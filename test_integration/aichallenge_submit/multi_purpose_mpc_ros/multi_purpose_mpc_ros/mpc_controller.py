#!/usr/bin/env python3

import yaml
from typing import List, Tuple, Optional, NamedTuple
import dataclasses
from scipy import sparse
from scipy.sparse import dia_matrix
import numpy as np
import copy
import os
import shutil
from datetime import datetime

# ROS 2
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import Parameter
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

from std_msgs.msg import Empty, Bool, Float32MultiArray, Float64MultiArray, Int32
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, Pose2D, Point, Vector3
from std_msgs.msg import ColorRGBA

from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter

# autoware
from autoware_auto_control_msgs.msg import AckermannControlCommand
from autoware_auto_planning_msgs.msg import Trajectory
from v2x_msgs.msg import V2XVehiclePositionArray
from multi_purpose_mpc_ros.v2x_vehicle_tracker import (
    V2XVehicleTracker,
    predictions_to_obstacles,
)

# Multi_Purpose_MPC
from multi_purpose_mpc_ros.core.map import (
    Map,
    Obstacle,
    obstacles_from_flat_array,
    find_blocking_obstacle,
    find_obstacle_ahead,
    zone_entry_distance,
)
from multi_purpose_mpc_ros.core.reference_path import ReferencePath
from multi_purpose_mpc_ros.core.spatial_bicycle_models import BicycleModel
from multi_purpose_mpc_ros.core.MPC import MPC
from multi_purpose_mpc_ros.core.utils import load_waypoints, kmh_to_m_per_sec, load_ref_path

# Project
from multi_purpose_mpc_ros.common import convert_to_namedtuple, file_exists
from multi_purpose_mpc_ros.simulation_logger import SimulationLogger
from multi_purpose_mpc_ros.obstacle_manager import ObstacleManager
from multi_purpose_mpc_ros.exexution_stats import ExecutionStats
from multi_purpose_mpc_ros_msgs.msg import AckermannControlBoostCommand, PathConstraints, BorderCells
from multi_purpose_mpc_ros.tools.reference_velocity_configulator import ReferenceVelocityConfigulator


RED = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
YELLOW = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)
CYAN = ColorRGBA(r=0.0, g=156.0 / 255.0, b=209.0 / 255.0, a=1.0)

def array_to_ackermann_control_command(stamp, u: np.ndarray, acc: float) -> AckermannControlCommand:
    msg = AckermannControlCommand()
    msg.stamp = stamp
    msg.lateral.stamp = stamp
    msg.lateral.steering_tire_angle = u[1]
    msg.lateral.steering_tire_rotation_rate = 2.0
    msg.longitudinal.stamp = stamp
    msg.longitudinal.speed = u[0]
    msg.longitudinal.acceleration = acc
    return msg

def yaw_from_quaternion(q: Quaternion):
    sqx = q.x * q.x
    sqy = q.y * q.y
    sqz = q.z * q.z
    sqw = q.w * q.w

    # Cases derived from https://orbitalstation.wordpress.com/tag/quaternion/
    sarg = -2 * (q.x*q.z - q.w*q.y) / (sqx + sqy + sqz + sqw) # normalization added from urdfom_headers

    if sarg <= -0.99999:
        yaw = -2. * np.arctan2(q.y, q.x)
    elif sarg >= 0.99999:
        yaw = 2. * np.arctan2(q.y, q.x)
    else:
        yaw = np.arctan2(2. * (q.x*q.y + q.w*q.z), sqw + sqx - sqy - sqz)

    return yaw

def odom_to_pose_2d(odom: Odometry) -> Pose2D:
    pose = Pose2D()
    pose.x = odom.pose.pose.position.x
    pose.y = odom.pose.pose.position.y
    pose.theta = yaw_from_quaternion(odom.pose.pose.orientation)

    return pose

@dataclasses.dataclass
class MPCConfig:
    N: int
    Q: dia_matrix
    R: dia_matrix
    QN: dia_matrix
    v_max: float
    a_min: float
    a_max: float
    ay_max: float
    delta_max: float
    steer_rate_max: float
    control_rate: float
    steering_tire_angle_gain_var: float
    accel_low_pass_gain: float
    steer_low_pass_gain: float
    wp_id_offset: int
    use_max_kappa_pred: bool


class MPCController(Node):

    PKG_PATH: str = get_package_share_directory('multi_purpose_mpc_ros') + "/"
    # MAX_LAPS = 6
    MAX_LAPS = 10000
    BUG_VEL = 40.0 # km/h
    BUG_ACC = 400.0

    SHOW_PLOT_ANIMATION = False
    PLOT_RESULTS = False
    ANIMATION_INTERVAL = 20

    KP = 100.0

    def __init__(self, config_path: str, ref_vel_config_path: Optional[str]) -> None:
        super().__init__("mpc_controller") # type: ignore

        # declare parameters
        self.declare_parameter("use_boost_acceleration", False)
        self.declare_parameter("use_obstacle_avoidance", False)
        self.declare_parameter("use_stats", False)
        # How long to wait for an Autoware trajectory at startup before
        # falling back to the csv_path loop (solo practice: set small/0 via
        # practice config, where update_by_topic is false anyway).
        self.declare_parameter("trajectory_wait_timeout", 30.0)

        # get parameters
        self.use_sim_time = self.get_parameter("use_sim_time").get_parameter_value().bool_value
        self.USE_BUG_ACC = self.get_parameter("use_boost_acceleration").get_parameter_value().bool_value
        self.USE_OBSTACLE_AVOIDANCE = self.get_parameter("use_obstacle_avoidance").get_parameter_value().bool_value
        self.use_stats = self.get_parameter("use_stats").get_parameter_value().bool_value
        # Launch may pass this as a string substitution; accept both types.
        _tw = self.get_parameter("trajectory_wait_timeout").get_parameter_value()
        self._trajectory_wait_timeout = float(
            _tw.double_value if _tw.type_ == Parameter.Type.DOUBLE else _tw.string_value)

        self._config_path = config_path
        self._ref_vel_config_path: Optional[str] = ref_vel_config_path
        self._cfg = self._load_config()
        self._odom: Optional[Odometry] = None
        self._enable_control = True
        self._initialize()
        self._setup_parameters_callback()
        self._setup_pub_sub()

        if self.use_sim_time:
            self.get_logger().warn("------------------------------------")
            self.get_logger().warn("use_sim_time is enabled!")
            self.get_logger().warn("------------------------------------")
        if self.USE_BUG_ACC:
            self.get_logger().warn("------------------------------------")
            self.get_logger().warn("USE_BUG_ACC is enabled!")
            self.get_logger().warn("------------------------------------")
        if self.USE_OBSTACLE_AVOIDANCE:
            self.get_logger().warn("------------------------------------")
            self.get_logger().warn("USE_OBSTACLE_AVOIDANCE is enabled!")
            self.get_logger().warn("------------------------------------")

    def _load_config(self) -> NamedTuple:

        # logging content
        with open(self._config_path, "r") as f:
            config_content = f.read()
            self.get_logger().info(
                "\n" +
                "----- config.yaml -----\n"+
                config_content + "\n" +
                "-----------------------")

        if self._ref_vel_config_path is not None:
            with open(self._ref_vel_config_path, "r") as f:
                ref_vel_config_content = f.read()
                self.get_logger().info(
                    "\n" +
                    "----- ref_vel.yaml -----\n"+
                    ref_vel_config_content + "\n" +
                    "-----------------------")

        with open(self._config_path, "r") as f:
            cfg: NamedTuple = convert_to_namedtuple(yaml.safe_load(f)) # type: ignore

        # Check if the files exist
        mandatory_files = [cfg.map.yaml_path, cfg.waypoints.csv_path] # type: ignore
        for file_path in mandatory_files:
            file_exists(self.in_pkg_share(file_path))
        return cfg

    def _create_reference_path_from_autoware_trajectory(self, trajectory: Trajectory) -> Optional[ReferencePath]:
        # Validate/dedupe topic points: an empty or degenerate trajectory
        # (planner failure, garage CSV not yet loaded) must never replace a
        # working reference path. ReferencePath() indexes wp_x[-1], so an
        # empty point list would raise here instead of degrading gracefully.
        wp_x: List[float] = []
        wp_y: List[float] = []
        for p in trajectory.points:
            x, y = float(p.pose.position.x), float(p.pose.position.y)
            if not (np.isfinite(x) and np.isfinite(y)):
                return None
            if wp_x and np.hypot(x - wp_x[-1], y - wp_y[-1]) < 0.1:
                continue
            wp_x.append(x)
            wp_y.append(y)
        if len(wp_x) < 10:
            self.get_logger().warn(
                f"Ignoring trajectory with only {len(wp_x)} valid points; keeping current reference path")
            return None

        cfg_ref_path = self._cfg.reference_path # type: ignore
        # Topic trajectories are open planned paths (garage -> track, or an
        # Autoware plan to a goal), never a closed loop: force circular=False
        # here. The closed-loop csv fallback uses circular_csv instead (see
        # _initialize.create_ref_path) so the two no longer share one flag.
        reference_path = ReferencePath(
            self._map,
            wp_x,
            wp_y,
            cfg_ref_path.resolution,
            cfg_ref_path.smoothing_distance,
            cfg_ref_path.max_width,
            False)

        mpc_config = self._mpc_cfg
        speed_profile_constraints = {
            "a_min": mpc_config.a_min, "a_max": mpc_config.a_max,
            "v_min": 0.0, "v_max": mpc_config.v_max, "ay_max": mpc_config.ay_max}

        if not reference_path.compute_speed_profile(speed_profile_constraints):
            return None

        return reference_path

    def _build_reversed_csv_path(self) -> Optional[ReferencePath]:
        """Closed csv loop traversed in reverse (Reverse-course scenario)."""
        fwd = self._csv_reference_path
        xs = [wp.x for wp in fwd.waypoints][::-1]
        ys = [wp.y for wp in fwd.waypoints][::-1]
        cfg_ref_path = self._cfg.reference_path # type: ignore
        path = ReferencePath(
            self._map, xs, ys,
            cfg_ref_path.resolution, cfg_ref_path.smoothing_distance,
            cfg_ref_path.max_width, True)
        mpc_config = self._mpc_cfg
        ok = path.compute_speed_profile({
            "a_min": mpc_config.a_min, "a_max": mpc_config.a_max,
            "v_min": 0.0, "v_max": mpc_config.v_max, "ay_max": mpc_config.ay_max})
        if not ok:
            return None
        if not self.USE_OBSTACLE_AVOIDANCE:
            path.update_simple_path_constraints(self._mpc.N, self._car.safety_margin)
        return path

    def _switch_csv_path(self, reversed_direction: bool) -> bool:
        if reversed_direction:
            if self._reversed_csv_path is None:
                try:
                    self._reversed_csv_path = self._build_reversed_csv_path()
                except Exception as e:
                    self.get_logger().warn(
                        f"Failed to build reversed reference path ({e!r}); keeping forward csv path")
                    return False
                if self._reversed_csv_path is None:
                    self.get_logger().warn("Reversed reference path has no valid speed profile; keeping forward csv path")
                    return False
            target = self._reversed_csv_path
        else:
            target = self._csv_reference_path
        self._reference_path = target
        self._car.reference_path = target
        self._car.update_reference_path(target)
        self._using_reversed_csv = reversed_direction
        return True

    def _update_direction_from_heading(self) -> None:
        """Keep the csv loop direction aligned with the car heading.

        The SafetyGate runs all six scenarios in ONE node session (the
        simulator teleports/resets the kart between tests), so this runs
        at startup AND periodically in the control loop: a Reverse-course
        spawn mid-run must switch to the reversed loop, and a later
        forward spawn must switch back. A topic path whose direction no
        longer agrees with the heading is dropped back to the csv loop.
        """
        pose = self._car.temporal_state
        dists = np.hypot(self._forward_xy[:, 0] - pose.x, self._forward_xy[:, 1] - pose.y)
        fwd_wp = self._csv_reference_path.waypoints[int(np.argmin(dists))]
        align_fwd = float(np.cos(pose.psi - fwd_wp.psi))
        dropped_topic = False
        if self._using_topic_path:
            twp = self._car.reference_path.get_waypoint(self._car.wp_id)
            if float(np.cos(pose.psi - twp.psi)) < -0.5:
                self.get_logger().warn(
                    "Heading opposite topic trajectory direction (scenario reset?); "
                    "dropping topic path back to csv loop")
                self._using_topic_path = False
                self._topic_path_hash = None
                dropped_topic = True
            else:
                return
        if dropped_topic:
            self._switch_csv_path(align_fwd < 0)
        elif align_fwd < 0 and not self._using_reversed_csv:
            if self._switch_csv_path(True):
                self.get_logger().warn(
                    "Heading opposite forward csv loop direction; "
                    "following reversed reference path (Reverse scenario)")
        elif align_fwd > 0.5 and self._using_reversed_csv:
            if self._switch_csv_path(False):
                self.get_logger().warn(
                    "Heading aligned with forward csv loop; resuming forward reference path")

    def _narrow_corridor_cap_kmh(self) -> Optional[float]:
        """Speed cap when the drivable corridor ahead is narrow (Narrow /
        Curve scenarios): narrower corridor -> lower cap."""
        path = self._car.reference_path
        min_width = np.inf
        for k in range(self._mpc.N):
            wp = path.get_waypoint(self._car.wp_id + k)
            if wp.ub is None or wp.lb is None:
                continue
            min_width = min(min_width, wp.ub - wp.lb)
        if min_width < 3.0:
            return 8.0
        if min_width < 4.0:
            return 12.0
        if min_width < 5.0:
            return 16.0
        return None

    def _try_update_reference_path_from_topic(self) -> None:
        """Swap in the latest topic trajectory if it is new and usable.

        Fixes the Oct 16 failure: a fresh ReferencePath has
        ``path_constraints is None`` until update_simple_path_constraints()
        runs on it (MPC.__init__ only does this for the initial path), so
        swapping paths bare crashed MPC._init_problem with
        ``TypeError: 'NoneType' object is not subscriptable`` at the first
        swap (loop 100) and the node died before producing any output.
        Constraints are therefore computed BEFORE the swap, and any build
        failure keeps the current (csv fallback) path instead of crashing.
        Identical republications (simple_trajectory_generator republishes
        the same CSV every second) are skipped by point hash so the control
        loop does not rebuild a ~600-waypoint path every 100 loops.
        """
        if self._trajectory is None:
            return
        points_hash = hash(tuple(
            (round(float(p.pose.position.x), 3), round(float(p.pose.position.y), 3))
            for p in self._trajectory.points))
        if points_hash == self._topic_path_hash:
            return
        # Throttle rebuilds: a replanning publisher changes points every
        # publish, and building a path costs ~1 s. At most one build
        # attempt per 200 loops (5 s at 40 Hz); startup builds immediately.
        loop_now = getattr(self, "_loop", 0)
        if loop_now - self._last_topic_build_loop < 200:
            return
        self._last_topic_build_loop = loop_now
        try:
            new_path = self._create_reference_path_from_autoware_trajectory(self._trajectory)
        except Exception as e:  # degenerate/partial plans must not kill control
            self.get_logger().warn(
                f"Failed to build reference path from trajectory ({e!r}); keeping current path",
                throttle_duration_sec=5.0)
            return
        if new_path is None or new_path.n_waypoints < 50:
            return
        # Reject plans that do not cover the car (wrong-segment teleport
        # would also corrupt wp_id and the ref_vel section lookup), and
        # plans whose closest waypoint is near the END of the path: the
        # garage raceline passes the track start twice, so from a track-
        # start spawn the closest waypoint is wp ~545/568 with ~15 m of
        # path left; accepting it drives to the open end and stops
        # forever (v_ref=0 at the final waypoint). Require a meaningful
        # remaining length ahead of the car.
        pose = self._car.temporal_state
        wps_xy = np.array([(wp.x, wp.y) for wp in new_path.waypoints])
        dists = np.hypot(wps_xy[:, 0] - pose.x, wps_xy[:, 1] - pose.y)
        nearest_idx = int(np.argmin(dists))
        dist_to_path = float(dists[nearest_idx])
        s_at_nearest = float(np.cumsum(new_path.segment_lengths)[nearest_idx])
        remaining_m = new_path.length - s_at_nearest
        if dist_to_path > 15.0 or remaining_m < max(25.0, 0.10 * new_path.length):
            self.get_logger().warn(
                f"Ignoring trajectory: {dist_to_path:.1f} m from car, "
                f"{remaining_m:.1f} m remaining from nearest waypoint; keeping current path",
                throttle_duration_sec=5.0)
            return
        # Heading must roughly agree with the path direction at the nearest
        # waypoint (a reversed-course spawn must not adopt the forward
        # raceline; the reversed csv path is used instead).
        heading_align = float(np.cos(pose.theta - new_path.waypoints[nearest_idx].psi))
        if heading_align < 0.3:
            self.get_logger().warn(
                f"Ignoring trajectory heading-misaligned (cos={heading_align:.2f}); keeping current path",
                throttle_duration_sec=5.0)
            return
        if not self.USE_OBSTACLE_AVOIDANCE:
            new_path.update_simple_path_constraints(self._mpc.N, self._car.safety_margin)
        self._reference_path = new_path
        self._car.reference_path = new_path
        self._car.update_reference_path(new_path)
        self._using_topic_path = True
        self._using_reversed_csv = False
        self._topic_path_hash = points_hash
        self.get_logger().info(
            f"Following topic trajectory: {new_path.n_waypoints} waypoints, "
            f"{new_path.length:.1f} m")

    def _setup_parameters_callback(self) -> None:
        def declatre_parameters():
            cfg_mpc = self._cfg.mpc
            self.declare_parameter("v_max", cfg_mpc.v_max)
            self.declare_parameter("steering_tire_angle_gain_var", cfg_mpc.steering_tire_angle_gain_var)
            self.declare_parameter("Q0", cfg_mpc.Q[0])
            self.declare_parameter("Q1", cfg_mpc.Q[1])
            self.declare_parameter("Q2", cfg_mpc.Q[2])
            self.declare_parameter("R0", cfg_mpc.R[0])
            self.declare_parameter("R1", cfg_mpc.R[1])
            self.declare_parameter("QN0", cfg_mpc.QN[0])
            self.declare_parameter("QN1", cfg_mpc.QN[1])
            self.declare_parameter("QN2", cfg_mpc.QN[2])

            mpc_cfg = self._mpc_cfg
            self.declare_parameter("ay_max", mpc_cfg.ay_max)
            self.declare_parameter("accel_low_pass_gain", mpc_cfg.accel_low_pass_gain)
            self.declare_parameter("steer_low_pass_gain", mpc_cfg.steer_low_pass_gain)
            self.declare_parameter("wp_id_offset", mpc_cfg.wp_id_offset)

        def param_cb(parameters):
            cfg_mpc = self._cfg.mpc # type: ignore
            mpc_cfg = self._mpc_cfg

            def update_Q(index: int, value: float):
                cfg_mpc.Q[index] = value
                mpc_cfg.Q = sparse.diags(cfg_mpc.Q)
                self._mpc.update_Q(mpc_cfg.Q)
                self.get_logger().warn(f"Q[{index}] was updated to '{value}'")

            def update_R(index: int, value: float):
                cfg_mpc.R[index] = value
                mpc_cfg.R = sparse.diags(cfg_mpc.R)
                self._mpc.update_R(mpc_cfg.R)
                self.get_logger().warn(f"R[{index}] was updated to '{value}'")

            def update_QN(index: int, value: float):
                cfg_mpc.QN[index] = value
                mpc_cfg.QN = sparse.diags(cfg_mpc.QN)
                self._mpc.update_QN(mpc_cfg.QN)
                self.get_logger().warn(f"QN[{index}] was updated to '{value}'")

            for param in parameters:
                if param.name == "v_max" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.v_max = param.value
                    self._mpc.update_v_max(kmh_to_m_per_sec(param.value))
                    v_ref: List[float] = [kmh_to_m_per_sec(param.value)] * len(self._reference_path.waypoints)
                    self._reference_path.set_v_ref(v_ref)

                    self.get_logger().warn(f"v_max was updated to '{param.value}' [km/h]")

                elif param.name == "steering_tire_angle_gain_var" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.steering_tire_angle_gain_var = param.value
                    self.get_logger().warn(f"steering_tire_angle_gain_var was updated to '{param.value}'")

                elif param.name == "Q0" and param.type_ == Parameter.Type.DOUBLE:
                    update_Q(0, param.value)
                elif param.name == "Q1" and param.type_ == Parameter.Type.DOUBLE:
                    update_Q(1, param.value)
                elif param.name == "Q2" and param.type_ == Parameter.Type.DOUBLE:
                    update_Q(2, param.value)


                elif param.name == "R0" and param.type_ == Parameter.Type.DOUBLE:
                    update_R(0, param.value)
                elif param.name == "R1" and param.type_ == Parameter.Type.DOUBLE:
                    update_R(1, param.value)

                elif param.name == "QN0" and param.type_ == Parameter.Type.DOUBLE:
                    update_QN(0, param.value)
                elif param.name == "QN1" and param.type_ == Parameter.Type.DOUBLE:
                    update_QN(1, param.value)
                elif param.name == "QN2" and param.type_ == Parameter.Type.DOUBLE:
                    update_QN(2, param.value)

                elif param.name == "ay_max" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.ay_max = param.value
                    self._mpc.update_ay_max(param.value)
                    self.get_logger().warn(f"ay_max was updated to '{param.value}'")

                elif param.name == "accel_low_pass_gain" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.accel_low_pass_gain = param.value
                    self.get_logger().warn(f"accel_low_pass_gain was updated to '{param.value}'")

                elif param.name == "steer_low_pass_gain" and param.type_ == Parameter.Type.DOUBLE:
                    mpc_cfg.steer_low_pass_gain = param.value
                    self.get_logger().warn(f"steer_low_pass_gain was updated to '{param.value}'")

                elif param.name == "wp_id_offset" and param.type_ == Parameter.Type.INTEGER:
                    mpc_cfg.wp_id_offset = param.value
                    self._mpc.update_wp_id_offset(param.value)
                    self.get_logger().warn(f"wp_id_offset was updated to '{param.value}'")


            return SetParametersResult(successful=True)

        declatre_parameters()
        self.add_on_set_parameters_callback(param_cb)

    def _initialize(self) -> None:
        def create_map() -> Map:
            return Map(self.in_pkg_share(self._cfg.map.yaml_path)) # type: ignore

        def create_ref_path(map: Map) -> ReferencePath:
            cfg_ref_path = self._cfg.reference_path # type: ignore
            # The csv fallback is a closed circuit loop, the topic path is
            # open. They must not share the `circular` flag: Oct 16 set
            # circular=false for topic mode, which also made the csv loop
            # non-circular -> v_ref=0 at the seam and a horizon/constraints
            # shape crash (MPC.py) every lap. circular_csv defaults to
            # circular for configs that predate the split.
            csv_circular = getattr(cfg_ref_path, "circular_csv", cfg_ref_path.circular)

            is_ref_path_given = cfg_ref_path.csv_path != "" # type: ignore
            if is_ref_path_given:
                print("Using given reference path")
                wp_x, wp_y, _, _ = load_ref_path(self.in_pkg_share(self._cfg.reference_path.csv_path)) # type: ignore
                return ReferencePath(
                    map,
                    wp_x,
                    wp_y,
                    cfg_ref_path.resolution,
                    cfg_ref_path.smoothing_distance,
                    cfg_ref_path.max_width,
                    csv_circular)

            else:
                print("Using waypoints to create reference path")
                wp_x, wp_y = load_waypoints(self.in_pkg_share(self._cfg.waypoints.csv_path)) # type: ignore

                return ReferencePath(
                    map,
                    wp_x,
                    wp_y,
                    cfg_ref_path.resolution,
                    cfg_ref_path.smoothing_distance,
                    cfg_ref_path.max_width,
                    csv_circular)


        def create_obstacles() -> List[Obstacle]:
            use_csv_obstacles = self._cfg.obstacles.csv_path != "" # type: ignore
            if use_csv_obstacles:
                obstacles_file_path = self.in_pkg_share(self._cfg.obstacles.csv_path) # type: ignore
                obs_x, obs_y = load_waypoints(obstacles_file_path)
                obstacles = []
                for cx, cy in zip(obs_x, obs_y):
                    obstacles.append(Obstacle(cx=cx, cy=cy, radius=self._cfg.obstacles.radius)) # type: ignore
                self._obstacle_manager = ObstacleManager(self._map, obstacles)
                return obstacles
            else:
                return []

        def create_car(ref_path: ReferencePath) -> BicycleModel:
            cfg_model = self._cfg.bicycle_model # type: ignore
            return BicycleModel(
                ref_path,
                cfg_model.length,
                cfg_model.width,
                1.0 / self._cfg.mpc.control_rate) # type: ignore

        def create_mpc(car: BicycleModel) -> Tuple[MPCConfig, MPC]:
            cfg_mpc = self._cfg.mpc # type: ignore

            mpc_cfg = MPCConfig(
                cfg_mpc.N,
                sparse.diags(cfg_mpc.Q),
                sparse.diags(cfg_mpc.R),
                sparse.diags(cfg_mpc.QN),
                kmh_to_m_per_sec(self.BUG_VEL if self.USE_BUG_ACC else cfg_mpc.v_max),
                cfg_mpc.a_min,
                cfg_mpc.a_max,
                cfg_mpc.ay_max,
                np.deg2rad(cfg_mpc.delta_max_deg),
                cfg_mpc.steer_rate_max,
                cfg_mpc.control_rate,
                cfg_mpc.steering_tire_angle_gain_var,
                cfg_mpc.accel_low_pass_gain,
                cfg_mpc.steer_low_pass_gain,
                cfg_mpc.wp_id_offset,
                cfg_mpc.use_max_kappa_pred)

            state_constraints = {
                "xmin": np.array([-np.inf, -np.inf, -np.inf]),
                "xmax": np.array([np.inf, np.inf, np.inf])}
            input_constraints = {
                "umin": np.array([0.0, -np.tan(mpc_cfg.delta_max) / car.length]),
                "umax": np.array([mpc_cfg.v_max, np.tan(mpc_cfg.delta_max) / car.length])}

            # mpcからのsteer指令出力は、gainを掛けて出力され、その状態で車体のsteer rate limit が適用されるため、
            # mpcの制御計算におけるsteer_rate_maxは、実際のsteer_rate_maxをgainで除した値で設定する
            scaled_steer_rate_max = mpc_cfg.steer_rate_max / mpc_cfg.steering_tire_angle_gain_var

            mpc = MPC(
                car,
                mpc_cfg.N,
                mpc_cfg.Q,
                mpc_cfg.R,
                mpc_cfg.QN,
                state_constraints,
                input_constraints,
                mpc_cfg.ay_max,
                scaled_steer_rate_max,
                mpc_cfg.wp_id_offset,
                self.USE_OBSTACLE_AVOIDANCE,
                self._cfg.reference_path.use_path_constraints_topic,
                mpc_cfg.use_max_kappa_pred)

            return mpc_cfg, mpc

        def compute_speed_profile(car: BicycleModel, mpc_config: MPCConfig) -> None:
            speed_profile_constraints = {
                "a_min": mpc_config.a_min, "a_max": mpc_config.a_max,
                "v_min": 0.0, "v_max": mpc_config.v_max, "ay_max": mpc_config.ay_max}
            car.reference_path.compute_speed_profile(speed_profile_constraints)

        def create_ref_vel_configulator() -> Optional[ReferenceVelocityConfigulator]:
            if self._ref_vel_config_path is None:
                return None
            return ReferenceVelocityConfigulator(self, self._config_path, self._ref_vel_config_path)

        self._map = create_map()
        self._reference_path = create_ref_path(self._map)
        self._car = create_car(self._reference_path)
        self._mpc_cfg, self._mpc = create_mpc(self._car)
        compute_speed_profile(self._car, self._mpc_cfg)

        self._ref_vel_configulator: Optional[ReferenceVelocityConfigulator] = create_ref_vel_configulator()

        self._trajectory: Optional[Trajectory] = None
        self._path_constraints = None
        # Topic-path state: ref_vel sections are indexed by csv-loop wp_id,
        # so they must not be applied while following a topic path.
        self._using_topic_path = False
        self._topic_path_hash: Optional[int] = None
        self._last_topic_build_loop = -10 ** 9
        # Reverse-course state: forward csv loop kept for possible reversal.
        self._csv_reference_path = self._reference_path
        self._forward_xy = np.array([(wp.x, wp.y) for wp in self._reference_path.waypoints])
        self._reversed_csv_path: Optional[ReferencePath] = None
        self._using_reversed_csv = False
        self._filtered_obstacles: List[Obstacle] = []
        # Simulator judging zone from /aichallenge/pitstop/area:
        # (cx, cy, yaw, size_x, size_y) in map frame, or None.
        self._pitstop_area = None
        self._stop_latched = False

        # Obstacles
        if self.USE_OBSTACLE_AVOIDANCE:
            self._static_obstacles: List[Obstacle] = create_obstacles()
            self._dynamic_obstacles: List[Obstacle] = []
            # Simulator objects from /aichallenge/objects (gate scenarios);
            # merged with V2X dynamic obstacles in the control loop.
            self._object_obstacles: List[Obstacle] = []
            self._obstacles_updated = bool(self._static_obstacles)
            v2x_cfg = self._cfg.v2x_obstacle_avoidance  # type: ignore
            self._v2x_tracker = V2XVehicleTracker(
                v_max_safety=float(v2x_cfg.v_max_safety),
                position_jump_threshold=float(v2x_cfg.position_jump_threshold),
                warn_callback=self.get_logger().warn,
            )
            self._v2x_vehicle_radius = float(v2x_cfg.vehicle_radius)
            mpc_N = int(self._cfg.mpc.N)  # type: ignore
            t_horizon = mpc_N / float(self._cfg.mpc.control_rate)  # type: ignore
            self._v2x_t_samples = [
                k * t_horizon / max(mpc_N - 1, 1) for k in range(mpc_N)
            ]
            # コリドー外の V2X 障害物で MPC のコリドー狭窄/反転が起きないよう、
            # ref-path 近傍のみに絞り込む。閾値 = max_width/2 + vehicle_radius + 余白。
            ref_max_width = float(self._cfg.reference_path.max_width)  # type: ignore
            self._v2x_corridor_threshold_sq = (
                ref_max_width / 2.0 + self._v2x_vehicle_radius + 0.5
            ) ** 2
            wps = self._reference_path.waypoints
            self._waypoint_xy = np.asarray(
                [(wp.x, wp.y) for wp in wps], dtype=np.float64)

        # Laps
        self._current_laps = 1
        self._last_lap_time = 0.0
        self._lap_times = [None] * (self.MAX_LAPS + 1) # +1 means include lap 0

        # condition
        self._last_condition = None
        self._last_colliding_time = None

        # per-lap telemetry
        self._lap_speed_sum = 0.0
        self._lap_speed_count = 0
        self._lap_speed_min = None
        self._lap_speed_max = 0.0
        self._lap_stuck_time = 0.0
        self._lap_collision_count = 0
        self._stuck_start_time = None
        self.STUCK_SPEED_KMH = 3.0
        self.STUCK_MIN_DURATION = 2.0

        # stats
        self._stats = ExecutionStats(self.get_logger(), window_size=50, record_count_threshold=1000)

        # save config
        if self._cfg.common.save_config:
            self._save_config()

    def _save_config(self) -> None:
        now = datetime.now().strftime("%Y%m%d_%H%M%S")
        dst_dir = self.PKG_PATH + f"log/{now}"
        os.makedirs(dst_dir, exist_ok=True)
        shutil.copy(self._config_path, os.path.join(dst_dir, "config.yaml"))

    def _setup_pub_sub(self) -> None:
        # Publishers
        if self.USE_BUG_ACC:
          self._command_pub = self.create_publisher(
            AckermannControlBoostCommand, "/boost_commander/command", 1)
        else:
          self._command_pub = self.create_publisher(
            AckermannControlCommand, "/control/command/control_cmd", 1)
          self._command_raw_pub = self.create_publisher(
            AckermannControlCommand, "/control/command/control_cmd_raw", 1)
          print("use normal ackermann control command")

        # NOTE:評価環境での可視化のためにダミーのトピック名を使用
        self._mpc_pred_pub = self.create_publisher(
            MarkerArray, "/mpc/prediction", 1)
        self._mpc_pred_pub_dummy = self.create_publisher(
            MarkerArray, "/planning/scenario_planning/lane_driving/motion_planning/obstacle_stop_planner/virtual_wall", 1)

        latching_qos = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        # NOTE:評価環境での可視化のためにダミーのトピック名を使用
        self._ref_path_pub = self.create_publisher(
            MarkerArray, "/mpc/ref_path", latching_qos)
        self._ref_path_pub_dummy = self.create_publisher(
            MarkerArray, "/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/debug/bound", latching_qos)

        # Subscribers
        self._odom_sub = self.create_subscription(
            Odometry, "/localization/kinematic_state", self._odom_callback, 1)
        self._control_mode_request_sub = self.create_subscription(
            Bool, "control/control_mode_request_topic", self._control_mode_request_callback, 1)
        # simple_trajectory_generator publishes with BEST_EFFORT/KEEP_LAST(1) — match it
        # so the subscription is QoS-compatible (rclpy default is RELIABLE).
        trajectory_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._trajectory_sub = self.create_subscription(
            Trajectory, "planning/scenario_planning/trajectory", self._trajectory_callback, trajectory_qos)
        self._stop_request_sub = self.create_subscription(
            Empty, "/control/mpc/stop_request", self._stop_request_callback, 1)

        if self.use_sim_time:
            self._awsim_status_sub = self.create_subscription(
                Float32MultiArray, "/awsim/status", self._awsim_status_callback, 1)
            self._condition_sub = self.create_subscription(
                Int32, "/aichallenge/pitstop/condition", self._condition_callback, 1)

        if self.USE_OBSTACLE_AVOIDANCE:
            if self._cfg.reference_path.use_path_constraints_topic: # type: ignore
                self._path_constraints_sub = self.create_subscription(
                    PathConstraints, "/path_constraints_provider/path_constraints", self._path_constraints_callback, 1)

            if self._cfg.reference_path.use_border_cells_topic: # type: ignore
                self._border_cells_sub = self.create_subscription(
                    BorderCells, "/path_constraints_provider/border_cells", self._border_cells_callback, 1)

            self._v2x_sub = self.create_subscription(
                V2XVehiclePositionArray,
                "/v2x/vehicle_positions",
                self._v2x_callback,
                1)

            # Simulator-published gate obstacles: /aichallenge/objects
            # Float64MultiArray [x, y, z, radius] * N (official interface
            # spec). BEST_EFFORT subscription is QoS-compatible with
            # either publisher reliability.
            objects_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=10,
            )
            self._objects_sub = self.create_subscription(
                Float64MultiArray,
                "/aichallenge/objects",
                self._objects_callback,
                objects_qos)

            # Judging zone (red stop area / green pass area) published as
            # /aichallenge/pitstop/area [x,y,z, quat(x,y,z,w), size_x,
            # size_y]. Latched reliable QoS, as in the organizers'
            # example marker node, so a late subscriber still gets it.
            pitstop_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self._pitstop_area_sub = self.create_subscription(
                Float64MultiArray,
                "/aichallenge/pitstop/area",
                self._pitstop_area_callback,
                pitstop_qos)

    def _create_ackerman_control_command(self, stamp, u, acc, bug_acc_enabled):
        v_cmd = u[0]
        steer_cmd = u[1]

        ackerman_cmd = array_to_ackermann_control_command(stamp.to_msg(), [v_cmd, steer_cmd], acc)

        if not self.USE_BUG_ACC:
            return ackerman_cmd

        ackerman_boost_cmd = AckermannControlBoostCommand()
        ackerman_boost_cmd.command = ackerman_cmd
        ackerman_boost_cmd.boost_mode = bug_acc_enabled
        return ackerman_boost_cmd

    def _publish_control_command(self, stamp, u, acc, bug_acc_enabled):
        cmd = self._create_ackerman_control_command(stamp, u, acc, bug_acc_enabled)

        # publish raw control command
        self._command_raw_pub.publish(cmd)

        # compensate steering angle for the real vehicle
        # AWSIMにおいても後段のactuation_cmd_converter でgainを考慮した指令を生成するため、実機/sim問わず
        # gain を掛ける
        cmd.lateral.steering_tire_angle *= self._mpc_cfg.steering_tire_angle_gain_var
        self._command_pub.publish(cmd)


    def _odom_callback(self, msg: Odometry) -> None:
        self._odom = msg

    def _control_mode_request_callback(self, msg):
        if msg.data and not self._enable_control:
            self.get_logger().info("Control mode request received")
            self._enable_control = True

    def _path_constraints_callback(self, msg: PathConstraints):
        self._reference_path.set_path_constraints(
            msg.upper_bounds, msg.lower_bounds, msg.rows, msg.cols)

    def _v2x_callback(self, msg: V2XVehiclePositionArray) -> None:
        try:
            self._v2x_tracker.update(msg)
            predictions = self._v2x_tracker.predict_all(self._v2x_t_samples)
            self._dynamic_obstacles = predictions_to_obstacles(
                predictions, self._v2x_vehicle_radius)
            self._obstacles_updated = True
        except Exception as e:  # malformed/unexpected V2X payload: ignore sample
            self.get_logger().warn(
                f"Ignoring malformed V2X message ({e!r})", throttle_duration_sec=5.0)

    def _pitstop_area_callback(self, msg: Float64MultiArray) -> None:
        try:
            d = msg.data
            if len(d) < 9:
                return
            x, y = float(d[0]), float(d[1])
            qx, qy, qz, qw = float(d[3]), float(d[4]), float(d[5]), float(d[6])
            yaw = float(np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))
            area = (x, y, yaw, float(d[7]), float(d[8]))
            if not all(np.isfinite(v) for v in area):
                return
            if area != self._pitstop_area:
                self._pitstop_area = area
                self.get_logger().info(
                    f"Judging zone (pitstop/area): center=({x:.1f}, {y:.1f}) "
                    f"yaw={np.rad2deg(yaw):.1f}deg size=({d[7]:.1f} x {d[8]:.1f}) m")
        except Exception as e:
            self.get_logger().warn(
                f"Ignoring malformed /aichallenge/pitstop/area message ({e!r})",
                throttle_duration_sec=5.0)

    def _objects_callback(self, msg: Float64MultiArray) -> None:
        try:
            self._object_obstacles = obstacles_from_flat_array(msg.data)
            self._obstacles_updated = True
        except Exception as e:  # malformed payload must not kill control
            self.get_logger().warn(
                f"Ignoring malformed /aichallenge/objects message ({e!r})",
                throttle_duration_sec=5.0)

    def _filter_obstacles_to_corridor(self, obstacles: List[Obstacle]) -> List[Obstacle]:
        if not obstacles or self._waypoint_xy.size == 0:
            return obstacles
        thr_sq = self._v2x_corridor_threshold_sq
        wps = self._waypoint_xy
        kept: List[Obstacle] = []
        for ob in obstacles:
            dxy = wps - np.array([ob.cx, ob.cy], dtype=np.float64)
            if np.min(np.einsum('ij,ij->i', dxy, dxy)) <= thr_sq:
                kept.append(ob)
        return kept

    def _border_cells_callback(self, msg: BorderCells):
        self._reference_path.set_border_cells(
            msg.dynamic_upper_bounds, msg.dynamic_lower_bounds, msg.rows, msg.cols)

    def _trajectory_callback(self, msg):
        self._trajectory = msg

    def _awsim_status_callback(self, msg):
        laps = int(msg.data[1])
        lap_time = msg.data[2]
        # section = int(msg.data[3])

        if self._current_laps is None:
            self._current_laps = 1 if laps == 0 else laps

        if laps > self._current_laps:
            mean_speed = self._lap_speed_sum / self._lap_speed_count if self._lap_speed_count else 0.0
            min_speed = self._lap_speed_min if self._lap_speed_min is not None else 0.0
            stuck_pct = 100.0 * self._lap_stuck_time / self._last_lap_time if self._last_lap_time > 0 else 0.0
            self.get_logger().info(
                f'\033[32mLap {self._current_laps} completed! Lap time: {self._last_lap_time} s\033[0m')
            self.get_logger().info(
                f'  lap {self._current_laps} telemetry: '
                f'mean_speed={mean_speed:.1f} km/h '
                f'min_speed={min_speed:.1f} km/h '
                f'max_speed={self._lap_speed_max:.1f} km/h '
                f'stuck={self._lap_stuck_time:.1f}s ({stuck_pct:.1f}%) '
                f'collisions={self._lap_collision_count}')
            self._lap_times[self._current_laps] = self._last_lap_time
            self._current_laps = laps
            self._lap_speed_sum = 0.0
            self._lap_speed_count = 0
            self._lap_speed_min = None
            self._lap_speed_max = 0.0
            self._lap_stuck_time = 0.0
            self._lap_collision_count = 0
            self._stuck_start_time = None

        self._last_lap_time = lap_time

    def _condition_callback(self, msg: Int32):
        if self._last_condition is None:
            self._last_condition = msg.data

        diff_condition = msg.data - self._last_condition
        if diff_condition > 30.0:
            self._last_colliding_time = self.get_clock().now()
            self._lap_collision_count += 1
            self.get_logger().warning(
                f"Collision detected! lap={self._current_laps} "
                f"total_this_lap={self._lap_collision_count}")
        self._last_condition = msg.data

    def _stop_request_callback(self, msg: Empty) -> None:
        if self._enable_control:
            self.get_logger().warn(f"Stop request received {self._enable_control}")
            self._enable_control = False

    def _wait_until_clock_received(self) -> None:
        if self.use_sim_time:
            self.get_logger().info(f"wait until clock received...")
            rate = self.create_rate(10)
            rate.sleep()
            self.get_logger().info(f">> OK!")

    def _wait_until_message_received(self, message_getter, message_name: str, timeout: float, rate_hz: int = 30) -> None:

        t_start = self.get_clock().now()
        rate = self.create_rate(rate_hz)

        self.get_logger().info(f"wait until {message_name} received...")

        while message_getter() is None:
            now = self.get_clock().now()
            if (now - t_start).nanoseconds > timeout * 1e9:
                self.get_logger().info(f"now: {now}, t_start: {t_start}")
                raise TimeoutError(f"Timeout while waiting for {message_name} message")
            rate.sleep()

        self.get_logger().info(f">> OK!")

    def _wait_until_odom_received(self, timeout: float = 30.) -> None:
        self._wait_until_message_received(lambda: self._odom, 'odometry', timeout)

    def _wait_until_trajectory_received(self, timeout: float = 30.) -> None:
        if self._cfg.reference_path.update_by_topic: # type: ignore
            try:
                self._wait_until_message_received(lambda: self._trajectory, 'trajectory', timeout)
            except TimeoutError:
                self.get_logger().warn(
                    "No trajectory received within timeout; "
                    "falling back to csv_path reference path")

    def _wait_until_path_constraints_received(self, timeout: float = 30.) -> None:
        if self.USE_OBSTACLE_AVOIDANCE and self._cfg.reference_path.use_path_constraints_topic: # type: ignore
            self._wait_until_message_received(lambda: self._reference_path.path_constraints, 'path constraints', timeout)

    def _publish_mpc_pred_marker(self, x_pred, y_pred):
        pred_marker_array = MarkerArray()
        m_base = Marker()
        m_base.header.frame_id = "map"
        m_base.ns = "mpc_pred"
        m_base.type = Marker.SPHERE
        m_base.action = Marker.ADD
        m_base.pose.position.z = 0.0
        m_base.scale = Vector3(x=0.5, y=0.5, z=0.5)
        m_base.color = self._pred_marker_color
        for i in range(len(x_pred)):
            m = copy.deepcopy(m_base)
            m.id = i
            m.pose.position.x = x_pred[i]
            m.pose.position.y = y_pred[i]
            pred_marker_array.markers.append(m) # type: ignore
        self._mpc_pred_pub.publish(pred_marker_array)
        self._mpc_pred_pub_dummy.publish(pred_marker_array)

    def _publish_ref_path_marker(self, ref_path: ReferencePath):
        WP_SPHERE_ENABLED = False

        ref_path_marker_array = MarkerArray()

        m_base = Marker()
        m_base.header.frame_id = "map"
        m_base.ns = "ref_path"
        m_base.type = Marker.LINE_STRIP
        m_base.action = Marker.ADD
        m_base.pose.position.z = 0.0
        m_base.scale.x = 0.2
        m_base.color = ColorRGBA(r=0.0, g=0.0, b=1.0, a=0.7)

        for i in range(len(ref_path.waypoints) - 1):
            m = copy.deepcopy(m_base)
            m.id = i
            start = Point()
            start.x = ref_path.waypoints[i].x
            start.y = ref_path.waypoints[i].y
            end = Point()
            end.x = ref_path.waypoints[i + 1].x
            end.y = ref_path.waypoints[i + 1].y
            m.points.append(start) # type: ignore
            m.points.append(end) # type: ignore
            ref_path_marker_array.markers.append(m) # type: ignore

        if WP_SPHERE_ENABLED:
            spheres = Marker()
            spheres.header.frame_id = "map"
            spheres.ns = "ref_path_point"
            spheres.type = Marker.SPHERE_LIST
            spheres.action = Marker.ADD
            radius = 0.2
            spheres.scale = Vector3(x=radius, y=radius, z=radius)
            spheres.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.7)
            for i in range(len(ref_path.waypoints) - 1):
                p = Point()
                p.x = ref_path.waypoints[i].x
                p.y = ref_path.waypoints[i].y
                p.z = 0.
                spheres.points.append(p) #type: ignore
            ref_path_marker_array.markers.append(spheres) # type: ignore

        self._ref_path_pub.publish(ref_path_marker_array)
        self._ref_path_pub_dummy.publish(ref_path_marker_array)

    def _control(self):
        now = self.get_clock().now()
        t = (now - self._t_start).nanoseconds / 1e9
        dt = (now - self._last_t).nanoseconds / 1e9

        self._last_t = now
        self._loop += 1

        # record and print execution stats
        if self.use_stats:
            self._stats.record()

        # self.get_logger().info("loop")
        self._control_rate.sleep()

        if self._loop % 100 == 0:
            # update reference path from topic (validated, constraints
            # precomputed, unchanged plans skipped; failures keep csv path)
            if self._cfg.reference_path.update_by_topic: # type: ignore
                self._try_update_reference_path_from_topic()
            # Scenario resets teleport the kart mid-run (single node session
            # for all six tests): re-check loop direction vs heading.
            self._update_direction_from_heading()
            if self._using_topic_path:
                remaining_m = self._car.reference_path.length - self._car.s
                if remaining_m < 15.0:
                    # Open topic path ended (planned stop / route end):
                    # hold position (v_ref=0 at final waypoint) instead of
                    # silently sitting forever with no explanation.
                    self.get_logger().warn(
                        "Topic trajectory end reached; holding stop. "
                        "Use practice_mode:=true for continuous csv laps.",
                        throttle_duration_sec=10.0)

            def plot_reference_path(car):
                import matplotlib.pyplot as plt
                import sys
                fig, ax = plt.subplots(1, 1)
                car.reference_path.show(ax)
                plt.show()
                sys.exit(1)
            # plot_reference_path(self._car)

        if self.USE_OBSTACLE_AVOIDANCE and self._obstacles_updated:
            self._obstacles_updated = False
            try:
                self._map.reset_map()
                filtered_dynamic = self._filter_obstacles_to_corridor(
                    self._dynamic_obstacles + self._object_obstacles)
                self._filtered_obstacles = filtered_dynamic
                map_obstacles = filtered_dynamic
                # Zone-stop arming: when a judging zone lies ahead of a
                # blocking obstacle, withhold obstacles beyond the zone's
                # far edge from the MPC map - otherwise corridor avoidance
                # steers the car sideways out of the zone before the stop
                # trigger fires. Stop detection still uses the full list.
                if self._pitstop_area is not None:
                    zone = zone_entry_distance(
                        self._car.reference_path, self._car.wp_id, self._pitstop_area)
                    if zone is not None:
                        far_edge_m = zone[0] + zone[1]
                        kept = []
                        for ob in filtered_dynamic:
                            ahead = find_obstacle_ahead(
                                self._car.reference_path, self._car.wp_id, [ob])
                            if ahead is None or ahead[0] <= far_edge_m + ob.radius:
                                kept.append(ob)
                        map_obstacles = kept
                self._map.add_obstacles(self._static_obstacles + map_obstacles)
                self._reference_path.reset_dynamic_constraints()
            except Exception as e:  # a bad V2X sample must not kill control
                self.get_logger().warn(
                    f"Obstacle map update failed ({e!r}); keeping previous map",
                    throttle_duration_sec=5.0)

        is_colliding = False
        if self._last_colliding_time is not None:
            elapsed_from_last_colliding = (now - self._last_colliding_time).nanoseconds / 1e9
            if elapsed_from_last_colliding < 5.0:
                is_colliding = True

        pose = odom_to_pose_2d(self._odom) # type: ignore
        v = self._odom.twist.twist.linear.x

        v_kmh = abs(v) * 3.6
        self._lap_speed_sum += v_kmh
        self._lap_speed_count += 1
        if self._lap_speed_min is None or v_kmh < self._lap_speed_min:
            self._lap_speed_min = v_kmh
        if v_kmh > self._lap_speed_max:
            self._lap_speed_max = v_kmh

        if self._enable_control and v_kmh < self.STUCK_SPEED_KMH:
            if self._stuck_start_time is None:
                self._stuck_start_time = now
            else:
                stuck_elapsed = (now - self._stuck_start_time).nanoseconds / 1e9
                if stuck_elapsed >= self.STUCK_MIN_DURATION:
                    self._lap_stuck_time += dt
        else:
            if self._stuck_start_time is not None and \
               (now - self._stuck_start_time).nanoseconds / 1e9 >= self.STUCK_MIN_DURATION:
                self.get_logger().warning(
                    f"STUCK lap={self._current_laps} for "
                    f"{(now - self._stuck_start_time).nanoseconds / 1e9:.1f}s "
                    f"at ({pose.x:.1f}, {pose.y:.1f})")
            self._stuck_start_time = None

        self._car.update_states(pose.x, pose.y, pose.theta)
        # print(f"car x: {self._car.temporal_state.x}, y: {self._car.temporal_state.y}, psi: {self._car.temporal_state.psi}")
        # print(f"mpc x: {self._mpc.model.temporal_state.x}, y: {self._mpc.model.temporal_state.y}, psi: {self._mpc.model.temporal_state.psi}")

        with self._stats.time_block("control"):
            u, max_delta = self._mpc.get_control()
            # self.get_logger().info(f"u: {u}")

        # ref_vel sections are tuned by csv-loop wp_id; on a topic path wp_id
        # indexes different geometry, so use the topic path's own speed
        # profile (computed in _create_reference_path_from_autoware_trajectory).
        if self._ref_vel_configulator is not None and not self._using_topic_path and not self._using_reversed_csv:
            ref_vel_mps = self._ref_vel_configulator.get_ref_vel(self._mpc.model.wp_id)
            ref_vel_kmph = min(
                kmh_to_m_per_sec(ref_vel_mps),
                self._mpc_cfg.v_max)
            self._mpc.update_v_max(ref_vel_kmph)
            v_ref: List[float] = [ref_vel_kmph] * len(self._reference_path.waypoints)
            self._reference_path.set_v_ref(v_ref)

        # SafetyGate behaviours (gate mode only; practice mode never enters):
        # narrow-corridor speed cap + stop before a blocking obstacle.
        if self.USE_OBSTACLE_AVOIDANCE:
            ref_vel_active = (self._ref_vel_configulator is not None
                              and not self._using_topic_path
                              and not self._using_reversed_csv)
            cap_kmh = self._narrow_corridor_cap_kmh()
            if cap_kmh is not None:
                self._mpc.update_v_max(min(kmh_to_m_per_sec(cap_kmh), self._mpc_cfg.v_max))
            elif not ref_vel_active:
                self._mpc.update_v_max(self._mpc_cfg.v_max)
            blocking = find_blocking_obstacle(
                self._car.reference_path, self._car.wp_id,
                self._filtered_obstacles,
                vehicle_width=float(self._cfg.bicycle_model.width))  # type: ignore
            # Judging-zone handling: a stop zone (red) counts only when a
            # blocking obstacle sits at/beyond it - then stop INSIDE the
            # zone. A pass zone (green) with no blocking obstacle, or an
            # overtakeable obstacle, is driven through normally.
            zone_stop = False
            zone_armed = False
            if self._pitstop_area is not None:
                zone = zone_entry_distance(
                    self._car.reference_path, self._car.wp_id, self._pitstop_area)
                if zone is not None:
                    d_zone, extent_m = zone
                    # Obstacle at/beyond the zone within 40 m lookahead
                    # (the 15 m blocking check alone fires too late when
                    # the obstacle sits well beyond the zone).
                    ahead_obs = find_obstacle_ahead(
                        self._car.reference_path, self._car.wp_id,
                        self._filtered_obstacles, lookahead_m=40.0)
                    if ahead_obs is not None and d_zone - 2.0 <= ahead_obs[0] <= d_zone + extent_m + 20.0:
                        zone_armed = True
                        target_m = d_zone + min(1.5, 0.3 * extent_m)
                        if target_m <= abs(v) ** 2 / (2.0 * abs(self._mpc_cfg.a_min)) + 0.5:
                            zone_stop = True
            if zone_stop or (self._stop_latched and (blocking is not None or zone_armed)):
                u[0] = 0.0
                self._stop_latched = True
                self.get_logger().warn(
                    "Stopping in judging zone before blocking obstacle",
                    throttle_duration_sec=5.0)
            elif blocking is not None:
                d_block, r_block = blocking
                brake_dist = abs(v) ** 2 / (2.0 * abs(self._mpc_cfg.a_min)) + r_block + 2.0
                if d_block <= brake_dist + 3.0:
                    u[0] = 0.0
                    self._stop_latched = True
                    self.get_logger().warn(
                        f"Blocking obstacle {d_block:.1f} m ahead; stopping",
                        throttle_duration_sec=5.0)
            else:
                self._stop_latched = False

        # override by brake command if control is disabled
        if not self._enable_control:
            last_v_cmd = self._last_u[0]
            if last_v_cmd < 0.5:
                u[0] = 0.0
            else:
                decel_v = last_v_cmd + self._mpc_cfg.a_min * dt
                u[0] = np.clip(decel_v, 0.0, self._mpc_cfg.v_max)

        if len(u) == 0:
            self.get_logger().error("No control signal", throttle_duration_sec=1)
            u = [0.0, 0.0]
            # continue

        acc = 0.
        bug_acc_enabled = False
        if self.USE_BUG_ACC:
            def deg2rad(deg):
                return deg * np.pi / 180.0

            if abs(v) > kmh_to_m_per_sec(44.0) or \
             (abs(v) > kmh_to_m_per_sec(38.0) and abs(max_delta) > deg2rad(12.0)):
                bug_acc_enabled = False
                acc = self._mpc_cfg.a_min / 3.0 * 2.0
                self._pred_marker_color = RED
            elif abs(v) > kmh_to_m_per_sec(41.0) or abs(u[1]) > deg2rad(10.0):
                bug_acc_enabled = False
                acc = self._mpc_cfg.a_max
                self._pred_marker_color = YELLOW
            else:
                bug_acc_enabled = True
                acc = 500.0
                self._pred_marker_color = CYAN
        else:
            acc =  self.KP * (u[0] - v)
            # print(f"v: {v}, u[0]: {u[0]}, acc: {acc}")
            acc = np.clip(acc, self._mpc_cfg.a_min, self._mpc_cfg.a_max)
        # u[0] = np.clip(last_u[0] + acc * dt, 0.0, self._mpc_cfg.v_max)

        # apply low pass filter to control signal
        acc = self._last_acc + (acc - self._last_acc) * self._mpc_cfg.accel_low_pass_gain
        u[1] = self._last_u[1] + (u[1] - self._last_u[1]) * self._mpc_cfg.steer_low_pass_gain

        self._last_acc = acc
        self._last_u[0] = u[0]
        self._last_u[1] = u[1]

        # update car state (use v for feedback actual speed)
        self._car.drive([v, u[1]])

        # Publish control command
        self._publish_control_command(now, u, acc, bug_acc_enabled)

        # Log states
        self._sim_logger.log(self._car, u, t)
        self._sim_logger.plot_animation(t, self._loop, self._current_laps, self._lap_times, is_colliding, u, self._mpc, self._car)

        # 約 0.25 秒ごとに予測結果を表示
        if (self._mpc.current_prediction is not None) and (self._loop % (self._mpc_cfg.control_rate // 4) == 0):
            self._publish_mpc_pred_marker(self._mpc.current_prediction[0], self._mpc.current_prediction[1]) # type: ignore

    def run(self) -> None:
        self._wait_until_clock_received()
        self._wait_until_odom_received()
        # No blocking trajectory wait at startup: if the evaluator stack
        # publishes no trajectory (or sim time is frozen until control
        # starts), a sim-clock timeout here can hang the node forever.
        # The control loop picks the topic up via
        # _try_update_reference_path_from_topic() as soon as a valid one
        # arrives; until then the circular csv loop drives. The
        # trajectory_wait_timeout parameter is retained for launch
        # compatibility but no longer blocks startup.
        self._wait_until_path_constraints_received()

        # initialize car states
        pose = odom_to_pose_2d(self._odom) # type: ignore
        self._car.update_states(pose.x, pose.y, pose.theta)
        self._car.update_reference_path(self._car.reference_path)
        self._update_direction_from_heading()

        # Start on the topic trajectory right away when one was received,
        # instead of driving the csv path for 100 loops and teleporting.
        if self._cfg.reference_path.update_by_topic: # type: ignore
            self._try_update_reference_path_from_topic()

        if self._ref_vel_configulator is None:
            self._publish_ref_path_marker(self._car.reference_path)

        self._pred_marker_color = CYAN

        # for i in range(10):
        #     self._obstacle_manager.push_next_obstacle()

        # initialize control states
        self._control_rate = self.create_rate(self._mpc_cfg.control_rate)
        self._sim_logger = SimulationLogger(
            self.get_logger(),
            self._car.temporal_state.x, self._car.temporal_state.y, self._cfg.sim_logger.animation_enabled, self.SHOW_PLOT_ANIMATION, self.PLOT_RESULTS, self.ANIMATION_INTERVAL) # type: ignore

        self._loop = 0
        self._last_acc = 0.0
        self._last_u = np.array([0.0, 0.0])
        self._t_start = self.get_clock().now()
        self._last_t = self._t_start

        self.get_logger().info("----------------------")
        self.get_logger().info("START!")
        self.get_logger().info("----------------------")

        while rclpy.ok() and (not self._sim_logger.stop_requested()):
            self._control()

    def stop(self):
        # Wait for stopping
        self.get_logger().warn("----------------------")
        self.get_logger().warn("Stopping...")
        self.get_logger().warn("----------------------")
        timeout_time = self.get_clock().now() + rclpy.time.Duration(seconds=5)
        while self._odom.twist.twist.linear.x > 0.1 and self.get_clock().now() < timeout_time:
            self._enable_control = False
            self._control()

        # Publish zero command to stop the car completely
        zero_cmd = self._create_ackerman_control_command(self.get_clock().now(), [0.0, 0.0], 0.0, False)
        self._command_pub.publish(zero_cmd)

        self.get_logger().warn(">> Stop Completed!")

        # show results
        self._sim_logger.show_results(self._current_laps, self._lap_times, self._car)

    @classmethod
    def in_pkg_share(cls, file_path: str) -> str:
        return cls.PKG_PATH + file_path
