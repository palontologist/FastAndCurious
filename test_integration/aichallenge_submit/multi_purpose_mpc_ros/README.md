# multi_purpose_mpc_ros

このパッケージはリポジトリ内（`aichallenge/workspace/src/aichallenge_submit/multi_purpose_mpc_ros/`）に直接収録されています。別途 `git clone` は不要です。

## build

autoware コンテナ内で実行します（`make autoware-bash` または `make autoware-build`）：

```bash
cd /aichallenge/workspace
colcon build --symlink-install --allow-overriding gyro_odometer \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- ビルド時に仮想環境が `${ROS_WS}/install/multi_purpose_mpc_ros/.venv` に作成されます。

## run

### MPC コントローラー
```bash
ros2 run multi_purpose_mpc_ros run_mpc_controller.bash
```

### MPC シミュレーション
```bash
ros2 run multi_purpose_mpc_ros run_mpc_simulation.bash
```

### まとめて起動（コントローラー + シミュレーション）
```bash
ros2 launch multi_purpose_mpc_ros test.launch.xml
```

### Solo practice (Dom fast) vs gate mode

Two MPC configurations ship in `config/`; launch selection is by file, not by tuning at runtime:

| Mode | Config | ref_vel | Path source | Startup |
|---|---|---|---|---|
| **Gate / 6 challenges (default in `aichallenge_submit_launch`)** | `config.yaml` | `ref_vel.yaml` | `planning/scenario_planning/trajectory` when available, else the same closed csv loop | waits up to `trajectory_wait_timeout` (10 s via `mpc.launch.xml`) |
| Solo practice (`practice_mode:=true`) | `practice_config.yaml` | `ref_vel_dom.yaml` | closed csv loop (`circular_csv: true`), never waits for a trajectory topic | immediate |

Gate-mode scenario coverage: obstacle avoidance is **on by default** in gate mode (`use_obstacle_avoidance` in `mpc.launch.xml`, forced off in practice mode) — MPC corridor constraints from the occupancy map plus dynamic obstacles from both `/v2x/vehicle_positions` (other vehicles) and `/aichallenge/objects` (simulator-published gate obstacles, `[x,y,z,radius]` Float64MultiArray per the official interface spec; corridor-filtered), which steers around a stuck vehicle headless (2.0 m closest centre distance in the core test). `stuck_recovery_controller` (launched in `reference.launch.xml`) reverses/boosts out after contact. Scenario-specific behaviours in gate mode: **Stop** — if an obstacle ahead blocks the corridor (no side room ≥ vehicle width within its corridor bounds, `find_blocking_obstacle` in `core/map.py`), the controller brakes to a hold at braking distance instead of creeping into it; when the simulator judging zone (`/aichallenge/pitstop/area`) lies ahead of that obstacle, the hold target is inside the zone (obstacles beyond the zone are withheld from the MPC map while armed so corridor avoidance doesn't steer the car out of the zone), while a zone with no blocking obstacle (pass/green) is driven through normally; **Overtake/Curve** — corridor MPC steers around when room exists; **Narrow** — speed capped by ahead corridor width (8/12/16 km/h for <3/<4/<5 m); **Reverse** — if the spawn heading is opposite the forward csv loop at the closest waypoint, the reversed closed loop is followed, and heading-misaligned topic trajectories are rejected. Limitations: in this launch stack the trajectory topic comes from `simple_trajectory_generator`'s fixed raceline, so stop/overtake/reverse-course behaviour fully depends on the evaluator stack publishing a scenario-aware `planning/scenario_planning/trajectory` (or V2X positions for the stuck vehicle); with only the fixed raceline, avoidance relies on map+V2X+objects corridor MPC, the stop/narrow rules above, and stuck recovery. Startup never blocks waiting for a trajectory (the control loop adopts a valid topic path when it arrives, subject to nearest-distance < 15 m and > 25 m remaining from the car's nearest waypoint — this rejects the garage raceline's end segment at a track-start spawn, which otherwise stops the car ~15 m in); reaching an accepted open path's end holds a stop with a warning (`practice_mode:=true` for continuous laps).

Dom practice tuning: `v_max 30 km/h`, `ay_max 11.5`, `a_max 1.2`, `steer_rate_max 0.50`, `wp_id_offset 0` (Aug 43 s-era profile), with ref_vel sections of 30 km/h on straights and 28 km/h at wp 155/265/320. Gate mode keeps the Oct 10 conservative profile (`v_max 20`, `ay_max 6.5`).

Run solo practice through the full launch (AWSIM):

```bash
ros2 launch aichallenge_submit_launch aichallenge_submit.launch.xml \
  simulation:=true use_sim_time:=true sensor_model:=... launch_vehicle_interface:=... practice_mode:=true
```

Or the MPC node alone against an already-running stack:

```bash
ros2 launch multi_purpose_mpc_ros mpc_controller.launch.py practice_mode:=true
```

Per-lap telemetry (`mean_speed`, `stuck`, `collisions`) is logged at each lap boundary so lap-time changes can be attributed.

### Attribution
This repository includes code derived from:

Multi-Purpose-MPC  
Author: Mats Steinweg  
Original repository: https://github.com/matssteinweg/Multi-Purpose-MPC

Used with permission from the author.
