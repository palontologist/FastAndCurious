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
| **Solo practice (default in `aichallenge_submit_launch`)** | `practice_config.yaml` | `ref_vel_dom.yaml` | closed csv loop (`circular_csv: true`), never waits for a trajectory topic | immediate |
| Gate / topic-follow (`practice_mode:=false`) | `config.yaml` | `ref_vel.yaml` | `planning/scenario_planning/trajectory` when available, else the same closed csv loop | waits up to `trajectory_wait_timeout` (10 s via `mpc.launch.xml`) |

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
