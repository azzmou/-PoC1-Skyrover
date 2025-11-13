 PoC-1 Skyrover — Integrated UAV–UGV System (ROS 2 Humble)

[![Status](https://img.shields.io/badge/status-proof--of--concept-yellow)](https://github.com/azzmou/-PoC1-Skyrover)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue)](https://index.ros.org/doc/ros2/)
[![License](https://img.shields.io/badge/license-per-package-lightgrey)](./)

Table of Contents
- Description
- Full documentation
- System overview
- Repository structure
- Requirements
- Installation and build
- Running — Simulation
- Running — MAVROS / UAV pipeline
- Drone → Rover bridge (drone_to_rover_goal)
- Running — Real UGV (Beast)
- Reinforcement Learning (PPO)
- Docker
- Verification / diagnostics
- Known issues & quick fixes
- Contributing
- Credits
- Licenses
- Contact

## Description
PoC-1 Skyrover is a proof-of-concept for real-time cooperative operation between an Unmanned Aerial Vehicle (UAV) and an Unmanned Ground Vehicle (UGV) using ROS 2 (Humble) and DDS. The workspace integrates simulation and real-robot support, a drone→rover bridge, custom Nav2 planners and costmap plugins, and a reinforcement learning navigation module.

Core components:
- UGV rover simulated in Gazebo with Nav2.
- UAV simulated with SimNet Aero / ArduPilot SITL, QGroundControl and MAVROS2.
- ROS 2 node bridging drone pose → Nav2 goals.
- Custom Nav2 planners (A*, straight-line) and costmap gradient layer.
- Reinforcement Learning module (PPO) for rover navigation.
- Support for the real UGV "Beast" (YOLOv11 ROS2, LiDAR, joystick).

## Full documentation
Complete project report:
- docs/PoC1_Skyrover_Report.pdf

## System overview
High-level pipeline:
SimNet Aero (ArduPilot SITL) → MAVLink → QGroundControl (forwarding) → MAVROS2 → ROS 2 topics → drone_to_rover_goal.py (convert UAV pose → Nav2 goal) → Nav2 → Rover (sim or real)

Bridge features:
- Zero-at-first-pose to handle scale/offset
- Scaling and XY offsets
- Exponential moving average (EMA) smoothing
- Hysteresis with min movement threshold and cooldown
- Yaw handling and optional mirroring to /move_base_simple/goal

## Repository structure
Root: Sim_Rover/
- Dockerfile
- docker_build.sh, docker_run.sh, docker_init.sh, docker_attach.sh
- docs/PoC1_Skyrover_Report.pdf
- src/pkg/
  - costmap_plugin/
  - drone_listener/ (drone_to_rover_goal node)
  - nav2_astar_planner/
  - nav2_straightline_planner/
  - rover_bringup/
  - rover_description_pkg/
  - rover_gazebo/
  - rover_rl_navigation/

Each ROS 2 package contains its CMakeLists.txt, package.xml, source files, configs and launch files. Generated folders (build/, install/, log/, models/, __pycache__/) are ignored via .gitignore.

## Requirements
- Linux (recommended). macOS/Windows possible with adaptations.
- ROS 2 Humble
- colcon
- CMake, build-essential, g++/clang++
- Python 3.8+
- pip, virtualenv
- Gazebo / Ignition dependencies as used in the project
- Docker (optional)
- A DDS RMW implementation (e.g. rmw_fastrtps_cpp / Fast DDS)

## Installation and build
1. Clone repo:
```
git clone https://github.com/azzmou/-PoC1-Skyrover.git
cd -PoC1-Skyrover/Sim_Rover
```

2. (Optional) Initialize submodules:
```
git submodule update --init --recursive
```

3. Build workspace:
```
colcon build
source install/setup.bash
```

4. Build single package (example):
```
colcon build --packages-select rover_rl_navigation
source install/setup.bash
```

## Running — Simulation (Gazebo + Nav2)
Main launch files:
```
ros2 launch rover_bringup navigation_sim.launch.py
ros2 launch rover_bringup slam_sim.launch.py
```
Included worlds:
- maze.sdf
- warehouse.sdf
- depot.sdf

Use RViz/ROS tools to inspect TFs, costmaps and topics.

## Running — MAVROS / UAV telemetry pipeline
Start MAVROS to connect to SITL:
```
ros2 launch mavros mavros.launch.py \
  fcu_url:=udp://@127.0.0.1:14551 \
  gcs_url:=udp://@127.0.0.1:14560
```
Verify MAVROS topics:
```
ros2 topic list | grep mavros
ros2 topic echo /mavros/local_position/pose --once
```

## Drone → Rover bridge (drone_to_rover_goal)
This ROS 2 node converts drone local pose into Nav2 goals for the rover, applying smoothing, offsets and hysteresis.

Example run command:
```
ros2 run drone_listener drone_to_rover_goal \
  --ros-args \
  -p drone_pose_topic:=/mavros/local_position/pose \
  -p goal_topic:=/goal_pose \
  -p mirror_move_base_simple:=true \
  -p mbs_topic:=/move_base_simple/goal \
  -p goal_frame:=map \
  -p zero_at_first_pose:=true \
  -p x_offset:=0.0 -p y_offset:=0.0 \
  -p ema_alpha:=0.35 \
  -p min_xy_move:=0.40 \
  -p cooldown_sec:=0.80 \
  -p copy_yaw:=true -p yaw_fixed_deg:=0.0
```

Key parameters:
- drone_pose_topic: input pose topic (drone)
- goal_topic: processed goal topic to publish
- mirror_move_base_simple: duplicate to /move_base_simple/goal if true
- goal_frame: frame of published goals (e.g. map)
- zero_at_first_pose: zero/normalize at the first received pose
- x_offset / y_offset: XY offsets applied to goals
- ema_alpha: EMA alpha for smoothing
- min_xy_move: minimum XY displacement required to accept a new goal
- cooldown_sec: minimum time between consecutive goal publications
- copy_yaw / yaw_fixed_deg: yaw handling options

## Running — Real UGV (Beast)
Recommended environment variables:
```
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export UGV_MODEL=ugv_beast
export LDLIDAR_MODEL=ld19
```

Primary launch commands:
```
ros2 launch ugv_bringup bringup_lidar.launch.py
ros2 launch yolov11_ros2 camera_yolo.launch.py
ros2 launch ugv_joy joy_ctrl.launch.py
```

## Reinforcement Learning (PPO)
Training:
```
colcon build --packages-select rover_rl_navigation
source install/setup.bash
ros2 run rover_rl_navigation train_rl.py
```
Saved model example:
- src/pkg/rover_rl_navigation/rover_rl_navigation/models/ppo_rover_model.zip

Run trained model:
```
ros2 run rover_rl_navigation run_trained_model.py
```

## Docker
Helper scripts:
- ./docker_build.sh
- ./docker_run.sh
- ./docker_attach.sh
- ./docker_init.sh

Build image:
```
./docker_build.sh
```
Run container:
```
./docker_run.sh
```
Attach:
```
./docker_attach.sh
```
Check the Dockerfile for exposed ports, volumes and environment variables.

## Verification / diagnostics
Useful checks:
```
ros2 topic info /goal_pose -v
ros2 topic echo /global_costmap/costmap --once
ros2 topic info /cmd_vel -v
ros2 lifecycle get /bt_navigator
ros2 topic list | grep mavros
ros2 topic echo /mavros/local_position/pose --once
```

## Known issues & quick fixes
- Rover does not move
  - Cause: Goals out of scale
  - Fix: set zero_at_first_pose=true, min_xy_move in [0.4, 0.6]
- Goal jitter
  - Cause: noisy MAVROS pose
  - Fix: ema_alpha=0.3–0.5, cooldown_sec >= 0.8
- Nav2 does not plan
  - Cause: frame mismatch (TF)
  - Fix: ensure goal_frame=map and TF tree is correct
- DDS connectivity problems
  - Cause: domain/transport mismatch
  - Fix: set ROS_DOMAIN_ID=10 and FASTDDS_SHM_TRANSPORT_DISABLE=1 if needed

## Contributing
- Open an issue to discuss major changes.
- Use branch names like feat/<desc> or fix/<desc>.
- Include tests for new behavior where possible.
- Follow formatting tools (clang-format for C++, black/isort for Python).
PR checklist:
1. Fork -> feature branch -> implement
2. Add/update tests and documentation
3. Run colcon build and local tests
4. Open PR with description and reproduction steps

## Credits
- Principal Supervisor: Pietro
- Tutors: Stefano (Robot), Nicola (Drone)
- Leads: Azzeddine (Robot & Integration), Koti (Drone)
- Team: Amir, Ahmad, Serena

## Licenses
Each package may include its own LICENSE file. This PoC has been developed under the 5G Academy — University of Naples Federico II. Check individual package folders for license details.
The licenses for the individual packages are included in their respective folders (LICENSE files where present). The project was developed as the official PoC of the 5G Academy — University of Naples Federico II.
## Contact
Repository: https://github.com/azzmou/-PoC1-Skyrover  
Author / Lead: azzmou

For technical details and in-depth explanations see docs/PoC1_Skyrover_Report.pdf
