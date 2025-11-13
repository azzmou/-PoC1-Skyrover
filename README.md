PoC-1 Skyrover – Integrated UAV–UGV System (ROS 2 Humble)

5G Academy – Università degli studi Federico II

Documentazione completa disponibile in:
docs/PoC1_Skyrover_Report.pdf

1. Overview

Questo workspace contiene l’intero sistema realizzato per il PoC-1 Skyrover, integrando:

Rover UGV simulato in Gazebo + Nav2

Drone UAV simulato in SimNet Aero + QGroundControl + MAVROS2

Nodo ROS 2 custom per il bridge Drone → Rover (goal_pose)

Plugin custom per Nav2 (A*, Straight-Line, costmap gradient layer)

Modulo di Reinforcement Learning (PPO)

Supporto a UGV reale Beast (YOLOv11 ROS2 + LiDAR + joystick)

L’obiettivo è la cooperazione real-time UAV–UGV tramite ROS 2 e DDS condiviso.

2. Repository Structure
Sim_Rover/
├── Dockerfile
├── docker_build.sh
├── docker_run.sh
├── docker_init.sh
├── docker_attach.sh
├── docs/
│   └── PoC1_Skyrover_Report.pdf
└── src/pkg/
    ├── costmap_plugin/
    ├── drone_listener/
    ├── nav2_astar_planner/
    ├── nav2_straightline_planner/
    ├── rover_bringup/
    ├── rover_description_pkg/
    ├── rover_gazebo/
    └── rover_rl_navigation/


Ogni package ROS 2 contiene i propri file (CMakeLists.txt, package.xml, sorgenti, config e launch).
I folder generati (build/, install/, log/, models/, __pycache__/) sono ignorati via .gitignore.

3. System Architecture

Pipeline UAV → UGV:

SimNet Aero (ArduPilot SITL) → MAVLink

QGroundControl → forwarding MAVLink

MAVROS2 → MAVLink → ROS 2 topics

drone_to_rover_goal.py → conversione pose UAV → Nav2 goals

Rover + Nav2 → pianificazione e movimento

4. Drone → Rover Bridge (Key Node)

Il nodo drone_to_rover_goal.py implementa:

Zero-at-first-pose

Scaling e offset pose

EMA smoothing

Hysteresis (min_xy_move + cooldown_sec)

Gestione yaw

Mirroring su /move_base_simple/goal

Comando di esecuzione consigliato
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

5. UGV Beast (Real Robot)
Environment
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export UGV_MODEL=ugv_beast
export LDLIDAR_MODEL=ld19

Launch principali
ros2 launch ugv_bringup bringup_lidar.launch.py
ros2 launch yolov11_ros2 camera_yolo.launch.py
ros2 launch ugv_joy joy_ctrl.launch.py

6. Simulation (Gazebo + Nav2)
Launch principali
ros2 launch rover_bringup navigation_sim.launch.py
ros2 launch rover_bringup slam_sim.launch.py

Mondi inclusi

maze.sdf

warehouse.sdf

depot.sdf

7. Reinforcement Learning (PPO)
Training
colcon build --packages-select rover_rl_navigation
source install/setup.bash
ros2 run rover_rl_navigation train_rl.py

Modello salvato
src/pkg/rover_rl_navigation/rover_rl_navigation/models/ppo_rover_model.zip

Inference
ros2 run rover_rl_navigation run_trained_model.py

8. MAVROS2 – UAV Telemetry Pipeline
Launch MAVROS2
ros2 launch mavros mavros.launch.py \
  fcu_url:=udp://@127.0.0.1:14551 \
  gcs_url:=udp://@127.0.0.1:14560

Verifica connessione
ros2 topic list | grep mavros
ros2 topic echo /mavros/local_position/pose --once

9. Verification Checklist
ros2 topic info /goal_pose -v
ros2 topic echo /global_costmap/costmap --once
ros2 topic info /cmd_vel -v
ros2 lifecycle get /bt_navigator

10. Docker Usage
Build
./docker_build.sh

Run
./docker_run.sh

Attach
./docker_attach.sh

11. Known Issues & Fixes
Problema	Causa	Fix
Rover non si muove	Goals fuori scala	zero_at_first_pose=true, min_xy_move=0.4–0.6
Jitter goals	Rumore MAVROS	ema_alpha=0.3–0.5, cooldown_sec >= 0.8
Nav2 non pianifica	Frame mismatch	goal_frame=map, controllare TF
Problemi DDS	Dominio/transport	ROS_DOMAIN_ID=10, FASTDDS_SHM_TRANSPORT_DISABLE=1
12. Credits

Principal Supervisor: Pietro

Tutors: Stefano (Robot), Nicola (Drone)

Leads: Azzeddine (Robot & Integration), Koti (Drone)

Team: Amir, Ahmad, Serena

13. License

Le licenze dei singoli pacchetti sono contenute nelle rispettive cartelle (LICENSE ove presente).
Il progetto è sviluppato come PoC ufficiale della 5G Academy – Politecnico di Bari.
