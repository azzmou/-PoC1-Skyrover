# PoC‑1 Skyrover — Integrated UAV–UGV System (ROS 2 Humble)

[![Status](https://img.shields.io/badge/status-proof--of--concept-yellow)](https://github.com/azzmou/-PoC1-Skyrover)
[![ROS2](https://img.shields.io/badge/ROS%202-Humble-blue)](https://index.ros.org/doc/ros2/)
[![License](https://img.shields.io/badge/license-check%20per%20package-lightgrey)](./)

Indice
- Descrizione
- Documentazione
- Panoramica architetturale
- Struttura del repository
- Requisiti
- Installazione e build
- Esecuzione (Simulazione / Robot reale / Docker)
- Drone → Rover bridge (drone_to_rover_goal)
- Reinforcement Learning (PPO)
- Verifica e diagnostica
- Problemi noti e fix
- Contribuire
- Crediti e licenze
- Contatti

## Descrizione
PoC‑1 Skyrover è un proof‑of‑concept per l'integrazione cooperative in tempo reale tra un UAV (drone) e un UGV (rover) usando ROS 2 (Humble) e DDS. Il sistema integra simulazione, bridge di comunicazione, planner Nav2 custom, moduli di RL per navigazione e supporto per UGV reale (Beast).

Componenti principali:
- Rover UGV simulato in Gazebo con Nav2.
- Drone UAV simulato (SimNet Aero / ArduPilot SITL) con QGroundControl e MAVROS2.
- Nodo ROS 2 custom per il bridge Drone → Rover (conversione pose → goal Nav2).
- Plugin Nav2 custom (A*, Straight‑Line, costmap gradient layer).
- Modulo RL (PPO) per navigazione.
- Supporto per UGV reale Beast (YOLOv11 ROS2, LiDAR, joystick).

## Documentazione
Documentazione completa e report del PoC:
- docs/PoC1_Skyrover_Report.pdf

## Panoramica architetturale
Pipeline di alto livello:
SimNet Aero (ArduPilot SITL) → MAVLink → QGroundControl (forwarding) → MAVROS2 → ROS 2 topics → drone_to_rover_goal.py (conversione pose UAV → Nav2 goals) → Nav2 → Rover (sim/real).

Caratteristiche del bridge:
- Zero-at-first-pose, scaling, offset
- EMA smoothing, hysteresis, cooldown
- Gestione yaw e mirroring su /move_base_simple/goal

## Struttura del repository
Root: Sim_Rover/
- Dockerfile, docker_build.sh, docker_run.sh, docker_attach.sh, docker_init.sh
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

Nota: Ogni package ROS2 contiene CMakeLists.txt, package.xml, sorgenti, config e launch. Cartelle build/, install/, log/, models/, __pycache__/ sono ignorate tramite .gitignore.

## Requisiti
- OS: Linux (raccomandato) — supporto parziale su macOS/Windows con adattamenti
- ROS 2 Humble
- Colcon build
- CMake, build-essential, compilers (g++, clang++)
- Python 3.8+
- pip, virtualenv (per componenti Python)
- Gazebo / Ignition (configurazione usata nel progetto)
- Docker (opzionale, per container)
- FastDDS / RMW implementation compatibile (es. rmw_fastrtps_cpp)

## Installazione e build
1. Clona il repository:
```
git clone https://github.com/azzmou/-PoC1-Skyrover.git
cd -PoC1-Skyrover/Sim_Rover
```

2. (Opzionale) Inizializza submodules:
```
git submodule update --init --recursive
```

3. Build workspace ROS2:
```
colcon build
source install/setup.bash
```

4. Build selettivo (es. RL package):
```
colcon build --packages-select rover_rl_navigation
source install/setup.bash
```

## Esecuzione — Simulazione (Gazebo + Nav2)
Principali launch:
```
ros2 launch rover_bringup navigation_sim.launch.py
ros2 launch rover_bringup slam_sim.launch.py
```
Mondi inclusi (esempi):
- maze.sdf
- warehouse.sdf
- depot.sdf

## Esecuzione — MAVROS2 / Drone pipeline
Avvia MAVROS2 per collegamento con SITL:
```
ros2 launch mavros mavros.launch.py \
  fcu_url:=udp://@127.0.0.1:14551 \
  gcs_url:=udp://@127.0.0.1:14560
```
Verifica:
```
ros2 topic list | grep mavros
ros2 topic echo /mavros/local_position/pose --once
```

## Drone → Rover Bridge (drone_to_rover_goal)
Nodo chiave che converte pose UAV in goal per Nav2 con smoothing e hysteresis.

Esempio di esecuzione:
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

Parametri principali:
- drone_pose_topic: topic di input pose drone
- goal_topic: topic su cui pubblicare goal processati
- mirror_move_base_simple: copia su /move_base_simple/goal
- goal_frame: frame target (es. map)
- zero_at_first_pose: azzera la prima pose (utile per scala)
- x_offset / y_offset: offset applicati
- ema_alpha: fattore smoothing esponenziale
- min_xy_move: soglia minima di movimento per considerare nuovo goal
- cooldown_sec: tempo minimo tra due pubblicazioni
- copy_yaw / yaw_fixed_deg: gestione yaw

## Esecuzione — UGV reale (Beast)
Ambiente consigliato:
```
export ROS_DOMAIN_ID=10
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export UGV_MODEL=ugv_beast
export LDLIDAR_MODEL=ld19
```

Launch principali:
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
Modello salvato (esempio):
- src/pkg/rover_rl_navigation/rover_rl_navigation/models/ppo_rover_model.zip

Inference (run modello salvato):
```
ros2 run rover_rl_navigation run_trained_model.py
```

## Docker
Script inclusi per build/run/attach:
- ./docker_build.sh
- ./docker_run.sh
- ./docker_attach.sh
- ./docker_init.sh

Costruire immagine:
```
./docker_build.sh
```
Eseguire container:
```
./docker_run.sh
```
Attach alla sessione:
```
./docker_attach.sh
```

(Controllare il Dockerfile nella root per variabili e porte esposte.)

## Verifica e diagnostica
Comandi utili per verificare i flussi principali:
```
ros2 topic info /goal_pose -v
ros2 topic echo /global_costmap/costmap --once
ros2 topic info /cmd_vel -v
ros2 lifecycle get /bt_navigator
```
Verificare connessione MAVROS:
```
ros2 topic list | grep mavros
ros2 topic echo /mavros/local_position/pose --once
```

## Problemi noti & Fix rapidi
| Problema | Causa probabile | Fix suggerito |
|---|---:|---|
| Rover non si muove | Goals fuori scala | Impostare zero_at_first_pose=true, min_xy_move=0.4–0.6 |
| Jitter goals | Rumore MAVROS | ema_alpha=0.3–0.5, cooldown_sec >= 0.8 |
| Nav2 non pianifica | Frame mismatch (TF) | Controllare goal_frame (es. map) e TF tree |
| Problemi DDS | Dominio/transport non corretti | ROS_DOMAIN_ID=10, FASTDDS_SHM_TRANSPORT_DISABLE=1 |

## Contribuire
- Apri issue per bug o feature.
- Crea branch dal main: feat/<descrizione> o fix/<descrizione>.
- Includi test automatici quando possibile.
- Mantieni coerenza nello stile (clang-format per C++, black/isort per Python).

Checklist PR:
1. Fork -> branch -> implementazione
2. Aggiungi test / aggiorna documentazione
3. Esegui colcon build e test locali
4. Apri PR con descrizione e passi per riprodurre

## Crediti
- Principal Supervisor: Pietro
- Tutors: Stefano (Robot), Nicola (Drone)
- Leads: Azzeddine (Robot & Integration), Koti (Drone)
- Team: Amir, Ahmad, Serena

## Licenze
Le licenze dei singoli pacchetti sono incluse nelle rispettive cartelle (LICENSE ove presente). Il progetto è sviluppato come PoC ufficiale della 5G Academy – Politecnico di Bari.

Per dettagli tecnici approfonditi: consultare docs/PoC1_Skyrover_Report.pdf

---

Se vuoi, posso:
- adattare il README per pubblicazione (aggiungere badge CI, coverage, run instructions step-by-step),
- generare example launch files o uno quickstart script,
- creare una sezione "Troubleshooting" estesa con comandi diagnostici.
Dimmi quale preferisci e provvedo alla versione successiva.
