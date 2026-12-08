# Piano di Implementazione — Booster K1 su ROS 2 Lyrical & Gazebo Sim 10 (High-Performance Python)

## 1. Obiettivo e Contesto Hardware

Costruire un framework completo, modulare e ad altissime prestazioni per programmare il robot umanoide bipede **Booster K1 (22 DoF)** in **Python 3.14** su **ROS 2 Lyrical** e **Gazebo Sim 10 (`gz-sim`)**, rispettando fedelmente l'architettura a 3 livelli definita in [`architecture.md`](./architecture.md) (`Controller` $\leftrightarrow$ `Middle layer` $\leftrightarrow$ `SIM_ROB`) e correggendo il rendering Mermaid del file per VS Code.

Poiché il sistema utilizza **Ubuntu 26.04 LTS**, **ROS 2 Lyrical** (`/opt/ros/lyrical`, compilato su Python 3.14), **Gazebo Sim 10.5.0**, CPU **Intel WhiskeyLake-U** e GPU integrata **Intel UHD Graphics 620** (senza GPU NVIDIA dedicata), ogni livello è progettato con librerie Python basate su core nativo C++/Rust/LLVM per mantenere un **Real-Time Factor (RTF)** elevato e latenze di controllo sub-millisecondo.

---

## 2. Architettura ROS 2 Mappata su `architecture.md`

```mermaid
flowchart TB
    subgraph ctrl["Controller"]
        ui["UserInterface (FastAPI + uvloop + WebSocket @ :8080)"]
        brain["Brain (py_trees Behavior Tree @ 20 Hz)"]
    end

    subgraph middle_layer["Middle layer"]
        perceptor["Perceptor (OpenCV RGB-D + Pinocchio FK + Motion Profiler @ 30-50 Hz)"]
    end

    subgraph sim["SIM_ROB"]
        rob["RobotBody (Hybrid: ONNX k1_walk + Pinocchio 4.1 IK + Numba PD @ 500 Hz)"]
        gz[("Gazebo Sim 10 + DART + gz_ros2_control")]
    end

    ui -->|"/robot/goal (Goal.msg)"| brain
    brain -->|"/robot/commands (BrainCommand.msg)"| perceptor
    perceptor -->|"/robot/actuation_middle (ActuationMiddle.msg)"| rob
    perceptor -->|"/robot/percepts (Percepts.msg)"| brain
    rob -->|"/joint_effort_controller/commands (actuation_low @ 500 Hz)"| gz
    gz -->|"/joint_states, /imu/data, /rgbd_camera/* (sensors_raw)"| rob
    rob -->|"/robot/sensors (RobotSensors.msg)"| perceptor

    classDef proc fill:#e8f1ff,stroke:#2b6cb0,color:#1a365d
    classDef simnode fill:#fff4e5,stroke:#c05621,color:#7b341e
    class ui,brain,rob,perceptor proc
    class gz simnode
```

### Mappatura Topic ROS 2

| Arco in `architecture.md` | Topic ROS 2 | Tipo Messaggio | Frequenza |
| :--- | :--- | :--- | :--- |
| `ui -->\|"goal"\| brain` | `/robot/goal` *(relativo `"goal"`)* | `booster_k1_interfaces/msg/Goal` | On-event / 20 Hz |
| `brain -->\|"commands"\| perceptor` | `/robot/commands` *(relativo `"commands"`)* | `booster_k1_interfaces/msg/BrainCommand` | 20 Hz |
| `perceptor -->\|"percepts"\| brain` | `/robot/percepts` *(relativo `"percepts"`)* | `booster_k1_interfaces/msg/Percepts` | 30–50 Hz |
| `perceptor -->\|"actuation_middle"\| rob` | `/robot/actuation_middle` *(relativo `"actuation_middle"`)* | `booster_k1_interfaces/msg/ActuationMiddle` | 50 Hz |
| `rob -->\|"sensors"\| perceptor` | `/robot/sensors` *(relativo `"sensors"`)* | `booster_k1_interfaces/msg/RobotSensors` | 100–200 Hz |
| `rob -->\|"actuation_low"\| gz` | `/joint_effort_controller/commands` | `std_msgs/msg/Float64MultiArray` | 500 Hz |
| `gz -->\|"sensors_raw"\| rob` | `/joint_states`, `/imu/data`, `/rgbd_camera/*` | Standard ROS 2 + `sensor_msgs` | 30–500 Hz |

---

## 3. Stack delle Librerie Scelte (Massima Velocità in Python)

| Livello / Compito | Libreria Scelta | Vantaggio Prestazionale su CPU Intel + UHD 620 |
| :--- | :--- | :--- |
| **Gestione pacchetti & Venv** | **`uv`** (Rust) | Risoluzione e installazione wheel `cp314` velocissima senza `ensurepip`, con `--system-site-packages` per vedere `rclpy` e `cv_bridge`. |
| **Trasporto ROS 2 / IPC** | **`rclpy` + FastDDS Shared Memory** | Profilo XML Shared Memory localhost (`fastdds_shm.xml`) per ridurre le copie su immagini RGB-D e stati giunto ad alta frequenza. |
| **Simulazione & Bridge (`SIM_ROB`)** | **Gazebo Sim 10 (DART) + `gz_ros2_control` + `ros_gz_image`** | Fisica C++ a 500 Hz (`dt = 0.002s`), collisioni suole semplificate a box primitivi ($\mu = 1.0$) e mondo leggero senza ombre pesanti (supporto `headless:=true`). |
| **Locomozione RL (`RobotBody`)** | **`onnxruntime` (CPUExecutionProvider AVX2)** | Policy ufficiale `k1_walk.pt` esportata in **`k1_walk.onnx`**: inferenza a 50 Hz sub-millisecondo senza caricare PyTorch a runtime. |
| **Cinematica & Dinamica (`RobotBody` / `Perceptor`)** | **`Pinocchio` (`pin`, C++ Eigen3 bindings)** | Cinematica diretta (FK), Jacobiani dei 22 DoF, Centro di Massa (CoM) e Inverse Kinematics CLIK in poche decine di microsecondi. |
| **Loop PD 500 Hz & Filtri** | **`NumPy` + `Numba` (`@njit`)** | Legge $\boldsymbol{\tau} = \text{clip}(\mathbf{K}_p(\mathbf{q}_d - \mathbf{q}) - \mathbf{K}_d\dot{\mathbf{q}}, \pm\boldsymbol{\tau}_{\max})$ compilata LLVM senza allocazioni dinamiche. |
| **Visione RGB-D (`Perceptor`)** | **`OpenCV` (`cv2`) + `cv_bridge` + `SciPy`** | Estrazione target, deproiezione 3D `(u, v, depth) -> (X, Y, Z)` vettorizzata e settori ostacoli a 320×240 @ 30 Hz. |
| **Decision Making (`Brain`)** | **`py_trees`** | Behavior Tree reattivo e modulare a 20 Hz: ogni comportamento è una classe Python isolata. |
| **Dashboard Web (`UserInterface`)** | **`FastAPI` + `uvicorn` + `uvloop` + `websockets`** | Event loop Cython su thread dedicato (`localhost:8080`): controlli goal/WASD, switch controller live `rl_onnx` $\leftrightarrow$ `pinocchio_pd`, telemetria 22 giunti/IMU e stream camera MJPEG. |

---

## 4. Struttura dei 4 Pacchetti ROS 2 (`src/`) & Fix `architecture.md`

### Fix Documentazione & Setup
- **`architecture.md`**: sostituzione `:::mermaid ... :::` $\to$ ```` ```mermaid ... ``` ````, rimozione spazi anomali nelle frecce, correzione `"Middle layer"`, aggiornamento `CoppeliaSim` $\to$ `GazeboSim`, oltre alla pulizia dell'estensione VS Code deprecata `bierner.markdown-mermaid` (conflitto con il renderer nativo di VS Code `1.148`).
- **`scripts/bootstrap.sh`**, **`scripts/export_k1_onnx.py`**, **`pyproject.toml`**, **`requirements.txt`**.

### Pacchetto 1: `src/booster_k1_interfaces` (`ament_cmake`)
- `msg/Goal.msg`: modalità (`stand`, `walk_vel`, `goto_pose`, `track_target`, `wave`, `kinematic_pose`, `estop`), backend (`rl_onnx` | `pinocchio_pd`), velocità/posa target, angoli testa e target braccia.
- `msg/BrainCommand.msg`: intento comportamentale generato dal `Brain` verso il `Perceptor`.
- `msg/Percepts.msg`: posa stimata `(x, y, yaw)`, assetto `(roll, pitch, yaw)`, altezza CoM, `is_fallen`, coordinate 3D `(X, Y, Z)` del target visivo e distanze minime ostacoli da depth map.
- `msg/ActuationMiddle.msg`: velocità profilate `(vx, vy, wz)`, riferimenti testa `(yaw, pitch)`, target braccia/postura e backend attivo.
- `msg/RobotSensors.msg`: stato dei 22 giunti (`pos`, `vel`, `effort`), IMU (`quat`, `gyro`, `accel`), odometria e frequenza del loop.

### Pacchetto 2: `src/booster_k1_description` (`ament_cmake`)
- `urdf/K1_22dof.urdf`, `urdf/K1_locomotion.urdf`, `mjcf/K1_22dof.xml`, `mjcf/K1_22dof_parallel.xml` e `meshes/*.STL` ufficiali da `BoosterRobotics/booster_assets`.
- `urdf/k1_22dof_gazebo.urdf.xacro`: path `package://booster_k1_description/meshes/...`, suole piedi semplificate a primitive `<box>` ($\mu_1=\mu_2=1.0$), plugin `<ros2_control>` (`GazeboSimSystem`) in modalità `effort`, IMU a 500 Hz su `trunk` e camera `rgbd_camera` (320×240 @ 30 Hz, FOV $105^\circ$) su `aahead_pitch_link`.
- `config/ros2_controllers.yaml`: `joint_state_broadcaster` + `joint_effort_controller` (`ForwardCommandController`) a 500 Hz.

### Pacchetto 3: `src/booster_k1_sim` (`ament_cmake`)
- `worlds/k1_arena.sdf`: arena leggera ottimizzata per Intel UHD 620 con sfera target colorata e ostacoli di test.
- `config/ros_gz_bridge.yaml` & `config/fastdds_shm.xml`: bridge C++ Gazebo $\leftrightarrow$ ROS 2 e profilo FastDDS Shared Memory.
- `launch/bringup.launch.py`: avvio unificato con argomenti `headless:=true|false`, `controller:=rl_onnx|pinocchio_pd`, `web_port:=8080` e spawn del Booster K1 a $z = 0.555\text{ m}$.

### Pacchetto 4: `src/booster_k1_control` (`ament_python`)

> [!NOTE]
> Lo sviluppo della logica di controllo (Fasi 4–6) procede in modo incrementale e modulare sui 4 script nella root del repository ([`robot_agent.py`](../robot_agent.py), [`sim_rob.py`](../sim_rob.py), [`perceptor.py`](../perceptor.py) e [`brain.py`](../brain.py)), tracciati passo-passo in [`GUIDA_ARCHITETTURA_E_NODI.md`](./GUIDA_ARCHITETTURA_E_NODI.md) e [`MAPPA_METODI_E_TOPIC.md`](./MAPPA_METODI_E_TOPIC.md), prima dell'eventuale consolidamento finale dentro `src/booster_k1_control`.

- `common/`: `k1_config.py` (22 giunti, $K_p, K_d$, limiti coppia, mappe `real <-> sim`) e `fast_math.py` (`@numba.njit`).
- `sim_rob/` (`RobotBody`):
  - `robot_body_node.py` (loop PD 500 Hz su `/joint_states` + safety anti-caduta)
  - `rl_onnx_controller.py` (inferenza `k1_walk.onnx` @ 50 Hz, history=10 + testa/braccia indipendenti)
  - `pinocchio_controller.py` (controllo analitico whole-body con Pinocchio 4.1: CoM, bilanciamento caviglie/anche su IMU, CLIK braccia/testa)
- `middle_layer/` (`Perceptor`): `perceptor_node.py`, `vision_pipeline.py` (OpenCV RGB-D 3D target + ostacoli), `state_estimator.py` (Pinocchio FK + assetto).
- `controller/` (`Brain` & `UserInterface`):
  - `brain_node.py` + `behaviors/` (`safety_guard.py`, `stand_and_look.py`, `walk_manual.py`, `track_and_approach.py`, `navigate_to_pose.py`, `wave_arm_ik.py`)
  - `ui_node.py` + `web/` (`index.html`, `style.css`, `app.js`)
- `examples/my_first_k1_program.py`: script d'esempio modulare pronto per iniziare subito a programmare comportamenti personalizzati.

---

## 5. Gestione Versioni Git & Preparazione GitHub

Il repository è tracciato localmente con **Git** sul branch `main`:
- **`.gitignore`**: esclude `.venv/`, `build/`, `install/`, `log/`, `__pycache__/`, `.pytest_cache/`, bag ROS 2 (`*.db3`, `*.mcap`) e file temporanei per mantenere il repository leggero e pronto per il push su GitHub.
- **Strategia Commit**: commit atomici per ogni fase completata (`chore(setup)`, `feat(interfaces)`, `feat(sim)`, `feat(robot_body)`, `feat(perceptor)`, `feat(brain_ui)`, `test(e2e)`).
- **Nota per GitHub**: per collegare in futuro un repository remoto basterà eseguire `git remote add origin <URL>` e `git push -u origin main`.

---

## 6. Fasi di Sviluppo & Piano di Verifica

- **Fase 0**: Analisi ambiente, diagnosi preview Mermaid in VS Code e pianificazione architetturale.
- **Fase 1**: Setup `.venv` Python 3.14 con `uv pip install`, download asset ufficiali Booster K1 (URDF/MJCF/STL) + policy `k1_walk.pt` e conversione/validazione `k1_walk.onnx`.
- **Fase 2**: Fix `architecture.md` + creazione `booster_k1_interfaces` e `booster_k1_description` (URDF Xacro + `ros2_control`).
- **Fase 3**: Creazione `booster_k1_sim` (mondo `k1_arena.sdf`, bridge, FastDDS SHM, `bringup.launch.py`).
- **Fase 4**: Implementazione `SIM_ROB` (`RobotBody`: `k1_config`, `fast_math`, `rl_onnx_controller`, `pinocchio_controller`).
- **Fase 5**: Implementazione `Middle layer` (`Perceptor`: `vision_pipeline`, `state_estimator`, `perceptor_node`).
- **Fase 6**: Implementazione `Controller` (`Brain` con `py_trees` + `UserInterface` Web FastAPI/WebSocket + esempio standalone).
- **Fase 7**: Build completo `colcon build --symlink-install`, unit test/benchmark (`pytest`) e verifica end-to-end headless in Gazebo Sim 10.
