# Progresso Lavori — Booster K1 su ROS 2 Lyrical & Gazebo Sim 10

> File di tracciamento dei progressi del progetto (vedi anche [`PLAN.md`](./PLAN.md)).

---

## Stato Attuale delle Fasi

- [x] **Fase 0 — Analisi Ambiente, Diagnosi Mermaid VS Code, Pianificazione & Setup Git**
  - Sistema rilevato: Ubuntu 26.04.1 LTS, **ROS 2 Lyrical** (`/opt/ros/lyrical`, Python 3.14), **Gazebo Sim 10.5.0**, CPU Intel WhiskeyLake-U / Intel UHD Graphics 620.
  - Individuata causa mancata preview Mermaid in [`architecture.md`](./architecture.md): sintassi `:::mermaid` non standard, spazi sulle frecce (`--> |...|`) e conflitto in VS Code tra `bierner.markdown-mermaid` (deprecata), `vstirbu.vscode-mermaid-preview` e il supporto Mermaid nativo integrato in VS Code `1.148.0`.
  - Creato [`PLAN.md`](./PLAN.md) con l'architettura completa e le specifiche dei 4 pacchetti ROS 2.
  - Inizializzato repository Git locale sul branch `main` con [`.gitignore`](./.gitignore) pronto per GitHub e commit baseline (`beb6f62`) dell'originale [`architecture.md`](./architecture.md).

- [x] **Fase 1 — Ambiente `.venv` Python 3.14 (`uv pip install`), Asset Ufficiali Booster K1 & Export Policy ONNX**
  - Ricreato `.venv` su **Python 3.14.4** con `--system-site-packages` e installati 50 pacchetti tramite `uv pip install -r requirements.txt` (vedi [`requirements.txt`](./requirements.txt)).
  - Verificata compatibilità ABI completa con ROS 2 Lyrical (`rclpy`, `cv_bridge`, `cv2 4.10.0`):
    - `numpy==2.5.5`, `scipy==1.18.1`, `numba==0.68.1`, `pinocchio==4.1.0`, `onnxruntime==1.32.0`, `onnx==1.23.2`, `py-trees==2.6.0`, `fastapi==0.165.0`, `uvicorn==0.55.0`, `uvloop==0.23.0`, `websockets==17.4`, `pytest==9.2.0`, `httpx==0.29.0`.
  - Scaricati gli asset ufficiali del robot da `BoosterRobotics/booster_assets`:
    - `src/booster_k1_description/urdf/K1_22dof.urdf` e `K1_locomotion.urdf`
    - `src/booster_k1_description/mjcf/K1_22dof.xml` e `K1_22dof_parallel.xml`
    - 52 file mesh `.STL` in `src/booster_k1_description/meshes/` (tutte le 24 mesh referenziate in `K1_22dof.urdf` presenti) e licenza `src/booster_k1_description/LICENSE_booster_assets`.
  - Scaricata la policy ufficiale `k1_walk.pt` (2.1 MB) da `BoosterRobotics/booster_deploy` in `src/booster_k1_control/models/` ed esportata in `src/booster_k1_control/models/k1_walk.onnx` (2.0 MB) tramite [`scripts/export_k1_onnx.py`](./scripts/export_k1_onnx.py).
  - **Validazione e Benchmark misurati su questa CPU**:
    - Equivalenza numerica `k1_walk.pt` vs `k1_walk.onnx` su 16 campioni random: **`max_abs_diff = 2.623e-06`** (`input=(1, 690)`, `output=[1, 20]`).
    - Latenza media inferenza **ONNX Runtime CPU** (500 iterazioni): **`0.121 ms`**.
    - Caricamento **Pinocchio 4.1.0** su `K1_22dof.urdf` (`nq=29, nv=28, 22 DoF attuati`) — latenza media `FK + CoM + Jacobiani` (1000 iterazioni): **`22.69 µs`**.
    - Latenza media passo PD 22-DoF compilato con **Numba `@njit`** (5000 iterazioni): **`1.85 µs`**.

- [x] **Fase 2 — Fix `architecture.md`, `booster_k1_interfaces` & `booster_k1_description` (Xacro + `ros2_control`)**
  - Corretto [`architecture.md`](./architecture.md) con blocco fenced ```` ```mermaid ````, typo `"Middle layer"`, nodo `gz[("GazeboSim")]` e frecce normalizzate.
  - Creato pacchetto `src/booster_k1_interfaces` (`ament_cmake` + `rosidl_default_generators`) con i 5 messaggi custom (`Goal`, `BrainCommand`, `Percepts`, `ActuationMiddle`, `RobotSensors`) compilati e verificati in Python 3.14.
  - Completato pacchetto `src/booster_k1_description` (`package.xml`, `CMakeLists.txt`, `config/ros2_controllers.yaml` @ 500 Hz e `urdf/k1_22dof_gazebo.urdf.xacro` con collisioni primitive, `gz_ros2_control`, IMU 500 Hz e camera RGB-D 320×240 @ 30 Hz), validato con `colcon build`, `xacro`, `check_urdf` e `gz sdf -p`.
- [x] **Fase 3 — Pacchetto `booster_k1_sim` (Mondo `k1_arena.sdf`, Bridge `ros_gz`, FastDDS SHM, `bringup.launch.py`)**
  - Creato il pacchetto `src/booster_k1_sim` (`ament_cmake`) con [`package.xml`](./src/booster_k1_sim/package.xml) e [`CMakeLists.txt`](./src/booster_k1_sim/CMakeLists.txt).
  - Creato [`worlds/k1_arena.sdf`](./src/booster_k1_sim/worlds/k1_arena.sdf): fisica **DART a 500 Hz** (`max_step_size=0.002`), ombre disattivate per Intel UHD 620, 6 system plugin (`Physics`, `UserCommands`, `SceneBroadcaster`, `Imu`, `Sensors/ogre2`, `Contact`), piano ad alto attrito (`mu=mu2=1.0`), sfera target rossa `red_target_ball` e ostacoli/cordoli di test.
  - Configurati [`config/ros_gz_bridge.yaml`](./src/booster_k1_sim/config/ros_gz_bridge.yaml) (`/clock`, `/imu/data`, `/rgbd_camera/camera_info`, `/booster_k1/sim_poses`) e [`config/fastdds_shm.xml`](./src/booster_k1_sim/config/fastdds_shm.xml) (profilo FastDDS 3.6 Shared Memory 16 MB + `127.0.0.1` UDPv4).
  - Creato [`launch/bringup.launch.py`](./src/booster_k1_sim/launch/bringup.launch.py) con `headless:=true|false`, `controller:=rl_onnx|pinocchio_pd`, `web_port:=8080`, `use_fastdds_shm`, `spawn_z:=0.55`, espansione Xacro, `robot_state_publisher`, `parameter_bridge`, `image_bridge` (`/rgbd_camera/image`, `/rgbd_camera/depth_image`), spawn in Gazebo e caricamento sequenziale degli spawner con `--param-file`.
  - **Verifica eseguita**:
    - `colcon build --symlink-install` e `colcon test` sui 3 pacchetti: **12 test, 0 errori, 0 failure**; `ruff check` / `ruff format --check` e `gz sdf -k` verdi.
    - Test end-to-end headless (`ros2 launch booster_k1_sim bringup.launch.py headless:=true`): `joint_state_broadcaster` e `joint_effort_controller` `active` (`+12.36s`), `/joint_states` (`22` giunti @ `499.7 Hz`), `/imu/data` (`500.0 Hz`), `/rgbd_camera/*` (`320x240`, `188` pixel rossi rilevati sulla sfera target a robot eretto, `RTF ≈ 0.65`).
- [ ] **Fase 4 — Layer `SIM_ROB` (`RobotBody`: `k1_config`, `fast_math`, `rl_onnx_controller`, `pinocchio_controller`)**
- [ ] **Fase 5 — `Middle layer` (`Perceptor`: `vision_pipeline`, `state_estimator`, `perceptor_node`)**
- [ ] **Fase 6 — `Controller` (`Brain` con `py_trees`, `UserInterface` Web FastAPI/WebSocket & Script Esempio)**
- [ ] **Fase 7 — Build Completo `colcon`, Suite `pytest` & Test End-to-End Headless in Gazebo Sim 10**

---

## Registro Aggiornamenti

| Data | Fase | Dettaglio |
| :--- | :--- | :--- |
| 2026-12-02 | Fase 0 & Fase 1 | Creati `PLAN.md`, `PROGRES.md`, `.gitignore`, `requirements.txt`, `scripts/export_k1_onnx.py`; configurato `.venv` Python 3.14 con `uv`; scaricati URDF/MJCF/52 STL del Booster K1 e convertita `k1_walk.pt` in `k1_walk.onnx` (`0.121 ms`/step). |
| 2026-12-02 | Setup Collaborazione & GitHub | Aggiunti `LEGGERE.md`, `README.md`, `pyproject.toml` (`ruff` + `pytest`), `scripts/bootstrap.sh`, `.vscode/` e `.github/` (CI + PR template); creato repository pubblico su GitHub e pushato il branch `main`. |
| 2026-12-02 | Fase 2 | Fix `architecture.md`; creati e compilati `booster_k1_interfaces` (5 `.msg`) e `booster_k1_description` (`k1_22dof_gazebo.urdf.xacro` + `ros2_controllers.yaml` @ 500 Hz, validati con `check_urdf` e `gz sdf -p`). |
| 2026-12-03 | Fase 3 | Creato e verificato `booster_k1_sim` (`k1_arena.sdf` DART 500 Hz, `ros_gz_bridge.yaml`, `fastdds_shm.xml`, `bringup.launch.py`); test headless Gazebo Sim 10 superato (`499.7 Hz` joint states, `500.0 Hz` IMU, RGB-D `320x240`, `12/12` `colcon test`). |
| 2026-12-03 | Bugfix Audit Codebase | Risolti tutti i 13 bug individuati su Fasi 0–3 (`cm_params_files.yaml`, `export_k1_onnx.py` PEP 723 + fix ReLU/MLP, hook `GZ_SIM_RESOURCE_PATH`, CI completa + `pytest`, `OdometryPublisher` `/booster_k1/odom`, `<frame_id>`, `spawn_z=0.555`, ordine canonico `joint_state_broadcaster`, pinning `requirements.txt`, sync docs) e creato [`RISOLUZIONE_BUG.md`](./RISOLUZIONE_BUG.md). |
