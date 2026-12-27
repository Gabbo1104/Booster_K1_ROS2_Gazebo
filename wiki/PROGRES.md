# Progresso Lavori — Booster K1 su ROS 2 Lyrical & Gazebo Sim 10

> File di tracciamento dei progressi del progetto (vedi anche [`LEGGERE.md`](./LEGGERE.md), [`PLAN.md`](./PLAN.md), [`GUIDA_ARCHITETTURA_E_NODI.md`](./GUIDA_ARCHITETTURA_E_NODI.md), [`MAPPA_METODI_E_TOPIC.md`](./MAPPA_METODI_E_TOPIC.md), [`ROS_GRAPH.md`](./ROS_GRAPH.md), [`RISOLUZIONE_BUG.md`](./RISOLUZIONE_BUG.md) e [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md)).

---

## Stato Attuale delle Fasi

- [x] **Fase 0 — Analisi Ambiente, Diagnosi Mermaid VS Code, Pianificazione & Setup Git**
  - Sistema rilevato: Ubuntu 26.04.1 LTS, **ROS 2 Lyrical** (`/opt/ros/lyrical`, Python 3.14), **Gazebo Sim 10.5.0**, CPU Intel WhiskeyLake-U / Intel UHD Graphics 620.
  - Individuata causa mancata preview Mermaid in [`architecture.md`](./architecture.md): sintassi `:::mermaid` non standard, spazi sulle frecce (`--> |...|`) e conflitto in VS Code tra `bierner.markdown-mermaid` (deprecata), `vstirbu.vscode-mermaid-preview` e il supporto Mermaid nativo integrato in VS Code `1.148.0`.
  - Creato [`PLAN.md`](./PLAN.md) con l'architettura completa e le specifiche dei 4 pacchetti ROS 2.
  - Inizializzato repository Git locale sul branch `main` con [`.gitignore`](../.gitignore) pronto per GitHub e commit baseline (`beb6f62`) dell'originale [`architecture.md`](./architecture.md).

- [x] **Fase 1 — Ambiente `.venv` Python 3.14 (`uv pip install`), Asset Ufficiali Booster K1 & Export Policy ONNX**
  - Ricreato `.venv` su **Python 3.14.4** con `--system-site-packages` e installati 50 pacchetti tramite `uv pip install -r requirements.txt` (vedi [`requirements.txt`](../requirements.txt)).
  - Verificata compatibilità ABI completa con ROS 2 Lyrical (`rclpy`, `cv_bridge`, `cv2 4.10.0`):
    - `numpy==2.5.5`, `scipy==1.18.1`, `numba==0.68.1`, `pinocchio==4.1.0`, `onnxruntime==1.32.0`, `onnx==1.23.2`, `py-trees==2.6.0`, `fastapi==0.165.0`, `uvicorn==0.55.0`, `uvloop==0.23.0`, `websockets==17.4`, `pytest==9.2.0`, `httpx==0.29.0`.
  - Scaricati gli asset ufficiali del robot da `BoosterRobotics/booster_assets`:
    - `src/booster_k1_description/urdf/K1_22dof.urdf` e `K1_locomotion.urdf`
    - `src/booster_k1_description/mjcf/K1_22dof.xml` e `K1_22dof_parallel.xml`
    - 52 file mesh `.STL` in `src/booster_k1_description/meshes/` (tutte le 24 mesh referenziate in `K1_22dof.urdf` presenti) e licenza `src/booster_k1_description/LICENSE_booster_assets`.
  - Scaricata la policy ufficiale `k1_walk.pt` (2.1 MB) da `BoosterRobotics/booster_deploy` in `src/booster_k1_control/models/` ed esportata in `src/booster_k1_control/models/k1_walk.onnx` (2.0 MB) tramite [`scripts/export_k1_onnx.py`](../scripts/export_k1_onnx.py).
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
  - Creato il pacchetto `src/booster_k1_sim` (`ament_cmake`) con [`package.xml`](../src/booster_k1_sim/package.xml) e [`CMakeLists.txt`](../src/booster_k1_sim/CMakeLists.txt).
  - Creato [`worlds/k1_arena.sdf`](../src/booster_k1_sim/worlds/k1_arena.sdf): fisica **DART a 500 Hz** (`max_step_size=0.002`), ombre disattivate per Intel UHD 620, 6 system plugin (`Physics`, `UserCommands`, `SceneBroadcaster`, `Imu`, `Sensors/ogre2`, `Contact`), piano ad alto attrito (`mu=mu2=1.0`), sfera target rossa `red_target_ball` e ostacoli/cordoli di test.
  - Configurati [`config/ros_gz_bridge.yaml`](../src/booster_k1_sim/config/ros_gz_bridge.yaml) (`/clock`, `/imu/data`, `/rgbd_camera/camera_info`, `/booster_k1/sim_poses` *(poi sostituito da `/robot/odom`)*) e [`config/fastdds_shm.xml`](../src/booster_k1_sim/config/fastdds_shm.xml) (profilo FastDDS 3.6 Shared Memory 16 MB + `127.0.0.1` UDPv4).
  - Creato [`launch/bringup.launch.py`](../src/booster_k1_sim/launch/bringup.launch.py) con `headless:=true|false`, `controller:=rl_onnx|pinocchio_pd`, `web_port:=8080`, `use_fastdds_shm`, `spawn_z:=0.55` *(poi calibrato a `spawn_z:=0.555`)*, espansione Xacro, `robot_state_publisher`, `parameter_bridge`, `image_bridge` (`/rgbd_camera/image`, `/rgbd_camera/depth_image`), spawn in Gazebo e caricamento sequenziale degli spawner con `--param-file`.
  - **Verifica eseguita**:
    - `colcon build --symlink-install` e `colcon test` sui 3 pacchetti: **12 test, 0 errori, 0 failure**; `ruff check` / `ruff format --check` e `gz sdf -k` verdi.
    - Test end-to-end headless (`ros2 launch booster_k1_sim bringup.launch.py headless:=true`): `joint_state_broadcaster` e `joint_effort_controller` `active` (`+12.36s`), `/joint_states` (`22` giunti @ `499.7 Hz`), `/imu/data` (`500.0 Hz`), `/rgbd_camera/*` (`320x240`, `188` pixel rossi rilevati sulla sfera target a robot eretto, `RTF ≈ 0.65`).
- [x] **Fase 4 — Layer `SIM_ROB` ([`robot_agent.py`](../robot_agent.py) + [`sim_rob.py`](../sim_rob.py))** *(Completata e verificata in Gazebo Sim 10)*
  - [x] **Passo 1 — Postura eretta a 500 Hz (PD Numba + Nodo ROS 2)**:
    - Completata la classe pura Python `RobotAgent` in [`robot_agent.py`](../robot_agent.py) (22 giunti canonici, 20 giunti policy, `_pd_torques` e `_projected_gravity_from_xyzw` compilate `@numba.njit`, `__init__`, `reset`, `update_joints`, `update_imu`, `set_command`, `is_fallen`, `step`), verificata anche con Pinocchio (`CoM = [+3.3 mm, -0.3 mm]`, centrato sul poligono di supporto dei piedi).
    - Completato il nodo ROS 2 `SimRobNode` in [`sim_rob.py`](../sim_rob.py) (loop 500 Hz su `/joint_states` -> `/joint_effort_controller/commands` con riordino automatico opzionale dei giunti, `namespace="robot"`, sottoscrizione a `/imu/data`, `"odom"` -> `/robot/odom`, `"actuation_middle"` -> `/robot/actuation_middle`, pubblicazione di `RobotSensors` a 100 Hz su `"sensors"` -> `/robot/sensors` e spegnimento sicuro `send_zero_torques()` su `Ctrl+C`).
    - Creati i test [`tests/test_robot_agent.py`](../tests/test_robot_agent.py) e [`tests/test_sim_rob.py`](../tests/test_sim_rob.py).
  - [x] **Passo 2 — Locomozione RL (`_update_policy_target` con `k1_walk.onnx` @ 50 Hz) — Completato**
    - Implementato e commentato in dettaglio `_update_policy_target()` in [`robot_agent.py`](../robot_agent.py): finestra storica `10 x 69 = 690` osservazioni, offset gomito destro `-0.2`, scala `0.25`, filtro `0.8`, rampa velocità *slew-rate*, *Heading Hold* su yaw IMU, `kd_scale` e scheduling a `50 Hz` basato su `sim_time` (`CONTROL_DT = 0.002`) per resistere a eventuali drop QoS `depth=1`.
    - Aggiornato [`sim_rob.py`](../sim_rob.py): `use_rl=True` di default, argomenti CLI (`--no-rl`, `--namespace`, `--vx`, `--vy`, `--wz`, `--head-yaw`, `--head-pitch` con ritardo di assestamento `1.0 s` in `sim_time`), QoS `depth=1` sui topic a 500 Hz e `kd_scale=0.0`.
    - Risolta la discrepanza Sim2Sim MuJoCo $\to$ Gazebo DART: aggiunta l'inerzia riflessa dei rotori (*armature* equivalente, con tensori 3D fisicamente validi `I1 + I2 > I3`) sui 12 link distali e allineato `<dynamics damping="1.0"/>` sulle caviglie in [`k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro), mantenendo intatto [`K1_22dof.urdf`](../src/booster_k1_description/urdf/K1_22dof.urdf).
    - **Verifica end-to-end headless in Gazebo Sim 10 (DART 500 Hz)**:
      - Postura eretta RL (`vx=0.0`, 4.5 s): `any_fallen=False`, `pos=(-0.015, -0.001, 0.551)`, `pitch=-0.5°`, `dq_ank=0.00 rad/s`.
      - Camminata avanti (`--vx 0.4`, 5.5 s): `any_fallen=False`, `pos=(+1.055, +0.013, 0.546)`, `rpy=(-0.2°, +0.4°, +0.6°)`, `max_dq_ank=4.97 rad/s`.
      - Camminata in curva (`--vx 0.3 --wz 0.5`, 5.5 s): `any_fallen=False`, `pos=(+0.263, +0.593, 0.540)`, `yaw=+128.2°`, `max_dq_ank=5.48 rad/s`.
- [x] **Fase 5 — `Middle layer` ([`perceptor.py`](../perceptor.py): percezione 3D depth camera, sicurezza anticollisione, watchdog e profilazione velocità — Passo 3)** *(Completata e verificata in Gazebo Sim 10)*
  - Implementato `Perceptor(Node)` in [`perceptor.py`](../perceptor.py): `_quaternione_a_eulero` (con guardie `NaN`/zero), `_calcolo_distanze_settori` (deproiezione 3D nel frame `trunk`, filtro pavimento `0.10 <= z_world <= 1.30 m`, corridoio spalle `±0.22 m` e supporto `32FC1`/`16UC1`), `_calcolo_scala_ostacolo`, `percept()`, `actuation()` (EMA + tetto anticollisione immediato su `vx`/`vy`/`head_yaw`, watchdog `0.5 s` e timeout depth `1.0 s`), `use_sim_time`, CLI (`--vx/--vy/--wz/--head-*`) e shutdown pulito su `SIGINT`/`SIGTERM`.
  - Estesi [`robot_agent.py`](../robot_agent.py) e [`sim_rob.py`](../sim_rob.py) con switching dinamico `rl_onnx` $\leftrightarrow$ `pinocchio_pd`, `com_height_offset`, target braccia e CLIK 4-DoF mano destra (`_right_hand_fk`, `_solve_right_hand_ik`), watchdog `/robot/actuation_middle`, `use_sim_time`, indicizzazione `JointState` robusta e nuova suite [`tests/test_perceptor.py`](../tests/test_perceptor.py) (**`24 passed`** con ROS 2 attivo; **`18 passed, 2 skipped`** senza ROS 2).
  - Documentati tutti i 9 bug risolti con confronto Prima/Dopo in [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md).
- [ ] **Fase 6 — `Controller` ([`brain.py`](../brain.py): logica `sense -> plan -> act` / `py_trees` + eventuale `UserInterface` — Passo 4)**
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
| 2026-12-06 | Wiki & Fase 4 (Passo 1) | Organizzata la cartella `wiki/` con [`GUIDA_ARCHITETTURA_E_NODI.md`](./GUIDA_ARCHITETTURA_E_NODI.md) e [`MAPPA_METODI_E_TOPIC.md`](./MAPPA_METODI_E_TOPIC.md); implementati e testati [`robot_agent.py`](../robot_agent.py) (`RobotAgent` PD @ 500 Hz) e [`sim_rob.py`](../sim_rob.py) (`SimRobNode` ROS 2) con [`tests/test_robot_agent.py`](../tests/test_robot_agent.py) e [`tests/test_sim_rob.py`](../tests/test_sim_rob.py) (`11 passed` con ROS 2 attivo, `ruff` verde). |
| 2026-12-08 | Refactoring Topic ROS 2 | Generalizzati tutti i topic `/booster_k1/*` a topic relativi (`"sensors"`, `"actuation_middle"`, `"percepts"`, `"commands"`, `"goal"`, `"odom"`) sotto `namespace="robot"` (`/robot/*` di default) in `sim_rob.py`, `k1_22dof_gazebo.urdf.xacro`, `ros_gz_bridge.yaml`, `bringup.launch.py`, `.msg`, test e `wiki/`. |
| 2026-12-10 | Fase 4 (Passo 2 — Work in Progress) | Implementata la pipeline RL `k1_walk.onnx` @ 50 Hz in `robot_agent.py` (con commenti dettagliati, *slew-rate* e *Heading Hold* IMU), CLI + QoS `depth=1` in `sim_rob.py`, smorzamento implicito `<dynamics damping>` in `k1_22dof_gazebo.urdf.xacro`, 2 nuovi test (`15 passed` con ROS 2 attivo); aggiornata `wiki/` segnalando che la camminata in Gazebo è ancora da sistemare (il robot corre e poi cade). |
| 2026-12-12 | Fase 4 (Passo 2 — Completato) | Risolta la stabilità della camminata RL in Gazebo Sim 10 (DART): aggiunta inerzia riflessa dei rotori (`armature` equivalente 3D-valida) sui 12 link distali e `damping="1.0"` sulle caviglie in `k1_22dof_gazebo.urdf.xacro`, aggiunto scheduling a 50 Hz su `sim_time` in `robot_agent.py` / `sim_rob.py`, verificati in headless Gazebo `vx=0.0`, `--vx 0.4` (`+1.055 m` in 5.5 s, `any_fallen=False`) e `--vx 0.3 --wz 0.5` (`yaw=+128.2°`, `any_fallen=False`), e aggiunti 2 test di regressione (`17 passed` con ROS 2 attivo). |
| 2026-12-13 | Fase 5 (Passo 3) & Bugfix Stack | Implementato `Perceptor` in `perceptor.py` e risolti 9 bug su `perceptor.py`, `sim_rob.py` e `robot_agent.py` (deproiezione 3D depth camera `32FC1`/`16UC1`, watchdog, shutdown pulito `SIGINT`, freno immediato `vx`/`vy`/`head_yaw`, `use_sim_time`, switching backend + braccia/IK mano destra, `JointState` >22 giunti, reset RL e guardie quaternioni); verificato in Gazebo headless (`--vx 0.4`) e con `pytest` (`24 passed` con ROS 2, `18 passed, 2 skipped` in CI); creato [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md) (lasciato `brain.py` intatto per il partner). |
| 2026-12-15 | Documentazione ROS Graph | Creato [`ROS_GRAPH.md`](./ROS_GRAPH.md) con il ROS 2 Computation Graph completo (nodi Python/C++, bridge Gazebo, QoS, domini di frequenza, barriere di sicurezza, servizi e albero TF2) e aggiornati i riferimenti incrociati nella wiki. |
| 2026-12-23 | Containerizzazione Docker Multi-OS | Aggiunti [`Dockerfile`](../Dockerfile), [`docker-compose.yml`](../docker-compose.yml), override GPU/OS (`docker/compose.*.yml`), orchestratore [`docker/demo_launch.sh`](../docker/demo_launch.sh) (con pre-riscaldamento Numba in memoria), launcher [`scripts/docker_run.sh`](../scripts/docker_run.sh) e VS Code Dev Container [`.devcontainer/devcontainer.json`](../.devcontainer/devcontainer.json); verificati in container 24/24 test `pytest` e camminata RL live in Gazebo Sim 10 (`490.5 Hz`, `fallen=False`). |
