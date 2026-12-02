# Progresso Lavori — Booster K1 su ROS 2 Lyrical & Gazebo Sim 10

> File di tracciamento dei progressi del progetto (vedi anche [`PLAN.md`](./PLAN.md)).

---

## Stato Attuale delle Fasi

- [x] **Fase 0 — Analisi Ambiente, Diagnosi Mermaid VS Code, Pianificazione & Setup Git**
  - Sistema rilevato: Ubuntu 26.04.1 LTS, **ROS 2 Lyrical** (`/opt/ros/lyrical`, Python 3.14), **Gazebo Sim 10.7.0**, CPU Intel WhiskeyLake-U / Intel UHD Graphics 620.
  - Individuata causa mancata preview Mermaid in [`architecture.md`](./architecture.md): sintassi `:::mermaid` non standard, spazi sulle frecce (`--> |...|`) e conflitto in VS Code tra `bierner.markdown-mermaid` (deprecata), `vstirbu.vscode-mermaid-preview` e il supporto Mermaid nativo integrato in VS Code `1.148.0`.
  - Creato [`PLAN.md`](./PLAN.md) con l'architettura completa e le specifiche dei 4 pacchetti ROS 2.
  - Inizializzato repository Git locale sul branch `main` con [`.gitignore`](./.gitignore) pronto per GitHub e commit baseline (`da93234`) dell'originale [`architecture.md`](./architecture.md).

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
- [ ] **Fase 3 — Pacchetto `booster_k1_sim` (Mondo `k1_arena.sdf`, Bridge `ros_gz`, FastDDS SHM, `bringup.launch.py`)**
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
