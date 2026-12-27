# Mappa Viva di Metodi, Classi e Topic ROS 2

> **Documento vivo**: questo file viene aggiornato ad ogni passo dello sviluppo per mostrare in un colpo d'occhio tutti i metodi del progetto, i topic ROS 2 e come comunicano tra loro (apri la preview in VS Code con `Ctrl+Shift+V`).
>
> Vedi anche: [`architecture.md`](./architecture.md) · [`ROS_GRAPH.md`](./ROS_GRAPH.md) · [`GUIDA_ARCHITETTURA_E_NODI.md`](./GUIDA_ARCHITETTURA_E_NODI.md) · [`PROGRES.md`](./PROGRES.md) · [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md)

## Legenda Stato Avanzamento

| Simbolo | Significato | Moduli attuali |
| :---: | :--- | :--- |
| ✅ | **Completato e testato** | `Gazebo Sim 10`, [`robot_agent.py`](../robot_agent.py) *(Passi 1 e 2 + braccia/IK)*, [`sim_rob.py`](../sim_rob.py) *(Passi 1 e 2)*, [`perceptor.py`](../perceptor.py) *(Passo 3 + lookahead 2D / HSV)*, [`brain.py`](../brain.py) e [`risolutore_labirinto.py`](../risolutore_labirinto.py) *(Passo 4)*, [`k1_camera_viewer.py`](../src/booster_k1_sim/scripts/k1_camera_viewer.py) |
| ⏳ | **Estensioni opzionali future** | `/robot/goal` e `UserInterface` Web FastAPI/WebSocket *(Fase 6 estesa)* |

---

## 1. Diagramma Generale: Metodi, Chiamate Dirette e Topic ROS 2

```mermaid
flowchart TB
    subgraph brain_box["Controller: brain.py — Brain (✅ Passo 4)"]
        direction LR
        b_on_percepts["_on_percepts(msg)"]
        b_sense["sense()"]
        b_plan["plan()"]
        b_act["act()"]
        b_step["step() @ 20 Hz"]
        b_on_percepts --> b_sense --> b_plan --> b_act
        b_step -.->|"esegue sense -> plan -> act"| b_sense
    end

    subgraph maze_box["Controller (Puro Python): risolutore_labirinto.py — RisolutoreLabirinto (✅ Passo 4)"]
        direction LR
        mz_calc["calcola_passo(...)"]
        mz_tremaux["_aggiorna_cella_tremaux / _scegli_uscita_tremaux"]
        mz_turn["_calcola_turno_cardinale"]
        mz_calc --> mz_tremaux
        mz_calc --> mz_turn
    end

    subgraph perc_box["Middle layer: perceptor.py — Perceptor (✅ Passo 3)"]
        direction LR
        p_on_sensors["_on_sensors(msg)"]
        p_on_rgb["_on_rgb_image(img) (target HSV)"]
        p_on_depth["_on_depth_image(img)"]
        p_on_cmd["_on_commands(msg)"]
        p_percept["percept()"]
        p_actuation["actuation()"]
        p_step["step() @ 30 Hz"]
        p_stop["send_stop()"]
        p_on_sensors --> p_percept
        p_on_rgb --> p_percept
        p_on_depth --> p_percept
        p_on_cmd --> p_actuation
        p_percept -.->|"ostacoli 3D -> safety"| p_actuation
        p_step -.->|"percept + actuation"| p_percept
    end

    subgraph simrob_box["SIM_ROB (Nodo ROS 2): sim_rob.py — SimRobNode (✅ Passi 1–2)"]
        direction LR
        sr_joints["_on_joint_states(msg) @ 500 Hz"]
        sr_imu["_on_imu(msg) @ 500 Hz"]
        sr_odom["_on_odom(msg) @ 200 Hz"]
        sr_cmd["_on_actuation_middle(msg)"]
        sr_pub_sens["_publish_sensors() @ 100 Hz"]
        sr_zero["send_zero_torques()"]
        sr_imu -.-> sr_pub_sens
        sr_odom -.-> sr_pub_sens
        sr_joints -.-> sr_pub_sens
    end

    subgraph agent_box["SIM_ROB (Puro Python): robot_agent.py — RobotAgent (✅ Passi 1–2)"]
        direction TB
        ra_reset["reset() -> None"]
        ra_uj["update_joints(q, dq, effort) -> None"]
        ra_uimu["update_imu(quat_xyzw, gyro_xyz) -> None"]
        ra_setcmd["set_command(vx, vy, wz, head, estop) -> None"]
        ra_fallen["is_fallen() -> bool"]
        ra_policy["_update_policy_target() (✅ ONNX 50 Hz)"]
        ra_step["step(sim_time=None) -> ndarray[22]"]
        ra_pd["_pd_torques(...) @numba.njit"]
        ra_uimu --> ra_fallen
        ra_fallen --> ra_step
        ra_uj --> ra_step
        ra_setcmd --> ra_step
        ra_policy -.->|"ogni 10 cicli (50 Hz)"| ra_step
        ra_step --> ra_pd
    end

    subgraph gz_box["Simulatore: Gazebo Sim 10 (✅ Attivo)"]
        gz[("Gazebo DART 500 Hz + Plugins")]
    end

    %% Topic ROS 2: Brain <-> Perceptor
    b_act -->|"/robot/commands (BrainCommand)"| p_on_cmd
    p_percept -->|"/robot/percepts (Percepts)"| b_on_percepts

    %% Topic ROS 2: Perceptor <-> SimRobNode
    p_actuation -->|"/robot/actuation_middle (ActuationMiddle)"| sr_cmd
    sr_pub_sens -->|"/robot/sensors (RobotSensors)"| p_on_sensors

    %% Chiamate dirette Python: Brain <-> RisolutoreLabirinto e SimRobNode <-> RobotAgent
    b_plan -->|"chiama"| mz_calc
    mz_calc -.->|"AzioneLabirinto"| b_plan
    sr_joints -->|"chiama"| ra_uj
    sr_joints -->|"chiama e legge 22 coppie"| ra_step
    sr_imu -->|"chiama"| ra_uimu
    sr_cmd -->|"chiama"| ra_setcmd
    sr_pub_sens -->|"legge"| ra_fallen

    %% Topic ROS 2: Gazebo <-> SimRobNode / Perceptor
    gz -->|"/joint_states (JointState @ 500 Hz)"| sr_joints
    gz -->|"/imu/data (Imu @ 500 Hz)"| sr_imu
    gz -->|"/robot/odom (Odometry @ 200 Hz)"| sr_odom
    gz -->|"/rgbd_camera/image (Image @ 30 Hz)"| p_on_rgb
    gz -->|"/rgbd_camera/depth_image (Image @ 30 Hz)"| p_on_depth
    sr_joints -->|"/joint_effort_controller/commands (Float64MultiArray @ 500 Hz)"| gz

    classDef doneNode fill:#e6f7ed,stroke:#2f855a,color:#1c4532
    classDef todoNode fill:#ebf8ff,stroke:#3182ce,color:#1a365d

    class gz,ra_reset,ra_uj,ra_uimu,ra_setcmd,ra_fallen,ra_policy,ra_step,ra_pd,sr_joints,sr_imu,sr_odom,sr_cmd,sr_pub_sens,sr_zero,p_on_sensors,p_on_rgb,p_on_depth,p_on_cmd,p_percept,p_actuation,p_step,p_stop,b_on_percepts,b_sense,b_plan,b_act,b_step,mz_calc,mz_tremaux,mz_turn doneNode
```

---

## 2. Sequenza Temporale di un Ciclo di Controllo

```mermaid
sequenceDiagram
    participant GZ as "Gazebo Sim 10"
    participant SR as "SimRobNode (sim_rob.py)"
    participant RA as "RobotAgent (robot_agent.py)"
    participant PR as "Perceptor (perceptor.py)"
    participant BR as "Brain (brain.py)"

    Note over GZ,RA: Loop veloce a 500 Hz (ogni 2 ms) — stabilità e attuazione
    GZ->>SR: "/imu/data (Imu)"
    SR->>RA: "update_imu(quat_xyzw, gyro_xyz)"
    GZ->>SR: "/joint_states (22 giunti)"
    SR->>RA: "update_joints(q, dq, effort)"
    SR->>RA: "step() -> 22 coppie Nm"
    RA-->>SR: "ndarray[22] float32"
    SR->>GZ: "/joint_effort_controller/commands (Float64MultiArray)"

    Note over SR,BR: Loop intermedio e alto (100 Hz / 30 Hz / 20 Hz) — percezione e decisioni
    SR->>RA: "is_fallen()"
    SR->>PR: "/robot/sensors (RobotSensors @ 100 Hz)"
    GZ->>PR: "/rgbd_camera/depth_image (Image @ 30 Hz)"
    PR->>BR: "/robot/percepts (Percepts @ 30 Hz)"
    BR->>BR: "step(): sense() -> plan() -> act()"
    BR->>PR: "/robot/commands (BrainCommand @ 20 Hz)"
    PR->>SR: "/robot/actuation_middle (ActuationMiddle @ 30 Hz)"
    SR->>RA: "set_command(vx, vy, wz, head, estop, backend, arm/IK)"
```

---

## 3. Dettaglio Metodi per ogni File

### Tabella 1 — [`robot_agent.py`](../robot_agent.py) (`RobotAgent` + helper Numba/IK) — Stato: ✅ Passi 1 e 2 + braccia/IK ([`tests/test_robot_agent.py`](../tests/test_robot_agent.py))

| Simbolo / Metodo | Firma e default | Ritorna | Chi lo chiama | Cosa fa |
| :--- | :--- | :--- | :--- | :--- |
| `_pd_torques` | `(q_target, q, dq, kp, kd, limit)` | `ndarray[22]` | `RobotAgent.step()` | Legge PD compilata LLVM (`@numba.njit`) con saturazione `±limit`. |
| `_projected_gravity_from_xyzw` | `(qx, qy, qz, qw)` | `ndarray[3]` | `RobotAgent.update_imu()` | Normalizza il quaternione (`NaN`/zero-safe) e ruota `[0, 0, -1]` nel frame tronco. |
| `_right_hand_fk` | `(q4)` | `ndarray[3]` | `_solve_right_hand_ik()`, test | Cinematica diretta 4-DoF della mano destra nel frame `trunk`. |
| `_solve_right_hand_ik` | `(target_xyz, q_init, max_iters=15, damping=0.05)` | `ndarray[4]` | `RobotAgent.set_command()` | CLIK Damped Least-Squares 4-DoF con limiti URDF e richiamo posturale. |
| `__init__` | `(onnx_path=".../k1_walk.onnx", decimation=10, use_rl=False, kd_scale=1.0)` | `None` | `SimRobNode.__init__()` | Prepara mappe indici giunti, sessione ONNX, `_kd` e chiama `reset()`. |
| `reset` | `()` | `None` | `__init__()`, `_reset_rl_state()` | Azzera contatori/comandi, buffer RL (`_obs_history`, `_last_action`), braccia/IK e `_q_target`. |
| `set_backend` | `(backend: str)` | `None` | `RobotAgent.set_command()` | Commuta dinamicamente tra `"rl_onnx"` e `"pinocchio_pd"` azzerando la memoria RL. |
| `update_joints` | `(q, dq, effort=None)` | `None` | `SimRobNode._on_joint_states()` | Salva stato dei 22 giunti in `float32` e imposta `_has_joints = True`. |
| `update_imu` | `(quat_xyzw=(0,0,0,1), gyro_xyz=(0,0,0))` | `None` | `SimRobNode._on_imu()` | Valida/normalizza IMU, salva giroscopio e aggiorna `_proj_gravity` e `_yaw`. |
| `set_command` | `(vx=0.0, vy=0.0, wz=0.0, head_..., controller_backend=None, com_height_offset=0.0, arm/IK...)` | `None` | `SimRobNode._apply_middle_msg()` | Imposta velocità, testa (clippata URDF), backend, squat CoM e target braccia/IK. |
| `is_fallen` | `(cos_tilt_threshold=0.5)` | `bool` | `step()`, `SimRobNode._publish_sensors()` | Controlla se l'inclinazione supera ~60° (`_proj_gravity[2] > -0.5`). |
| `_update_policy_target` *(✅ attivo)* | `()` | `None` | `step()` (a `50 Hz` in `sim_time`) | Esegue `k1_walk.onnx` (`10 x 69`) a `50 Hz` con *slew-rate* e *Heading Hold* anche in frenata. |
| `step` | `(sim_time=None)` | `ndarray[22]` | `SimRobNode._on_joint_states()` | Resetta su caduta/`estop`; altrimenti gestisce RL/PD, squat, braccia/IK e coppie PD. |

---

### Tabella 2 — [`sim_rob.py`](../sim_rob.py) (`SimRobNode`) — Stato: ✅ Passi 1 e 2 + Bugfix completati ([`tests/test_sim_rob.py`](../tests/test_sim_rob.py))

| Funzione / Metodo | Topic in ingresso | Metodi `RobotAgent` chiamati | Topic in uscita | Frequenza / Trigger |
| :--- | :--- | :--- | :--- | :--- |
| `__init__(use_rl=True, namespace="robot", init_cmd=None, use_sim_time=False, cmd_timeout_s=0.5)` | — | `RobotAgent(use_rl=use_rl, kd_scale=0.0)` | Registra publisher, subscriber (`depth=1` a 500 Hz) e `use_sim_time` | All'avvio |
| `_now_sec()` | — | — | — | Restituisce tempo ROS/sim se > 0, else `time.monotonic()` |
| `_on_imu(msg: Imu)` | `/imu/data` | `update_imu(...)` | — | 500 Hz (da Gazebo) |
| `_on_odom(msg: Odometry)` | `/robot/odom` *(relativo `"odom"`)* | — *(salva `_last_odom`)* | — | 200 Hz (da Gazebo) |
| `_apply_middle_msg(msg, allow_motion=True)` | — | `set_command(...)` completo | — | Inoltra velocità, testa, backend, CoM offset, braccia e IK |
| `_on_actuation_middle(msg: ActuationMiddle)` | `/robot/actuation_middle` *(relativo `"actuation_middle"`)* | `_apply_middle_msg(...)` | — | ~30 Hz (da `Perceptor`, rispetta settling 1 s) |
| `_on_joint_states(msg: JointState)` | `/joint_states` | `update_joints(...)`, watchdog, `step()` | `/joint_effort_controller/commands` | 500 Hz (riordino sicuro anche con >22 giunti o array vuoti) |
| `_publish_sensors()` | — | `use_rl`, `is_fallen()` | `/robot/sensors` *(relativo `"sensors"`)* | 100 Hz (timer ROS 2 con stamp simulato) |
| `send_zero_torques()` | — | — | `/joint_effort_controller/commands` (22 zeri) | Su spegnimento (`SIGINT`/`SIGTERM`) |
| `main()` | — | CLI (`--no-rl`, `--vx..--head-*`, `--wall-time`, `--cmd-timeout`) | Chiama `send_zero_torques()` a contesto attivo | Entrypoint script (`SignalHandlerOptions.NO`) |

---

### Tabella 3 — [`perceptor.py`](../perceptor.py) (`Perceptor` + helper 3D/HSV/safety) — Stato: ✅ Passo 3 + Lookahead 2D completati ([`tests/test_perceptor.py`](../tests/test_perceptor.py))

| Funzione / Metodo | Topic in ingresso | Topic in uscita | Ruolo svolto nel Middle layer ROS 2 |
| :--- | :--- | :--- | :--- |
| `_quaternione_a_eulero(qx, qy, qz, qw)` | — | — | Converte quaternioni in `(roll, pitch, yaw)` con guardie `NaN`/inf/zero (`< 1e-12`). |
| `_calcolo_distanze_settori(depth_m, ...)` | — | — | Deproietta 3D tutta l'immagine nel frame `trunk`, compensa roll/pitch/testa, scarta pavimento (`z_world < 0.10 m`) e calcola 5° percentile nei 3 settori (centro min `±0.22 m`). |
| `_calcolo_profondita_sguardo(depth_m, ...)` | — | — | Calcola la profondità libera del corridoio lungo lo sguardo corrente della testa (`gaze_distance`, usata durante la scansione `±0.92 rad`). |
| `_rileva_vicolo_cieco_frontale(depth_m, ...)` | — | — | Analizza la geometria 3D del corridoio frontale (`1.15–2.85 m`) per rilevare vicoli ciechi chiusi senza aperture laterali (`front_dead_end`). |
| `_rileva_target_rosso_hsv(rgb, depth_m, ...)` | — | — | Rileva la sfera rossa target tramite soglia HSV sull'immagine RGB e stima bearing yaw e distanza dalla depth map. |
| `_calcolo_scala_ostacolo(dist_center, ...)` | — | — | Rampa lineare `0.0..1.0` tra `stop_dist=0.45 m` e `slow_dist=1.20 m`. |
| `__init__(namespace="robot", rate_hz=30.0, alpha=0.2, ...)` | Sensori, RGB, depth, comandi | `percepts`, `actuation_middle` | Configura `CvBridge`, watchdog `0.5 s`, depth timeout `1.0 s` e `use_sim_time`. |
| `_now_sec()` | — | — | Clock simulato se disponibile, altrimenti `time.monotonic()`. |
| `_on_sensors(msg: RobotSensors)` | `/robot/sensors` *(relativo `"sensors"`)* | — | Salva posa odom, IMU `(roll, pitch, yaw)`, testa, `is_fallen` e applica CLI `init_cmd` dopo 1 s. |
| `_on_rgb_image(msg: Image)` | `/rgbd_camera/image` | — | Acquisisce l'ultimo frame `rgb8` (`_last_rgb`, `_has_rgb`, `_last_rgb_time`) per il rilevamento del target rosso HSV. |
| `_on_depth_image(msg: Image)` | `/rgbd_camera/depth_image` | — | Decodifica `32FC1` (m) e `16UC1` (mm $\to$ m) e calcola distanze settori, `gaze_distance` e `front_dead_end`. |
| `_on_commands(msg: BrainCommand)` | `/robot/commands` *(relativo `"commands"`)* | — | Memorizza l'ultimo `BrainCommand` e resetta il timer watchdog. |
| `percept()` | — | `/robot/percepts` *(relativo `"percepts"`)* | Pubblica `Percepts` completo (`obstacle_dist_*`, `head_yaw`, `gaze_distance`, `front_dead_end`, `target_*`) a 30 Hz. |
| `actuation()` | — | `/robot/actuation_middle` *(relativo `"actuation_middle"`)* | Filtra `(vx, vy, wz, testa)` con EMA, applica freno immediato su ostacoli/`vy`/`head_yaw`, depth-stale e watchdog (30 Hz). |
| `step()` | — | — | Chiama `percept()`, `actuation()` e logga telemetria sintetica a ~1 Hz. |
| `send_stop()` / `main()` | — | `actuation_middle` (vel nulle) | CLI (`--vx..--head-*`, `--no-slowdown`, `--wall-time`, `--*-timeout`) + arresto sicuro su `SIGINT`. |

---

### Tabella 4 — [`brain.py`](../brain.py) (`Brain`) + [`risolutore_labirinto.py`](../risolutore_labirinto.py) (`RisolutoreLabirinto`) — Stato: ✅ Passo 4 completato ([`tests/test_brain.py`](../tests/test_brain.py), [`tests/test_risolutore_labirinto.py`](../tests/test_risolutore_labirinto.py))

| File / Metodo | Topic in ingresso | Topic in uscita | Ruolo (ciclo `sense -> plan -> act` + risolutore a passi) |
| :--- | :--- | :--- | :--- |
| `Brain.__init__(...)` | Sottoscrive `"percepts"` (`namespace="robot"`) | Crea publisher `"commands"` | Configura nodo `brain_node` a 20 Hz, `use_sim_time` e istanza `RisolutoreLabirinto`. |
| `Brain._on_percepts(msg: Percepts)` | `/robot/percepts` *(relativo `"percepts"`)* | — | Accoda il messaggio `Percepts` e attiva `_new_data = True`. |
| `Brain.sense()` | — | — | Estrae l'ultimo `Percepts` ricevuto in `_current_percept` e svuota il buffer. |
| `Brain.plan()` | — | — | Inoltra distanze, posa, `head_yaw`, `gaze_distance`, `front_dead_end` e target RGB a `RisolutoreLabirinto.calcola_passo(...)` preparando `BrainCommand`. |
| `Brain.act()` | — | `/robot/commands` *(relativo `"commands"`)* | Pubblica `BrainCommand` con timestamp simulato verso `Perceptor` e logga a ~1 Hz. |
| `Brain.step()` / `main()` | — | — | Esegue `sense() -> plan() -> act()` su timer (20 Hz); CLI `--namespace`, `--rate`, `--strategy`, `--vx`, `--wz`, `--seed`, `--wall-time` e shutdown pulito `SIGINT`. |
| `RisolutoreLabirinto.calcola_passo(...)` | *(chiamata Python diretta)* | `AzioneLabirinto` | Gestisce caduta (`estop`), visual homing RGB (`track_target`/`arrived`), modalità classica reattiva (fallback), scansione attiva testa (`±0.92 rad`), Taglio 1 (`front_dead_end`), Taglio 2 (curve a L rapide) e svolte cardinali 90°/180°. |
| `RisolutoreLabirinto._aggiorna_cella_tremaux(...)` / `_scegli_uscita_tremaux(...)` | *(chiamata interna)* | `(cella, dist)` / `dir` | Mantiene il conteggio bidirezionale degli archi `(cella, direzione)` e sceglie l'uscita migliore combinando Trémaux e profondità vista. |
| `RisolutoreLabirinto._calcola_turno_cardinale(...)` | *(chiamata interna)* | `AzioneLabirinto` | Esegue rotazioni precise 90°/180° su `pose_yaw` evitando flip vicino a `±pi` e riallinea la testa prima di avanzare. |

---

## 4. Tabella Riepilogativa di tutti i Topic ROS 2

| Topic ROS 2 | Tipo Messaggio | Chi Pubblica (Metodo) | Chi Ascolta (Callback) | Frequenza | Stato |
| :--- | :--- | :--- | :--- | :---: | :---: |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo (`joint_state_broadcaster`) | `SimRobNode._on_joint_states` | 500 Hz | ✅ Attivo |
| `/imu/data` | `sensor_msgs/msg/Imu` | Gazebo (`trunk_imu`) | `SimRobNode._on_imu` | 500 Hz | ✅ Attivo |
| `/robot/odom` | `nav_msgs/msg/Odometry` | Gazebo (`OdometryPublisher`) | `SimRobNode._on_odom` | 200 Hz | ✅ Attivo |
| `/joint_effort_controller/commands` | `std_msgs/msg/Float64MultiArray` | `SimRobNode._on_joint_states` | Gazebo (`joint_effort_controller`) | 500 Hz | ✅ Attivo |
| `/rgbd_camera/image` | `sensor_msgs/msg/Image` | Gazebo (`rgbd_camera`) | `Perceptor._on_rgb_image` *(passivo)*, `k1_camera_viewer.py` | 30 Hz | ✅ Attivo |
| `/rgbd_camera/depth_image` | `sensor_msgs/msg/Image` | Gazebo (`rgbd_camera`) | `Perceptor._on_depth_image` | 30 Hz | ✅ Attivo |
| `/robot/sensors` | `booster_k1_interfaces/msg/RobotSensors` | `SimRobNode._publish_sensors` | `Perceptor._on_sensors` | 100 Hz | ✅ Attivo |
| `/robot/actuation_middle` | `booster_k1_interfaces/msg/ActuationMiddle` | `Perceptor.actuation` | `SimRobNode._on_actuation_middle` | 30 Hz | ✅ Attivo |
| `/robot/percepts` | `booster_k1_interfaces/msg/Percepts` | `Perceptor.percept` | `Brain._on_percepts` | 30 Hz | ✅ Attivo |
| `/robot/commands` | `booster_k1_interfaces/msg/BrainCommand` | `Brain.act` | `Perceptor._on_commands` | 20 Hz | ✅ Attivo |
| `/robot/goal` | `booster_k1_interfaces/msg/Goal` | Terminale / UI *(opzionale)* | *(estensione Fase 6 / `py_trees`)* | On-event | ⏳ Opzionale |
