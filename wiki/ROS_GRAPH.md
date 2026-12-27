# ROS 2 Computation Graph Completo — Booster K1 (ROS 2 Lyrical & Gazebo Sim 10)

> Documento di riferimento completo per il **ROS 2 Computation Graph** del progetto Booster K1 (22 DoF): include nodi Python applicativi, nodi infrastrutturali C++ (`ros_gz_bridge`, `ros_gz_image`, `robot_state_publisher`), plugin `gz_ros2_control`, topic di controllo/sensori/sistema, servizi e albero delle trasformate `TF2` (apri la preview in VS Code con `Ctrl+Shift+V`).
>
> Vedi anche: [`architecture.md`](./architecture.md) · [`MAPPA_METODI_E_TOPIC.md`](./MAPPA_METODI_E_TOPIC.md) · [`GUIDA_ARCHITETTURA_E_NODI.md`](./GUIDA_ARCHITETTURA_E_NODI.md) · [`LEGGERE.md`](./LEGGERE.md) · [`PLAN.md`](./PLAN.md) · [`PROGRES.md`](./PROGRES.md)

---

## Contesto Rete, Trasporto DDS e Namespace

- **Isolamento dominio locale**: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (impostato da [`bringup.launch.py`](../src/booster_k1_sim/launch/bringup.launch.py) e richiesto in ogni terminale per evitare discovery cross-host su rete LAN/Wi-Fi).
- **Trasporto FastDDS Shared Memory**: profilo [`fastdds_shm.xml`](../src/booster_k1_sim/config/fastdds_shm.xml) (attivo con `use_fastdds_shm:=true` via `FASTDDS_DEFAULT_PROFILES_FILE`) che usa memoria condivisa `SHM` da `16 MB` (`16777216` byte) con fallback `UDPv4` su `127.0.0.1` (`booster_k1_shm_localhost`).
- **Namespace parametrico (`/<namespace>/...`)**: tutti i nodi applicativi e i topic robot-agnostic usano nomi relativi sotto il namespace configurabile (`namespace:="robot"` di default $\to$ `/robot/...`), mentre i topic hardware/simulatore di basso livello restano globali (`/joint_states`, `/dynamic_joint_states`, `/joint_effort_controller/commands`, `/imu/data`, `/rgbd_camera/*`, `/clock`, `/tf`, `/tf_static`, `/robot_description`).

### Legenda Stato e Tipologia Componenti

| Categoria | Significato | Esempi nel Grafo |
| :---: | :--- | :--- |
| ✅ | **Nodo / flusso attivo e verificato** | `/robot/sim_rob_node`, `/robot/perceptor_node`, `/robot/brain_node`, `/k1_camera_viewer`, infrastruttura `bringup.launch.py` |
| ⏳ | **Nodo / flusso pianificato (opzionale)** | `/robot/ui_node` (*Fase 6 — Dashboard Web*), `/robot/goal` |
| 🟠 | **Simulatore Gazebo Sim 10 (`gz.transport`)** | Solver `DART 500 Hz`, `trunk_imu`, `rgbd_camera`, `OdometryPublisher` |
| 🟣 | **Infrastruttura ROS 2 C++ / `gz_ros2_control`** | `/robot_state_publisher`, `/ros_gz_bridge`, `/ros_gz_image`, `/controller_manager` |
| 🟡 | **Topic ROS 2 (canali DDS pub/sub)** | `/robot/commands`, `/robot/percepts`, `/robot/actuation_middle`, `/robot/sensors`, `/joint_states` |
| ⚪ | **Modulo Python in-process (non nodo DDS)** | `RobotAgent` (`robot_agent.py`: ONNX @ 50 Hz + CLIK + PD Numba @ 500 Hz), `RisolutoreLabirinto` (`risolutore_labirinto.py`: Trémaux + head scan + lookahead 2D) |

---

## 1. ROS 2 Computation Graph Completo (stile `rqt_graph` — *Nodes / Topics (all)*)

Nel diagramma seguente **sia i nodi ROS 2 sia i topic ROS 2 sono rappresentati come vertici espliciti** (esattamente come nella vista *Nodes/Topics (all)* di `rqt_graph`), raggruppati per livello architetturale e processo. Le frecce continue indicano i flussi attivi o di contratto principale; le frecce tratteggiate indicano flussi di telemetria opzionali, predisposizioni future o chiamate dirette in-process.

> [!NOTE]
> Per mantenere leggibile il grafo principale (come l'opzione *Hide Clock/Debug* in `rqt_graph`), il topic `/clock`, i nodi one-shot di avvio (`/spawn_booster_k1`, `/spawner_controllers`), `/robot_description` e i servizi di `/controller_manager` sono rappresentati nel dettaglio nella **Sezione 3**.

```mermaid
flowchart TB
    %% ==================== LIVELLO CONTROLLER ====================
    subgraph ctrl_ns["Livello Controller — Namespace /robot (Passo 4 attivo / UI opzionale)"]
        n_ui["/robot/ui_node (FastAPI + WebSocket :8080 - Fase 6 opz.)"]
        n_brain["/robot/brain_node (brain.py - sense/plan/act @ 20 Hz - Passo 4)"]
        m_maze["RisolutoreLabirinto in-process (risolutore_labirinto.py: Trémaux + head scan + lookahead 2D)"]
    end

    t_goal(["/robot/goal (Goal - QoS 10 - on-event)"])
    t_cmd(["/robot/commands (BrainCommand - QoS 10 - 20 Hz)"])
    t_perc(["/robot/percepts (Percepts - QoS 10 - 30 Hz)"])

    %% ==================== LIVELLO MIDDLE LAYER ====================
    subgraph mid_ns["Livello Middle Layer — Namespace /robot (Passo 3 attivo)"]
        n_perc["/robot/perceptor_node (perceptor.py - Perceptor @ 30 Hz - use_sim_time)"]
    end

    t_act_mid(["/robot/actuation_middle (ActuationMiddle - QoS 10 - 30 Hz)"])
    t_sens(["/robot/sensors (RobotSensors - QoS 10 - 100 Hz)"])

    %% ==================== LIVELLO SIM_ROB ====================
    subgraph simrob_ns["Livello SIM_ROB — Namespace /robot (Passi 1-2 attivi)"]
        n_simrob["/robot/sim_rob_node (sim_rob.py - SimRobNode - use_sim_time)"]
        m_agent["RobotAgent in-process (robot_agent.py: ONNX 50 Hz + CLIK + PD Numba 500 Hz)"]
    end

    %% ==================== TOPIC GLOBALI BASSO LIVELLO, SENSORI & TF2 ====================
    t_effort(["/joint_effort_controller/commands (Float64MultiArray - QoS 1 - 500 Hz)"])
    t_js(["/joint_states (JointState - 500 Hz)"])
    t_djs(["/dynamic_joint_states (DynamicJointState - 500 Hz)"])
    t_imu(["/imu/data (Imu - 500 Hz)"])
    t_odom(["/robot/odom (Odometry - 200 Hz - remap /namespace/odom)"])
    t_depth(["/rgbd_camera/depth_image (Image 32FC1 320x240 - 30 Hz)"])
    t_rgb(["/rgbd_camera/image (Image rgb8 320x240 - 30 Hz)"])
    t_cinfo(["/rgbd_camera/camera_info (CameraInfo - 30 Hz)"])
    t_tf(["/tf (tf2_msgs/TFMessage - 500 Hz)"])
    t_tf_static(["/tf_static (tf2_msgs/TFMessage - latched)"])

    %% ==================== INFRASTRUTTURA ROS 2 C++ ====================
    subgraph infra_cpp["Infrastruttura ROS 2 C++ (bringup.launch.py)"]
        n_rsp["/robot_state_publisher (robot_state_publisher - use_sim_time)"]
        n_bridge["/ros_gz_bridge (parameter_bridge - ros_gz_bridge.yaml - use_sim_time)"]
        n_img_bridge["/ros_gz_image (image_bridge - use_sim_time)"]
        n_cam_viewer["/k1_camera_viewer (k1_camera_viewer.py - 2 finestre RGB/Depth)"]
    end

    %% ==================== PROCESSO GAZEBO SIM 10 ====================
    subgraph gz_ctrl["Gazebo Sim 10 — Nodi ROS 2 in-process (gz_ros2_control)"]
        n_cm["/controller_manager (update_rate 500 Hz)"]
        n_jsb["/joint_state_broadcaster (JointStateBroadcaster)"]
        n_jec["/joint_effort_controller (ForwardCommandController 22 effort)"]
    end

    subgraph gz_sim_core["Gazebo Sim 10 — Fisica DART 500 Hz e Sensori (gz.transport)"]
        gz_dart[("DART Physics 500 Hz (dt=0.002s + dynamics damping)")]
        gz_imu[("trunk_imu (500 Hz)")]
        gz_odom[("OdometryPublisher (200 Hz: odom -> trunk)")]
        gz_cam[("rgbd_camera (ogre2 320x240 @ 30 Hz)")]
    end

    %% ==================== CONNESSIONI IN-PROCESS & HARDWARE ====================
    n_brain -.->|"calcola_passo(...)"| m_maze
    m_maze -.->|"AzioneLabirinto"| n_brain
    n_simrob -.->|"update_joints / update_imu / set_command"| m_agent
    m_agent -.->|"step() -> 22 coppie Nm + is_fallen()"| n_simrob
    n_cm -.->|"gestisce @ 500 Hz"| n_jsb
    n_cm -.->|"gestisce @ 500 Hz"| n_jec
    n_jec -->|"22 command_interface effort"| gz_dart
    gz_dart -->|"22 state_interface pos/vel/eff"| n_jsb

    %% ==================== CONNESSIONI PUB / SUB ====================
    %% Controller <-> Middle layer
    n_ui -->|"pubblica"| t_goal
    t_goal -->|"sottoscrive"| n_brain
    n_brain -->|"pubblica @ 20 Hz"| t_cmd
    t_cmd -->|"sottoscrive (watchdog 0.5 s)"| n_perc
    n_perc -->|"pubblica @ 30 Hz"| t_perc
    t_perc -->|"sottoscrive"| n_brain

    %% Telemetria UI (Fase 6)
    t_perc -.->|"telemetria WebSocket"| n_ui
    t_sens -.->|"telemetria giunti/IMU"| n_ui
    t_rgb -.->|"stream MJPEG"| n_ui

    %% Middle layer <-> SIM_ROB
    n_perc -->|"pubblica @ 30 Hz"| t_act_mid
    t_act_mid -->|"sottoscrive (QoS 10, watchdog 0.5 s)"| n_simrob
    n_simrob -->|"pubblica @ 100 Hz"| t_sens
    t_sens -->|"sottoscrive (QoS 10)"| n_perc

    %% SIM_ROB <-> Topic basso livello
    n_simrob -->|"pubblica (QoS 1 @ 500 Hz)"| t_effort
    t_effort -->|"sottoscrive"| n_jec
    n_jsb -->|"pubblica @ 500 Hz"| t_js
    n_jsb -->|"pubblica @ 500 Hz"| t_djs
    t_js -->|"sottoscrive (QoS 1)"| n_simrob
    t_js -->|"sottoscrive"| n_rsp

    %% TF2
    n_rsp -->|"pubblica @ 500 Hz"| t_tf
    n_rsp -->|"pubblica (latched)"| t_tf_static

    %% Sensori Gazebo -> Bridge -> Topic ROS 2 -> Nodi
    gz_imu -->|"gz.msgs.IMU /imu/data"| n_bridge
    gz_odom -->|"gz.msgs.Odometry /robot/odom"| n_bridge
    gz_cam -->|"gz.msgs.CameraInfo /rgbd_camera/camera_info"| n_bridge
    gz_cam -->|"gz.msgs.Image RGB + Depth"| n_img_bridge

    n_bridge -->|"pubblica (lazy=false)"| t_imu
    n_bridge -->|"pubblica (lazy=false)"| t_odom
    n_bridge -->|"pubblica (lazy=false)"| t_cinfo
    n_img_bridge -->|"pubblica @ 30 Hz"| t_depth
    n_img_bridge -->|"pubblica @ 30 Hz"| t_rgb

    t_imu -->|"sottoscrive (QoS 1)"| n_simrob
    t_odom -->|"sottoscrive (QoS 10)"| n_simrob
    t_depth -->|"sottoscrive (QoS 1 - timeout 1.0 s)"| n_perc
    t_rgb -->|"sottoscrive HSV target (QoS 1)"| n_perc
    t_rgb -->|"finestra RGB live (QoS 1)"| n_cam_viewer
    t_depth -->|"finestra Depth TURBO (QoS 1)"| n_cam_viewer

    %% ==================== STILI NODI E TOPIC ====================
    classDef activeNode fill:#e6f7ed,stroke:#2f855a,color:#1c4532
    classDef futureNode fill:#ebf8ff,stroke:#3182ce,color:#1a365d
    classDef cppNode fill:#f3e8ff,stroke:#6b46c1,color:#322659
    classDef gzNode fill:#fff4e5,stroke:#c05621,color:#7b341e
    classDef topicNode fill:#fefce8,stroke:#b7791f,color:#5f370e
    classDef helperMod fill:#f8fafc,stroke:#64748b,color:#1e293b,stroke-dasharray: 4 3

    class n_brain,n_perc,n_simrob activeNode
    class n_ui futureNode
    class n_rsp,n_bridge,n_img_bridge,n_cam_viewer,n_cm,n_jsb,n_jec cppNode
    class gz_dart,gz_imu,gz_odom,gz_cam gzNode
    class t_goal,t_cmd,t_perc,t_act_mid,t_sens,t_effort,t_js,t_djs,t_imu,t_odom,t_depth,t_rgb,t_cinfo,t_tf,t_tf_static topicNode
    class m_agent,m_maze helperMod
```

---

## 2. Vista Compatta *Nodes-Only*: Domini di Frequenza e Barriere di Sicurezza

Questa vista (equivalente a `rqt_graph` in modalità *Nodes only*) evidenzia i **4 domini di frequenza** della pipeline di controllo e le **barriere di sicurezza** distribuite tra i nodi:

```mermaid
flowchart LR
    UI["/robot/ui_node (On-event / WebSocket)"] -->|"goal"| BR["/robot/brain_node (20 Hz - sense/plan/act)"]
    BR -->|"commands (20 Hz)"| PR["/robot/perceptor_node (30 Hz - deproiezione 3D + EMA + safety)"]
    PR -->|"percepts (30 Hz)"| BR
    PR -->|"actuation_middle (30 Hz)"| SR["/robot/sim_rob_node + RobotAgent (500 Hz PD / 50 Hz ONNX)"]
    SR -->|"sensors (100 Hz)"| PR
    SR -->|"commands 22 effort (500 Hz)"| CM["gz_ros2_control + Gazebo DART (500 Hz)"]
    CM -->|"/joint_states (500 Hz)"| SR
    BRG["/ros_gz_bridge + /ros_gz_image"] -->|"/imu/data (500 Hz) + /robot/odom (200 Hz)"| SR
    BRG -->|"/rgbd_camera/depth_image (30 Hz)"| PR
    CM -->|"/joint_states"| RSP["/robot_state_publisher"]
    RSP -->|"/tf + /tf_static"| TF["Albero TF2"]

    classDef activeNode fill:#e6f7ed,stroke:#2f855a,color:#1c4532
    classDef futureNode fill:#ebf8ff,stroke:#3182ce,color:#1a365d
    classDef cppNode fill:#f3e8ff,stroke:#6b46c1,color:#322659
    classDef tfNode fill:#fefce8,stroke:#b7791f,color:#5f370e

    class BR,PR,SR activeNode
    class UI futureNode
    class CM,BRG,RSP cppNode
    class TF tfNode
```

### Barriere di Sicurezza Lungo la Catena

1. **Watchdog `Brain -> Perceptor` (`0.5 s`)**: in [`perceptor.py`](../perceptor.py), se dopo il primo messaggio su `/robot/commands` non arrivano comandi per più di `cmd_timeout_s` (`0.5 s` di default), le velocità filtrate `(_vx_filt, _vy_filt, _wz_filt)` vengono azzerate immediatamente.
2. **Freschezza Depth Camera (`1.0 s`) + Freno Anticollisione 3D**: se `/rgbd_camera/depth_image` è assente o scaduta oltre `depth_timeout_s` (`1.0 s`) con `enable_obstacle_slowdown=true`, `Perceptor` blocca avanzamento (`vx <= 0`) e traslazione laterale (`vy = 0`). Quando la depth è valida, `_calcolo_distanze_settori` deproietta i pixel nel frame `trunk` (compensando `head_yaw`, `head_pitch`, `roll`, `pitch`, `com_height`), scarta il pavimento (`0.10 <= z_world <= 1.30 m`), protegge il corridoio spalle (`±0.22 m`) e applica il tetto lineare `_calcolo_scala_ostacolo` (`stop_dist = 0.45 m`, `slow_dist = 1.20 m`) anche su `vy` e per grandi rotazioni della testa (`head_yaw`).
3. **Settling Iniziale (`1.0 s`) + Watchdog `Perceptor -> SIM_ROB` (`0.5 s`)**: in [`sim_rob.py`](../sim_rob.py), allo spawn in Gazebo le velocità di avanzamento vengono tenute a zero durante il primo secondo (`settled = (sim_time - _first_joint_sim_time) >= 1.0`, oppure `500` step) per stabilizzare il contatto a terra; superato `cmd_timeout_s` (`0.5 s`) su `/robot/actuation_middle`, `SimRobNode` azzera `(vx, vy, wz)`.
4. **Anti-Caduta + Spegnimento Sicuro (`SIGINT`/`SIGTERM`)**: [`RobotAgent.is_fallen()`](../robot_agent.py) controlla `_proj_gravity[2] > -0.5` (inclinazione `> 60°`) azzerando le 22 coppie; alla chiusura dei nodi `Perceptor.send_stop()` pubblica velocità nulle e `SimRobNode.send_zero_torques()` invia 22 coppie nulle.

---

## 3. Grafo di Boot (`bringup.launch.py`), Servizi `/controller_manager` e Distribuzione `/clock`

Questo diagramma mostra l'orchestrazione all'avvio definita in [`bringup.launch.py`](../src/booster_k1_sim/launch/bringup.launch.py), i nodi *one-shot*, i servizi `controller_manager` e la distribuzione del tempo simulato `/clock`.

```mermaid
flowchart TB
    xacro["xacro k1_22dof_gazebo.urdf.xacro (+ ros2_controllers.yaml + cm_params_files.yaml)"] -->|"parametro robot_description"| rsp["/robot_state_publisher"]
    rsp -->|"pubblica /robot_description (TRANSIENT_LOCAL latched)"| t_desc(["/robot_description (std_msgs/String)"])
    t_desc -->|"legge descrizione robot"| spawner_gz["/spawn_booster_k1 (ros_gz_sim/create - one-shot)"]
    spawner_gz -->|"crea modello booster_k1 in k1_arena (z=0.555 m)"| gz_world[("Gazebo Sim 10: world k1_arena")]
    spawner_gz -.->|"OnProcessExit avvia"| spawner_ctrl["/spawner_controllers (controller_manager/spawner - one-shot)"]

    spawner_ctrl -->|"servizi load_controller / configure_controller / switch_controller"| cm["/controller_manager (gz_ros2_control)"]
    cm -->|"attiva"| jsb["/joint_state_broadcaster"]
    cm -->|"attiva"| jec["/joint_effort_controller"]

    gz_world -->|"gz.msgs.Clock (/clock)"| bridge["/ros_gz_bridge (parameter_bridge)"]
    bridge -->|"pubblica /clock (rosgraph_msgs/Clock)"| t_clock(["/clock (sim_time)"])

    t_clock -->|"use_sim_time=true"| rsp
    t_clock -->|"use_sim_time=true"| bridge
    t_clock -->|"use_sim_time=true"| img_bridge["/ros_gz_image"]
    t_clock -->|"use_sim_time=true"| cm
    t_clock -->|"use_sim_time=true"| simrob["/robot/sim_rob_node"]
    t_clock -->|"use_sim_time=true"| perc["/robot/perceptor_node"]
    t_clock -->|"use_sim_time=true"| brain["/robot/brain_node"]

    classDef activeNode fill:#e6f7ed,stroke:#2f855a,color:#1c4532
    classDef futureNode fill:#ebf8ff,stroke:#3182ce,color:#1a365d
    classDef cppNode fill:#f3e8ff,stroke:#6b46c1,color:#322659
    classDef oneshotNode fill:#ede9fe,stroke:#5b21b6,color:#2e1065,stroke-dasharray: 4 3
    classDef gzNode fill:#fff4e5,stroke:#c05621,color:#7b341e
    classDef topicNode fill:#fefce8,stroke:#b7791f,color:#5f370e

    class simrob,perc,brain activeNode
    class rsp,bridge,img_bridge,cm,jsb,jec cppNode
    class spawner_gz,spawner_ctrl oneshotNode
    class gz_world gzNode
    class t_desc,t_clock topicNode
    class xacro oneshotNode
```

---

## 4. Albero Completo delle Trasformate `TF2` (`/tf`, `/tf_static` e frame `odom`)

L'albero cinematico nasce dal link radice `trunk` dell'URDF [`k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro): `/robot_state_publisher` pubblica i **22 giunti `revolute`** su `/tf` a `500 Hz` (guidato da `/joint_states`) e i **3 giunti `fixed`** della testa su `/tf_static`. Il plugin `OdometryPublisher` pubblica la posa 3D del tronco rispetto al frame mondo `odom` sul topic `/robot/odom` (`200 Hz`).

```mermaid
flowchart LR
    odom["odom (frame mondo)"] -.->|"/robot/odom @ 200 Hz (OdometryPublisher)"| trunk["trunk (link radice URDF - trunk_imu)"]

    %% Testa (2 revolute + 3 fixed)
    trunk -->|"aahead_yaw_joint (/tf)"| hy["aahead_yaw_link"]
    hy -->|"aahead_pitch_joint (/tf)"| hp["aahead_pitch_link"]
    hp -->|"head_realsense_rgb_joint (/tf_static)"| cam_rgb["head_realsense_rgb_link (frame_id rgbd_camera)"]
    hp -->|"head_realsense_gz_joint (/tf_static)"| cam_gz["head_realsense_gz_link"]
    hp -->|"head_booster_stereo_rgb_joint (/tf_static)"| cam_stereo["head_booster_stereo_rgb_link"]

    %% Braccio Sinistro (4 revolute)
    trunk -->|"aaleft_shoulder_pitch_joint (/tf)"| lsp["aaleft_shoulder_pitch_link"]
    lsp -->|"left_shoulder_roll_joint (/tf)"| lsr["left_shoulder_roll_link"]
    lsr -->|"left_elbow_pitch_joint (/tf)"| lep["left_elbow_pitch_link"]
    lep -->|"left_elbow_yaw_joint (/tf)"| ley["left_elbow_yaw_link"]

    %% Braccio Destro (4 revolute)
    trunk -->|"aaright_shoulder_pitch_joint (/tf)"| rsp_l["aaright_shoulder_pitch_link"]
    rsp_l -->|"right_shoulder_roll_joint (/tf)"| rsr["right_shoulder_roll_link"]
    rsr -->|"right_elbow_pitch_joint (/tf)"| rep["right_elbow_pitch_link"]
    rep -->|"right_elbow_yaw_joint (/tf)"| rey["right_elbow_yaw_link"]

    %% Gamba Sinistra (6 revolute)
    trunk -->|"left_hip_pitch_joint (/tf)"| lhp["left_hip_pitch_link"]
    lhp -->|"left_hip_roll_joint (/tf)"| lhr["left_hip_roll_link"]
    lhr -->|"left_hip_yaw_joint (/tf)"| lhy["left_hip_yaw_link"]
    lhy -->|"left_knee_pitch_joint (/tf)"| lkp["left_knee_pitch_link"]
    lkp -->|"left_ankle_pitch_joint (/tf)"| lap["left_ankle_pitch_link"]
    lap -->|"left_ankle_roll_joint (/tf)"| lar["left_ankle_roll_link (piede sx)"]

    %% Gamba Destra (6 revolute)
    trunk -->|"right_hip_pitch_joint (/tf)"| rhp["right_hip_pitch_link"]
    rhp -->|"right_hip_roll_joint (/tf)"| rhr["right_hip_roll_link"]
    rhr -->|"right_hip_yaw_joint (/tf)"| rhy["right_hip_yaw_link"]
    rhy -->|"right_knee_pitch_joint (/tf)"| rkp["right_knee_pitch_link"]
    rkp -->|"right_ankle_pitch_joint (/tf)"| rap["right_ankle_pitch_link"]
    rap -->|"right_ankle_roll_joint (/tf)"| rar["right_ankle_roll_link (piede dx)"]

    classDef rootLink fill:#fff4e5,stroke:#c05621,color:#7b341e
    classDef dynLink fill:#e6f7ed,stroke:#2f855a,color:#1c4532
    classDef staticLink fill:#f3e8ff,stroke:#6b46c1,color:#322659
    classDef odomFrame fill:#ebf8ff,stroke:#3182ce,color:#1a365d

    class odom odomFrame
    class trunk rootLink
    class hy,hp,lsp,lsr,lep,ley,rsp_l,rsr,rep,rey,lhp,lhr,lhy,lkp,lap,lar,rhp,rhr,rhy,rkp,rap,rar dynLink
    class cam_rgb,cam_gz,cam_stereo staticLink
```

> [!TIP]
> **Deproiezione 3D senza latenze `tf2` in `Perceptor`**: per evitare lookup asincroni su `/tf` durante l'elaborazione a `30 Hz` della depth map, [`_calcolo_distanze_settori`](../perceptor.py#L60-L146) replica analiticamente in NumPy la catena cinematica `rgbd_camera (tilt 0.264592 rad) -> aahead_pitch_link -> aahead_yaw_link -> trunk -> z_world` utilizzando direttamente `head_yaw`, `head_pitch`, `roll`, `pitch` e `com_height` ricevuti da `/robot/sensors`.

---

## 5. Tabelle di Riferimento Completo del ROS Graph

### 5.1 Catalogo di tutti i Nodi ROS 2

| Nodo ROS 2 | Pacchetto / File Sorgente | Ciclo di Vita | `use_sim_time` | Ruolo nel Sistema | Stato |
| :--- | :--- | :--- | :---: | :--- | :---: |
| `/robot/sim_rob_node` | [`sim_rob.py`](../sim_rob.py) (`SimRobNode`) | Permanente | `True` *(opz. `--wall-time`)* | Loop coppie PD 500 Hz + ONNX 50 Hz (via `RobotAgent`) e telemetria `RobotSensors` 100 Hz | ✅ Attivo |
| `/robot/perceptor_node` | [`perceptor.py`](../perceptor.py) (`Perceptor`) | Permanente | `True` *(opz. `--wall-time`)* | Deproiezione depth 3D, 3 settori, `gaze_distance`, `front_dead_end`, target HSV, EMA, anticollisione e watchdog | ✅ Attivo |
| `/robot/brain_node` | [`brain.py`](../brain.py) (`Brain`) + [`risolutore_labirinto.py`](../risolutore_labirinto.py) | Permanente | `True` *(opz. `--wall-time`)* | Logica decisionale `sense -> plan -> act` a 20 Hz (Trémaux, scansione testa, svolte 90°/180°, lookahead 2D, visual homing HSV) | ✅ Attivo |
| `/robot/ui_node` | `booster_k1_control` *(opzionale)* | Permanente | `True` *(previsto)* | Dashboard web FastAPI + WebSocket `:8080`, invio `Goal` e telemetria | ⏳ Fase 6 opz. |
| `/robot_state_publisher` | `robot_state_publisher` | Permanente | `True` | Pubblica `/robot_description`, `/tf` (22 giunti) e `/tf_static` (3 frame camera) | ✅ Attivo |
| `/ros_gz_bridge` | `ros_gz_bridge` (`parameter_bridge`) | Permanente | `True` | Bridge C++ `GZ_TO_ROS` per `/clock`, `/imu/data`, `/robot/odom`, `/rgbd_camera/camera_info` | ✅ Attivo |
| `/ros_gz_image` | `ros_gz_image` (`image_bridge`) | Permanente | `True` | Bridge C++ immagini `/rgbd_camera/image` e `/rgbd_camera/depth_image` | ✅ Attivo |
| `/k1_camera_viewer` | [`k1_camera_viewer.py`](../src/booster_k1_sim/scripts/k1_camera_viewer.py) | Permanente *(se `camera_view:=true`)* | `True` | Apre 2 finestre PyQt6 separate per stream live RGB e Depth (`COLORMAP_TURBO`) | ✅ Attivo |
| `/controller_manager` | `gz_ros2_control` (in Gazebo) | Permanente | `True` | Gestore hardware `BoosterK1System` (`effort`/`position`/`velocity`) @ 500 Hz | ✅ Attivo |
| `/joint_state_broadcaster` | `joint_state_broadcaster` | Permanente | `True` | Legge i 22 giunti da `ros2_control` e pubblica `/joint_states` e `/dynamic_joint_states` | ✅ Attivo |
| `/joint_effort_controller` | `forward_command_controller` | Permanente | `True` | Riceve 22 coppie su `/joint_effort_controller/commands` e le applica in DART | ✅ Attivo |
| `/spawn_booster_k1` | `ros_gz_sim` (`create`) | One-shot | `False` | Legge `/robot_description` e spawna `booster_k1` in `k1_arena` o `k1_labyrinth` a `(0, 0, 0.555)` | ✅ Attivo |
| `/spawner_controllers` | `controller_manager` (`spawner`) | One-shot | `False` | Dopo exit di `/spawn_booster_k1`, carica e attiva i 2 controller su `/controller_manager` | ✅ Attivo |

### 5.2 Catalogo Topic Applicativi e Sensoriali

| Topic ROS 2 | Tipo Messaggio | Publisher | Subscriber | QoS (`depth`) | Frequenza | Stato |
| :--- | :--- | :--- | :--- | :---: | :---: | :---: |
| `/joint_states` | `sensor_msgs/msg/JointState` | `/joint_state_broadcaster` | `/robot/sim_rob_node`, `/robot_state_publisher` | `1` *(sub SimRob)* | `500 Hz` | ✅ Attivo |
| `/dynamic_joint_states` | `control_msgs/msg/DynamicJointState` | `/joint_state_broadcaster` | *(diagnostica / tool ROS 2)* | default | `500 Hz` | ✅ Attivo |
| `/joint_effort_controller/commands` | `std_msgs/msg/Float64MultiArray` | `/robot/sim_rob_node` | `/joint_effort_controller` | `1` | `500 Hz` | ✅ Attivo |
| `/imu/data` | `sensor_msgs/msg/Imu` | `/ros_gz_bridge` | `/robot/sim_rob_node` | `1` *(sub SimRob)* | `500 Hz` | ✅ Attivo |
| `/robot/odom` *(remap `/<ns>/odom`)* | `nav_msgs/msg/Odometry` | `/ros_gz_bridge` | `/robot/sim_rob_node` | `10` | `200 Hz` | ✅ Attivo |
| `/rgbd_camera/depth_image` | `sensor_msgs/msg/Image` (`32FC1`) | `/ros_gz_image` | `/robot/perceptor_node`, `/k1_camera_viewer` | `1` *(sub Perceptor/Viewer)* | `30 Hz` | ✅ Attivo |
| `/rgbd_camera/image` | `sensor_msgs/msg/Image` (`rgb8`) | `/ros_gz_image` | `/robot/perceptor_node` *(target HSV)*, `/k1_camera_viewer`, `/robot/ui_node` *(opz.)* | `1` *(sub Perceptor/Viewer)* | `30 Hz` | ✅ Attivo |
| `/rgbd_camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `/ros_gz_bridge` | *(opzionale / RViz2)* | default | `30 Hz` | ✅ Attivo |
| `/robot/sensors` | [`RobotSensors.msg`](../src/booster_k1_interfaces/msg/RobotSensors.msg) | `/robot/sim_rob_node` | `/robot/perceptor_node`, `/robot/ui_node` *(Fase 6)* | `10` | `100 Hz` | ✅ Attivo |
| `/robot/actuation_middle` | [`ActuationMiddle.msg`](../src/booster_k1_interfaces/msg/ActuationMiddle.msg) | `/robot/perceptor_node` | `/robot/sim_rob_node` | `10` | `30 Hz` | ✅ Attivo |
| `/robot/percepts` | [`Percepts.msg`](../src/booster_k1_interfaces/msg/Percepts.msg) | `/robot/perceptor_node` | `/robot/brain_node`, `/robot/ui_node` *(opz.)* | `10` | `30 Hz` | ✅ Attivo |
| `/robot/commands` | [`BrainCommand.msg`](../src/booster_k1_interfaces/msg/BrainCommand.msg) | `/robot/brain_node` | `/robot/perceptor_node` | `10` | `20 Hz` | ✅ Attivo |
| `/robot/goal` | [`Goal.msg`](../src/booster_k1_interfaces/msg/Goal.msg) | `/robot/ui_node` / CLI | *(estensione Fase 6 / `py_trees`)* | `10` | On-event | ⏳ Opzionale |

### 5.3 Catalogo Topic Infrastrutturali, TF2 e di Sistema

| Topic ROS 2 | Tipo Messaggio | Publisher | Subscriber | QoS / Note |
| :--- | :--- | :--- | :--- | :--- |
| `/clock` | `rosgraph_msgs/msg/Clock` | `/ros_gz_bridge` | Tutti i nodi con `use_sim_time:=true` | Clock simulato da Gazebo Physics (`dt = 0.002 s`) |
| `/robot_description` | `std_msgs/msg/String` | `/robot_state_publisher` | `/spawn_booster_k1` *(e RViz2)* | `TRANSIENT_LOCAL` (latched), XML espanso da Xacro |
| `/tf` | `tf2_msgs/msg/TFMessage` | `/robot_state_publisher` | Tool TF2 / RViz2 | Trasformate dinamiche dei 22 giunti `revolute` @ `500 Hz` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `/robot_state_publisher` | Tool TF2 / RViz2 | `TRANSIENT_LOCAL`, 3 trasformate fisse camera su `aahead_pitch_link` |
| `/rosout` | `rcl_interfaces/msg/Log` | Tutti i nodi ROS 2 | Console / `rqt_console` | Log centralizzati di sistema |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | Tutti i nodi ROS 2 | Tool / listener parametri | Notifiche su modifiche dinamiche dei parametri |

### 5.4 Mappatura Bridge `Gazebo Sim 10 (gz.transport)` $\to$ `ROS 2`

| Nodo Bridge | Topic Gazebo (`gz.transport`) | Tipo Gazebo | Topic ROS 2 | Tipo ROS 2 | Configurazione |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/ros_gz_bridge` | `/clock` | `gz.msgs.Clock` | `/clock` | `rosgraph_msgs/msg/Clock` | [`ros_gz_bridge.yaml`](../src/booster_k1_sim/config/ros_gz_bridge.yaml) (`GZ_TO_ROS`, `lazy: false`) |
| `/ros_gz_bridge` | `/imu/data` | `gz.msgs.IMU` | `/imu/data` | `sensor_msgs/msg/Imu` | [`ros_gz_bridge.yaml`](../src/booster_k1_sim/config/ros_gz_bridge.yaml) (`GZ_TO_ROS`, `lazy: false`) |
| `/ros_gz_bridge` | `/rgbd_camera/camera_info` | `gz.msgs.CameraInfo` | `/rgbd_camera/camera_info` | `sensor_msgs/msg/CameraInfo` | [`ros_gz_bridge.yaml`](../src/booster_k1_sim/config/ros_gz_bridge.yaml) (`GZ_TO_ROS`, `lazy: false`) |
| `/ros_gz_bridge` | `/robot/odom` | `gz.msgs.Odometry` | `/<namespace>/odom` *(default `/robot/odom`)* | `nav_msgs/msg/Odometry` | [`ros_gz_bridge.yaml`](../src/booster_k1_sim/config/ros_gz_bridge.yaml) + remap in `bringup.launch.py` |
| `/ros_gz_image` | `/rgbd_camera/image` | `gz.msgs.Image` | `/rgbd_camera/image` | `sensor_msgs/msg/Image` | Argomento CLI `image_bridge` (`320x240`, `rgb8`, `30 Hz`) |
| `/ros_gz_image` | `/rgbd_camera/depth_image` | `gz.msgs.Image` | `/rgbd_camera/depth_image` | `sensor_msgs/msg/Image` | Argomento CLI `image_bridge` (`320x240`, `32FC1`, `30 Hz`) |

### 5.5 Servizi ROS 2 Principali

| Servizio ROS 2 | Tipo Servizio | Server | Client Principali | Funzione |
| :--- | :--- | :--- | :--- | :--- |
| `/controller_manager/load_controller` | `controller_manager_msgs/srv/LoadController` | `/controller_manager` | `/spawner_controllers` | Carica `joint_state_broadcaster` e `joint_effort_controller` |
| `/controller_manager/configure_controller` | `controller_manager_msgs/srv/ConfigureController` | `/controller_manager` | `/spawner_controllers` | Configura i controller con `ros2_controllers.yaml` |
| `/controller_manager/switch_controller` | `controller_manager_msgs/srv/SwitchController` | `/controller_manager` | `/spawner_controllers` | Porta i due controller nello stato `active` |
| `/controller_manager/list_controllers` | `controller_manager_msgs/srv/ListControllers` | `/controller_manager` | `ros2 control list_controllers` | Ispezione runtime dello stato dei controller |
| `/controller_manager/list_hardware_interfaces` | `controller_manager_msgs/srv/ListHardwareInterfaces` | `/controller_manager` | `ros2 control list_hardware_interfaces` | Verifica interfacce `effort` (command) e `position`/`velocity`/`effort` (state) |
| `/<nodo>/get_parameters`, `set_parameters`, `list_parameters` | `rcl_interfaces/srv/*` | Ogni nodo ROS 2 | `ros2 param`, `bringup.launch.py` | Lettura/scrittura parametri (`use_sim_time`, ecc.) |

### 5.6 Migrazione Completata di `brain.py` (Legacy MQTT $\to$ ROS 2 Passo 4 + `risolutore_labirinto.py`)

Il file [`brain.py`](../brain.py) è stato convertito dal prototipo legacy `paho.mqtt` a nodo ROS 2 (`rclpy`), delegando la logica di navigazione e risoluzione del labirinto alla libreria pura Python [`risolutore_labirinto.py`](../risolutore_labirinto.py):

| Aspetto | Prototipo Legacy (MQTT) | Implementazione Attuale ROS 2 (Passo 4) |
| :--- | :--- | :--- |
| **Middleware & Indirizzo** | `paho.mqtt.client` su `localhost:1883` | `rclpy.node.Node` (`brain_node`, `namespace="robot"`, `use_sim_time`) |
| **Ingresso Percezioni** | Topic MQTT `"robot_body/percepts"` (stringa CSV) | Topic ROS 2 `/robot/percepts` (`Percepts.msg` con `head_yaw`, `gaze_distance`, `front_dead_end`, target HSV) |
| **Uscita Comandi** | Topic MQTT `"robot_body/commands"` (`"stop"`, `"forward"`, `"right"`, `"left"`) | Topic ROS 2 `/robot/commands` (`BrainCommand.msg` con `(cmd_vx, cmd_vy, cmd_wz, head_yaw, head_pitch)`) |
| **Logica Decisionale** | Confronto semplice sin/des in `brain.py` | Modulo isolato [`risolutore_labirinto.py`](../risolutore_labirinto.py) (Trémaux, scansione testa, svolte 90°/180°, lookahead 2D e visual homing RGB) |
| **Frequenza Ciclo** | `sleep(0.5)` (`2 Hz`) | Timer ROS 2 a `20 Hz` (`sense -> plan -> act`) |

---

## 6. Comandi CLI per Ispezionare il ROS Graph a Runtime

In ogni terminale di ispezione (dopo aver avviato la simulazione e i nodi), preparare l'ambiente con *(se stai usando Docker con `./scripts/docker_run.sh demo` o `dev`, apri direttamente `./scripts/docker_run.sh shell`: l'ambiente è già caricato automaticamente)*:

```bash
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Quindi eseguire i comandi desiderati:

```bash
# 1. Visualizzazione grafica interattiva live (Nodes/Topics all & Nodes only)
rqt_graph

# 2. Lista nodi attivi e dettaglio publisher/subscriber/servizi di ciascuno
ros2 node list
ros2 node info /robot/sim_rob_node
ros2 node info /robot/perceptor_node
ros2 node info /robot/brain_node

# 3. Lista completa dei topic con tipo, QoS e frequenza reale (Hz)
ros2 topic list -t
ros2 topic info -v /robot/actuation_middle
ros2 topic hz /joint_states /imu/data /robot/sensors /robot/percepts /robot/actuation_middle

# 4. Verifica controller ros2_control e interfacce hardware
ros2 control list_controllers
ros2 control list_hardware_interfaces

# 5. Esportazione in PDF dell'albero TF2 live (/tf e /tf_static)
ros2 run tf2_tools view_frames
```
