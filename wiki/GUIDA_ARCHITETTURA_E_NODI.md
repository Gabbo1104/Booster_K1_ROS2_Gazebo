# Guida Pratica: Stato del Progetto, Topic ROS 2 e Ruolo dei File Python

Questa guida riassume in modo pratico tutto quello che è già pronto nei pacchetti ROS 2 / Gazebo, cosa cambia rispetto ai vecchi script del laboratorio (CoppeliaSim + MQTT), quali topic ROS 2 usare e qual è il ruolo di ciascuno dei 4 file Python principali ([`robot_agent.py`](../robot_agent.py), [`sim_rob.py`](../sim_rob.py), [`perceptor.py`](../perceptor.py), [`brain.py`](../brain.py)).

---

## 1. Cosa è già stato fatto nei commit Git vs cosa è stato aggiunto ora

### Già pronto e funzionante nei commit Git (Fasi 0–3 + bugfix in [`PROGRES.md`](./PROGRES.md), [`RISOLUZIONE_BUG.md`](./RISOLUZIONE_BUG.md) e [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md))

1. **Ambiente Python 3.14 (`.venv`) e Modello ONNX**:
   - Nella `.venv` sono già installate tutte le librerie compatibili con ROS 2 Lyrical (`rclpy`, `numpy`, `numba`, `onnxruntime`, `pinocchio`, `cv2`, `cv_bridge`).
   - La rete neurale ufficiale per far camminare il robot è già convertita in [`k1_walk.onnx`](../src/booster_k1_control/models/k1_walk.onnx) (prende in ingresso `690` float e restituisce `20` angoli target per braccia e gambe).
2. **I 5 messaggi ROS 2 custom (`booster_k1_interfaces`)**:
   - Già creati e compilati in `src/booster_k1_interfaces/msg/`: [`Goal.msg`](../src/booster_k1_interfaces/msg/Goal.msg), [`BrainCommand.msg`](../src/booster_k1_interfaces/msg/BrainCommand.msg), [`Percepts.msg`](../src/booster_k1_interfaces/msg/Percepts.msg), [`ActuationMiddle.msg`](../src/booster_k1_interfaces/msg/ActuationMiddle.msg) e [`RobotSensors.msg`](../src/booster_k1_interfaces/msg/RobotSensors.msg). Sono già pronti da importare in Python.
3. **Modello del robot e Simulatore Gazebo (`booster_k1_description` + `booster_k1_sim`)**:
   - Il modello [`k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro) e i controller [`ros2_controllers.yaml`](../src/booster_k1_description/config/ros2_controllers.yaml) configurano i **22 motori in modalità coppia (`effort`) a 500 Hz**, l'IMU sul tronco, l'odometria e la telecamera RGB-D sulla testa.
   - Il mondo [`k1_arena.sdf`](../src/booster_k1_sim/worlds/k1_arena.sdf) (pavimento, palla rossa target e 3 ostacoli) e il launch file [`bringup.launch.py`](../src/booster_k1_sim/launch/bringup.launch.py) avviano già tutto il simulatore e i bridge Gazebo↔ROS 2 ([`ros_gz_bridge.yaml`](../src/booster_k1_sim/config/ros_gz_bridge.yaml)).
   - *Nota pratica*: avviando il simulatore da solo senza controllore il robot cade per gravità; avviando invece [`sim_rob.py`](../sim_rob.py) prima di `ros2 launch booster_k1_sim bringup.launch.py`, `SimRobNode` applica subito le coppie PD a 500 Hz e mantiene il robot in equilibrio stabile.

### Stato attuale dei 4 file Python principali

> Per i grafici completi di tutti i metodi e topic aggiornati passo dopo passo vedi [`MAPPA_METODI_E_TOPIC.md`](./MAPPA_METODI_E_TOPIC.md) e [`ROS_GRAPH.md`](./ROS_GRAPH.md).

- [`pyproject.toml`](../pyproject.toml) e [`.vscode/settings.json`](../.vscode/settings.json): configurazioni per far riconoscere `.venv`, `tests/` e i pacchetti ROS 2 a VS Code / Pylance.
- [`robot_agent.py`](../robot_agent.py): ✅ **Passi 1 e 2 completati + braccia/IK** (`RobotAgent` con controllo PD `@numba.njit`, inferenza `k1_walk.onnx` @ 50 Hz schedulata su `sim_time`, switching `rl_onnx` $\leftrightarrow$ `pinocchio_pd`, `com_height_offset`, CLIK 4-DoF mano destra, *Heading Hold* anche in frenata), verificato in [`tests/test_robot_agent.py`](../tests/test_robot_agent.py).
- [`sim_rob.py`](../sim_rob.py): ✅ **Passi 1 e 2 + bugfix completati** (`SimRobNode` ROS 2 a 500 Hz con `namespace="robot"`, `use_rl=True`, `use_sim_time`, watchdog `0.5 s`, forwarding completo braccia/IK/backend, `JointState` >22 giunti e shutdown pulito `SIGINT`), verificato in [`tests/test_sim_rob.py`](../tests/test_sim_rob.py).
- [`perceptor.py`](../perceptor.py): ✅ **Passo 3 + lookahead 2D/HSV completati** (`Perceptor` ROS 2 a 30 Hz con deproiezione 3D della depth camera nel frame `trunk`, supporto `32FC1`/`16UC1`, filtro pavimento `z_world`, corridoio spalle `±0.22 m`, `gaze_distance`, `front_dead_end`, target rosso HSV, freno immediato su ostacoli/`vy`/`head_yaw`, watchdog e CLI `--vx`), verificato in [`tests/test_perceptor.py`](../tests/test_perceptor.py) e Gazebo Sim 10.
- [`brain.py`](../brain.py) + [`risolutore_labirinto.py`](../risolutore_labirinto.py): ✅ **Passo 4 completato** (`Brain` ROS 2 a 20 Hz `sense -> plan -> act` con `use_sim_time` e libreria pura Python `RisolutoreLabirinto`: scansione attiva testa `±0.92 rad`, svolte cardinali 90°/180°, memoria topologica Trémaux, lookahead 2D vicoli ciechi/curve a L e visual homing RGB HSV), verificati in [`tests/test_brain.py`](../tests/test_brain.py), [`tests/test_risolutore_labirinto.py`](../tests/test_risolutore_labirinto.py) e Gazebo Sim 10 su [`k1_labyrinth.sdf`](../src/booster_k1_sim/worlds/k1_labyrinth.sdf) con viewer PyQt6 [`k1_camera_viewer.py`](../src/booster_k1_sim/scripts/k1_camera_viewer.py).

---

## 2. Cosa cambia rispetto ai vecchi file del laboratorio (il "ponte mentale")

L'architettura a 3 livelli di [`architecture.md`](./architecture.md) (`Brain` ↔ `Perceptor` ↔ `SIM_ROB`) rimane **identica**. Cambiano solo 3 aspetti concreti:

1. **Da MQTT (`paho.mqtt`) a ROS 2 (`rclpy`)**:
   - Prima si usava `client.subscribe("canale")` + decodifica di stringhe `msg.payload.decode().split(",")`.
   - Ora si usa un nodo `rclpy` con `create_subscription(...)` e `create_publisher(...)`, e i dati arrivano già strutturati nei campi dei messaggi `.msg` (es. `msg.vx`, `msg.obstacle_dist_left`) senza parsing manuale di stringhe.
2. **Niente più `Simulator()` e `my_sim.do_1_step()`**:
   - Con CoppeliaSim era [`sim_rob.py`](../sim_rob.py) ad avviare il simulatore e farlo avanzare passo-passo nel `while True`.
   - Con **Gazebo**, il simulatore gira già autonomamente a 500 Hz in un altro terminale (`ros2 launch booster_k1_sim bringup.launch.py`). `sim_rob.py` deve solo ascoltare i sensori pubblicati da Gazebo e rispondere con le coppie ai motori.
3. **Da 2 ruote a 22 giunti**:
   - Dall'alto (`Brain` e `Perceptor`) si continua a ragionare in modo semplice: *"vai avanti / gira a destra / gira a sinistra / fermati"* tramite 3 velocità planari: `vx` (avanti/indietro in m/s), `vy` (laterale in m/s), `wz` (rotazione in rad/s).
   - Sarà solo `robot_agent.py` a trasformare `(vx, vy, wz)` nelle 22 coppie per far stare in piedi e camminare l'umanoide.

---

## 3. Tutti i Topic ROS 2 e come usarli

I topic si dividono in **due gruppi**: quelli già esposti da Gazebo verso il basso livello e quelli di comunicazione tra i livelli Python.

### Gruppo A — Topic GIÀ ATTIVI in Gazebo (tra Gazebo e `sim_rob.py` / `perceptor.py`)

Appena si avvia `ros2 launch booster_k1_sim bringup.launch.py`, questi topic esistono già:

| Topic ROS 2 | Tipo Messaggio | Chi scrive / Chi legge | A cosa serve e cosa contiene |
| :--- | :--- | :--- | :--- |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo $\to$ `sim_rob` (500 Hz) | Posizione `msg.position`, velocità `msg.velocity` e coppia `msg.effort` dei **22 giunti**, già nell'ordine esatto di `CANONICAL_JOINTS`. |
| `/imu/data` | `sensor_msgs/msg/Imu` | Gazebo $\to$ `sim_rob` (500 Hz) | Quaternione orientamento tronco (`msg.orientation.x, y, z, w`) e giroscopio (`msg.angular_velocity.x, y, z`). Serve per equilibrio e rilevamento caduta. |
| `/joint_effort_controller/commands` | `std_msgs/msg/Float64MultiArray` | `sim_rob` $\to$ Gazebo (500 Hz) | **Comanda i 22 motori (`actuation_low`)**: si inseriscono le 22 coppie in `msg.data = coppie.tolist()` e si pubblica. |
| `/robot/odom` | `nav_msgs/msg/Odometry` | Gazebo $\to$ `sim_rob` (200 Hz) | Posizione `(x, y, z)` e velocità del tronco nel mondo (`msg.pose.pose`, `msg.twist.twist`). |
| `/rgbd_camera/image` | `sensor_msgs/msg/Image` | Gazebo $\to$ `perceptor` (30 Hz) | Immagine RGB `320x240` della telecamera sulla testa (es. per rilevare la palla rossa). |
| `/rgbd_camera/depth_image` | `sensor_msgs/msg/Image` | Gazebo $\to$ `perceptor` (30 Hz) | Mappa di profondità `320x240` con le distanze in metri (sostituisce i sensori di distanza del vecchio esercizio). |

### Gruppo B — Topic tra i livelli Python (sostituiscono i vecchi topic MQTT)

I nodi Python usano **topic relativi senza `/` iniziale** (`"sensors"`, `"actuation_middle"`, `"percepts"`, `"commands"`, `"goal"`, `"odom"`) con `namespace="robot"` di default, così risultano `/robot/...` ma restano riutilizzabili su qualsiasi robot cambiando semplicemente il namespace.

| Vecchio canale MQTT | Nuovo Topic ROS 2 *(relativo $\to$ default)* | Tipo Messaggio (`booster_k1_interfaces.msg`) | Direzione |
| :--- | :--- | :--- | :--- |
| `"robot_body/sensors"` | `"sensors"` $\to$ `/robot/sensors` | [`RobotSensors.msg`](../src/booster_k1_interfaces/msg/RobotSensors.msg) | `sim_rob` $\to$ `perceptor` |
| `"perceptor/actuation"` | `"actuation_middle"` $\to$ `/robot/actuation_middle` | [`ActuationMiddle.msg`](../src/booster_k1_interfaces/msg/ActuationMiddle.msg) | `perceptor` $\to$ `sim_rob` |
| `"perceptor/percepts"` | `"percepts"` $\to$ `/robot/percepts` | [`Percepts.msg`](../src/booster_k1_interfaces/msg/Percepts.msg) | `perceptor` $\to$ `brain` |
| `"brain/commands"` | `"commands"` $\to$ `/robot/commands` | [`BrainCommand.msg`](../src/booster_k1_interfaces/msg/BrainCommand.msg) | `brain` $\to$ `perceptor` |
| *(nuovo, opzionale)* | `"goal"` $\to$ `/robot/goal` | [`Goal.msg`](../src/booster_k1_interfaces/msg/Goal.msg) | Terminale / UI $\to$ `brain` |

**Schema base in codice `rclpy` (identico per tutti i nodi):**

```python
# Ricevere (equivalente di client.subscribe + on_message)
self.sub = self.create_subscription(JointState, "/joint_states", self.mia_callback, 10)

# Inviare (equivalente di client.publish)
self.pub = self.create_publisher(Float64MultiArray, "/joint_effort_controller/commands", 10)
msg = Float64MultiArray()
msg.data = lista_22_coppie
self.pub.publish(msg)
```

---

## 4. Ruolo di ogni file, cosa tenere dai vecchi e che librerie importare

Separare `robot_agent.py` da `sim_rob.py` mantiene il calcolo matematico isolato da ROS 2 e facile da testare:

### 1) [`robot_agent.py`](../robot_agent.py) — Il "corpo" matematico (SENZA ROS 2 — ✅ Passi 1 e 2 completati + braccia/IK)

- **Cosa fa già oggi**:
  - **Nessun import ROS 2 qui dentro**: solo calcolo puro (`math`, `numpy`, `numba`, `onnxruntime`, `pathlib.Path`), ampiamente commentato e testabile in isolamento ([`tests/test_robot_agent.py`](../tests/test_robot_agent.py)).
  - Espone `reset()`, `update_joints(q, dq, effort=None)`, `update_imu(quat_xyzw, gyro_xyz)`, `set_command(vx, vy, wz, head_yaw, head_pitch, emergency_stop)`, `is_fallen()`, `step()` e un `main` di prova.
  - **Passo 1 (completato)**: usa `_pd_torques(self._q_target, self._q, self._dq, KP, self._kd, EFFORT_LIMIT)` per restituire le 22 coppie che tengono il robot dritto in piedi (e azzera le coppie in caso di caduta o `emergency_stop`).
  - **Passo 2 (completato e verificato in Gazebo Sim 10)**: `_update_policy_target()` esegue [`k1_walk.onnx`](../src/booster_k1_control/models/k1_walk.onnx) con `onnxruntime` ogni `0.02 s` di tempo di simulazione (`50 Hz` su loop `500 Hz`) su finestra `10 x 69 = 690`, con rampa dolce *slew-rate* e *Heading Hold* su yaw IMU; insieme all'inerzia riflessa dei rotori in [`k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro), il robot cammina stabilmente in Gazebo senza cadere.
- **Librerie importate**: `math`, `numpy as np`, `numba`, `onnxruntime as ort`, `pathlib.Path`.

### 2) [`sim_rob.py`](../sim_rob.py) — Il nodo ROS 2 di basso livello (`SIM_ROB` — ✅ Passi 1 e 2 + bugfix completati)

- **Cosa è stato implementato**: via `Simulator` e `paho.mqtt`, al loro posto la classe `SimRobNode(Node)` con `self._agent = RobotAgent(use_rl=use_rl, kd_scale=0.0)`, testata in [`tests/test_sim_rob.py`](../tests/test_sim_rob.py).
- **Metodi implementati**:
  - Sottoscrive `/joint_states` (`_on_joint_states`, QoS `depth=1`), `/imu/data` (`_on_imu`, `depth=1`), `"odom"` $\to$ `/robot/odom` (`_on_odom`) e `"actuation_middle"` $\to$ `/robot/actuation_middle` (`_on_actuation_middle`).
  - In `_on_joint_states` (500 Hz) riordina all'occorrenza i 22 giunti, applica un eventuale `init_cmd` da CLI dopo 1 s di assestamento allo spawn, chiama `self._agent.update_joints(...)` + `self._agent.step()` e pubblica le 22 coppie su `/joint_effort_controller/commands` (`depth=1`).
  - Con un timer a 100 Hz (`_publish_sensors`) impacchetta giunti, IMU, odometria, `is_fallen()` e `loop_rate_hz` in `RobotSensors` su `"sensors"` $\to$ `/robot/sensors`, mentre `send_zero_torques()` azzera i motori su `Ctrl+C`.
  - Supporta avvio da CLI con `--no-rl` (solo postura eretta PD), `--vx`, `--vy`, `--wz`, `--head-yaw`, `--head-pitch`, `--namespace`.
- **Librerie importate**:

  ```python
  import rclpy
  from rclpy.node import Node
  from sensor_msgs.msg import Imu, JointState
  from nav_msgs.msg import Odometry
  from std_msgs.msg import Float64MultiArray
  from booster_k1_interfaces.msg import ActuationMiddle, RobotSensors
  from robot_agent import CANONICAL_JOINTS, DEFAULT_JOINT_POS, RobotAgent
  ```

### 3) [`perceptor.py`](../perceptor.py) — Il filtro intermedio (`Middle layer` — ✅ Passo 3 completato)

- **Cosa è stato implementato su ROS 2**:
  - Classe `Perceptor(Node)` (in [`perceptor.py`](../perceptor.py), testata in [`tests/test_perceptor.py`](../tests/test_perceptor.py)) con separazione `percept()` $\to$ `actuation()` dentro `step()` a 30 Hz.
  - Converte i quaternioni IMU in Eulero (`_quaternione_a_eulero` con guardie `NaN`/zero), legge `/rgbd_camera/depth_image` (`32FC1` in metri o `16UC1` in mm $\to$ metri) ed esegue una deproiezione 3D completa nel frame `trunk` (`_calcolo_distanze_settori`) escludendo il pavimento (`0.10 <= z_world <= 1.30 m`) e garantendo la protezione spalle (`±0.22 m`).
  - Filtra `(vx, vy, wz, head_yaw, head_pitch)` con la media mobile esponenziale corretta (`alpha * val + (1 - alpha) * prev`), poi applica il freno anticollisione immediato (`_calcolo_scala_ostacolo`, protezione `vy` e `head_yaw`), il blocco in caso di depth scaduta (`1.0 s`) e il watchdog `/robot/commands` (`0.5 s`), con `use_sim_time`, flag CLI (`--vx/--vy/--wz/--head-*`) e `send_stop()` su `SIGINT`.
- **Librerie importate**:

  ```python
  import rclpy
  from rclpy.node import Node
  from rclpy.parameter import Parameter
  import numpy as np
  from cv_bridge import CvBridge
  from scipy.spatial.transform import Rotation
  from sensor_msgs.msg import Image
  from booster_k1_interfaces.msg import ActuationMiddle, BrainCommand, Percepts, RobotSensors
  ```

### 4) [`brain.py`](../brain.py) + [`risolutore_labirinto.py`](../risolutore_labirinto.py) — La logica decisionale (`Controller` — ✅ Passo 4 completato)

- **Architettura modulare (separazione nodo ROS 2 vs algoritmo)**:
  - [`brain.py`](../brain.py) implementa `Brain(Node)` (`brain_node`, `namespace="robot"`, timer `20 Hz`, `use_sim_time=True` da CLI con `--wall-time`, shutdown pulito `SIGINT`/`SIGTERM`), eseguendo il ciclo **`sense() -> plan() -> act()`**.
  - [`risolutore_labirinto.py`](../risolutore_labirinto.py) isola la classe pura Python `RisolutoreLabirinto` (zero import ROS 2, riutilizzabile in futuri Behavior Tree `py_trees`): compatibile sia in modalità classica reattiva (fallback), sia in modalità autonoma completa con scansione attiva della testa (`±0.92 rad` su `gaze_distance`), svolte cardinali 90°/180°, memoria bidirezionale di Trémaux, lookahead 2D su vicoli ciechi (`front_dead_end`, Taglio 1) e curve a L evidenti (Taglio 2), più inseguimento visivo della sfera rossa (`track_target` / `arrived`).
- **Scambio topic ROS 2**:
  - Sottoscrive `"percepts"` (`/robot/percepts`, `Percepts.msg`) in `_on_percepts()` / `sense()`.
  - Pubblica `"commands"` (`/robot/commands`, `BrainCommand.msg` con `cmd_vx`, `cmd_vy`, `cmd_wz`, `head_yaw`, `head_pitch`, `active_behavior`, `emergency_stop`) in `act()`.
- **Librerie importate in `brain.py`**:

  ```python
  import argparse
  import signal

  import rclpy
  from rclpy.node import Node
  from rclpy.parameter import Parameter

  from booster_k1_interfaces.msg import BrainCommand, Percepts
  from risolutore_labirinto import STATO_ERRORE, RisolutoreLabirinto
  ```

---

## 5. Piano di sviluppo passo-passo

Per procedere in modo graduale e verificare ogni pezzo su Gazebo prima di passare al successivo:

1. ✅ **Passo 1 (Stare in piedi — Completato)**: implementati [`robot_agent.py`](../robot_agent.py) (`RobotAgent` PD @ 500 Hz) e [`sim_rob.py`](../sim_rob.py) (`SimRobNode` ROS 2), verificati con `pytest -v` e pronti per l'avvio con Gazebo (`python sim_rob.py --no-rl`).
2. ✅ **Passo 2 (Camminare — Completato e verificato su Gazebo)**: implementata in [`robot_agent.py`](../robot_agent.py) l'inferenza di [`k1_walk.onnx`](../src/booster_k1_control/models/k1_walk.onnx) dentro `_update_policy_target()` con rampa velocità, *Heading Hold*, scheduling a 50 Hz su `sim_time`, smorzamento implicito e inerzia riflessa dei rotori in [`k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro); verificata in Gazebo headless (`vx=0.0`, `--vx 0.4`, `--vx 0.3 --wz 0.5`) e coperta da `pytest -v`.
3. ✅ **Passo 3 (`perceptor.py` — Completato e verificato su Gazebo)**: implementato [`perceptor.py`](../perceptor.py) con deproiezione 3D della depth camera, `gaze_distance`, `front_dead_end`, target rosso HSV, frenata anticollisione immediata, watchdog e CLI standalone (`python sim_rob.py` + `python perceptor.py --vx 0.4` + `ros2 launch booster_k1_sim bringup.launch.py`).
4. ✅ **Passo 4 (`brain.py` + `risolutore_labirinto.py` — Completato e verificato su Gazebo)**: convertito [`brain.py`](../brain.py) (`sense -> plan -> act` @ 20 Hz) a ROS 2 con risolutore Trémaux + scansione testa + lookahead 2D nel labirinto 9×9 [`k1_labyrinth.sdf`](../src/booster_k1_sim/worlds/k1_labyrinth.sdf) e viewer duale PyQt6 [`k1_camera_viewer.py`](../src/booster_k1_sim/scripts/k1_camera_viewer.py).
