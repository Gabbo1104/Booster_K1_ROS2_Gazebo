# LEGGERE — Guida Completa per Collaborare sul Progetto Booster K1

Benvenuto nel repository del progetto **Booster K1 (22 DoF)** su **ROS 2 Lyrical** e **Gazebo Sim 10** in **Python 3.14 ad alte prestazioni**.
Qui trovi **tutto quello che è già stato fatto finora** e **tutto quello che devi sapere** per configurare il tuo PC ed iniziare a lavorare sullo stesso repository senza intoppi.

> Documenti collegati:
>
> - [`PLAN.md`](./PLAN.md) — Piano tecnico completo dell'architettura, dei 4 pacchetti ROS 2 e delle scelte di design.
> - [`PROGRES.md`](./PROGRES.md) — Stato di avanzamento aggiornato di tutte le fasi del progetto.
> - [`architecture.md`](./architecture.md) — Schema architetturale originale a 3 livelli (`Controller` $\leftrightarrow$ `Middle layer` $\leftrightarrow$ `SIM_ROB`).
> - [`GUIDA_ARCHITETTURA_E_NODI.md`](./GUIDA_ARCHITETTURA_E_NODI.md) — Guida pratica a topic ROS 2, ruolo dei 4 file Python e piano incrementale.
> - [`MAPPA_METODI_E_TOPIC.md`](./MAPPA_METODI_E_TOPIC.md) — Mappa viva con grafici Mermaid di metodi, chiamate Python e topic ROS 2.
> - [`ROS_GRAPH.md`](./ROS_GRAPH.md) — ROS 2 Computation Graph completo (nodi, topic, bridge `ros_gz`, controller `ros2_control`, QoS e albero `TF2`).
> - [`RISOLUZIONE_BUG.md`](./RISOLUZIONE_BUG.md) — Riepilogo dei 13 bug risolti nelle Fasi 0–3.
> - [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md) — Riepilogo Prima/Dopo dei 9 bug risolti su `perceptor.py`, `sim_rob.py` e `robot_agent.py`.

---

## 1. Cos'è questo progetto

L'obiettivo è programmare il robot umanoide bipede **Booster K1 (22 DoF)** dentro **Gazebo Sim 10** usando **ROS 2 Lyrical** e **Python 3.14**, scegliendo librerie con backend C++/Rust/LLVM per mantenere alte prestazioni e un Real-Time Factor elevato anche su CPU laptop e GPU integrata (senza GPU NVIDIA dedicata).

L'architettura software segue i 3 livelli definiti in [`architecture.md`](./architecture.md):

1. **`Controller`** (`UserInterface` Web FastAPI/WebSocket + `Brain` con Behavior Tree `py_trees`)
2. **`Middle layer`** (`Perceptor` con percezione RGB-D 3D + stima stato / profilazione moto)
3. **`SIM_ROB`** (`RobotBody` a 500 Hz con controllo ibrido selezionabile — policy RL ufficiale in ONNX Runtime o cinematica/controllo analitico + loop PD Numba — collegato a **Gazebo Sim 10**)

---

## 2. Fondamenta dello Stack e Asset (Fasi 0 e 1)

Lo stato aggiornato di tutte le fasi è tracciato in [`PROGRES.md`](./PROGRES.md). Qui di seguito trovi i dettagli dell'ambiente di base e degli asset scaricati nelle fasi iniziali:

### A. Stack Python 3.14 ad alte prestazioni (`requirements.txt` & `pyproject.toml`)

Tutte le librerie core sono state scelte e verificate insieme a **ROS 2 Lyrical** (`rclpy`, `cv_bridge`, `cv2 4.10.0`):

- **Gestione pacchetti & venv**: `uv`
- **Inferenza RL locomozione**: `onnxruntime==1.32.0` (`CPUExecutionProvider`) + `onnx==1.23.2`
- **Cinematica e dinamica robot**: `pin==4.1.0` (**Pinocchio 4.1.0**)
- **Loop PD 500 Hz & calcolo numerico**: `numba==0.68.1`, `numpy==2.5.5`, `scipy==1.18.1`
- **Decision making**: `py-trees==2.6.0`
- **Dashboard Web & WebSocket**: `fastapi==0.165.0`, `uvicorn==0.55.0`, `uvloop==0.23.0`, `websockets==17.4`
- **Test & formattazione/linting**: `pytest==9.2.0`, `httpx==0.29.0`, `ruff` (configurato in [`pyproject.toml`](../pyproject.toml))

### B. Modello Ufficiale Booster K1 (22 DoF) scaricato

Da `BoosterRobotics/booster_assets` sono già presenti nel repository:

- `src/booster_k1_description/urdf/K1_22dof.urdf` e `K1_locomotion.urdf`
- `src/booster_k1_description/mjcf/K1_22dof.xml` e `K1_22dof_parallel.xml`
- Tutte le **52 mesh `.STL`** in `src/booster_k1_description/meshes/` (tutte le 24 mesh referenziate da `K1_22dof.urdf` sono verificate presenti)
- Licenza ufficiale: `src/booster_k1_description/LICENSE_booster_assets`

### C. Policy di camminata ufficiale esportata e validata in ONNX

Da `BoosterRobotics/booster_deploy` è stata scaricata la policy ufficiale `k1_walk.pt` e convertita in **ONNX** tramite [`scripts/export_k1_onnx.py`](../scripts/export_k1_onnx.py) (così a runtime non serve installare PyTorch in `.venv`):

- `src/booster_k1_control/models/k1_walk.pt` (originale TorchScript, 2.1 MB)
- `src/booster_k1_control/models/k1_walk.onnx` (modello esportato, 2.0 MB, `obs: [1, 690] -> actions: [1, 20]`)
- `src/booster_k1_control/models/LICENSE_booster_deploy`

### D. Benchmark e verifiche già eseguite

- Equivalenza numerica `k1_walk.pt` vs `k1_walk.onnx` su 16 input casuali: **`max_abs_diff = 2.623e-06`**
- Latenza media inferenza **ONNX Runtime CPU**: **`0.121 ms`**
- **Pinocchio 4.1.0** su `K1_22dof.urdf` (`nq=29, nv=28`, 22 DoF attuati — `FK + CoM + Jacobiani`): **`22.69 µs`**
- Loop PD 22-DoF compilato con **Numba `@njit`**: **`1.85 µs`**

### E. Strumenti di collaborazione già configurati nel repo

- [`.gitignore`](../.gitignore): esclude `.venv/`, `build/`, `install/`, `log/`, `__pycache__/`, `.pytest_cache/`, bag ROS 2 e file temporanei.
- [`scripts/bootstrap.sh`](../scripts/bootstrap.sh): script automatico per ricreare `.venv` con `uv` e verificare tutto in un comando.
- [`.vscode/settings.json`](../.vscode/settings.json) e [`.vscode/extensions.json`](../.vscode/extensions.json): configurazione condivisa VS Code (interprete `.venv`, path ROS 2 Lyrical per l'autocomplete, formattazione automatica).
- [`.github/workflows/ci.yml`](../.github/workflows/ci.yml) e [`.github/PULL_REQUEST_TEMPLATE.md`](../.github/PULL_REQUEST_TEMPLATE.md): controlli automatici su ogni push/PR (`ruff`, validazione URDF/XML e verifica modello ONNX).
- [`Dockerfile`](../Dockerfile), [`docker-compose.yml`](../docker-compose.yml), [`scripts/docker_run.sh`](../scripts/docker_run.sh) e [`.devcontainer/devcontainer.json`](../.devcontainer/devcontainer.json): ambiente Docker multi-OS (Linux Intel/AMD, NVIDIA, Windows WSL2) e VS Code Dev Container per collaboratori e valutazione docente.

---

## 3. Tutto quello che devi sapere per lavorare sul progetto

### 1. Prerequisiti di sistema sul tuo PC

- **OS**: Ubuntu 26.04 LTS
- **ROS 2 Lyrical** (`/opt/ros/lyrical`) con i pacchetti Gazebo e controllo già installati (`ros-lyrical-desktop`, `ros-lyrical-ros-gz`, `ros-lyrical-gz-ros2-control`, `ros-lyrical-ros2-controllers`, `ros-lyrical-xacro`, `ros-lyrical-robot-state-publisher`).
- **Python 3.14** (`/usr/bin/python3.14`).
- **`uv`** (gestore ambienti/pacchetti veloce in Rust). Se non lo hai ancora:

  ```bash
  curl -LsSf https://astral.sh/uv/install.sh | sh
  ```

### 2. Setup iniziale dopo `git clone` (1 solo comando)

Poiché `.venv/`, `build/`, `install/` e `log/` **non** vengono caricati su Git, dopo aver clonato il repository lancia:

```bash
git clone https://github.com/Gabbo1104/Booster_K1_ROS2_Gazebo.git
cd Booster_K1_ROS2_Gazebo
./scripts/bootstrap.sh
```

> [!IMPORTANT]
> **Regola fondamentale su `.venv` (Python 3.14 + `--system-site-packages`)**:
>
> I binding C++ di ROS 2 Lyrical (`rclpy`, `cv_bridge`, `cv2`) sono compilati per `/usr/bin/python3.14` di sistema.
> **Non creare mai `.venv` con una versione diversa da Python 3.14 né senza `--system-site-packages`**, altrimenti `import rclpy` o `import cv_bridge` falliranno. Usa sempre `./scripts/bootstrap.sh`.

### 2b. Opzione Alternativa (Consigliata se NON hai Ubuntu 26.04): Docker & VS Code Dev Container

Se sul tuo PC hai un altro OS (es. Ubuntu 22.04/24.04, un'altra distribuzione Linux, Windows 10/11 con WSL2 o macOS), **non devi installare ROS 2 Lyrical né Python 3.14 in nativo**: usa l'ambiente Docker già configurato nel repository.

- **Prerequisiti**:
  - **Linux**: installa Docker Engine + Compose v2 con i comandi ufficiali:

    ```bash
    curl -fsSL https://get.docker.com | sh
    sudo usermod -aG docker $USER
    # Poi effettua logout/login (o riavvia il PC)
    ```

    *(Se hai una GPU NVIDIA dedicata, installa anche `nvidia-container-toolkit` per la GUI 3D accelerata.)*
  - **Windows 10/11**: installa **Docker Desktop** con backend **WSL2**, abilita l'integrazione con la distro **Ubuntu WSL2** nelle impostazioni e lancia i comandi `./scripts/docker_run.sh ...` direttamente dal terminale Ubuntu WSL2.
  - **macOS**: installa Docker Desktop (supporta sviluppo, test ROS 2 e simulazione `HEADLESS=true` via software rendering; la GUI Gazebo non ha GPU passthrough OpenGL su Docker Desktop macOS).

- **Workflow quotidiano con Docker**:
  1. **Build iniziale** (una sola volta, oppure quando cambia `requirements.txt` o `Dockerfile`):

     ```bash
     ./scripts/docker_run.sh build
     ```

  2. **Scrivere codice Python** (`brain.py`, `perceptor.py`, `sim_rob.py`, `robot_agent.py`): apri il repository in VS Code e clicca **Reopen in Container** (usa [`.devcontainer/devcontainer.json`](../.devcontainer/devcontainer.json) con `/opt/booster_venv/bin/python` senza toccare [`.vscode/settings.json`](../.vscode/settings.json)), oppure entra via terminale con `./scripts/docker_run.sh dev`. Le modifiche ai file `.py` sono **immediate** (nessun rebuild necessario).
  3. **Quando rilanciare `colcon build` dentro Docker**: **solo** se modifichi messaggi `.msg`, file `.xacro`/`.urdf`/`.sdf`, config YAML o `CMakeLists.txt` sotto `src/`:

     ```bash
     ./scripts/docker_run.sh colcon
     ```

     I pacchetti compilati finiscono in volumi Docker isolati (`booster_colcon_*`) così da non sovrascrivere eventuali `build/`/`install/` nativi.
  4. **Provare la simulazione completa** (da terminale host o WSL2 per aprire la GUI accelerata):

     ```bash
     ./scripts/docker_run.sh demo
     # In un secondo terminale, per ispezionare topic ROS 2 / eseguire comandi:
     ./scripts/docker_run.sh shell
     ```

  5. **Controllare linting e tutti i 42 test (inclusi ROS 2 e viewer camera) prima di aprire una Pull Request**:

     ```bash
     ./scripts/docker_run.sh test
     ```

  6. **Pulizia/arresto container**:

     ```bash
     ./scripts/docker_run.sh down          # Ferma i container
     ./scripts/docker_run.sh down --clean  # Ferma e azzera anche i volumi colcon/cache
     ```

### 3. Comandi da eseguire in ogni nuovo terminale

Prima di compilare o eseguire codice ROS 2 / Python in **Bash**:

```bash
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Se invece usi la shell **`fish`**, usa i rispettivi script `.fish` (non quelli `.bash`):

```fish
source /opt/ros/lyrical/setup.fish
source .venv/bin/activate.fish
source install/setup.fish
set -gx ROS_AUTOMATIC_DISCOVERY_RANGE LOCALHOST
```

> [!WARNING]
> **Attenzione se lavoriamo nella stessa stanza / sulla stessa rete Wi-Fi**:
>
> Di default ROS 2 scopre automaticamente tutti i nodi sulla stessa rete locale: senza `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, i nodi lanciati sul tuo PC potrebbero connettersi al simulatore Gazebo dell'altro PC!
> Tieni sempre impostata `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (puoi anche aggiungerla al tuo `~/.bashrc` durante lo sviluppo locale).

### 4. VS Code e visualizzazione di `architecture.md`

- Il grafico dentro [`architecture.md`](./architecture.md) inizialmente non si vedeva nella Markdown Preview di VS Code (`Ctrl+Shift+V`) per due motivi:
  1. Il file usava la sintassi non standard `:::mermaid ... :::` e spazi extra dopo `-->`. **È già stato corretto nella Fase 2** (vedi Sezione 5.1).
  2. VS Code moderno (`1.104+` / `1.148+`) ha già il **supporto Mermaid integrato nativamente**: se hai installata la vecchia estensione **`bierner.markdown-mermaid`** (ora deprecata), **disinstallala** perché va in conflitto con il renderer nativo. Assicurati inoltre che la cartella del progetto sia marcata come *Trusted* (*Workspace Trust*).

### 5. Workflow Git per lavorare insieme senza conflitti

Usiamo **GitHub Flow** (semplice e pulito):

1. **`main` resta sempre pulito e funzionante** (non fare push diretti di codice non testato su `main`).
2. **Prima di iniziare una modifica**, aggiornati e crea un branch dedicato:

   ```bash
   git switch main
   git pull
   git switch -c feat/nome-breve-feature   # es: feat/interfaces-xacro, fix/pd-gains
   ```

3. **Prima di fare commit di file Python**, formatta e controlla con `ruff` (così evitiamo diff inutili dovuti a spazi o stili diversi):

   ```bash
   .venv/bin/ruff format .
   .venv/bin/ruff check .
   ```

4. **Fai push del branch e apri una Pull Request** su GitHub verso `main`; quando la CI è verde e l'altro ha dato un'occhiata, si fa Merge.
5. **Aggiorna [`PROGRES.md`](./PROGRES.md) e [`MAPPA_METODI_E_TOPIC.md`](./MAPPA_METODI_E_TOPIC.md)** quando una fase o un modulo chiave viene completato.

---

## 4. Cosa c'è ancora da fare (Prossime Fasi)

Tutte le fasi dettagliate sono in [`PLAN.md`](./PLAN.md) e tracciate in [`PROGRES.md`](./PROGRES.md):

- ~~**Fase 2**: Fix `architecture.md`, creazione messaggi `booster_k1_interfaces` e `booster_k1_description`~~ *(Completata — spiegata nei minimi dettagli nella Sezione 5 qui sotto)*.
- ~~**Fase 3**: Pacchetto `booster_k1_sim` (mondo `k1_arena.sdf`, bridge C++, FastDDS SHM, `bringup.launch.py`)~~ *(Completata — spiegata nei minimi dettagli nella Sezione 6 qui sotto)*.
- ~~**Fase 4**: Layer `SIM_ROB` ([`robot_agent.py`](../robot_agent.py) + [`sim_rob.py`](../sim_rob.py))~~ *(Completata — **Passo 1** postura eretta PD e **Passo 2** camminata RL `k1_walk.onnx` verificati in Gazebo Sim 10, spiegati nella Sezione 7)*.
- ~~**Fase 5**: `Middle layer` ([`perceptor.py`](../perceptor.py))~~ *(Completata — **Passo 3** percezione depth 3D, sicurezza anticollisione, watchdog e CLI verificati in Gazebo Sim 10, spiegati nella Sezione 8)*.
- ~~**Fase 6**: `Controller` (`brain.py` con logica `sense -> plan -> act` + `risolutore_labirinto.py`, mappa `k1_labyrinth.sdf` e viewer PyQt6)~~ *(Passo 4 completato e verificato in Gazebo Sim 10 — spiegato nella Sezione 9; eventuale Dashboard Web FastAPI/WebSocket `UserInterface` opzionale)*.
- **Fase 7**: Build completo `colcon`, test `pytest` e verifica end-to-end in Gazebo Sim 10.

---

## 5. Spiegazione Dettagliata della Fase 2 (Cosa è stato fatto e Perché)

Nella **Fase 2** abbiamo costruito tutte le fondamenta ROS 2 su cui poggeranno il simulatore (Fase 3) e i nodi di controllo/visione/intelligenza (Fasi 4–6). Ecco esattamente **cosa** è stato modificato o creato e **perché** è stato progettato in questo modo.

### 5.1 Fix di `architecture.md`

- **Cosa è stato fatto**:
  - Sostituiti i delimitatori `:::mermaid` / `:::` con il blocco fenced Markdown standard ```` ```mermaid ```` / ```` ``` ```` (e aggiunta la newline finale).
  - Corretto il refuso `"Middel layer"` $\to$ `"Middle layer"`.
  - Rimossi gli spazi superflui dopo `-->` negli archi `perceptor -->|"actuation_middle"| rob` e `perceptor -->|"percepts"| brain` (e gli spazi trailing sulle righe vuote).
  - Aggiornato il nodo simulatore da `cop[("CoppeliaSim")]` a `gz[("GazeboSim")]` (inclusi gli archi `actuation_low`, `sensors_raw` e `class gz simnode`).
- **Perché**:
  1. `:::mermaid` non fa parte dello standard GitHub Flavored Markdown e impediva al renderer integrato di VS Code `1.148+` (e a GitHub) di mostrare il diagramma.
  2. Il progetto gira su **Gazebo Sim 10 (DART)** e non su CoppeliaSim, quindi il diagramma architetturale ora riflette il sistema reale.

### 5.2 Pacchetto `src/booster_k1_interfaces` (I 5 Messaggi ROS 2 Custom)

- **Perché serve un pacchetto `ament_cmake` separato**:
  1. **Vincolo tecnico di ROS 2 (`rosidl`)**: in ROS 2 non è possibile generare interfacce `.msg` dentro un pacchetto Python (`ament_python`, come sarà `booster_k1_control`). I file `.msg` devono stare in un pacchetto `ament_cmake` dedicato con `rosidl_default_generators`, `rosidl_default_runtime` e `<member_of_group>rosidl_interface_packages</member_of_group>` nel [`package.xml`](../src/booster_k1_interfaces/package.xml). Durante `colcon build`, ROS 2 compila automaticamente sia le struct C++ sia i binding Python importabili (`from booster_k1_interfaces.msg import ...`).
  2. **Contratto unico fra i 3 livelli**: fissare i tipi di messaggio prima di scrivere i nodi garantisce che `Controller`, `Middle layer` e `SIM_ROB` usino esattamente gli stessi campi, nomi e unità di misura (metri, radianti, m/s, rad/s), permettendoci di sviluppare in parallelo su parti diverse senza conflitti.

- **Cosa contiene ciascuno dei 5 file `.msg` in `src/booster_k1_interfaces/msg/` (e perché)**:
  1. [`Goal.msg`](../src/booster_k1_interfaces/msg/Goal.msg) (`UserInterface -> Brain`, topic relativo `"goal"`, default `/robot/goal`):
     - Definisce le costanti stringa ufficiali per le modalità (`MODE_STAND`, `MODE_WALK_VEL`, `MODE_GOTO_POSE`, `MODE_TRACK_TARGET`, `MODE_WAVE`, `MODE_KINEMATIC_POSE`, `MODE_ESTOP`) e per i due controller intercambiabili a runtime (`BACKEND_RL_ONNX="rl_onnx"`, `BACKEND_PINOCCHIO_PD="pinocchio_pd"`), evitando errori di battitura con stringhe hardcoded nel codice Python.
     - Trasporta sia comandi di velocità planare `(vx, vy, wz)`, sia pose di navigazione 2D `(target_x, target_y, target_yaw)`, angoli testa `(head_yaw, head_pitch)`, offset altezza CoM (`com_height_offset`), target diretti dei 4 giunti braccia (`left_arm_q`, `right_arm_q`) o target cartesiano della mano destra nel frame del tronco (`right_hand_target_body`) per l'IK con Pinocchio.
  2. [`BrainCommand.msg`](../src/booster_k1_interfaces/msg/BrainCommand.msg) (`Brain -> Perceptor`, topic relativo `"commands"`, default `/robot/commands`):
     - Rappresenta l'**intento comportamentale grezzo** prodotto dal Behavior Tree (`py_trees` a 20 Hz): contiene `active_behavior`, `controller_backend`, `emergency_stop`, `enable_obstacle_slowdown`, `cmd_vx/cmd_vy/cmd_wz`, testa, `com_height_offset` e target braccia/IK.
     - *Perché è separato da `ActuationMiddle`*: il `Brain` decide *cosa fare* (es. "avanza a 0.5 m/s verso il target"), ma non dovrebbe inviare scalini bruschi direttamente ai motori né occuparsi dei filtri di sicurezza reattiva.
  3. [`Percepts.msg`](../src/booster_k1_interfaces/msg/Percepts.msg) (`Perceptor -> Brain`, topic relativo `"percepts"`, default `/robot/percepts`):
     - Riassume ciò che serve al `Brain` per decidere senza fargli elaborare immagini RGB-D o matrici cinematiche: posa planare stimata `(pose_x, pose_y, pose_yaw)`, assetto `(roll, pitch, yaw)`, altezza del Centro di Massa (`com_height`), flag anti-caduta `is_fallen`, stato del target visivo in coordinate corpo (`target_detected`, `target_pos_body`, `target_bearing_yaw`, `target_distance`), distanze minime dagli ostacoli nei 3 settori orizzontali (`obstacle_dist_left`, `obstacle_dist_center`, `obstacle_dist_right`), angolo testa attuale e profondità libera lungo lo sguardo (`head_yaw`, `gaze_distance`) e flag geometrico di vicolo cieco frontale (`front_dead_end`).
  4. [`ActuationMiddle.msg`](../src/booster_k1_interfaces/msg/ActuationMiddle.msg) (`Perceptor -> RobotBody`, topic relativo `"actuation_middle"`, default `/robot/actuation_middle`):
     - Contiene i comandi a 50 Hz **già profilati e messi in sicurezza** dal `Perceptor`: velocità `(vx, vy, wz)` filtrate con slew-rate limiting (rampe dolci di accelerazione, fondamentali per non far perdere l'equilibrio alla policy RL) e ridotte in presenza di ostacoli vicini, oltre a testa, `com_height_offset`, braccia/IK ed `emergency_stop`.
  5. [`RobotSensors.msg`](../src/booster_k1_interfaces/msg/RobotSensors.msg) (`RobotBody -> Perceptor`, topic relativo `"sensors"`, default `/robot/sensors`):
     - Aggrega lo stato a basso livello con array a dimensione fissa di 22 elementi (`NUM_JOINTS=22`): `joint_pos`, `joint_vel`, `joint_effort` già ordinati nell'**ordine canonico del Booster K1** (`2 testa + 4 braccio sx + 4 braccio dx + 6 gamba sx + 6 gamba dx`), oltre alle costanti `BACKEND_*`, i dati IMU del tronco (`orientation`, `angular_velocity`, `linear_acceleration`), `base_pose`, `base_twist`, `active_backend`, `is_fallen` e la frequenza misurata del loop (`loop_rate_hz`).
     - *Perché*: `RobotBody` riordina una sola volta i giunti che arrivano da Gazebo/ROS 2 secondo l'ordine canonico, così il `Middle layer` riceve vettori NumPy sempre coerenti senza dover serializzare 22 stringhe o rifare lookup per nome ad ogni step.

### 5.3 Pacchetto `src/booster_k1_description` (Modello Xacro per Gazebo Sim 10, `ros2_control` e Sensori)

- **Perché abbiamo affiancato [`k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro) invece di modificare `K1_22dof.urdf`**:
  - L'URDF originale [`K1_22dof.urdf`](../src/booster_k1_description/urdf/K1_22dof.urdf) è rimasto **intatto**: è il modello puro usato da **Pinocchio 4.1.0** per cinematica, CoM, Jacobiani e IK.
  - Per **Gazebo Sim 10** e **`robot_state_publisher`** abbiamo creato il pacchetto completo con [`package.xml`](../src/booster_k1_description/package.xml), [`CMakeLists.txt`](../src/booster_k1_description/CMakeLists.txt), [`config/ros2_controllers.yaml`](../src/booster_k1_description/config/ros2_controllers.yaml) e [`urdf/k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro).

- **Le 5 scelte tecniche chiave dentro `k1_22dof_gazebo.urdf.xacro` e `ros2_controllers.yaml`**:
  1. **Percorsi `package://` e materiali nominati**:
     - Tutti i `<visual>` usano `package://booster_k1_description/meshes/...` (in `K1_22dof.urdf` erano relativi `meshes/...`, che Gazebo e RViz2 non trovano dal topic `/robot_description`).
     - I materiali vuoti `<material name="">` sono stati sostituiti con due materiali globali nominati (`k1_silver` e `k1_logo_blue`), eliminando i warning del parser `urdfdom`.
  2. **Collisioni 100% a primitive geometriche (zero mesh nelle `<collision>`)**:
     - Tutte le 24 mesh `.STL` sono mantenute nei `<visual>` per l'estetica, ma **nessuna `<collision>` usa più mesh triangolari**.
     - In particolare, le suole dei piedi (`left_ankle_roll_link` e `right_ankle_roll_link`) usano un `<box size="0.18 0.07 0.036"/>` centrato in `xyz="0.026 0 -0.02"` (conversione esatta in full-extents del box ufficiale in [`K1_22dof.xml`](../src/booster_k1_description/mjcf/K1_22dof.xml), dove MuJoCo usa half-extents `0.09 0.035 0.018`), con attrito e rigidezza di contatto `<mu1>1.0</mu1>`, `<mu2>1.0</mu2>`, `<kp>1000000.0</kp>`, `<kd>100.0</kd>`. Testa e avambracci usano sfere/cilindri leggeri.
     - *Perché*: far collidere mesh `.STL` contro il pavimento a 500 Hz con DART su CPU laptop farebbe crollare il Real-Time Factor e introdurrebbe micro-rimbalzi ai piedi; con i box piatti il contatto piede-terreno è veloce, stabile e deterministico.
  3. **Smorzamento giunti (`<dynamics damping="..." friction="0.01"/>`) e inerzia riflessa dei rotori**:
     - Impostato lo smorzamento viscoso sui 22 giunti `revolute` con i valori fisici `KD` (`1.0` su testa e caviglie, `2.0` su braccia/anche/ginocchia) così il solver DART di Gazebo integra il termine derivativo **implicitamente in C++ a ritardo zero**.
     - Poiché SDFormat/DART non supporta il tag `<armature>` di MuJoCo, ai 12 link distali (testa, gomiti, ginocchia, caviglie/piedi) è stata aggiunta in `<inertial>` l'inerzia riflessa equivalente dei motoriduttori (tensori 3D che soddisfano la disuguaglianza triangolare `I1 + I2 > I3` mantenendo invariati massa totale `19.666 kg` e centri di massa), evitando picchi di velocità alle caviglie durante i contatti e stabilizzando la camminata Sim2Sim.
  4. **`gz_ros2_control` in modalità `effort` a 500 Hz + posa iniziale `default_joint_pos`**:
     - [`config/ros2_controllers.yaml`](../src/booster_k1_description/config/ros2_controllers.yaml) imposta `controller_manager` a `update_rate: 500` con `joint_state_broadcaster` e `joint_effort_controller` (`forward_command_controller/ForwardCommandController` con `interface_name: effort`) sui 22 giunti nell'ordine canonico di `BoosterRobotics/booster_deploy`.
     - *Perché `effort` e non `position`*: sia la policy RL ufficiale `k1_walk.onnx` sia il controller Pinocchio calcolano le coppie ai motori tramite legge PD $\boldsymbol{\tau} = \text{clip}(\mathbf{K}_p(\mathbf{q}_d - \mathbf{q}) - \mathbf{K}_d\dot{\mathbf{q}}, \pm\boldsymbol{\tau}_{\max})$ a 500 Hz, replicando fedelmente la fisica degli attuatori reali.
     - *Perché `initial_value` su ogni `<state_interface name="position">`*: impostiamo i 22 giunti alla posa di camminata ufficiale di `K1WalkControllerCfg` (`shoulder_roll = ∓1.25`, `shoulder_pitch = 0.2`, `elbow_yaw = ∓0.5`, `hip_pitch = -0.15`, `knee_pitch = +0.30`, `ankle_pitch = -0.15`). In questo modo il robot nasce in Gazebo già con braccia lungo i fianchi, ginocchia leggermente flesse e suole parallele al terreno (`-0.15 + 0.30 - 0.15 = 0`), con il fondo del piede a `z = -0.547 m` dal `trunk` — perfetto per lo spawn a `z = 0.555 m` senza sprofondare né cadere in T-pose.
  5. **Sensori integrati nel modello (`trunk_imu` a 500 Hz + `rgbd_camera` 320×240 @ 30 Hz + `OdometryPublisher` 3D)**:
     - **`trunk_imu`** (`type="imu"`, topic `imu/data`, `update_rate=500`, `<frame_id>trunk</frame_id>`) sul `trunk` (dichiarata anche dentro `<ros2_control>`): fornisce quaternione, velocità angolare e accelerazione lineare allo stesso ritmo del loop PD per stimare l'orientamento e la gravità proiettata richieste da `k1_walk.onnx`.
     - **`OdometryPublisher`** (`gz-sim-odometry-publisher-system` su `/robot/odom` @ 200 Hz, `odom -> trunk`, `dimensions=3`): pubblica posa e twist 3D ground-truth del tronco.
     - **`rgbd_camera`** (`type="rgbd_camera"`, topic `rgbd_camera`, `update_rate=30`, `320×240`, `FOV = 1.8326 rad ≈ 105°`, range `0.1–10.0 m`) su `aahead_pitch_link` con posa `0.053617 -0.0115 0.10231 0 0.264592 0`:
       - *Perché questa posa*: nel `K1_22dof.urdf`, `head_realsense_rgb_link` usa la convenzione ottica ROS (`+Z` in avanti, inclinata di `~15.16°` verso il basso rispetto all'orizzonte), mentre Gazebo Sim 10 orienta i sensori camera lungo `+X` in avanti e `+Z` in alto. Impostando `pitch = 0.264592 rad` (`1.835388 - π/2`), il raggio di vista `+X` in Gazebo punta esattamente nella stessa direzione del raggio ottico della RealSense reale.
       - *Perché `320×240 @ 30 Hz`*: è leggera per la GPU integrata Intel UHD 620 e più che sufficiente per rilevare target colorati e mappa di profondità degli ostacoli in OpenCV.

### 5.4 Come compilare e verificare la Fase 2 sul tuo PC dopo `git pull`

1. Aggiorna e compila entrambi i pacchetti (anche semplicemente rilanciando `./scripts/bootstrap.sh`, oppure manualmente):

   ```bash
   source /opt/ros/lyrical/setup.bash
   source .venv/bin/activate
   colcon build --symlink-install --packages-select booster_k1_interfaces booster_k1_description
   source install/setup.bash
   export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
   ```

2. Controlla che i 5 messaggi custom siano visibili e importabili in Python 3.14:

   ```bash
   ros2 interface list | grep booster_k1_interfaces
   python -c "from booster_k1_interfaces.msg import Goal, BrainCommand, Percepts, ActuationMiddle, RobotSensors; print('OK', RobotSensors.NUM_JOINTS)"
   ```

3. Controlla che lo Xacro si espanda in un URDF e in un SDF Gazebo validi:

   ```bash
   xacro src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro | check_urdf /dev/stdin
   xacro src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro > /tmp/k1_test.urdf && gz sdf -p /tmp/k1_test.urdf > /dev/null && echo "SDF OK"
   ```

---

## 6. Spiegazione Dettagliata della Fase 3 (`booster_k1_sim`: Mondo, Bridge, FastDDS SHM & Bringup)

Nella **Fase 3** abbiamo collegato il modello Xacro della Fase 2 a **Gazebo Sim 10** e ai bridge C++ di ROS 2 Lyrical, creando il pacchetto [`src/booster_k1_sim`](../src/booster_k1_sim):

### 6.1 Struttura del pacchetto `src/booster_k1_sim`

1. [`worlds/k1_arena.sdf`](../src/booster_k1_sim/worlds/k1_arena.sdf):
   - **Fisica DART a 500 Hz** (`<max_step_size>0.002</max_step_size>`, `real_time_update_rate=500`) abbinata al `controller_manager` a 500 Hz.
   - **Ottimizzazione per Intel UHD 620**: ombre disattivate (`<shadows>false</shadows>`, `<cast_shadows>false</cast_shadows>`) e sole primitive geometriche.
   - **6 System Plugin di Gazebo Sim 10**: `Physics`, `UserCommands`, `SceneBroadcaster`, `Imu` (per `/imu/data`), `Sensors` con `ogre2` (per `rgbd_camera`) e `Contact`.
   - **Scena di test**: `ground_plane` 30×30 m (`mu=mu2=1.0`, `kp=1e6`, `kd=100`), sfera target rossa `red_target_ball` (`pose="2.0 0.35 0.45"`, `r=0.15 m`) per la segmentazione HSV, tre ostacoli di colori freddi (`obstacle_pillar_left`, `obstacle_box_right`, `obstacle_box_center_far`) e quattro cordoli perimetrali a `±6.0 m`. Per il test di navigazione autonoma è inoltre disponibile il labirinto braided 9×9 [`worlds/k1_labyrinth.sdf`](../src/booster_k1_sim/worlds/k1_labyrinth.sdf).
2. [`config/ros_gz_bridge.yaml`](../src/booster_k1_sim/config/ros_gz_bridge.yaml) & `ros_gz_image`:
   - `parameter_bridge` gestisce `/clock`, `/imu/data`, `/rgbd_camera/camera_info` e `/robot/odom` (`nav_msgs/msg/Odometry` dal plugin `OdometryPublisher`).
   - I due flussi pesanti `/rgbd_camera/image` e `/rgbd_camera/depth_image` vengono gestiti separatamente dal nodo C++ `ros_gz_image/image_bridge`, evitando duplicazioni e riducendo l'overhead di trasporto.
3. [`config/fastdds_shm.xml`](../src/booster_k1_sim/config/fastdds_shm.xml):
   - Profilo XML per **FastDDS 3.6** che attiva il trasporto **Shared Memory (`SHM`, 16 MB)** più fallback `UDPv4` su `127.0.0.1`, caricato via `FASTDDS_DEFAULT_PROFILES_FILE`.
4. [`launch/bringup.launch.py`](../src/booster_k1_sim/launch/bringup.launch.py) e [`scripts/k1_camera_viewer.py`](../src/booster_k1_sim/scripts/k1_camera_viewer.py):
   - Argomenti supportati: `headless:=true|false`, `camera_view:=true|false` (apre 2 finestre PyQt6 separate per stream RGB e Depth `COLORMAP_TURBO`), `controller:=rl_onnx|pinocchio_pd`, `web_port:=8080`, `use_sim_time:=true|false`, `use_fastdds_shm:=true|false`, `spawn_x`, `spawn_y`, `spawn_yaw`, `spawn_z:=0.555`, `world:=...` (supporta alias `arena`, `k1_labyrinth`, `labirinto`, `labyrinth`, `maze` o path SDF).
   - Imposta `GZ_SIM_RESOURCE_PATH`, `GZ_SIM_SYSTEM_PLUGIN_PATH`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, espande lo Xacro (passando anche `cm_params_files_yaml` generato da [`cm_params_files.yaml.in`](../src/booster_k1_description/cm_params_files.yaml.in)), avvia Gazebo + `robot_state_publisher` + bridge + `ros_gz_sim/create`, e carica `joint_state_broadcaster` e `joint_effort_controller` con `--param-file` verso [`ros2_controllers.yaml`](../src/booster_k1_description/config/ros2_controllers.yaml).

### 6.2 Come compilare e avviare il simulatore (Fase 3)

```bash
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
colcon build --symlink-install
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Avvio con GUI Gazebo
ros2 launch booster_k1_sim bringup.launch.py

# Oppure avvio headless (senza finestra GUI)
ros2 launch booster_k1_sim bringup.launch.py headless:=true
```

---

## 7. Spiegazione Dettagliata della Fase 4 — Passi 1 e 2 (`wiki/`, `robot_agent.py` & `sim_rob.py`)

Per procedere in modo graduale e leggibile, tutta la documentazione di progetto è stata organizzata dentro `wiki/` (vedi [`GUIDA_ARCHITETTURA_E_NODI.md`](./GUIDA_ARCHITETTURA_E_NODI.md) e [`MAPPA_METODI_E_TOPIC.md`](./MAPPA_METODI_E_TOPIC.md)): è stato completato il **Passo 1** (tenere il Booster K1 in piedi in equilibrio a 500 Hz su Gazebo) ed è stata implementata l'architettura del **Passo 2** (camminata RL con `k1_walk.onnx` a 50 Hz):

### 7.1 Separazione calcolo puro (`robot_agent.py`) vs nodo ROS 2 (`sim_rob.py`)

1. [`robot_agent.py`](../robot_agent.py) (**puro Python, senza import ROS 2, commentato nel dettaglio**):
   - Contiene l'ordine canonico `CANONICAL_JOINTS` (22 giunti), `POLICY_JOINTS` (20 giunti), `DEFAULT_JOINT_POS`, i guadagni `KP`, `KD`, `EFFORT_LIMIT`, i parametri `K1LocomotionPolicyCfg` / `VelocityCommandCfg` e le funzioni compilate `@numba.njit` (`_pd_torques`, `_projected_gravity_from_xyzw`).
   - La classe `RobotAgent` espone `reset()`, `update_joints()`, `update_imu()` (con calcolo di `_proj_gravity` e `_yaw`), `set_command()`, `is_fallen()`, `step(sim_time=None)`, il parametro `kd_scale` e l'inferenza RL `_update_policy_target()` a 50 Hz in tempo di simulazione (`10 x 69 = 690` osservazioni, offset gomito destro `-0.2`, filtro `0.8`, rampa *slew-rate* e *Heading Hold* su yaw IMU). In caso di caduta (`cos_tilt_threshold=0.5`), `emergency_stop` o assenza di giunti, `step()` restituisce 22 coppie nulle.
2. [`sim_rob.py`](../sim_rob.py) (**nodo ROS 2 `SimRobNode`**, `namespace="robot"`):
   - Sottoscrive `/joint_states` (`_on_joint_states` @ 500 Hz, QoS `depth=1`, con riordino automatico opzionale dei giunti se i nomi differiscono da `CANONICAL_JOINTS`), `/imu/data` (`_on_imu`, `depth=1`), `"odom"` $\to$ `/robot/odom` (`_on_odom`) e `"actuation_middle"` $\to$ `/robot/actuation_middle` (`_on_actuation_middle`).
   - Istanzia `RobotAgent(use_rl=use_rl, kd_scale=0.0)` (`use_rl=True` di default), passa `sim_time` da `/joint_states` a `RobotAgent.step(sim_time=...)` e pubblica le 22 coppie su `/joint_effort_controller/commands` (`depth=1`), inoltra `RobotSensors` su `"sensors"` $\to$ `/robot/sensors` a 100 Hz (`_publish_sensors`) e azzera i motori in chiusura tramite `send_zero_torques()`. Supporta opzioni CLI (`--no-rl`, `--vx`, `--vy`, `--wz`, `--head-yaw`, `--head-pitch`, `--namespace`).

### 7.2 Test aggiunti, taratura Sim2Sim DART e come lanciare controllore + Gazebo

- **Suite test**: [`tests/test_robot_agent.py`](../tests/test_robot_agent.py), [`tests/test_sim_rob.py`](../tests/test_sim_rob.py), [`tests/test_perceptor.py`](../tests/test_perceptor.py), [`tests/test_brain.py`](../tests/test_brain.py), [`tests/test_risolutore_labirinto.py`](../tests/test_risolutore_labirinto.py), [`tests/test_camera_viewer.py`](../tests/test_camera_viewer.py) e [`tests/test_codebase_integrity.py`](../tests/test_codebase_integrity.py): **`42 passed`** con ROS 2 attivo (`QT_QPA_PLATFORM=offscreen`) e **`27 passed, 5 skipped`** senza ROS 2 (modalità CI).

> [!NOTE]
> **Passo 2 completato e verificato in Gazebo Sim 10**:
>
> Aggiungendo l'inerzia riflessa dei rotori (`armature` equivalente 3D-valida) sui link distali in [`k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro) e schedulando la policy a `50 Hz` in `sim_time`, il robot resta fermo in equilibrio (`vx=0.0`, `z=0.551 m`), cammina dritto (`--vx 0.4`, `x=+1.055 m` in 5.5 s senza cadere) e gira su comando (`--vx 0.3 --wz 0.5`).

- **Prova su Gazebo** (avvia prima il **Terminale 1**, poi il **Terminale 2**, entrambi dopo aver eseguito `source /opt/ros/lyrical/setup.bash`, `source .venv/bin/activate`, `source install/setup.bash`, `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`):

  ```bash
  # Terminale 1: postura eretta stabile (Passo 1)
  python sim_rob.py --no-rl

  # Oppure camminata RL (Passo 2 — verificata in Gazebo Sim 10)
  python sim_rob.py --vx 0.4

  # Terminale 2: simulatore Gazebo Sim 10
  ros2 launch booster_k1_sim bringup.launch.py
  ```

---

## 8. Spiegazione Dettagliata della Fase 5 — Passo 3 (`perceptor.py` + Bugfix Controllo)

Nella **Fase 5** è stato implementato il livello intermedio [`perceptor.py`](../perceptor.py) ed è stato eseguito un audit completo sullo stack `perceptor.py` / `sim_rob.py` / `robot_agent.py` (documentato in [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md)):

- **Percezione depth 3D robusta (`_calcolo_distanze_settori`)**: deproietta l'intera depth map (`32FC1` in m o `16UC1` in mm $\to$ m) nel frame `trunk`, compensando inclinazione testa (`head_yaw`, `head_pitch`) e assetto IMU (`roll`, `pitch`, `com_height`) per filtrare il pavimento (`0.10 <= z_world <= 1.30 m`) senza perdere muretti bassi né generare falsi ostacoli quando si guarda in basso, e proteggendo il corridoio spalle (`±0.22 m`).
- **Sicurezza, timing e manipolazione**: filtro EMA seguito da freno immediato sotto `0.45 m`, frenata simmetrica su `vy` e `head_yaw`, blocco in caso di depth assente/scaduta (`1.0 s`), watchdog `0.5 s` su `/robot/commands` e `/robot/actuation_middle`, `use_sim_time`, shutdown pulito su `SIGINT`/`SIGTERM` e supporto completo a `controller_backend`, `com_height_offset`, braccia e CLIK mano destra.
- **Prova completa `SIM_ROB + Perceptor + Gazebo` (3 terminali)** (in ogni terminale caricare prima `source /opt/ros/lyrical/setup.bash`, `source install/setup.bash`, `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`):

  ```bash
  # Terminale 1: nodo SIM_ROB in ascolto di /robot/actuation_middle
  .venv/bin/python sim_rob.py

  # Terminale 2: Middle layer Perceptor con comando CLI diretto (senza brain.py)
  .venv/bin/python perceptor.py --vx 0.4

  # Terminale 3: simulatore Gazebo Sim 10
  ros2 launch booster_k1_sim bringup.launch.py
  ```

---

## 9. Spiegazione Dettagliata della Fase 6 — Passo 4 (`brain.py`, `risolutore_labirinto.py`, Viewer & Labirinto 9×9)

Nel **Passo 4** è stata completata la migrazione del livello decisionale [`brain.py`](../brain.py) da MQTT a ROS 2 (`20 Hz`, `use_sim_time`, CLI `--strategy`/`--vx`/`--wz`/`--seed`/`--wall-time`), isolando l'algoritmo di navigazione nel modulo puro Python [`risolutore_labirinto.py`](../risolutore_labirinto.py):

- **Scansione attiva testa & svolte cardinali**: usa `head_yaw` e `gaze_distance` (`_calcolo_profondita_sguardo` in `perceptor.py`) per verificare se un corridoio a 90° è realmente aperto (`head_yaw = ±0.92 rad`) ed esegue rotazioni precise di 90°/180° su `pose_yaw`.
- **Memoria topologica di Trémaux & visual homing RGB**: registra i passaggi bidirezionali sugli archi `(cella, direzione)` per evitare vicoli ciechi e loop, e passa a `track_target` / `arrived` quando `_rileva_target_rosso_hsv` aggancia la sfera rossa target.
- **Lookahead 2D su vicoli ciechi e curve a L**: `_rileva_vicolo_cieco_frontale` pubblica `front_dead_end` su `/robot/percepts` (disattivato se il target rosso è visibile) per potare preventivamente i rami chiusi dritti (**Taglio 1**, `_dead_end_streak >= 2`), mentre la preview laterale tra `1.02` e `1.85 m` consente svolte rapide nelle curve a L evidenti senza sostare per la scansione testa (**Taglio 2**).
- **Avvio rapido completo sul labirinto 9×9**:

  ```bash
  # Con Docker (un solo comando):
  ./scripts/docker_run.sh demo --labyrinth --full

  # Oppure in nativo (4 terminali con ambiente ROS 2 + .venv + install/setup.bash caricato):
  .venv/bin/python sim_rob.py
  .venv/bin/python perceptor.py
  .venv/bin/python brain.py
  ros2 launch booster_k1_sim bringup.launch.py world:=k1_labyrinth
  ```
