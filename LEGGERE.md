# LEGGERE — Guida Completa per Collaborare sul Progetto Booster K1

Benvenuto nel repository del progetto **Booster K1 (22 DoF)** su **ROS 2 Lyrical** e **Gazebo Sim 10** in **Python 3.14 ad alte prestazioni**.  
Qui trovi **tutto quello che è già stato fatto finora** e **tutto quello che devi sapere** per configurare il tuo PC ed iniziare a lavorare sullo stesso repository senza intoppi.

> Documenti collegati:
> - [`PLAN.md`](./PLAN.md) — Piano tecnico completo dell'architettura, dei 4 pacchetti ROS 2 e delle scelte di design.
> - [`PROGRES.md`](./PROGRES.md) — Stato di avanzamento aggiornato di tutte le fasi del progetto.
> - [`architecture.md`](./architecture.md) — Schema architetturale originale a 3 livelli (`Controller` $\leftrightarrow$ `Middle layer` $\leftrightarrow$ `SIM_ROB`).

---

## 1. Cos'è questo progetto

L'obiettivo è programmare il robot umanoide bipede **Booster K1 (22 DoF)** dentro **Gazebo Sim 10** usando **ROS 2 Lyrical** e **Python 3.14**, scegliendo librerie con backend C++/Rust/LLVM per mantenere alte prestazioni e un Real-Time Factor elevato anche su CPU laptop e GPU integrata (senza GPU NVIDIA dedicata).

L'architettura software segue i 3 livelli definiti in [`architecture.md`](./architecture.md):
1. **`Controller`** (`UserInterface` Web FastAPI/WebSocket + `Brain` con Behavior Tree `py_trees`)
2. **`Middle layer`** (`Perceptor` con visione RGB-D OpenCV + stima stato / profilazione moto)
3. **`SIM_ROB`** (`RobotBody` a 500 Hz con controllo ibrido selezionabile — policy RL ufficiale in ONNX Runtime o cinematica/controllo analitico Pinocchio + loop PD Numba — collegato a **Gazebo Sim 10**)

---

## 2. Tutto quello che è stato fatto finora (Fasi 0 e 1)

Al momento sono state completate le **Fasi 0 e 1** (setup ambiente, librerie, asset ufficiali del robot, policy di camminata ONNX e configurazione Git/GitHub):

### A. Stack Python 3.14 ad alte prestazioni (`requirements.txt` & `pyproject.toml`)
Tutte le librerie core sono state scelte e verificate insieme a **ROS 2 Lyrical** (`rclpy`, `cv_bridge`, `cv2 4.10.0`):
- **Gestione pacchetti & venv**: `uv`
- **Inferenza RL locomozione**: `onnxruntime==1.32.0` (`CPUExecutionProvider`) + `onnx==1.23.2`
- **Cinematica e dinamica robot**: `pin==4.1.0` (**Pinocchio 4.1.0**)
- **Loop PD 500 Hz & calcolo numerico**: `numba==0.68.1`, `numpy==2.5.5`, `scipy==1.18.1`
- **Decision making**: `py-trees==2.6.0`
- **Dashboard Web & WebSocket**: `fastapi==0.165.0`, `uvicorn==0.55.0`, `uvloop==0.23.0`, `websockets==17.4`
- **Test & formattazione/linting**: `pytest==9.2.0`, `httpx==0.29.0`, `ruff` (configurato in [`pyproject.toml`](./pyproject.toml))

### B. Modello Ufficiale Booster K1 (22 DoF) scaricato
Da `BoosterRobotics/booster_assets` sono già presenti nel repository:
- `src/booster_k1_description/urdf/K1_22dof.urdf` e `K1_locomotion.urdf`
- `src/booster_k1_description/mjcf/K1_22dof.xml` e `K1_22dof_parallel.xml`
- Tutte le **52 mesh `.STL`** in `src/booster_k1_description/meshes/` (tutte le 24 mesh referenziate da `K1_22dof.urdf` sono verificate presenti)
- Licenza ufficiale: `src/booster_k1_description/LICENSE_booster_assets`

### C. Policy di camminata ufficiale esportata e validata in ONNX
Da `BoosterRobotics/booster_deploy` è stata scaricata la policy ufficiale `k1_walk.pt` e convertita in **ONNX** tramite [`scripts/export_k1_onnx.py`](./scripts/export_k1_onnx.py) (così a runtime non serve installare PyTorch in `.venv`):
- `src/booster_k1_control/models/k1_walk.pt` (originale TorchScript, 2.1 MB)
- `src/booster_k1_control/models/k1_walk.onnx` (modello esportato, 2.0 MB, `obs: [1, 690] -> actions: [1, 20]`)
- `src/booster_k1_control/models/LICENSE_booster_deploy`

### D. Benchmark e verifiche già eseguite
- Equivalenza numerica `k1_walk.pt` vs `k1_walk.onnx` su 16 input casuali: **`max_abs_diff = 2.623e-06`**
- Latenza media inferenza **ONNX Runtime CPU**: **`0.121 ms`**
- **Pinocchio 4.1.0** su `K1_22dof.urdf` (`nq=29, nv=28`, 22 DoF attuati — `FK + CoM + Jacobiani`): **`22.69 µs`**
- Loop PD 22-DoF compilato con **Numba `@njit`**: **`1.85 µs`**

### E. Strumenti di collaborazione già configurati nel repo
- [`.gitignore`](./.gitignore): esclude `.venv/`, `build/`, `install/`, `log/`, `__pycache__/`, `.pytest_cache/`, bag ROS 2 e file temporanei.
- [`scripts/bootstrap.sh`](./scripts/bootstrap.sh): script automatico per ricreare `.venv` con `uv` e verificare tutto in un comando.
- [`.vscode/settings.json`](./.vscode/settings.json) e [`.vscode/extensions.json`](./.vscode/extensions.json): configurazione condivisa VS Code (interprete `.venv`, path ROS 2 Lyrical per l'autocomplete, formattazione automatica).
- [`.github/workflows/ci.yml`](./.github/workflows/ci.yml) e [`.github/PULL_REQUEST_TEMPLATE.md`](./.github/PULL_REQUEST_TEMPLATE.md): controlli automatici su ogni push/PR (`ruff`, validazione URDF/XML e verifica modello ONNX).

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
> I binding C++ di ROS 2 Lyrical (`rclpy`, `cv_bridge`, `cv2`) sono compilati per `/usr/bin/python3.14` di sistema.  
> **Non creare mai `.venv` con una versione diversa da Python 3.14 né senza `--system-site-packages`**, altrimenti `import rclpy` o `import cv_bridge` falliranno. Usa sempre `./scripts/bootstrap.sh`.

### 3. Comandi da eseguire in ogni nuovo terminale
Prima di compilare o eseguire codice ROS 2 / Python:
```bash
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
# Dalla Fase 2 in poi (quando avremo compilato i pacchetti con colcon build):
# source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

> [!WARNING]
> **Attenzione se lavoriamo nella stessa stanza / sulla stessa rete Wi-Fi**:  
> Di default ROS 2 scopre automaticamente tutti i nodi sulla stessa rete locale: senza `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, i nodi lanciati sul tuo PC potrebbero connettersi al simulatore Gazebo dell'altro PC!  
> Tieni sempre impostata `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (puoi anche aggiungerla al tuo `~/.bashrc` durante lo sviluppo locale).

### 4. VS Code e visualizzazione di `architecture.md`
- Il grafico dentro [`architecture.md`](./architecture.md) non si vedeva nella Markdown Preview di VS Code (`Ctrl+Shift+V`) per due motivi:
  1. Il file usa ancora la sintassi `:::mermaid ... :::` invece di ```` ```mermaid ... ``` ```` (e ha degli spazi dopo `-->` in un paio di frecce). **Verrà corretto all'inizio della Fase 2.**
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
5. **Aggiorna [`PROGRES.md`](./PROGRES.md)** quando una fase o un modulo chiave viene completato.

---

## 4. Cosa c'è ancora da fare (Prossime Fasi)

Tutte le fasi dettagliate sono in [`PLAN.md`](./PLAN.md) e tracciate in [`PROGRES.md`](./PROGRES.md):
- **Fase 2**: Fix `architecture.md`, creazione messaggi `booster_k1_interfaces` e `booster_k1_description` (URDF Xacro per Gazebo + `ros2_control` + camera RGB-D + IMU).
- **Fase 3**: Pacchetto `booster_k1_sim` (mondo `k1_arena.sdf`, bridge C++, FastDDS SHM, `bringup.launch.py`).
- **Fase 4**: Layer `SIM_ROB` (`RobotBody`: `k1_config`, `fast_math` Numba, `rl_onnx_controller`, `pinocchio_controller`).
- **Fase 5**: `Middle layer` (`Perceptor`: OpenCV RGB-D, `state_estimator`, `perceptor_node`).
- **Fase 6**: `Controller` (`Brain` con `py_trees`, Dashboard Web FastAPI/WebSocket `UserInterface` + script esempio).
- **Fase 7**: Build completo `colcon`, test `pytest` e verifica end-to-end in Gazebo Sim 10.
