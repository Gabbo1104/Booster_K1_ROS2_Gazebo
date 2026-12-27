# Booster K1 — ROS 2 Lyrical & Gazebo Sim 10 (High-Performance Python)

Framework modulare ad alte prestazioni in **Python 3.14** per programmare il robot umanoide bipede **Booster K1 (22 DoF)** su **ROS 2 Lyrical** e **Gazebo Sim 10**, basato sull'architettura a 3 livelli definita in [`architecture.md`](./wiki/architecture.md).

> [!NOTE]
> **Stato del progetto: Fasi 4 (`SIM_ROB`), 5 (`Middle layer`) e 6 — Passo 4 (`Brain` + Labirinto 9×9) completate e verificate in Gazebo Sim 10**
>
> - **Completato e stabile**: ambiente Python 3.14, simulatore Gazebo Sim 10 (DART 500 Hz) con viewer duale PyQt6 ([`k1_camera_viewer.py`](./src/booster_k1_sim/scripts/k1_camera_viewer.py)) e labirinto 9×9 ([`k1_labyrinth.sdf`](./src/booster_k1_sim/worlds/k1_labyrinth.sdf)), **Passo 1** (postura eretta PD a 500 Hz con `.venv/bin/python sim_rob.py --no-rl`), **Passo 2** (camminata RL `k1_walk.onnx` @ 50 Hz con `.venv/bin/python sim_rob.py --vx 0.4`), **Passo 3** (Middle layer [`perceptor.py`](./perceptor.py) con deproiezione 3D depth camera, `gaze_distance`, `front_dead_end`, target HSV, frenata anticollisione e watchdog) e **Passo 4** (Controller ROS 2 [`brain.py`](./brain.py) + [`risolutore_labirinto.py`](./risolutore_labirinto.py) con Trémaux, scansione attiva testa e lookahead 2D).
> - **Estensioni opzionali future**: Dashboard Web FastAPI/WebSocket (`UserInterface`) e topic `/robot/goal`.
> Vedi [`PROGRES.md`](./wiki/PROGRES.md) per l'avanzamento dettagliato e leggi [`LEGGERE.md`](./wiki/LEGGERE.md) prima di lavorare sul repository.

## Avvio Rapido (dopo `git clone`)

```bash
git clone https://github.com/Gabbo1104/Booster_K1_ROS2_Gazebo.git
cd Booster_K1_ROS2_Gazebo
./scripts/bootstrap.sh
```

In ogni nuovo terminale:

```bash
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## Avvio Simulazione + Controllore (Passi 1–4)

1. **Terminale 1 — Controllore `sim_rob.py` (avviare prima per sostenere il robot allo spawn):**

   ```bash
   # Postura eretta stabile (Passo 1 — solo PD a 500 Hz)
   .venv/bin/python sim_rob.py --no-rl

   # Camminata RL con k1_walk.onnx (Passo 2) oppure in ascolto di Perceptor (Passi 3–4)
   .venv/bin/python sim_rob.py --vx 0.4
   .venv/bin/python sim_rob.py
   ```

2. **Terminale 2 — Middle layer `perceptor.py` (senza o con `brain.py`):**

   ```bash
   # Test diretto senza brain.py (Passo 3)
   .venv/bin/python perceptor.py --vx 0.4

   # In coppia con brain.py (Passo 4)
   .venv/bin/python perceptor.py
   ```

3. **Terminale 3 — Controller `brain.py` (Passo 4 — navigazione autonoma con `risolutore_labirinto.py`):**

   ```bash
   .venv/bin/python brain.py
   ```

4. **Terminale 4 — Simulatore Gazebo Sim 10 (apre anche le 2 finestre live RGB e Depth):**

   ```bash
   ros2 launch booster_k1_sim bringup.launch.py
   # Mappa labirinto complesso 9x9 (k1_labyrinth.sdf):
   ros2 launch booster_k1_sim bringup.launch.py world:=k1_labyrinth
   # Oppure con alias:
   ros2 launch booster_k1_sim bringup.launch.py world:=labirinto
   # Senza le due finestre camera extra:
   ros2 launch booster_k1_sim bringup.launch.py camera_view:=false
   ```

5. **Suite di test (include unit test, ROS 2, `brain.py`, risolutore labirinto e viewer camera):**

   ```bash
   .venv/bin/pytest -v
   ```

## Esecuzione con Docker (Sviluppo Multi-OS)

Per eseguire il progetto senza installare **Ubuntu 26.04 + ROS 2 Lyrical + Gazebo Sim 10 + Python 3.14** in nativo (e senza toccare l'eventuale setup locale `.venv/` o `install/`), è disponibile un ambiente Docker completo che preserva **FastDDS Shared Memory** a 500 Hz (`shm_size: 1gb`, `ipc: shareable`).

### Comandi

```bash
# 1. Build iniziale dell'immagine (una sola volta)
./scripts/docker_run.sh build

# 2. Demo completa (Gazebo Sim 10 GUI + sim_rob.py + perceptor.py anticollisione)
./scripts/docker_run.sh demo

# Varianti utili:
./scripts/docker_run.sh demo --stand          # Solo postura eretta PD (sim_rob.py --no-rl)
./scripts/docker_run.sh demo --labyrinth      # Mappa labirinto complesso (k1_labyrinth.sdf)
./scripts/docker_run.sh demo --world NOME     # Seleziona mappa per nome/alias o path SDF
./scripts/docker_run.sh demo --vx 0.3         # Velocità forward personalizzata
./scripts/docker_run.sh demo --no-camera-view # Senza le 2 finestre live RGB e Depth
./scripts/docker_run.sh demo --headless       # Senza finestra GUI (server/SSH/VM)
./scripts/docker_run.sh demo --full           # Include anche brain.py (Fase 6)

# 3. Suite completa di controllo (validazione URDF/SDF + tutti i 42 test ROS 2 + ruff)
./scripts/docker_run.sh test
```

**Ispezione live del grafo ROS 2 mentre la demo è in esecuzione** (in un secondo terminale):

```bash
./scripts/docker_run.sh shell
# Dentro il container:
ros2 node list
ros2 topic hz /joint_effort_controller/commands
ros2 topic echo /robot/percepts --once
```

### Per i Compagni di Gruppo (Sviluppo Codice)

- **VS Code Dev Container (consigliato per scrivere codice)**: apri la cartella in VS Code e seleziona **Reopen in Container**. I file Python sono montati in tempo reale in `/workspace` (nessun `docker build` ad ogni modifica), con interprete `/opt/booster_venv/bin/python`, autocomplete `rclpy`/`booster_k1_interfaces`, `ruff` e `pytest` già pronti.
- **Da terminale**:

  ```bash
  ./scripts/docker_run.sh dev      # Avvia il container persistente e apre una shell bash
  ./scripts/docker_run.sh colcon   # Necessario solo dopo modifiche a .msg, .xacro o .sdf in src/
  ./scripts/docker_run.sh down     # Ferma i container (--clean rimuove anche i volumi colcon/cache)
  ```

### Compatibilità OS / GPU (rilevamento automatico)

| Ambiente | Accelerazione Gazebo / GUI | Note |
| :--- | :--- | :--- |
| **Linux (Intel / AMD)** | `/dev/dri` (Mesa OpenGL/Vulkan) + X11/XWayland | Override automatico `docker/compose.linux-gpu.yml`. |
| **Linux (NVIDIA / Optimus)** | `gpus: all` (GLVND) + X11/XWayland | Richiede `nvidia-container-toolkit`; usa `docker/compose.nvidia.yml`. |
| **Windows 10/11 (WSL2)** | `/dev/dxg` (DirectX 12) + `WSLg` | Eseguire `./scripts/docker_run.sh` dal terminale **Ubuntu WSL2** con Docker Desktop attivo (`docker/compose.wsl2.yml`). |
| **macOS (Intel / Apple Silicon)** | Rendering software CPU (`LIBGL_ALWAYS_SOFTWARE=1`) | Docker Desktop su macOS non espone GPU OpenGL al container: la demo passa automaticamente a `HEADLESS=true` (`test` e sviluppo funzionano normalmente). |

> [!TIP]
> I comandi grafici di Gazebo accelerati da GPU su Linux/WSL2 vanno lanciati con `./scripts/docker_run.sh demo` dal terminale host (o WSL2). Per il normale sviluppo Python, linting e test ROS 2 è sufficiente il **VS Code Dev Container** (`.devcontainer/devcontainer.json`).

## Documenti Principali

- [`LEGGERE.md`](./wiki/LEGGERE.md) — Guida completa per collaboratori (stato attuale + tutto ciò che serve sapere).
- [`PLAN.md`](./wiki/PLAN.md) — Piano tecnico dettagliato dell'architettura, librerie e pacchetti ROS 2.
- [`PROGRES.md`](./wiki/PROGRES.md) — Stato di avanzamento delle fasi di sviluppo.
- [`architecture.md`](./wiki/architecture.md) — Diagramma architetturale a 3 livelli (`Controller`, `Middle layer`, `SIM_ROB`).
- [`GUIDA_ARCHITETTURA_E_NODI.md`](./wiki/GUIDA_ARCHITETTURA_E_NODI.md) — Spiegazione pratica di topic ROS 2, ruolo dei 4 file Python, librerie e piano passo-passo.
- [`MAPPA_METODI_E_TOPIC.md`](./wiki/MAPPA_METODI_E_TOPIC.md) — Mappa viva (con grafici Mermaid) di metodi, chiamate Python, topic ROS 2 e stato avanzamento.
- [`ROS_GRAPH.md`](./wiki/ROS_GRAPH.md) — ROS 2 Computation Graph completo del progetto (nodi, topic, bridge Gazebo, QoS, servizi e albero TF2).
- [`RISOLUZIONE_BUG.md`](./wiki/RISOLUZIONE_BUG.md) — Storico dei 13 bug risolti nelle Fasi 0–3.
- [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./wiki/RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md) — Riepilogo Prima/Dopo dei 9 bug risolti su `perceptor.py`, `sim_rob.py` e `robot_agent.py`.
