# Booster K1 — ROS 2 Lyrical & Gazebo Sim 10 (High-Performance Python)

Framework modulare ad alte prestazioni in **Python 3.14** per programmare il robot umanoide bipede **Booster K1 (22 DoF)** su **ROS 2 Lyrical** e **Gazebo Sim 10**, basato sull'architettura a 3 livelli definita in [`architecture.md`](./wiki/architecture.md).

> [!NOTE]
> **Stato del progetto: Fasi 4 (`SIM_ROB`) e 5 (`Middle layer`) completate e verificate in Gazebo Sim 10**
>
> - **Completato e stabile**: ambiente Python 3.14, simulatore Gazebo Sim 10 (DART 500 Hz), messaggi ROS 2 custom, **Passo 1** (postura eretta PD a 500 Hz con `.venv/bin/python sim_rob.py --no-rl`), **Passo 2** (camminata RL `k1_walk.onnx` @ 50 Hz con `.venv/bin/python sim_rob.py --vx 0.4`) e **Passo 3** (Middle layer [`perceptor.py`](./perceptor.py) con deproiezione 3D depth camera, frenata anticollisione e watchdog).
> - **Da convertire a ROS 2**: livello decisionale [`brain.py`](./brain.py) (**Passo 4**).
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

## Avvio Simulazione + Controllore (Passi 1–3)

1. **Terminale 1 — Controllore `sim_rob.py` (avviare prima per sostenere il robot allo spawn):**

   ```bash
   # Postura eretta stabile (Passo 1 — solo PD a 500 Hz)
   .venv/bin/python sim_rob.py --no-rl

   # Camminata RL con k1_walk.onnx (Passo 2) oppure in ascolto di Perceptor (Passo 3)
   .venv/bin/python sim_rob.py --vx 0.4
   .venv/bin/python sim_rob.py
   ```

2. **Terminale 2 — Middle layer `perceptor.py` (opzionale per testare percezione 3D e anticollisione senza `brain.py`):**

   ```bash
   .venv/bin/python perceptor.py --vx 0.4
   ```

3. **Terminale 3 — Simulatore Gazebo Sim 10:**

   ```bash
   ros2 launch booster_k1_sim bringup.launch.py
   ```

4. **Suite di test (`24` test con ROS 2 attivo, `18 passed, 2 skipped` senza ROS 2):**

   ```bash
   .venv/bin/pytest -v
   ```

## Documenti Principali

- [`LEGGERE.md`](./wiki/LEGGERE.md) — Guida completa per collaboratori (stato attuale + tutto ciò che serve sapere).
- [`PLAN.md`](./wiki/PLAN.md) — Piano tecnico dettagliato dell'architettura, librerie e pacchetti ROS 2.
- [`PROGRES.md`](./wiki/PROGRES.md) — Stato di avanzamento delle fasi di sviluppo.
- [`architecture.md`](./wiki/architecture.md) — Diagramma architetturale a 3 livelli (`Controller`, `Middle layer`, `SIM_ROB`).
- [`GUIDA_ARCHITETTURA_E_NODI.md`](./wiki/GUIDA_ARCHITETTURA_E_NODI.md) — Spiegazione pratica di topic ROS 2, ruolo dei 4 file Python, librerie e piano passo-passo.
- [`MAPPA_METODI_E_TOPIC.md`](./wiki/MAPPA_METODI_E_TOPIC.md) — Mappa viva (con grafici Mermaid) di metodi, chiamate Python, topic ROS 2 e stato avanzamento.
- [`RISOLUZIONE_BUG.md`](./wiki/RISOLUZIONE_BUG.md) — Storico dei 13 bug risolti nelle Fasi 0–3.
- [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./wiki/RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md) — Riepilogo Prima/Dopo dei 9 bug risolti su `perceptor.py`, `sim_rob.py` e `robot_agent.py`.
