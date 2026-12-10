# Booster K1 — ROS 2 Lyrical & Gazebo Sim 10 (High-Performance Python)

Framework modulare ad alte prestazioni in **Python 3.14** per programmare il robot umanoide bipede **Booster K1 (22 DoF)** su **ROS 2 Lyrical** e **Gazebo Sim 10**, basato sull'architettura a 3 livelli definita in [`architecture.md`](./wiki/architecture.md).

> [!WARNING]
> **Stato del progetto: In fase di sviluppo (non ancora completo)**  
> - **Completato e stabile**: ambiente Python 3.14, simulatore Gazebo Sim 10, messaggi ROS 2 custom e **Passo 1** (postura eretta PD a 500 Hz con `python sim_rob.py --no-rl`).
> - **Implementato ma da sistemare**: il **Passo 2** (camminata RL `k1_walk.onnx` @ 50 Hz in [`robot_agent.py`](./robot_agent.py), CLI/QoS in [`sim_rob.py`](./sim_rob.py) e smorzamento implicito in [`k1_22dof_gazebo.urdf.xacro`](./src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro)) è collegato nel codice, ma **la camminata in Gazebo è ancora da sistemare** (con `python sim_rob.py --vx 0.4` il robot avanza ma tende a correre e poi cade a terra).
> - **Da convertire a ROS 2**: livello intermedio [`perceptor.py`](./perceptor.py) (**Passo 3**) e livello decisionale [`brain.py`](./brain.py) (**Passo 4**).  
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

## Avvio Simulazione + Controllore (Passi 1 e 2)

1. **Terminale 1 — Controllore `sim_rob.py` (avviare prima per sostenere il robot allo spawn):**
   ```bash
   # Postura eretta stabile (Passo 1 — solo PD a 500 Hz)
   python sim_rob.py --no-rl

   # Test camminata RL con k1_walk.onnx (Passo 2 — camminata in Gazebo ancora da sistemare)
   python sim_rob.py --vx 0.4
   ```
2. **Terminale 2 — Simulatore Gazebo Sim 10:**
   ```bash
   ros2 launch booster_k1_sim bringup.launch.py
   ```
3. **Suite di test (`15` test con ROS 2 attivo, `13` senza ROS 2):**
   ```bash
   pytest -v
   ```

## Documenti Principali

- [`LEGGERE.md`](./wiki/LEGGERE.md) — Guida completa per collaboratori (stato attuale + tutto ciò che serve sapere).
- [`PLAN.md`](./wiki/PLAN.md) — Piano tecnico dettagliato dell'architettura, librerie e pacchetti ROS 2.
- [`PROGRES.md`](./wiki/PROGRES.md) — Stato di avanzamento delle fasi di sviluppo.
- [`architecture.md`](./wiki/architecture.md) — Diagramma architetturale a 3 livelli (`Controller`, `Middle layer`, `SIM_ROB`).
- [`GUIDA_ARCHITETTURA_E_NODI.md`](./wiki/GUIDA_ARCHITETTURA_E_NODI.md) — Spiegazione pratica di topic ROS 2, ruolo dei 4 file Python, librerie e piano passo-passo.
- [`MAPPA_METODI_E_TOPIC.md`](./wiki/MAPPA_METODI_E_TOPIC.md) — Mappa viva (con grafici Mermaid) di metodi, chiamate Python, topic ROS 2 e stato avanzamento.
- [`RISOLUZIONE_BUG.md`](./wiki/RISOLUZIONE_BUG.md) — Storico dei 13 bug risolti nelle Fasi 0–3.
