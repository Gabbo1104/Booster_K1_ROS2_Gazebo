# Booster K1 — ROS 2 Lyrical & Gazebo Sim 10 (High-Performance Python)

Framework modulare ad alte prestazioni in **Python 3.14** per programmare il robot umanoide bipede **Booster K1 (22 DoF)** su **ROS 2 Lyrical** e **Gazebo Sim 10**, basato sull'architettura a 3 livelli definita in [`architecture.md`](./wiki/architecture.md).

> [!WARNING]
> **Stato del progetto: In fase di sviluppo (non ancora completo)**  
> Al momento sono completati e testati il simulatore Gazebo Sim 10, i messaggi ROS 2 custom e il **Passo 1** del controllo a 500 Hz (postura eretta PD in [`robot_agent.py`](./robot_agent.py) + [`sim_rob.py`](./sim_rob.py)).  
> Restano in sviluppo la camminata RL con `k1_walk.onnx` (**Passo 2**), il livello intermedio `perceptor.py` (**Passo 3**) e il livello decisionale `brain.py` (**Passo 4**).  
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

## Avvio Simulazione + Controllore (Passo 1: Postura Eretta)

1. **Terminale 1 — Controllore `sim_rob.py` (avviare prima per sostenere il robot allo spawn):**
   ```bash
   python sim_rob.py
   ```
2. **Terminale 2 — Simulatore Gazebo Sim 10:**
   ```bash
   ros2 launch booster_k1_sim bringup.launch.py
   ```
3. **Suite di test (`11` test con ROS 2 attivo, `10` senza ROS 2):**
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
