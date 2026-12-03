# Booster K1 — ROS 2 Lyrical & Gazebo Sim 10 (High-Performance Python)

Framework modulare ad alte prestazioni in **Python 3.14** per programmare il robot umanoide bipede **Booster K1 (22 DoF)** su **ROS 2 Lyrical** e **Gazebo Sim 10**, basato sull'architettura a 3 livelli definita in [`architecture.md`](./architecture.md).

> **Prima di iniziare a lavorare sul repository, leggi [`LEGGERE.md`](./LEGGERE.md)!**  
> Trovi tutte le istruzioni complete di setup, cosa è già stato fatto e le regole condivise del repository.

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

## Documenti Principali

- [`LEGGERE.md`](./LEGGERE.md) — Guida completa per collaboratori (stato attuale + tutto ciò che serve sapere).
- [`PLAN.md`](./PLAN.md) — Piano tecnico dettagliato dell'architettura, librerie e pacchetti ROS 2.
- [`PROGRES.md`](./PROGRES.md) — Stato di avanzamento delle fasi di sviluppo.
- [`architecture.md`](./architecture.md) — Diagramma architetturale a 3 livelli (`Controller`, `Middle layer`, `SIM_ROB`).
