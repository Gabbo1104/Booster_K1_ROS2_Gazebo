"""
Controller layer (Brain) dell'architettura a 3 livelli del Booster K1.

Riceve:
    - percezioni aggregate dal Perceptor (/robot/percepts, tipo Percepts)
Produce:
    - comandi comportamentali verso il Perceptor (/robot/commands, tipo BrainCommand)

Delega la logica di risoluzione del labirinto alla libreria pura Python
``risolutore_labirinto.py``, cosi' in futuro il nodo potra' essere convertito
facilmente a Behavior Tree (``py_trees``) riutilizzando la stessa classe.
"""

# Abilita la valutazione posticipata delle annotazioni di tipo (es. `Percepts | None`)
# cosi' Python le tratta in modo pulito e leggero in qualsiasi versione 3.x.
from __future__ import annotations

# Modulo standard per leggere gli argomenti passati da riga di comando (es. --rate 10).
import argparse

# Modulo standard per intercettare i segnali di arresto del sistema (Ctrl+C / SIGTERM).
import signal

# Libreria client ufficiale Python per ROS 2 (sostituisce paho.mqtt):
# gestisce inizializzazione del middleware DDS, ciclo eventi (spin_once) e shutdown.
import rclpy

# Classe base di tutti i nodi ROS 2: fornisce publisher, subscriber, timer,
# logger e clock (sostituisce il client MQTT passato dall'esterno).
from rclpy.node import Node

# Classe usata per dichiarare/sovrascrivere parametri del nodo all'avvio
# (qui ci serve per attivare `use_sim_time` e seguire il `/clock` di Gazebo).
from rclpy.parameter import Parameter

# Messaggi ROS 2 custom del pacchetto `booster_k1_interfaces`:
# - BrainCommand: comando in uscita verso Perceptor (cmd_vx, cmd_vy, cmd_wz, testa, estop, ...)
#   che sostituisce le vecchie stringhe MQTT "forward", "left", "right", "stop".
# - Percepts: stato ambientale in ingresso da Perceptor (pose_x/y/yaw, is_fallen,
#   obstacle_dist_left/center/right, ...) che sostituisce la vecchia stringa CSV MQTT.
from booster_k1_interfaces.msg import BrainCommand, Percepts

# Libreria locale pura Python (zero import ROS 2) che contiene la logica del labirinto.
from risolutore_labirinto import STATO_ERRORE, RisolutoreLabirinto


class Brain(Node):
    """Nodo decisionale ROS 2: riceve Percepts e pubblica BrainCommand.

    Ereditando da ``Node``, un'istanza di ``Brain`` e' direttamente un nodo
    della rete ROS 2 (con nome ``brain_node`` dentro il namespace ``/robot``).
    """

    def __init__(
        self,
        namespace: str = "robot",
        rate_hz: float = 20.0,
        percepts_topic: str = "percepts",
        commands_topic: str = "commands",
        use_sim_time: bool = False,
        risolutore: RisolutoreLabirinto | None = None,
    ) -> None:
        """Configura il nodo ROS 2, lo stato interno, i topic e il timer di controllo.

        Args:
            namespace: Prefisso dei topic relativi (default "robot" -> /robot/...).
                Permette di riutilizzare lo stesso codice con piu' robot diversi.
            rate_hz: Frequenza di chiamata di ``step()`` in Hz (default 20 Hz -> ogni 0.05 s).
                Deve essere ben piu' alta del watchdog di Perceptor (0.5 s).
            percepts_topic: Nome relativo del topic in ingresso da Perceptor.
            commands_topic: Nome relativo del topic in uscita verso Perceptor.
            use_sim_time: Se True, il timer e i timestamp del nodo seguono ``/clock``
                di Gazebo anziche' l'orologio reale del PC.
            risolutore: Istanza opzionale di ``RisolutoreLabirinto`` (se None usa il default).
        """
        # Se richiesto, crea l'override per il parametro ROS 2 `use_sim_time = True`;
        # altrimenti lascia None (comportamento standard con wall-clock di sistema).
        overrides = [Parameter("use_sim_time", Parameter.Type.BOOL, True)] if use_sim_time else None

        # Inizializza la classe padre `rclpy.node.Node` registrando il nodo nel grafo ROS 2
        # come "/<namespace>/brain_node" (di default "/robot/brain_node").
        super().__init__("brain_node", namespace=namespace, parameter_overrides=overrides)

        # Salva la configurazione del nodo come attributi interni (tipizzati esplicitamente).
        self._rate_hz: float = float(rate_hz)
        self._percepts_topic: str = percepts_topic
        self._commands_topic: str = commands_topic

        # Libreria decisionale esterna per risolvere il labirinto a passi.
        self._risolutore: RisolutoreLabirinto = (
            risolutore if risolutore is not None else RisolutoreLabirinto()
        )

        # Stato interno per il ciclo sense -> plan -> act (stessi nomi del vecchio MQTT):
        # - _new_data: True quando e' arrivato almeno un nuovo Percepts non ancora letto.
        self._new_data: bool = False
        # - _data: coda/buffer dei messaggi Percepts ricevuti in attesa di essere elaborati.
        self._data: list[Percepts] = []
        # - _current_percept: ultima percezione valida usata da `plan()` per decidere.
        self._current_percept: Percepts | None = None
        # - _action: comando BrainCommand preparato da `plan()` pronto da pubblicare in `act()`.
        self._action: BrainCommand | None = None

        # Contatore per stampare un log sintetico circa una volta al secondo (~1 Hz).
        self._step_count: int = 0
        self._log_every_n: int = max(1, int(round(self._rate_hz)))

        # Publisher verso Perceptor:
        # il nome relativo "commands" sotto namespace="robot" diventa "/robot/commands".
        # Il terzo argomento (10) e' la dimensione della coda QoS (profondita' del buffer).
        self._commands_pub = self.create_publisher(BrainCommand, self._commands_topic, 10)

        # Subscriber da Perceptor:
        # sostituisce `mqtt_client.subscribe(...)` e `mqtt_client.on_message = ...`.
        # Ogni volta che arriva un messaggio su "/robot/percepts", ROS 2 invoca
        # automaticamente `self._on_percepts(msg)`. (In ROS 2 non servono on_connect/on_subscribe.)
        self.create_subscription(Percepts, self._percepts_topic, self._on_percepts, 10)

        # Timer periodico del ciclo principale:
        # sostituisce `while True: my_brain.step(); sleep(0.5)`.
        # Con rate_hz=20.0, il periodo e' 1.0 / 20.0 = 0.05 s (50 ms) e richiama `self.step`.
        self.create_timer(1.0 / self._rate_hz, self.step)

        # Messaggio informativo sul logger ROS 2 per confermare avvio, namespace e frequenza.
        self.get_logger().info(
            f"Brain avviato (ns={self.get_namespace()}, rate={self._rate_hz:.0f} Hz)."
        )

    def _on_percepts(self, msg: Percepts) -> None:
        """Callback ROS 2 invocata automaticamente a ogni messaggio su /robot/percepts."""
        self._data.append(msg)
        self._new_data = True

    def sense(self) -> None:
        """Fase SENSE: aggiorna ``self._current_percept`` con l'ultimo dato ricevuto."""
        if self._new_data and self._data:
            self._current_percept = self._data[-1]
            self._data.clear()
            self._new_data = False

    def plan(self) -> None:
        """Fase PLAN: interroga ``RisolutoreLabirinto`` e prepara ``self._action``."""
        if self._current_percept is None:
            return

        p = self._current_percept
        azione = self._risolutore.calcola_passo(
            dist_sx=p.obstacle_dist_left,
            dist_centro=p.obstacle_dist_center,
            dist_dx=p.obstacle_dist_right,
            is_fallen=bool(p.is_fallen),
            target_visibile=bool(p.target_detected),
            target_yaw=float(p.target_bearing_yaw),
            target_dist=float(p.target_distance),
            pose_x=float(p.pose_x),
            pose_y=float(p.pose_y),
            pose_yaw=float(p.pose_yaw),
            head_yaw_attuale=float(p.head_yaw),
            dist_vista_testa=float(p.gaze_distance),
            vicolo_cieco_frontale=bool(p.front_dead_end),
        )

        cmd = BrainCommand()
        cmd.active_behavior = azione.comportamento
        cmd.enable_obstacle_slowdown = True
        cmd.emergency_stop = azione.stato == STATO_ERRORE
        cmd.cmd_vx = float(azione.vx)
        cmd.cmd_vy = float(azione.vy)
        cmd.cmd_wz = float(azione.wz)
        cmd.head_yaw = float(azione.head_yaw)
        cmd.head_pitch = float(azione.head_pitch)
        self._action = cmd

    def act(self) -> None:
        """Fase ACT: pubblica ``self._action`` su /robot/commands tramite ``self._commands_pub``."""
        if self._action is None:
            return

        cmd = self._action
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "trunk"
        self._commands_pub.publish(cmd)
        self._action = None

        self._step_count += 1
        if self._current_percept is not None and self._step_count % self._log_every_n == 0:
            p = self._current_percept
            self.get_logger().info(
                f"stato={self._risolutore.stato} | beh={cmd.active_behavior} | "
                f"dist(sx,c,dx)=({p.obstacle_dist_left:.2f},{p.obstacle_dist_center:.2f},"
                f"{p.obstacle_dist_right:.2f})m | cmd=({cmd.cmd_vx:.2f},{cmd.cmd_wz:.2f})"
            )

    def step(self) -> None:
        """Ciclo principale chiamato dal timer a ``rate_hz`` (coordina sense -> plan -> act)."""
        self.sense()
        self.plan()
        self.act()


def main() -> None:
    """Avvia il nodo ROS 2 Brain finche' non viene interrotto con Ctrl+C o SIGTERM."""
    # Configura il parser degli argomenti da riga di comando (es. `python brain.py --rate 10`).
    parser = argparse.ArgumentParser(description="Nodo ROS 2 Controller (Brain) Booster K1.")
    # --namespace permette di cambiare prefisso ai topic relativi (default: /robot/...).
    parser.add_argument(
        "--namespace",
        default="robot",
        help="Namespace ROS 2 per i topic relativi (default: robot).",
    )
    # --rate imposta la frequenza in Hz con cui il timer esegue `step()`.
    parser.add_argument(
        "--rate",
        type=float,
        default=20.0,
        help="Frequenza del ciclo sense/plan/act in Hz (default: 20.0).",
    )
    # --strategy seleziona la variante del Livello 1 dentro `RisolutoreLabirinto`.
    parser.add_argument(
        "--strategy",
        choices=["max_clearance", "random"],
        default="max_clearance",
        help="Strategia Livello 1 del risolutore labirinto (default: max_clearance).",
    )
    # --vx imposta la velocita' di avanzamento nei corridoi liberi.
    parser.add_argument(
        "--vx",
        type=float,
        default=0.45,
        help="Velocita' di avanzamento nei corridoi [m/s] (default: 0.45).",
    )
    # --wz imposta la velocita' di rotazione durante le svolte.
    parser.add_argument(
        "--wz",
        type=float,
        default=0.85,
        help="Velocita' di rotazione nelle svolte [rad/s] (default: 0.85).",
    )
    # --seed rende riproducibili le scelte casuali sui bivi simmetrici.
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Seed opzionale per il generatore casuale (default: None).",
    )
    # --wall-time disattiva use_sim_time: utile per test rapidi senza Gazebo avviato.
    parser.add_argument(
        "--wall-time",
        action="store_true",
        help="Usa il clock di sistema al posto di /clock (utile per test senza Gazebo).",
    )
    # Legge effettivamente gli argomenti passati al lancio dello script.
    args = parser.parse_args()

    # Flag locale che diventa True quando l'utente preme Ctrl+C (SIGINT) o il processo
    # riceve una richiesta di terminazione gentile (SIGTERM).
    stop_requested = False

    def _on_signal(_signum: int, _frame: object) -> None:
        # `nonlocal` permette di modificare la variabile `stop_requested` definita in `main()`.
        nonlocal stop_requested
        stop_requested = True

    # Collega entrambi i segnali di arresto alla nostra funzione `_on_signal`.
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    # Inizializza il contesto ROS 2 disattivando il signal handler interno di rclpy
    # (`SignalHandlerOptions.NO`), cosi' gestiamo noi l'uscita ordinata dal ciclo `while`
    # e possiamo pubblicare un ultimo comando di stop prima di chiudere il nodo.
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)

    # Istanzia il risolutore con i parametri scelti da riga di comando.
    risolutore = RisolutoreLabirinto(
        vx_avanti=args.vx,
        wz_svolta=args.wz,
        strategia=args.strategy,
        seed=args.seed,
    )

    # Crea il nodo `Brain` con i valori ricevuti da CLI (`use_sim_time` attivo se non --wall-time).
    node = Brain(
        namespace=args.namespace,
        rate_hz=args.rate,
        use_sim_time=not args.wall_time,
        risolutore=risolutore,
    )

    try:
        # Ciclo eventi ROS 2: gira finche' ROS e' attivo e non e' stato chiesto lo stop.
        # `spin_once(..., timeout_sec=0.1)` processa eventuali callback arrivate
        # (`_on_percepts`) o scadenze del timer (`step`) attendendo al massimo 0.1 s.
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        # Arresto sicuro: se il contesto ROS 2 e' ancora valido, invia un `BrainCommand()`
        # con valori di default (velocita' 0.0, 0.0, 0.0) per fermare subito il robot.
        if rclpy.ok():
            node._commands_pub.publish(BrainCommand())
        # Distrugge il nodo liberando topic, timer e risorse DDS.
        node.destroy_node()
        # Chiude definitivamente il contesto globale rclpy se ancora aperto.
        if rclpy.ok():
            rclpy.shutdown()


# Punto di ingresso dello script: esegue `main()` solo quando il file viene lanciato
# direttamente (`python brain.py`), non quando viene importato da altri moduli o test.
if __name__ == "__main__":
    main()
