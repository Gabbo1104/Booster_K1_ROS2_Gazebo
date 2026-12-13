"""
SIM_ROB (Nodo ROS 2) — Collega Gazebo Sim 10, RobotAgent e il Middle layer.
Vedi: wiki/architecture.md e wiki/MAPPA_METODI_E_TOPIC.md
"""

from __future__ import annotations

import argparse
import signal
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray

from booster_k1_interfaces.msg import ActuationMiddle, RobotSensors
from robot_agent import CANONICAL_JOINTS, DEFAULT_JOINT_POS, RobotAgent


class SimRobNode(Node):
    """Nodo ROS 2 di basso livello: legge Gazebo a 500 Hz e invia le coppie motori."""

    def __init__(
        self,
        use_rl: bool = True,
        namespace: str = "robot",
        init_cmd: tuple[float, float, float, float, float] | None = None,
        use_sim_time: bool = False,
        cmd_timeout_s: float = 0.5,
    ) -> None:
        overrides = [Parameter("use_sim_time", Parameter.Type.BOOL, True)] if use_sim_time else None
        super().__init__("sim_rob_node", namespace=namespace, parameter_overrides=overrides)
        self._use_rl = use_rl
        self._cmd_timeout_s = float(cmd_timeout_s)
        # kd_scale=0.0: lo smorzamento viscoso KD e' gia' integrato implicitamente in C++
        # dal solver DART di Gazebo tramite <dynamics damping="..."/> (zero ritardo ROS 2).
        self._agent = RobotAgent(use_rl=use_rl, kd_scale=0.0)
        self._init_cmd = init_cmd
        self._init_cmd_applied: bool = False
        self._received_middle_cmd: bool = False
        self._last_middle_cmd_time: float | None = None
        self._middle_timed_out: bool = False
        self._pending_middle_msg: ActuationMiddle | None = None
        self._settled: bool = False
        self._total_joint_steps: int = 0
        self._first_joint_sim_time: float | None = None

        # Stato locale salvato per comporre il messaggio RobotSensors verso Perceptor
        self._has_joints: bool = False
        self._joint_idx: np.ndarray | None = None
        self._last_joint_names: tuple[str, ...] | None = None
        self._missing_joints_warned: bool = False
        self._last_joint_stamp: Time | None = None
        self._last_q: np.ndarray = DEFAULT_JOINT_POS.copy()
        self._last_dq: np.ndarray = np.zeros(22, dtype=np.float32)
        self._last_effort: np.ndarray = np.zeros(22, dtype=np.float32)
        self._last_imu: Imu | None = None
        self._last_odom: Odometry | None = None

        # Contatori per misurare la frequenza reale del loop di controllo (Hz)
        self._step_counter: int = 0
        self._last_rate_time: float = time.monotonic()
        self._loop_rate_hz: float = 0.0

        # Publisher verso i motori di Gazebo (500 Hz, depth=1 per latenza minima) e Perceptor
        self._effort_pub = self.create_publisher(
            Float64MultiArray, "/joint_effort_controller/commands", 1
        )
        self._sensors_pub = self.create_publisher(RobotSensors, "sensors", 10)

        # Subscriber da Gazebo (depth=1 a 500 Hz per evitare code vecchie con GUI) e Perceptor
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 1)
        self.create_subscription(Imu, "/imu/data", self._on_imu, 1)
        self.create_subscription(Odometry, "odom", self._on_odom, 10)
        self.create_subscription(ActuationMiddle, "actuation_middle", self._on_actuation_middle, 10)

        # Timer a 100 Hz (ogni 0.01 s) per inoltrare lo stato aggregato a Perceptor
        self.create_timer(0.01, self._publish_sensors)

        self.get_logger().info(
            f"SimRobNode avviato (ns={self.get_namespace()}, use_rl={self._use_rl}). "
            "In attesa di /joint_states da Gazebo..."
        )

    def _on_imu(self, msg: Imu) -> None:
        """Aggiorna orientamento e giroscopio del tronco ricevuti da /imu/data."""
        self._last_imu = msg
        q = msg.orientation
        w = msg.angular_velocity
        self._agent.update_imu((q.x, q.y, q.z, q.w), (w.x, w.y, w.z))

    def _on_odom(self, msg: Odometry) -> None:
        """Salva l'ultima odometria del tronco dal topic relativo 'odom' (/robot/odom)."""
        self._last_odom = msg

    def _now_sec(self) -> float:
        """Restituisce il tempo corrente del nodo (sim_time se disponibile, else monotonic)."""
        now_ns = self.get_clock().now().nanoseconds
        if now_ns > 0:
            return float(now_ns) * 1e-9
        return time.monotonic()

    def _apply_middle_msg(self, msg: ActuationMiddle, allow_motion: bool = True) -> None:
        """Inoltra tutti i campi di ActuationMiddle al motore RobotAgent."""
        self._agent.set_command(
            vx=float(msg.vx) if allow_motion else 0.0,
            vy=float(msg.vy) if allow_motion else 0.0,
            wz=float(msg.wz) if allow_motion else 0.0,
            head_yaw=float(msg.head_yaw),
            head_pitch=float(msg.head_pitch),
            emergency_stop=bool(msg.emergency_stop),
            controller_backend=None if msg.emergency_stop else (msg.controller_backend or None),
            com_height_offset=float(msg.com_height_offset),
            use_arm_joint_targets=bool(msg.use_arm_joint_targets),
            left_arm_q=list(msg.left_arm_q),
            right_arm_q=list(msg.right_arm_q),
            use_right_hand_ik=bool(msg.use_right_hand_ik),
            right_hand_target_body=(
                float(msg.right_hand_target_body.x),
                float(msg.right_hand_target_body.y),
                float(msg.right_hand_target_body.z),
            ),
        )

    def _on_actuation_middle(self, msg: ActuationMiddle) -> None:
        """Inoltra i comandi filtrati del Perceptor a RobotAgent rispettando il settling."""
        self._received_middle_cmd = True
        self._last_middle_cmd_time = self._now_sec()
        self._middle_timed_out = False
        self._pending_middle_msg = msg

        allow_motion = not (self._first_joint_sim_time is not None and not self._settled)
        self._apply_middle_msg(msg, allow_motion=allow_motion)

    def _on_joint_states(self, msg: JointState) -> None:
        """Loop veloce (500 Hz): aggiorna i 22 giunti, calcola le coppie e le pubblica."""
        n_msg = len(msg.position)
        if n_msg < 22:
            return

        if msg.name:
            names_tuple = tuple(msg.name)
            if names_tuple != self._last_joint_names:
                if names_tuple[:22] == CANONICAL_JOINTS and n_msg == 22:
                    self._joint_idx = None
                else:
                    name_to_idx = {name: idx for idx, name in enumerate(names_tuple)}
                    missing = [name for name in CANONICAL_JOINTS if name not in name_to_idx]
                    if missing:
                        if not self._missing_joints_warned:
                            self.get_logger().warning(
                                f"JointState incompleto: giunti mancanti {missing[:3]}..."
                            )
                            self._missing_joints_warned = True
                        return
                    self._joint_idx = np.array(
                        [name_to_idx[name] for name in CANONICAL_JOINTS], dtype=np.int64
                    )
                self._last_joint_names = names_tuple
                self._missing_joints_warned = False

        if not self._has_joints:
            self._has_joints = True
            self._last_rate_time = time.monotonic()
            self.get_logger().info("Connesso a Gazebo! Controllo 22 giunti a 500 Hz attivo.")

        q_raw = np.asarray(msg.position, dtype=np.float32)
        dq_raw = (
            np.asarray(msg.velocity, dtype=np.float32)
            if len(msg.velocity) == n_msg
            else np.zeros(n_msg, dtype=np.float32)
        )
        effort_raw = (
            np.asarray(msg.effort, dtype=np.float32)
            if len(msg.effort) == n_msg
            else np.zeros(n_msg, dtype=np.float32)
        )

        if self._joint_idx is not None:
            q = q_raw[self._joint_idx]
            dq = dq_raw[self._joint_idx]
            effort = effort_raw[self._joint_idx]
        else:
            q = q_raw[:22]
            dq = dq_raw[:22]
            effort = effort_raw[:22]

        self._last_q = q
        self._last_dq = dq
        self._last_effort = effort
        self._last_joint_stamp = msg.header.stamp

        self._agent.update_joints(q, dq, effort)
        self._total_joint_steps += 1
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        sim_time = stamp_sec if stamp_sec > 0.0 else None
        if sim_time is not None and (
            self._first_joint_sim_time is None or sim_time < self._first_joint_sim_time
        ):
            self._first_joint_sim_time = sim_time

        settled = (
            (sim_time - self._first_joint_sim_time) >= 1.0
            if (sim_time is not None and self._first_joint_sim_time is not None)
            else (self._total_joint_steps >= 500)
        )
        if settled and not self._settled:
            self._settled = True
            if self._pending_middle_msg is not None and not self._middle_timed_out:
                self._apply_middle_msg(self._pending_middle_msg, allow_motion=True)

        if (
            self._received_middle_cmd
            and self._cmd_timeout_s > 0.0
            and self._last_middle_cmd_time is not None
            and (self._now_sec() - self._last_middle_cmd_time) > self._cmd_timeout_s
            and not self._middle_timed_out
        ):
            self._agent.set_command(vx=0.0, vy=0.0, wz=0.0)
            self._middle_timed_out = True
            self.get_logger().warning(
                f"Watchdog /robot/actuation_middle scaduto (>{self._cmd_timeout_s:.2f}s): "
                "velocita' azzerate."
            )

        if (
            self._init_cmd is not None
            and not self._init_cmd_applied
            and not self._received_middle_cmd
            and settled
        ):
            vx, vy, wz, head_yaw, head_pitch = self._init_cmd
            self._agent.set_command(
                vx=vx,
                vy=vy,
                wz=wz,
                head_yaw=head_yaw,
                head_pitch=head_pitch,
            )
            self._init_cmd_applied = True
            self.get_logger().info(
                f"Comando iniziale applicato (vx={vx:.2f}, vy={vy:.2f}, wz={wz:.2f}, "
                f"head=({head_yaw:.2f}, {head_pitch:.2f}))"
            )
        torques = self._agent.step(sim_time=sim_time)

        out_msg = Float64MultiArray()
        out_msg.data = torques.astype(np.float64)
        self._effort_pub.publish(out_msg)

        # Aggiorna la stima della frequenza ogni 100 cicli (~0.2 s a 500 Hz)
        self._step_counter += 1
        if self._step_counter >= 100:
            now = time.monotonic()
            elapsed = now - self._last_rate_time
            if elapsed > 0.0:
                self._loop_rate_hz = self._step_counter / elapsed
            self._step_counter = 0
            self._last_rate_time = now

    def _publish_sensors(self) -> None:
        """Pubblica stato giunti e IMU sul topic relativo 'sensors' (/robot/sensors, 100 Hz)."""
        if not self._has_joints:
            return

        msg = RobotSensors()
        if self._last_joint_stamp is not None and (
            self._last_joint_stamp.sec > 0 or self._last_joint_stamp.nanosec > 0
        ):
            msg.header.stamp = self._last_joint_stamp
        else:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "trunk"

        msg.joint_pos = self._last_q.astype(np.float64)
        msg.joint_vel = self._last_dq.astype(np.float64)
        msg.joint_effort = self._last_effort.astype(np.float64)

        if self._last_imu is not None:
            msg.orientation = self._last_imu.orientation
            msg.angular_velocity = self._last_imu.angular_velocity
            msg.linear_acceleration = self._last_imu.linear_acceleration
        else:
            msg.orientation.w = 1.0

        if self._last_odom is not None:
            msg.base_pose = self._last_odom.pose.pose
            msg.base_twist = self._last_odom.twist.twist

        msg.active_backend = (
            RobotSensors.BACKEND_RL_ONNX
            if self._agent.use_rl
            else RobotSensors.BACKEND_PINOCCHIO_PD
        )
        msg.is_fallen = self._agent.is_fallen()
        msg.loop_rate_hz = float(self._loop_rate_hz)

        self._sensors_pub.publish(msg)

    def send_zero_torques(self) -> None:
        """Invia 22 coppie nulle ai motori per spegnimento sicuro."""
        out_msg = Float64MultiArray()
        out_msg.data = [0.0] * 22
        self._effort_pub.publish(out_msg)


def main() -> None:
    """Avvia il nodo SimRobNode finché non viene interrotto con Ctrl+C."""
    parser = argparse.ArgumentParser(description="Nodo ROS 2 SIM_ROB per Booster K1.")
    parser.add_argument(
        "--no-rl",
        action="store_true",
        help="Disattiva k1_walk.onnx usando solo il mantenimento posa PD statico.",
    )
    parser.add_argument(
        "--namespace",
        default="robot",
        help="Namespace ROS 2 per i topic relativi (default: robot).",
    )
    parser.add_argument("--vx", type=float, default=0.0, help="Velocita' iniziale vx [m/s].")
    parser.add_argument("--vy", type=float, default=0.0, help="Velocita' iniziale vy [m/s].")
    parser.add_argument("--wz", type=float, default=0.0, help="Velocita' iniziale wz [rad/s].")
    parser.add_argument("--head-yaw", type=float, default=0.0, help="Yaw iniziale testa [rad].")
    parser.add_argument("--head-pitch", type=float, default=0.0, help="Pitch iniziale testa [rad].")
    parser.add_argument(
        "--wall-time",
        action="store_true",
        help="Usa il clock di sistema al posto di /clock (utile per test senza Gazebo).",
    )
    parser.add_argument(
        "--cmd-timeout",
        type=float,
        default=0.5,
        help="Watchdog su /robot/actuation_middle [s] (<=0 disattiva, default: 0.5).",
    )
    args = parser.parse_args()

    cmd_vals = (args.vx, args.vy, args.wz, args.head_yaw, args.head_pitch)
    init_cmd = cmd_vals if any(v != 0.0 for v in cmd_vals) else None

    stop_requested = False

    def _on_signal(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = SimRobNode(
        use_rl=not args.no_rl,
        namespace=args.namespace,
        init_cmd=init_cmd,
        use_sim_time=not args.wall_time,
        cmd_timeout_s=args.cmd_timeout,
    )
    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if rclpy.ok():
            node.send_zero_torques()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
