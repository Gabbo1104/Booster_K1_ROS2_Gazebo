"""
SIM_ROB (Nodo ROS 2) — Collega Gazebo Sim 10, RobotAgent e il Middle layer.
Vedi: wiki/architecture.md e wiki/MAPPA_METODI_E_TOPIC.md
"""

from __future__ import annotations

import argparse
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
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
    ) -> None:
        super().__init__("sim_rob_node", namespace=namespace)
        self._use_rl = use_rl
        # kd_scale=0.0: lo smorzamento viscoso KD e' gia' integrato implicitamente in C++
        # dal solver DART di Gazebo tramite <dynamics damping="..."/> (zero ritardo ROS 2).
        self._agent = RobotAgent(use_rl=use_rl, kd_scale=0.0)
        self._init_cmd = init_cmd
        self._init_cmd_applied: bool = False
        self._received_middle_cmd: bool = False
        self._total_joint_steps: int = 0
        self._first_joint_sim_time: float | None = None

        # Stato locale salvato per comporre il messaggio RobotSensors verso Perceptor
        self._has_joints: bool = False
        self._joint_idx: np.ndarray | None = None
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

    def _on_actuation_middle(self, msg: ActuationMiddle) -> None:
        """Inoltra i comandi filtrati del Perceptor a RobotAgent."""
        self._received_middle_cmd = True
        self._agent.set_command(
            vx=msg.vx,
            vy=msg.vy,
            wz=msg.wz,
            head_yaw=msg.head_yaw,
            head_pitch=msg.head_pitch,
            emergency_stop=msg.emergency_stop,
        )

    def _on_joint_states(self, msg: JointState) -> None:
        """Loop veloce (500 Hz): aggiorna i 22 giunti, calcola le coppie e le pubblica."""
        if len(msg.position) < 22:
            return

        if not self._has_joints:
            # Se Gazebo pubblica i giunti in un ordine diverso, costruisce la mappa una volta sola
            if tuple(msg.name) != CANONICAL_JOINTS:
                self._joint_idx = np.array(
                    [msg.name.index(name) for name in CANONICAL_JOINTS], dtype=np.int64
                )
            self._has_joints = True
            self._last_rate_time = time.monotonic()
            self.get_logger().info("Connesso a Gazebo! Controllo 22 giunti a 500 Hz attivo.")

        q = np.asarray(msg.position, dtype=np.float32)
        dq = (
            np.asarray(msg.velocity, dtype=np.float32)
            if len(msg.velocity) >= 22
            else np.zeros(22, dtype=np.float32)
        )
        effort = (
            np.asarray(msg.effort, dtype=np.float32)
            if len(msg.effort) >= 22
            else np.zeros(22, dtype=np.float32)
        )

        if self._joint_idx is not None:
            q = q[self._joint_idx]
            dq = dq[self._joint_idx]
            effort = effort[self._joint_idx]

        self._last_q = q
        self._last_dq = dq
        self._last_effort = effort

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
            RobotSensors.BACKEND_RL_ONNX if self._use_rl else RobotSensors.BACKEND_PINOCCHIO_PD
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
    args = parser.parse_args()

    cmd_vals = (args.vx, args.vy, args.wz, args.head_yaw, args.head_pitch)
    init_cmd = cmd_vals if any(v != 0.0 for v in cmd_vals) else None

    rclpy.init()
    node = SimRobNode(use_rl=not args.no_rl, namespace=args.namespace, init_cmd=init_cmd)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send_zero_torques()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
