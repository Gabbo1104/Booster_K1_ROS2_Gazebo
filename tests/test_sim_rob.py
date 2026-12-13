"""Test di integrazione ROS 2 per SimRobNode (richiede ROS 2 + install/setup.bash)."""

from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np
import pytest

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("booster_k1_interfaces.msg")

from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402

from booster_k1_interfaces.msg import ActuationMiddle, RobotSensors  # noqa: E402
from robot_agent import CANONICAL_JOINTS, DEFAULT_JOINT_POS  # noqa: E402
from sim_rob import SimRobNode  # noqa: E402


def _spin_until(
    nodes: list[Node],
    predicate: callable,
    timeout_s: float = 2.0,
) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        for n in nodes:
            rclpy.spin_once(n, timeout_sec=0.01)
        if predicate():
            return True
    return False


def test_sim_rob_joint_reordering_estop_and_sensors(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verifica riordino giunti, coppie PD, emergency_stop e pubblicazione RobotSensors."""
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()

    sim_node = SimRobNode(use_rl=False)
    assert sim_node.get_namespace() == "/robot"
    probe = rclpy.create_node("test_sim_rob_probe")

    efforts_received: list[list[float]] = []
    sensors_received: list[RobotSensors] = []

    probe.create_subscription(
        Float64MultiArray,
        "/joint_effort_controller/commands",
        lambda msg: efforts_received.append(list(msg.data)),
        10,
    )
    probe.create_subscription(
        RobotSensors,
        "/robot/sensors",
        lambda msg: sensors_received.append(msg),
        10,
    )
    js_pub = probe.create_publisher(JointState, "/joint_states", 10)
    cmd_pub = probe.create_publisher(ActuationMiddle, "/robot/actuation_middle", 10)

    try:
        # Attende discovery locale dei topic
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            rclpy.spin_once(sim_node, timeout_sec=0.01)
            rclpy.spin_once(probe, timeout_sec=0.01)
            if (
                js_pub.get_subscription_count() >= 1
                and cmd_pub.get_subscription_count() >= 1
                and sim_node._effort_pub.get_subscription_count() >= 1
                and sim_node._sensors_pub.get_subscription_count() >= 1
            ):
                break

        # 1. Invia JointState con nomi in ordine inverso e ginocchio sx (idx 13) +0.1 rad
        q_canon = DEFAULT_JOINT_POS.copy()
        q_canon[13] += 0.1
        rev_idx = list(reversed(range(22)))

        js_msg = JointState()
        js_msg.name = [CANONICAL_JOINTS[i] for i in rev_idx]
        js_msg.position = [float(q_canon[i]) for i in rev_idx]
        js_msg.velocity = [0.0] * 22
        js_msg.effort = [0.0] * 22
        js_pub.publish(js_msg)

        assert _spin_until([sim_node, probe], lambda: len(efforts_received) >= 1)
        assert len(efforts_received[-1]) == 22
        assert np.isclose(efforts_received[-1][13], -10.0, atol=1e-4)

        # 2. Invia emergency_stop=True e verifica azzeramento delle 22 coppie
        cmd_msg = ActuationMiddle()
        cmd_msg.emergency_stop = True
        cmd_pub.publish(cmd_msg)

        # Fa arrivare prima ActuationMiddle a sim_node, poi manda nuovo JointState
        _spin_until([sim_node, probe], lambda: sim_node._agent._emergency_stop is True)
        prev_count = len(efforts_received)
        js_pub.publish(js_msg)
        assert _spin_until([sim_node, probe], lambda: len(efforts_received) > prev_count)
        assert np.allclose(efforts_received[-1], 0.0)

        # 3. Pubblica RobotSensors e verifica i campi
        sim_node._publish_sensors()
        assert _spin_until([sim_node, probe], lambda: len(sensors_received) >= 1)
        rs = sensors_received[-1]
        assert len(rs.joint_pos) == 22
        assert np.isclose(rs.joint_pos[13], float(q_canon[13]), atol=1e-5)
        assert rs.is_fallen is False
        assert rs.active_backend == RobotSensors.BACKEND_PINOCCHIO_PD
    finally:
        probe.destroy_node()
        sim_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_sim_rob_custom_namespace(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verifica che i topic relativi si risolvano sotto un namespace custom."""
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()

    sim_node = SimRobNode(use_rl=False, namespace="altro_robot")
    try:
        assert sim_node.get_namespace() == "/altro_robot"
        assert sim_node._sensors_pub.topic_name == "/altro_robot/sensors"
        assert sim_node._effort_pub.topic_name == "/joint_effort_controller/commands"
    finally:
        sim_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_sim_rob_extra_joints_empty_vel_forwarding_and_watchdog(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verifica JointState >22 con vel/effort vuoti, forwarding campi e watchdog."""
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()

    sim_node = SimRobNode(use_rl=False, cmd_timeout_s=0.05)
    try:
        # 1. JointState con nome mancante non lancia ValueError
        bad_js = JointState()
        bad_js.name = ["joint_inesistente"] * 22
        bad_js.position = [0.0] * 22
        sim_node._on_joint_states(bad_js)
        assert sim_node._has_joints is False

        # 2. JointState con 25 giunti (>22), ordine inverso e velocity/effort vuoti (Bug #8)
        names_25 = list(reversed(CANONICAL_JOINTS)) + ["extra_1", "extra_2", "extra_3"]
        pos_rev = [
            float(DEFAULT_JOINT_POS[CANONICAL_JOINTS.index(n)]) if n in CANONICAL_JOINTS else 1.0
            for n in names_25
        ]
        extra_js = JointState()
        extra_js.name = names_25
        extra_js.position = pos_rev
        extra_js.velocity = []
        extra_js.effort = []
        sim_node._on_joint_states(extra_js)
        assert sim_node._has_joints is True
        assert np.allclose(sim_node._last_q, DEFAULT_JOINT_POS, atol=1e-5)

        # 3. Forwarding campi avanzati (Bug #6)
        msg = ActuationMiddle()
        msg.controller_backend = ActuationMiddle.BACKEND_PINOCCHIO_PD
        msg.vx = 0.35
        msg.com_height_offset = -0.04
        msg.use_arm_joint_targets = True
        msg.left_arm_q = [-0.3, -1.1, 0.1, -0.2]
        msg.right_arm_q = [0.3, 1.1, 0.1, 0.2]
        sim_node._on_actuation_middle(msg)
        assert sim_node._agent.use_rl is False
        assert np.isclose(sim_node._agent._cmd_vel[0], 0.35, atol=1e-5)
        assert np.isclose(sim_node._agent._com_height_offset, -0.04, atol=1e-5)
        assert np.isclose(sim_node._agent._left_arm_target[0], -0.3, atol=1e-5)

        # 4. Scatto del watchdog dopo 0.05 s senza nuovi comandi (Bug #2)
        time.sleep(0.08)
        sim_node._on_joint_states(extra_js)
        assert sim_node._middle_timed_out is True
        assert np.all(sim_node._agent._cmd_vel == 0.0)
    finally:
        sim_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
