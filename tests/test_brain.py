"""Test ROS 2 per il nodo Brain collegato a RisolutoreLabirinto."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("booster_k1_interfaces.msg")

from booster_k1_interfaces.msg import BrainCommand, Percepts  # noqa: E402
from brain import Brain  # noqa: E402
from risolutore_labirinto import RisolutoreLabirinto  # noqa: E402


def test_brain_pub_sub_cycle_with_risolutore(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verifica ciclo Percepts -> Brain.step() -> BrainCommand (scan/turn/walk/arrived/estop)."""
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()

    solver = RisolutoreLabirinto(seed=7)
    node = Brain(risolutore=solver)
    probe = rclpy.create_node("test_brain_probe")
    received: list[BrainCommand] = []
    probe.create_subscription(BrainCommand, "/robot/commands", received.append, 10)

    def _send_and_step(p: Percepts) -> BrainCommand:
        node._on_percepts(p)
        node.step()
        for _ in range(15):
            rclpy.spin_once(probe, timeout_sec=0.01)
        return received[-1]

    def _make_percept(
        dl: float,
        dc: float,
        dr: float,
        *,
        pose_x: float = 0.0,
        pose_y: float = 0.0,
        pose_yaw: float = 0.0,
        head_yaw: float = 0.0,
        gaze_dist: float = 3.0,
        is_fallen: bool = False,
        target_det: bool = False,
        target_yaw: float = 0.0,
        target_dist: float = 0.0,
    ) -> Percepts:
        p = Percepts()
        p.obstacle_dist_left = dl
        p.obstacle_dist_center = dc
        p.obstacle_dist_right = dr
        p.pose_x = pose_x
        p.pose_y = pose_y
        p.pose_yaw = pose_yaw
        p.head_yaw = head_yaw
        p.gaze_distance = gaze_dist
        p.is_fallen = is_fallen
        p.target_detected = target_det
        p.target_bearing_yaw = target_yaw
        p.target_distance = target_dist
        return p

    try:
        # 1. Nessun comando alla cieca prima del primo Percepts
        node.step()
        for _ in range(10):
            rclpy.spin_once(probe, timeout_sec=0.01)
        assert not received

        # 2. Corridoio libero -> walk veloce (0.45 m/s)
        c_walk = _send_and_step(_make_percept(2.0, 3.0, 2.0, gaze_dist=3.0))
        assert c_walk.active_behavior == "walk"
        assert c_walk.cmd_vx == pytest.approx(0.45)
        assert c_walk.emergency_stop is False

        # 3. Muro frontale -> scan sx (chiuso 0.7 m) -> scan dx (aperto 2.8 m) -> svolta dx
        c_sl = _send_and_step(_make_percept(0.8, 0.85, 0.8, head_yaw=0.0, gaze_dist=0.85))
        assert c_sl.active_behavior == "scan_left"
        assert c_sl.head_yaw > 0.8

        _send_and_step(_make_percept(0.8, 0.85, 0.8, head_yaw=0.85, gaze_dist=0.70))
        c_sr = _send_and_step(_make_percept(0.8, 0.85, 0.8, head_yaw=0.85, gaze_dist=0.70))
        assert c_sr.active_behavior == "scan_right"
        assert c_sr.head_yaw < -0.8

        _send_and_step(_make_percept(0.8, 0.85, 0.8, head_yaw=-0.85, gaze_dist=2.80))
        c_turn = _send_and_step(_make_percept(0.8, 0.85, 0.8, head_yaw=-0.85, gaze_dist=2.80))
        assert c_turn.active_behavior == "turn_right"
        assert c_turn.cmd_vx == 0.0
        assert c_turn.cmd_wz < 0.0

        # 4. Completamento svolta cardinale (-90°) -> walk
        c_after = _send_and_step(
            _make_percept(0.8, 2.8, 0.8, pose_yaw=-math.pi * 0.5, head_yaw=0.0, gaze_dist=2.8)
        )
        assert c_after.active_behavior == "walk"

        # 5. Target RGB vicino -> arrived
        c_arr = _send_and_step(
            _make_percept(1.0, 0.9, 1.0, target_det=True, target_yaw=0.0, target_dist=0.50)
        )
        assert c_arr.active_behavior == "arrived"
        assert c_arr.cmd_vx == 0.0 and c_arr.cmd_wz == 0.0

        # 6. Caduta -> emergency_stop True
        c_fall = _send_and_step(_make_percept(2.0, 2.0, 2.0, is_fallen=True))
        assert c_fall.active_behavior == "estop"
        assert c_fall.emergency_stop is True
        assert c_fall.cmd_vx == 0.0 and c_fall.cmd_wz == 0.0
    finally:
        probe.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
