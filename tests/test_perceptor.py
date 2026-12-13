"""Unit test e test ROS 2 per Perceptor (depth 3D, sicurezza, watchdog, 16UC1)."""

from __future__ import annotations

import math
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

from sensor_msgs.msg import Image  # noqa: E402

from booster_k1_interfaces.msg import ActuationMiddle, BrainCommand, Percepts  # noqa: E402
from perceptor import (  # noqa: E402
    CAM_FIXED_PITCH,
    CAM_HFOV,
    Perceptor,
    _calcolo_distanze_settori,
    _quaternione_a_eulero,
)


def _synthetic_ground_depth(
    width: int = 320,
    height: int = 240,
    head_yaw: float = 0.0,
    head_pitch: float = 0.0,
    com_height: float = 0.54,
    wall_dist_x: float | None = None,
    wall_max_z: float = 0.35,
    box_center: tuple[float, float, float, float] | None = None,
) -> np.ndarray:
    """Genera una depth map sintetica di pavimento z_world=0 + eventuale muro o box."""
    fx = (width * 0.5) / math.tan(CAM_HFOV * 0.5)
    cx = width * 0.5
    cy = height * 0.5
    u = (np.arange(width, dtype=np.float64) - cx) / fx
    v = (np.arange(height, dtype=np.float64) - cy) / fx
    uu, vv = np.meshgrid(u, v)

    # Direzione raggio nel frame camera (+X avanti, +Y sinistra, +Z alto)
    rx_cam = np.ones_like(uu)
    ry_cam = -uu
    rz_cam = -vv

    # Rotazione camera -> aahead_pitch_link -> aahead_yaw_link -> trunk
    total_pitch = CAM_FIXED_PITCH + head_pitch
    cp, sp = math.cos(total_pitch), math.sin(total_pitch)
    rx1 = cp * rx_cam + sp * rz_cam
    ry1 = ry_cam
    rz1 = -sp * rx_cam + cp * rz_cam

    cyw, syw = math.cos(head_yaw), math.sin(head_yaw)
    rx_body = cyw * rx1 - syw * ry1
    ry_body = syw * rx1 + cyw * ry1
    rz_body = rz1

    # Origine ottica nel frame world (trunk allineato, a quota com_height)
    px_p, py_p, pz_p = 0.053617, -0.0115, 0.10231
    chp, shp = math.cos(head_pitch), math.sin(head_pitch)
    ox1 = chp * px_p + shp * pz_p
    oy1 = py_p
    oz1 = -shp * px_p + chp * pz_p + 0.033
    ox = cyw * ox1 - syw * oy1 + 0.0056
    oy = syw * ox1 + cyw * oy1
    oz = com_height + oz1 + 0.2149

    depth = np.full((height, width), 10.0, dtype=np.float32)

    # Intersezione con il pavimento z = 0
    ground_mask = rz_body < -1e-4
    t_ground = -oz / np.where(ground_mask, rz_body, -1.0)
    valid_ground = ground_mask & (t_ground > 0.15) & (t_ground < 10.0)
    depth[valid_ground] = t_ground[valid_ground].astype(np.float32)

    # Eventuale muro verticale davanti a x = wall_dist_x alto [0, wall_max_z]
    if wall_dist_x is not None:
        mask_x = rx_body > 1e-4
        t_wall = (wall_dist_x - ox) / np.where(mask_x, rx_body, 1.0)
        z_hit = oz + t_wall * rz_body
        hit = mask_x & (t_wall > 0.15) & (z_hit >= 0.0) & (z_hit <= wall_max_z)
        depth[hit] = np.minimum(depth[hit], t_wall[hit].astype(np.float32))

    # Eventuale pilastro stretto (x_target, y_min, y_max, z_max)
    if box_center is not None:
        bx, y_min, y_max, z_max = box_center
        mask_x = rx_body > 1e-4
        t_box = (bx - ox) / np.where(mask_x, rx_body, 1.0)
        y_hit = oy + t_box * ry_body
        z_hit = oz + t_box * rz_body
        hit = (
            mask_x
            & (t_box > 0.15)
            & (y_hit >= y_min)
            & (y_hit <= y_max)
            & (z_hit >= 0.0)
            & (z_hit <= z_max)
        )
        depth[hit] = np.minimum(depth[hit], t_box[hit].astype(np.float32))

    return depth


def test_quaternione_a_eulero_guards() -> None:
    """Verifica gestione quaternione nullo, quasi-nullo, NaN/inf e rotazione nota."""
    assert _quaternione_a_eulero(0.0, 0.0, 0.0, 0.0) == (0.0, 0.0, 0.0)
    assert _quaternione_a_eulero(1e-10, 0.0, 0.0, 0.0) == (0.0, 0.0, 0.0)
    assert _quaternione_a_eulero(float("nan"), 0.0, 0.0, 1.0) == (0.0, 0.0, 0.0)
    assert _quaternione_a_eulero(float("inf"), 0.0, 0.0, 1.0) == (0.0, 0.0, 0.0)

    r, p, y = _quaternione_a_eulero(0.0, 0.0, math.sin(0.25), math.cos(0.25))
    assert np.isclose(r, 0.0, atol=1e-6)
    assert np.isclose(p, 0.0, atol=1e-6)
    assert np.isclose(y, 0.5, atol=1e-6)


def test_depth_3d_ignores_ground_detects_low_wall_and_protects_shoulders() -> None:
    """Verifica filtraggio pavimento con testa bassa, muri bassi e corridoio spalle."""
    # 1. Pavimento libero sia a testa dritta sia inclinata verso il basso (+0.60 rad)
    d_flat_0 = _synthetic_ground_depth(head_pitch=0.0)
    assert _calcolo_distanze_settori(d_flat_0, head_pitch=0.0) == (10.0, 10.0, 10.0)

    d_flat_down = _synthetic_ground_depth(head_pitch=0.60)
    assert _calcolo_distanze_settori(d_flat_down, head_pitch=0.60) == (10.0, 10.0, 10.0)

    # 2. Muro basso alto 0.35 m a x=0.80 m (era invisibile sotto riga 115!)
    d_wall = _synthetic_ground_depth(wall_dist_x=0.80, wall_max_z=0.35)
    dl, dc, dr = _calcolo_distanze_settori(d_wall)
    assert 0.72 <= dc <= 0.92
    assert dl < 2.0 and dr < 2.0

    # 3. Ostacolo stretto davanti alla spalla sinistra (y=+0.18 m, x=0.50 m)
    d_shoulder = _synthetic_ground_depth(box_center=(0.50, 0.14, 0.21, 0.80))
    dl_s, dc_s, dr_s = _calcolo_distanze_settori(d_shoulder)
    assert 0.45 <= dc_s <= 0.62
    assert dl_s == 10.0 and dr_s == 10.0


def test_perceptor_16uc1_instant_brake_vy_head_yaw_and_watchdogs(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verifica 16UC1, frenata istantanea, blocco vy/head_yaw e watchdog depth/commands."""
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()

    node = Perceptor(cmd_timeout_s=0.10, depth_timeout_s=0.10)
    probe = rclpy.create_node("test_perceptor_probe")
    percepts_list: list[Percepts] = []
    act_list: list[ActuationMiddle] = []
    probe.create_subscription(Percepts, "/robot/percepts", percepts_list.append, 10)
    probe.create_subscription(ActuationMiddle, "/robot/actuation_middle", act_list.append, 10)

    def _make_16uc1(depth_m: np.ndarray) -> Image:
        mm = np.clip(np.round(depth_m * 1000.0), 0.0, 65535.0).astype(np.uint16)
        msg = Image()
        msg.height = int(depth_m.shape[0])
        msg.width = int(depth_m.shape[1])
        msg.encoding = "16UC1"
        msg.step = int(depth_m.shape[1]) * 2
        msg.data = mm.tobytes()
        return msg

    try:
        # 1. Depth assente all'avvio -> avanzamento e vy bloccati per sicurezza (Bug #7)
        cmd = BrainCommand()
        cmd.cmd_vx = 0.5
        cmd.cmd_vy = 0.2
        cmd.enable_obstacle_slowdown = True
        node._on_commands(cmd)
        node.step()
        for _ in range(15):
            rclpy.spin_once(probe, timeout_sec=0.01)
        assert act_list[-1].vx == 0.0
        assert act_list[-1].vy == 0.0

        # 2. Arriva depth 16UC1 libera -> robot accelera normalmente
        node._on_depth_image(_make_16uc1(_synthetic_ground_depth()))
        node._on_commands(cmd)
        node.step()
        for _ in range(15):
            rclpy.spin_once(probe, timeout_sec=0.01)
        assert act_list[-1].vx > 0.05

        # 3. Ostacolo improvviso sotto stop_dist (0.35 m) -> freno istantaneo a 0.0 (Bug #3a)
        node._vx_filt = 0.45
        node._on_depth_image(
            _make_16uc1(_synthetic_ground_depth(wall_dist_x=0.35, wall_max_z=0.90))
        )
        node._on_commands(cmd)
        node.step()
        for _ in range(15):
            rclpy.spin_once(probe, timeout_sec=0.01)
        assert act_list[-1].vx == 0.0

        # 4. Testa girata lateralmente (>= 0.85 rad) -> avanzamento vx bloccato (Bug #3c)
        node._vx_filt = 0.30
        node._head_yaw = 0.90
        node._on_depth_image(_make_16uc1(_synthetic_ground_depth(head_yaw=0.90)))
        cmd_head = BrainCommand()
        cmd_head.cmd_vx = 0.4
        cmd_head.head_yaw = 0.90
        cmd_head.enable_obstacle_slowdown = True
        node._on_commands(cmd_head)
        node.step()
        for _ in range(15):
            rclpy.spin_once(probe, timeout_sec=0.01)
        assert act_list[-1].vx == 0.0
        node._head_yaw = 0.0

        # 5. Scatto watchdog BrainCommand dopo 0.12 s (Bug #2)
        node._vx_filt = 0.40
        time.sleep(0.12)
        node._on_depth_image(_make_16uc1(_synthetic_ground_depth()))
        node.step()
        for _ in range(15):
            rclpy.spin_once(probe, timeout_sec=0.01)
        assert act_list[-1].vx == 0.0
        assert node._cmd_timed_out is True
    finally:
        probe.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
