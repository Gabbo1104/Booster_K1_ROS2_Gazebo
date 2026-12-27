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
    _calcolo_profondita_sguardo,
    _quaternione_a_eulero,
    _rileva_target_rosso_hsv,
    _rileva_vicolo_cieco_frontale,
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


def test_perceptor_passive_rgb_subscription(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verifica acquisizione passiva RGB su /rgbd_camera/image senza alterare percept/actuation."""
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    rclpy.init()

    node = Perceptor()
    pub_node = rclpy.create_node("test_perceptor_rgb_pub")
    rgb_pub = pub_node.create_publisher(Image, "/rgbd_camera/image", 1)

    try:
        assert node._has_rgb is False
        assert node._last_rgb is None
        assert node._last_rgb_time is None

        # Frame BGR blu puro [255, 0, 0] -> deve essere salvato come RGB [0, 0, 255]
        bgr = np.zeros((240, 320, 3), dtype=np.uint8)
        bgr[:, :, 0] = 255
        msg = Image()
        msg.height = 240
        msg.width = 320
        msg.encoding = "bgr8"
        msg.step = 320 * 3
        msg.data = bgr.tobytes()

        rgb_pub.publish(msg)
        for _ in range(20):
            if node._has_rgb:
                break
            rgb_pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)

        assert node._has_rgb is True
        assert node._last_rgb is not None
        assert node._last_rgb.shape == (240, 320, 3)
        assert node._last_rgb.dtype == np.uint8
        assert tuple(int(c) for c in node._last_rgb[120, 160]) == (0, 0, 255)
        assert node._last_rgb_time is not None

        # Le distanze ostacoli restano invariate (solo depth camera le aggiorna)
        assert (node._dist_left, node._dist_center, node._dist_right) == (10.0, 10.0, 10.0)
    finally:
        pub_node.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_gaze_depth_cross_corridor_and_red_target_hsv() -> None:
    """Verifica profondita' sguardo a ±90° e rilevamento sfera rossa HSV + depth."""
    # Corridoio laterale sinistro aperto, destro chiuso a y = -0.68 m
    w, h = 320, 240
    fx = (w * 0.5) / math.tan(CAM_HFOV * 0.5)
    cx, cy = w * 0.5, h * 0.5
    u = (np.arange(w, dtype=np.float64) - cx) / fx
    v = (np.arange(h, dtype=np.float64) - cy) / fx
    uu, vv = np.meshgrid(u, v)

    def _side_wall_depth(head_yaw: float, wall_y: float | None) -> np.ndarray:
        d = _synthetic_ground_depth(head_yaw=head_yaw)
        if wall_y is None:
            return d
        cp, sp = math.cos(CAM_FIXED_PITCH), math.sin(CAM_FIXED_PITCH)
        rx1 = cp * np.ones_like(uu) + sp * (-vv)
        ry1 = -uu
        rz1 = -sp * np.ones_like(uu) + cp * (-vv)
        cyw, syw = math.cos(head_yaw), math.sin(head_yaw)
        ry_body = syw * rx1 + cyw * ry1
        rz_body = rz1
        oy = syw * 0.053617 + cyw * (-0.0115)
        oz = 0.54 + 0.10231 + 0.033 + 0.2149
        mask = (ry_body < -1e-4) if wall_y < 0 else (ry_body > 1e-4)
        t_hit = (wall_y - oy) / np.where(mask, ry_body, 1.0)
        z_hit = oz + t_hit * rz_body
        hit = mask & (t_hit > 0.15) & (z_hit >= 0.05) & (z_hit <= 1.20)
        d[hit] = np.minimum(d[hit], t_hit[hit].astype(np.float32))
        return d

    d_left_open = _side_wall_depth(head_yaw=0.90, wall_y=None)
    assert _calcolo_profondita_sguardo(d_left_open, head_yaw=0.90) > 2.5

    d_right_closed = _side_wall_depth(head_yaw=-0.90, wall_y=-0.68)
    gaze_r = _calcolo_profondita_sguardo(d_right_closed, head_yaw=-0.90)
    assert 0.55 <= gaze_r <= 0.82

    # Rilevamento HSV target rosso su sfondo blu/grigio + depth uniforme 2.0 m
    rgb = np.full((h, w, 3), (80, 120, 160), dtype=np.uint8)
    rgb[110:136, 148:174] = (240, 20, 20)
    depth_2m = np.full((h, w), 2.0, dtype=np.float32)
    det, (tx, ty, _tz), bearing, dist = _rileva_target_rosso_hsv(rgb, depth_2m)
    assert det is True
    assert 1.7 <= tx <= 2.3
    assert abs(ty) < 0.25
    assert abs(bearing) < 0.15
    assert 1.7 <= dist <= 2.3

    # Immagine senza rosso -> non rilevato
    rgb_blue = np.full((h, w, 3), (40, 90, 220), dtype=np.uint8)
    det_no, _, _, _ = _rileva_target_rosso_hsv(rgb_blue, depth_2m)
    assert det_no is False


def test_dead_end_tunnel_detection() -> None:
    """Verifica rilevamento vicolo cieco chiuso sui 3 lati vs curva a L e corridoio aperto."""
    w, h = 320, 240
    fx = (w * 0.5) / math.tan(CAM_HFOV * 0.5)
    cx, cy = w * 0.5, h * 0.5
    u = (np.arange(w, dtype=np.float64) - cx) / fx
    v = (np.arange(h, dtype=np.float64) - cy) / fx
    uu, vv = np.meshgrid(u, v)

    cp, sp = math.cos(CAM_FIXED_PITCH), math.sin(CAM_FIXED_PITCH)
    rx = cp * np.ones_like(uu) + sp * (-vv)
    ry = -uu
    rz = -sp * np.ones_like(uu) + cp * (-vv)
    ox, oy = 0.053617, -0.0115
    oz = 0.54 + 0.10231 + 0.033 + 0.2149

    def _box_depth(x_end: float | None, left_closed: bool, right_closed: bool) -> np.ndarray:
        d = _synthetic_ground_depth()
        if x_end is not None:
            m = rx > 1e-4
            t = (x_end - ox) / np.where(m, rx, 1.0)
            y_hit = oy + t * ry
            z_hit = oz + t * rz
            hit = m & (t > 0.15) & (np.abs(y_hit) <= 0.72) & (z_hit >= 0.0) & (z_hit <= 1.20)
            d[hit] = np.minimum(d[hit], t[hit].astype(np.float32))
        if left_closed:
            m = ry > 1e-4
            t = (0.68 - oy) / np.where(m, ry, 1.0)
            x_hit = ox + t * rx
            z_hit = oz + t * rz
            x_max = x_end if x_end is not None else 6.0
            hit = (
                m
                & (t > 0.15)
                & (x_hit >= 0.20)
                & (x_hit <= x_max)
                & (z_hit >= 0.0)
                & (z_hit <= 1.20)
            )
            d[hit] = np.minimum(d[hit], t[hit].astype(np.float32))
        if right_closed:
            m = ry < -1e-4
            t = (-0.68 - oy) / np.where(m, ry, 1.0)
            x_hit = ox + t * rx
            z_hit = oz + t * rz
            x_max = x_end if x_end is not None else 6.0
            hit = (
                m
                & (t > 0.15)
                & (x_hit >= 0.20)
                & (x_hit <= x_max)
                & (z_hit >= 0.0)
                & (z_hit <= 1.20)
            )
            d[hit] = np.minimum(d[hit], t[hit].astype(np.float32))
        return d

    # 1. Vicolo cieco sigillato (parete di fondo a 2.18 m + entrambi i lati chiusi) -> True
    d_dead = _box_depth(x_end=2.18, left_closed=True, right_closed=True)
    assert _rileva_vicolo_cieco_frontale(d_dead) is True

    # 2. Curva a L (sinistra aperta) -> False
    d_lturn = _box_depth(x_end=2.18, left_closed=False, right_closed=True)
    assert _rileva_vicolo_cieco_frontale(d_lturn) is False

    # 3. Corridoio aperto lungo -> False
    d_open = _box_depth(x_end=None, left_closed=True, right_closed=True)
    assert _rileva_vicolo_cieco_frontale(d_open) is False
