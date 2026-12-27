"""Test unitari e ROS 2 (PyQt6 offscreen) per k1_camera_viewer.py."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2")
rclpy = pytest.importorskip("rclpy")
cv_bridge = pytest.importorskip("cv_bridge")
QtWidgets = pytest.importorskip("PyQt6.QtWidgets")

from sensor_msgs.msg import Image  # noqa: E402

ROOT_DIR = Path(__file__).resolve().parent.parent


def _load_viewer_module():
    script_path = ROOT_DIR / "src" / "booster_k1_sim" / "scripts" / "k1_camera_viewer.py"
    spec = importlib.util.spec_from_file_location("k1_camera_viewer", script_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_decode_depth_meters_32fc1_and_16uc1() -> None:
    """Verifica decodifica depth da 32FC1 (metri) e 16UC1 (mm -> metri con 0 -> NaN)."""
    mod = _load_viewer_module()
    bridge = cv_bridge.CvBridge()

    arr_f = np.array([[0.5, 1.25], [np.inf, np.nan]], dtype=np.float32)
    msg_f = bridge.cv2_to_imgmsg(arr_f, encoding="32FC1")
    out_f = mod.decode_depth_meters(msg_f, bridge)
    assert out_f.dtype == np.float32
    assert np.isclose(out_f[0, 0], 0.5)
    assert np.isclose(out_f[0, 1], 1.25)
    assert np.isinf(out_f[1, 0])
    assert np.isnan(out_f[1, 1])

    arr_u = np.array([[0, 1500], [3200, 500]], dtype=np.uint16)
    msg_u = bridge.cv2_to_imgmsg(arr_u, encoding="16UC1")
    out_u = mod.decode_depth_meters(msg_u, bridge)
    assert out_u.dtype == np.float32
    assert np.isnan(out_u[0, 0])
    assert np.isclose(out_u[0, 1], 1.5)
    assert np.isclose(out_u[1, 0], 3.2)
    assert np.isclose(out_u[1, 1], 0.5)


def test_colorize_depth_handles_inf_nan_and_center_distance() -> None:
    """Verifica colorizzazione TURBO su valori finiti, +inf (cielo) e NaN."""
    mod = _load_viewer_module()

    depth = np.full((240, 320), 2.0, dtype=np.float32)
    depth[0:60, :] = np.inf
    depth[60:80, :] = np.nan
    depth[100:140, 0:80] = 0.25  # vicino
    depth[100:140, 240:320] = 6.0  # lontano

    colored, center_dist = mod.colorize_depth_image(depth, d_min=0.10, d_max=6.50)
    assert colored.shape == (240, 320, 3)
    assert colored.dtype == np.uint8
    assert center_dist is not None and np.isclose(center_dist, 2.0, atol=1e-4)

    # Pixel cielo (+inf) e NaN devono avere sfondo scuro fisso
    assert tuple(int(c) for c in colored[10, 160]) == mod.INVALID_DEPTH_BGR
    assert tuple(int(c) for c in colored[70, 160]) == mod.INVALID_DEPTH_BGR

    # Vicino e lontano devono avere colori ben distinti
    near_px = colored[120, 40].astype(np.int16)
    far_px = colored[120, 280].astype(np.int16)
    assert int(np.sum(np.abs(near_px - far_px))) > 100

    # Immagine tutta invalida -> center_dist None
    all_inf = np.full((20, 20), np.inf, dtype=np.float32)
    _, none_dist = mod.colorize_depth_image(all_inf)
    assert none_dist is None


def test_parse_args_strips_ros_args() -> None:
    """Verifica che parse_args ignori --ros-args passati da ros2 launch."""
    mod = _load_viewer_module()
    args = mod.parse_args(
        [
            "k1_camera_viewer.py",
            "--min-depth",
            "0.2",
            "--max-depth",
            "5.0",
            "--ros-args",
            "-p",
            "use_sim_time:=true",
        ]
    )
    assert args.rgb_topic == "/rgbd_camera/image"
    assert args.depth_topic == "/rgbd_camera/depth_image"
    assert np.isclose(args.min_depth, 0.2)
    assert np.isclose(args.max_depth, 5.0)


def test_dual_camera_windows_receive_rgb_and_depth(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verifica apertura e aggiornamento delle 2 finestre separate RGB e Depth (offscreen)."""
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")

    mod = _load_viewer_module()
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    rclpy.init()
    node = mod.CameraViewerNode(
        rgb_topic="/test_viewer/rgb",
        depth_topic="/test_viewer/depth",
    )
    pub_node = rclpy.create_node("test_camera_viewer_pub")
    rgb_pub = pub_node.create_publisher(Image, "/test_viewer/rgb", 1)
    depth_pub = pub_node.create_publisher(Image, "/test_viewer/depth", 1)
    rgb_win = mod.CameraStreamWindow("Test RGB", "/test_viewer/rgb", pos=(40, 50))
    depth_win = mod.CameraStreamWindow("Test Depth", "/test_viewer/depth", pos=(40, 425))

    try:
        assert rgb_win is not depth_win
        assert rgb_win.windowTitle() == "Test RGB"
        assert depth_win.windowTitle() == "Test Depth"

        rgb_img = np.zeros((240, 320, 3), dtype=np.uint8)
        rgb_img[:, :, 0] = 255  # rosso puro
        rgb_msg = Image()
        rgb_msg.height = 240
        rgb_msg.width = 320
        rgb_msg.encoding = "rgb8"
        rgb_msg.step = 320 * 3
        rgb_msg.data = rgb_img.tobytes()

        depth_arr = np.full((240, 320), 1.8, dtype=np.float32)
        depth_arr[0:30, :] = np.inf
        depth_msg = Image()
        depth_msg.height = 240
        depth_msg.width = 320
        depth_msg.encoding = "32FC1"
        depth_msg.step = 320 * 4
        depth_msg.data = depth_arr.tobytes()

        rgb_item = None
        depth_item = None
        for _ in range(30):
            if rgb_item is None:
                rgb_pub.publish(rgb_msg)
            if depth_item is None:
                depth_pub.publish(depth_msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            if rgb_item is None:
                rgb_item = node.pop_pending_rgb()
            if depth_item is None:
                depth_item = node.pop_pending_depth()
            if rgb_item is not None and depth_item is not None:
                break

        assert rgb_item is not None
        assert depth_item is not None

        rgb_win.update_frame(rgb_item[0], is_rgb=True, status_text=rgb_item[1])
        depth_win.update_frame(depth_item[0], is_rgb=False, status_text=depth_item[1])
        app.processEvents()

        assert rgb_win.raw_pixmap is not None and not rgb_win.raw_pixmap.isNull()
        assert depth_win.raw_pixmap is not None and not depth_win.raw_pixmap.isNull()
        assert "320x240" in rgb_win.status_text
        assert "centro: 1.80 m" in depth_win.status_text
    finally:
        rgb_win.close()
        depth_win.close()
        pub_node.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
