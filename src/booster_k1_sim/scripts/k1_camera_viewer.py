#!/usr/bin/env python3
"""Visualizzatore ROS 2 leggero con due finestre separate: RGB e Depth camera."""

from __future__ import annotations

import argparse
import signal
import sys
import time
from collections.abc import Sequence

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtGui import QImage, QPixmap, QResizeEvent
from PyQt6.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget
from rclpy.node import Node
from sensor_msgs.msg import Image

INVALID_DEPTH_BGR: tuple[int, int, int] = (28, 22, 20)


def decode_depth_meters(msg: Image, bridge: CvBridge) -> np.ndarray:
    """Converte un messaggio Image depth (32FC1 in m o 16UC1 in mm) in float32 metri."""
    depth_raw = bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
    arr = np.asarray(depth_raw)
    if msg.encoding == "16UC1" or arr.dtype == np.uint16:
        depth_m = arr.astype(np.float32) * 0.001
        depth_m[arr == 0] = np.nan
        return depth_m
    return np.asarray(arr, dtype=np.float32)


def colorize_depth_image(
    depth_m: np.ndarray,
    d_min: float = 0.10,
    d_max: float = 6.50,
) -> tuple[np.ndarray, float | None]:
    """Colora una depth map in BGR (TURBO: vicino=caldo, lontano=freddo, invalido=scuro)."""
    if depth_m.ndim != 2 or depth_m.size == 0:
        return np.full((240, 320, 3), INVALID_DEPTH_BGR, dtype=np.uint8), None

    valid = np.isfinite(depth_m) & (depth_m > 0.0)
    span = max(1e-6, float(d_max) - float(d_min))
    depth_safe = np.where(valid, depth_m, np.float32(d_max))
    clipped = np.clip(depth_safe, np.float32(d_min), np.float32(d_max))
    norm = 1.0 - (clipped - np.float32(d_min)) / np.float32(span)
    gray = np.clip(np.round(norm * 255.0), 0.0, 255.0).astype(np.uint8)

    colored = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)
    colored[~valid] = INVALID_DEPTH_BGR

    h, w = depth_m.shape
    r0 = max(0, int(round(h * 0.45)))
    r1 = min(h, max(r0 + 1, int(round(h * 0.55))))
    c0 = max(0, int(round(w * 0.45)))
    c1 = min(w, max(c0 + 1, int(round(w * 0.55))))
    roi = depth_m[r0:r1, c0:c1]
    roi_valid = np.isfinite(roi) & (roi > 0.0)
    center_dist = float(np.median(roi[roi_valid])) if bool(np.any(roi_valid)) else None
    return colored, center_dist


class CameraStreamWindow(QWidget):
    """Finestra desktop indipendente e ridimensionabile per un singolo flusso immagine."""

    def __init__(self, title: str, topic: str, pos: tuple[int, int]) -> None:
        super().__init__()
        self._topic = topic
        self._raw_pixmap: QPixmap | None = None

        self.setWindowTitle(title)
        self.setMinimumSize(320, 260)
        self.resize(420, 342)
        self.move(pos[0], pos[1])
        self.setStyleSheet("background-color: #14161c; color: #e2e8f0;")

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        self._image_label = QLabel(self)
        self._image_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._image_label.setStyleSheet("background-color: #14161c;")
        layout.addWidget(self._image_label, stretch=1)

        self._status_label = QLabel(f"In attesa di {topic}...", self)
        self._status_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self._status_label.setFixedHeight(26)
        self._status_label.setStyleSheet(
            "background-color: #1e222b; color: #cbd5e1; font-size: 11px; padding: 2px 6px;"
        )
        layout.addWidget(self._status_label)

        placeholder = np.full((240, 320, 3), INVALID_DEPTH_BGR, dtype=np.uint8)
        cv2.putText(
            placeholder,
            "Waiting for stream...",
            (58, 124),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (203, 213, 225),
            1,
            cv2.LINE_AA,
        )
        self.update_frame(placeholder, is_rgb=False, status_text=f"In attesa di {topic}...")

    @property
    def raw_pixmap(self) -> QPixmap | None:
        """Restituisce l'ultima pixmap caricata a risoluzione nativa."""
        return self._raw_pixmap

    @property
    def status_text(self) -> str:
        """Restituisce il testo corrente della barra di stato."""
        return self._status_label.text()

    def _apply_scaled_pixmap(self) -> None:
        if self._raw_pixmap is None or self._raw_pixmap.isNull():
            return
        target = self._image_label.size()
        if target.width() <= 0 or target.height() <= 0:
            return
        scaled = self._raw_pixmap.scaled(
            target,
            Qt.AspectRatioMode.KeepAspectRatio,
            Qt.TransformationMode.SmoothTransformation,
        )
        self._image_label.setPixmap(scaled)

    def update_frame(
        self,
        image: np.ndarray,
        is_rgb: bool,
        status_text: str,
    ) -> None:
        """Aggiorna il frame mostrato nella finestra e la barra di stato."""
        buf = np.ascontiguousarray(image, dtype=np.uint8)
        h, w = buf.shape[:2]
        fmt = QImage.Format.Format_RGB888 if is_rgb else QImage.Format.Format_BGR888
        qimg = QImage(buf.data, w, h, int(buf.strides[0]), fmt)
        self._raw_pixmap = QPixmap.fromImage(qimg)
        self._status_label.setText(status_text)
        self._apply_scaled_pixmap()

    def resizeEvent(self, event: QResizeEvent | None) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._apply_scaled_pixmap()


class _FpsTracker:
    """Stima semplice e smussata del framerate dei messaggi in arrivo."""

    def __init__(self) -> None:
        self._last_time: float | None = None
        self._fps: float = 0.0

    def tick(self) -> float:
        now = time.monotonic()
        if self._last_time is not None:
            dt = now - self._last_time
            if dt > 1e-4:
                inst = 1.0 / dt
                self._fps = inst if self._fps <= 0.0 else (0.85 * self._fps + 0.15 * inst)
        self._last_time = now
        return self._fps


class CameraViewerNode(Node):
    """Nodo ROS 2 che riceve RGB e Depth e memorizza l'ultimo frame per la GUI PyQt6."""

    def __init__(
        self,
        rgb_topic: str = "/rgbd_camera/image",
        depth_topic: str = "/rgbd_camera/depth_image",
        min_depth: float = 0.10,
        max_depth: float = 6.50,
    ) -> None:
        super().__init__("k1_camera_viewer")
        self._bridge = CvBridge()
        self._rgb_topic = rgb_topic
        self._depth_topic = depth_topic
        self._min_depth = float(min_depth)
        self._max_depth = float(max_depth)

        self._rgb_fps = _FpsTracker()
        self._depth_fps = _FpsTracker()

        self._pending_rgb: tuple[np.ndarray, str] | None = None
        self._pending_depth: tuple[np.ndarray, str] | None = None

        self.create_subscription(Image, self._rgb_topic, self._on_rgb, 1)
        self.create_subscription(Image, self._depth_topic, self._on_depth, 1)

        self.get_logger().info(
            f"Camera viewer attivo: RGB={self._rgb_topic} | "
            f"Depth={self._depth_topic} ([{self._min_depth:.2f}, {self._max_depth:.2f}] m)"
        )

    def _on_rgb(self, msg: Image) -> None:
        rgb = np.array(self._bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8"), copy=True)
        fps = self._rgb_fps.tick()
        h, w = rgb.shape[:2]
        status = f"{self._rgb_topic} | {w}x{h} | {fps:.1f} FPS"
        self._pending_rgb = (rgb, status)

    def _on_depth(self, msg: Image) -> None:
        depth_m = decode_depth_meters(msg, self._bridge)
        colored, center_dist = colorize_depth_image(
            depth_m,
            d_min=self._min_depth,
            d_max=self._max_depth,
        )
        fps = self._depth_fps.tick()
        h, w = depth_m.shape[:2]
        dist_str = f"{center_dist:.2f} m" if center_dist is not None else "inf"
        status = (
            f"{self._depth_topic} | {w}x{h} | {fps:.1f} FPS | "
            f"centro: {dist_str} | range: {self._min_depth:.1f}-{self._max_depth:.1f} m"
        )
        self._pending_depth = (colored, status)

    def pop_pending_rgb(self) -> tuple[np.ndarray, str] | None:
        """Restituisce e consuma l'ultimo frame RGB pronto per il rendering."""
        item = self._pending_rgb
        self._pending_rgb = None
        return item

    def pop_pending_depth(self) -> tuple[np.ndarray, str] | None:
        """Restituisce e consuma l'ultimo frame Depth colorato pronto per il rendering."""
        item = self._pending_depth
        self._pending_depth = None
        return item


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Esegue il parsing degli argomenti CLI ignorando gli argomenti ROS (--ros-args)."""
    raw = list(sys.argv if argv is None else argv)
    clean_argv = rclpy.utilities.remove_ros_args(args=raw)
    parser = argparse.ArgumentParser(
        description="Apre due finestre separate per RGB e Depth camera del Booster K1."
    )
    parser.add_argument(
        "--rgb-topic",
        default="/rgbd_camera/image",
        help="Topic ROS 2 immagine RGB (default: /rgbd_camera/image).",
    )
    parser.add_argument(
        "--depth-topic",
        default="/rgbd_camera/depth_image",
        help="Topic ROS 2 immagine Depth (default: /rgbd_camera/depth_image).",
    )
    parser.add_argument(
        "--min-depth",
        type=float,
        default=0.10,
        help="Distanza minima scala colori depth [m] (default: 0.10).",
    )
    parser.add_argument(
        "--max-depth",
        type=float,
        default=6.50,
        help="Distanza massima scala colori depth [m] (default: 6.50).",
    )
    return parser.parse_args(clean_argv[1:])


def main(argv: Sequence[str] | None = None) -> int:
    """Avvia il nodo ROS 2 e le due finestre PyQt6 (RGB e Depth)."""
    raw_argv = list(sys.argv if argv is None else argv)
    args = parse_args(raw_argv)

    stop_requested = False

    def _on_signal(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    rclpy.init(args=raw_argv, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    app = QApplication(raw_argv)
    app.setQuitOnLastWindowClosed(True)

    node = CameraViewerNode(
        rgb_topic=args.rgb_topic,
        depth_topic=args.depth_topic,
        min_depth=args.min_depth,
        max_depth=args.max_depth,
    )
    rgb_win = CameraStreamWindow(
        title=f"Booster K1 — RGB ({args.rgb_topic})",
        topic=args.rgb_topic,
        pos=(40, 50),
    )
    depth_win = CameraStreamWindow(
        title=f"Booster K1 — Depth ({args.depth_topic})",
        topic=args.depth_topic,
        pos=(40, 425),
    )
    rgb_win.show()
    depth_win.show()

    def _poll_ros() -> None:
        if stop_requested or not rclpy.ok():
            app.quit()
            return
        for _ in range(4):
            rclpy.spin_once(node, timeout_sec=0.0)
        rgb_item = node.pop_pending_rgb()
        if rgb_item is not None:
            rgb_win.update_frame(rgb_item[0], is_rgb=True, status_text=rgb_item[1])
        depth_item = node.pop_pending_depth()
        if depth_item is not None:
            depth_win.update_frame(depth_item[0], is_rgb=False, status_text=depth_item[1])

    timer = QTimer()
    timer.timeout.connect(_poll_ros)
    timer.start(33)

    exit_code = 0
    try:
        exit_code = app.exec()
    finally:
        timer.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return int(exit_code)


if __name__ == "__main__":
    raise SystemExit(main())
