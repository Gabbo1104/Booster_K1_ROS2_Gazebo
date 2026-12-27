"""
Perception layer of the trhree layer control

Recevies:
       - raw sensor data from the robot_body ( hardware controller ....)
       - commands from the brain to actuate
Produces:
       - perception for the brain
       - raw actuations commands for the robot body ( hardware )
"""

from __future__ import annotations

import argparse
import math
import signal
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.parameter import Parameter
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image

from booster_k1_interfaces.msg import ActuationMiddle, BrainCommand, Percepts, RobotSensors

# Limiti fisici di velocita' e angoli testa (coerenti con robot_agent.py e URDF)
VX_MIN: float = -0.3
VX_MAX: float = 1.6
VX_APPROACH_CAP: float = 1.20
VY_MAX: float = 0.3
WZ_MAX: float = 1.8
HEAD_YAW_MAX: float = 1.012
HEAD_PITCH_MIN: float = -0.314
HEAD_PITCH_MAX: float = 0.794

# Parametri geometrici camera RGB-D URDF (320x240, HFOV 1.8326 rad, tilt fisso 15.16 deg)
CAM_HFOV: float = 1.8326
CAM_FIXED_PITCH: float = 0.264592
BODY_HALF_CORRIDOR: float = 0.22


# Funzione per trasformare un quaternione in un angolo di eulero (Roll, Pitch, Yaw)
def _quaternione_a_eulero(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    # Sezione di controllo per evitare errori in SciPy (zero norm, NaN o inf)
    if not (math.isfinite(qx) and math.isfinite(qy) and math.isfinite(qz) and math.isfinite(qw)):
        return 0.0, 0.0, 0.0
    controllo = (qx * qx) + (qy * qy) + (qz * qz) + (qw * qw)
    if controllo < 1e-12:
        return 0.0, 0.0, 0.0

    # Sezione del calcolo con la funzione di SciPy
    r, p, y = Rotation.from_quat([qx, qy, qz, qw]).as_euler("xyz", degrees=False)
    return float(r), float(p), float(y)


def _calcolo_distanze_settori(
    depth_m: np.ndarray,
    row_min: int = 0,
    row_max: int = 240,
    d_min: float = 0.15,
    d_max: float = 10.0,
    head_yaw: float = 0.0,
    head_pitch: float = 0.0,
    trunk_roll: float = 0.0,
    trunk_pitch: float = 0.0,
    com_height: float = 0.54,
    z_min: float = 0.10,
    z_max: float = 1.30,
) -> tuple[float, float, float]:
    # Controllo di sicurezza per l'immagine 2D
    if depth_m.ndim != 2 or depth_m.shape[0] < 1 or depth_m.shape[1] < 3:
        return d_max, d_max, d_max

    h_img, w_img = depth_m.shape
    r_start = max(0, row_min)
    r_end = min(h_img, row_max)
    if r_end <= r_start:
        return d_max, d_max, d_max
    roi = depth_m[r_start:r_end, :]
    valid_roi = np.isfinite(roi) & (roi >= d_min) & (roi < d_max - 1e-3)
    roi_safe = np.where(valid_roi, roi, np.float32(0.0))

    # Deproiezione 3D completa in frame camera (+X avanti, +Y sinistra, +Z alto)
    fx = (w_img * 0.5) / math.tan(CAM_HFOV * 0.5)
    fy = fx
    cx = w_img * 0.5
    cy = h_img * 0.5
    u_norm = ((np.arange(w_img, dtype=np.float32) - cx) / fx)[np.newaxis, :]
    v_norm = ((np.arange(r_start, r_end, dtype=np.float32) - cy) / fy)[:, np.newaxis]

    x_cam = roi_safe
    y_cam = -u_norm * roi_safe
    z_cam = -v_norm * roi_safe

    # Trasformazione cinematica camera -> aahead_pitch_link -> aahead_yaw_link -> trunk
    cos_c, sin_c = math.cos(CAM_FIXED_PITCH), math.sin(CAM_FIXED_PITCH)
    x_p = cos_c * x_cam + sin_c * z_cam + 0.053617
    y_p = y_cam - 0.0115
    z_p = -sin_c * x_cam + cos_c * z_cam + 0.10231

    cos_p, sin_p = math.cos(head_pitch), math.sin(head_pitch)
    x1 = cos_p * x_p + sin_p * z_p
    y1 = y_p
    z1 = -sin_p * x_p + cos_p * z_p + 0.033

    cos_y, sin_y = math.cos(head_yaw), math.sin(head_yaw)
    x_body = cos_y * x1 - sin_y * y1 + 0.0056
    y_body = sin_y * x1 + cos_y * y1
    z_body = z1 + 0.2149

    # Quota dal suolo compensando assetto IMU (roll/pitch) e altezza tronco
    h_trunk = com_height if com_height > 0.15 else 0.54
    rot_rp = Rotation.from_euler("xyz", [trunk_roll, trunk_pitch, 0.0], degrees=False).as_matrix()
    r2 = rot_rp[2, :]
    z_world = h_trunk + float(r2[0]) * x_body + float(r2[1]) * y_body + float(r2[2]) * z_body

    d_planar = np.hypot(x_body, y_body)
    valid_base = (
        valid_roi
        & (x_body > 0.05)
        & (d_planar >= d_min)
        & (d_planar <= d_max)
        & (z_world >= z_min)
        & (z_world <= z_max)
    )

    # 3 settori nel frame del corpo (il settore centrale garantisce almeno la larghezza spalle)
    half_w = np.maximum(BODY_HALF_CORRIDOR, 0.315 * x_body)
    sector_masks = (
        valid_base & (y_body > half_w),
        valid_base & (np.abs(y_body) <= half_w),
        valid_base & (y_body < -half_w),
    )

    distanze: list[float] = []
    for mask in sector_masks:
        if int(np.count_nonzero(mask)) < 8:
            distanze.append(float(d_max))
        else:
            distanze.append(float(np.percentile(d_planar[mask], 5.0)))

    return distanze[0], distanze[1], distanze[2]


def _calcolo_profondita_sguardo(
    depth_m: np.ndarray,
    d_min: float = 0.15,
    d_max: float = 10.0,
    head_yaw: float = 0.0,
    head_pitch: float = 0.0,
    trunk_roll: float = 0.0,
    trunk_pitch: float = 0.0,
    com_height: float = 0.54,
    z_min: float = 0.10,
    z_max: float = 1.30,
) -> float:
    """Misura la profondita' libera lungo la direzione in cui sta guardando la testa."""
    if depth_m.ndim != 2 or depth_m.shape[0] < 1 or depth_m.shape[1] < 3:
        return float(d_max)

    h_img, w_img = depth_m.shape
    valid_roi = np.isfinite(depth_m) & (depth_m >= d_min) & (depth_m < d_max - 1e-3)
    roi_safe = np.where(valid_roi, depth_m, np.float32(0.0))

    fx = (w_img * 0.5) / math.tan(CAM_HFOV * 0.5)
    fy = fx
    cx = w_img * 0.5
    cy = h_img * 0.5
    u_norm = ((np.arange(w_img, dtype=np.float32) - cx) / fx)[np.newaxis, :]
    v_norm = ((np.arange(h_img, dtype=np.float32) - cy) / fy)[:, np.newaxis]

    x_cam = roi_safe
    y_cam = -u_norm * roi_safe
    z_cam = -v_norm * roi_safe

    cos_c, sin_c = math.cos(CAM_FIXED_PITCH), math.sin(CAM_FIXED_PITCH)
    x_p = cos_c * x_cam + sin_c * z_cam + 0.053617
    y_p = y_cam - 0.0115
    z_p = -sin_c * x_cam + cos_c * z_cam + 0.10231

    cos_p, sin_p = math.cos(head_pitch), math.sin(head_pitch)
    x1 = cos_p * x_p + sin_p * z_p
    y1 = y_p
    z1 = -sin_p * x_p + cos_p * z_p + 0.033

    cos_y, sin_y = math.cos(head_yaw), math.sin(head_yaw)
    x_body = cos_y * x1 - sin_y * y1 + 0.0056
    y_body = sin_y * x1 + cos_y * y1
    z_body = z1 + 0.2149

    h_trunk = com_height if com_height > 0.15 else 0.54
    rot_rp = Rotation.from_euler("xyz", [trunk_roll, trunk_pitch, 0.0], degrees=False).as_matrix()
    r2 = rot_rp[2, :]
    z_world = h_trunk + float(r2[0]) * x_body + float(r2[1]) * y_body + float(r2[2]) * z_body

    d_planar = np.hypot(x_body, y_body)
    valid_obs = (
        valid_roi
        & (d_planar >= d_min)
        & (d_planar <= d_max)
        & (z_world >= z_min)
        & (z_world <= z_max)
    )

    if head_yaw >= 0.35:
        lane = valid_obs & (y_body >= 0.25) & (x_body >= -0.15) & (x_body <= 0.45)
        if int(np.count_nonzero(lane)) < 8:
            return float(d_max)
        return float(np.percentile(y_body[lane], 15.0))
    if head_yaw <= -0.35:
        lane = valid_obs & (y_body <= -0.25) & (x_body >= -0.15) & (x_body <= 0.45)
        if int(np.count_nonzero(lane)) < 8:
            return float(d_max)
        return float(np.percentile(-y_body[lane], 15.0))

    lane = valid_obs & (x_body >= 0.15) & (np.abs(y_body) <= 0.30)
    if int(np.count_nonzero(lane)) < 8:
        return float(d_max)
    return float(np.percentile(x_body[lane], 15.0))


def _rileva_vicolo_cieco_frontale(
    depth_m: np.ndarray,
    d_min: float = 0.15,
    d_max: float = 10.0,
    head_yaw: float = 0.0,
    head_pitch: float = 0.0,
    trunk_roll: float = 0.0,
    trunk_pitch: float = 0.0,
    com_height: float = 0.54,
    z_min: float = 0.10,
    z_max: float = 1.30,
) -> bool:
    """Rileva se il corridoio frontale (1.45-4.20 m) e' un vicolo cieco chiuso sui 3 lati."""
    if abs(head_yaw) > 0.22 or depth_m.ndim != 2 or depth_m.size == 0:
        return False

    h_img, w_img = depth_m.shape
    valid_roi = np.isfinite(depth_m) & (depth_m >= d_min) & (depth_m < d_max - 1e-3)
    roi_safe = np.where(valid_roi, depth_m, np.float32(0.0))

    fx = (w_img * 0.5) / math.tan(CAM_HFOV * 0.5)
    fy = fx
    cx = w_img * 0.5
    cy = h_img * 0.5
    u_norm = ((np.arange(w_img, dtype=np.float32) - cx) / fx)[np.newaxis, :]
    v_norm = ((np.arange(h_img, dtype=np.float32) - cy) / fy)[:, np.newaxis]

    x_cam = roi_safe
    y_cam = -u_norm * roi_safe
    z_cam = -v_norm * roi_safe

    cos_c, sin_c = math.cos(CAM_FIXED_PITCH), math.sin(CAM_FIXED_PITCH)
    x_p = cos_c * x_cam + sin_c * z_cam + 0.053617
    y_p = y_cam - 0.0115
    z_p = -sin_c * x_cam + cos_c * z_cam + 0.10231

    cos_p, sin_p = math.cos(head_pitch), math.sin(head_pitch)
    x1 = cos_p * x_p + sin_p * z_p
    y1 = y_p
    z1 = -sin_p * x_p + cos_p * z_p + 0.033

    cos_y, sin_y = math.cos(head_yaw), math.sin(head_yaw)
    x_body = cos_y * x1 - sin_y * y1 + 0.0056
    y_body = sin_y * x1 + cos_y * y1
    z_body = z1 + 0.2149

    h_trunk = com_height if com_height > 0.15 else 0.54
    rot_rp = Rotation.from_euler("xyz", [trunk_roll, trunk_pitch, 0.0], degrees=False).as_matrix()
    r2 = rot_rp[2, :]
    z_world = h_trunk + float(r2[0]) * x_body + float(r2[1]) * y_body + float(r2[2]) * z_body

    d_planar = np.hypot(x_body, y_body)
    valid_obs = (
        valid_roi
        & (x_body >= 0.20)
        & (d_planar >= d_min)
        & (d_planar <= d_max)
        & (z_world >= z_min)
        & (z_world <= z_max)
    )

    center_lane = valid_obs & (np.abs(y_body) <= 0.30) & (x_body >= 0.80)
    if int(np.count_nonzero(center_lane)) < 25:
        return False

    d_end = float(np.percentile(x_body[center_lane], 20.0))
    if d_end < 1.45 or d_end > 4.20:
        return False

    x_start = 0.85
    x_stop = d_end - 0.20
    if x_stop - x_start < 0.35:
        return False

    edges = list(np.arange(x_start, x_stop + 1e-3, 0.45))
    if len(edges) < 2 or edges[-1] < x_stop - 0.15:
        edges.append(x_stop)

    for x0, x1 in zip(edges[:-1], edges[1:], strict=True):
        in_slice = valid_obs & (x_body >= x0) & (x_body <= x1)
        n_left = int(np.count_nonzero(in_slice & (y_body >= 0.46) & (y_body <= 0.92)))
        n_right = int(np.count_nonzero(in_slice & (y_body <= -0.46) & (y_body >= -0.92)))
        if n_left < 10 or n_right < 10:
            return False

    back_wall = valid_obs & (np.abs(x_body - d_end) <= 0.28) & (np.abs(y_body) <= 0.45)
    return int(np.count_nonzero(back_wall)) >= 30


def _rileva_target_rosso_hsv(
    rgb: np.ndarray | None,
    depth_m: np.ndarray | None,
    head_yaw: float = 0.0,
    head_pitch: float = 0.0,
    min_pixels: int = 18,
) -> tuple[bool, tuple[float, float, float], float, float]:
    """Rileva la sfera rossa in HSV e stima posa 3D/bearing/distanza nel frame trunk."""
    if rgb is None or rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.size == 0:
        return False, (0.0, 0.0, 0.0), 0.0, 0.0

    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = (
        ((hsv[:, :, 0] <= 12) | (hsv[:, :, 0] >= 168))
        & (hsv[:, :, 1] >= 120)
        & (hsv[:, :, 2] >= 70)
    )
    n_px = int(np.count_nonzero(mask))
    if n_px < min_pixels:
        return False, (0.0, 0.0, 0.0), 0.0, 0.0

    ys, xs = np.nonzero(mask)
    u_c = float(np.mean(xs))
    v_c = float(np.mean(ys))
    h_img, w_img = rgb.shape[:2]
    fx = (w_img * 0.5) / math.tan(CAM_HFOV * 0.5)
    fy = fx
    cx = w_img * 0.5
    cy = h_img * 0.5

    d_cam: float | None = None
    if depth_m is not None and depth_m.shape == (h_img, w_img):
        vals = depth_m[mask]
        valid_d = vals[np.isfinite(vals) & (vals >= 0.10) & (vals < 9.95)]
        if valid_d.size >= 4:
            d_cam = float(np.median(valid_d))
    if d_cam is None:
        r_px = math.sqrt(n_px / math.pi)
        d_cam = float((fx * 0.18) / max(r_px, 1.0))

    x_cam = d_cam
    y_cam = -((u_c - cx) / fx) * d_cam
    z_cam = -((v_c - cy) / fy) * d_cam

    cos_c, sin_c = math.cos(CAM_FIXED_PITCH), math.sin(CAM_FIXED_PITCH)
    x_p = cos_c * x_cam + sin_c * z_cam + 0.053617
    y_p = y_cam - 0.0115
    z_p = -sin_c * x_cam + cos_c * z_cam + 0.10231

    cos_p, sin_p = math.cos(head_pitch), math.sin(head_pitch)
    x1 = cos_p * x_p + sin_p * z_p
    y1 = y_p
    z1 = -sin_p * x_p + cos_p * z_p + 0.033

    cos_y, sin_y = math.cos(head_yaw), math.sin(head_yaw)
    tx_body = cos_y * x1 - sin_y * y1 + 0.0056
    ty_body = sin_y * x1 + cos_y * y1
    tz_body = z1 + 0.2149

    dist_planar = float(math.hypot(tx_body, ty_body))
    bearing_yaw = float(math.atan2(ty_body, tx_body))
    return True, (float(tx_body), float(ty_body), float(tz_body)), bearing_yaw, dist_planar


# Funzione per calcolare il fattore di rallentamento (0.0..1.0) davanti a un ostacolo
def _calcolo_scala_ostacolo(
    dist_center: float,
    stop_dist: float = 0.45,
    slow_dist: float = 1.20,
) -> float:
    # 1. Ostacolo lontano: nessun rallentamento (100% della velocita')
    if dist_center >= slow_dist:
        return 1.0

    # 2. Ostacolo troppo vicino (o soglie invertite): fermo l'avanzamento (0%)
    if dist_center <= stop_dist or slow_dist <= stop_dist:
        return 0.0

    # 3. Fascia intermedia: riduzione lineare morbida tra 0.0 e 1.0
    return float((dist_center - stop_dist) / (slow_dist - stop_dist))


class Perceptor(Node):
    """Middle layer ROS 2: elabora sensori/depth camera e filtra i comandi verso SIM_ROB."""

    def __init__(
        self,
        namespace: str = "robot",
        rate_hz: float = 30.0,
        alpha: float = 0.2,
        init_cmd: BrainCommand | None = None,
        use_sim_time: bool = False,
        cmd_timeout_s: float = 0.5,
        depth_timeout_s: float = 1.0,
    ) -> None:
        overrides = [Parameter("use_sim_time", Parameter.Type.BOOL, True)] if use_sim_time else None
        super().__init__("perceptor_node", namespace=namespace, parameter_overrides=overrides)
        self._alpha: float = float(alpha)
        self._rate_hz: float = float(rate_hz)
        self._cmd_timeout_s: float = float(cmd_timeout_s)
        self._depth_timeout_s: float = float(depth_timeout_s)
        self._bridge = CvBridge()

        # 1. Stato percepito da RobotSensors (/robot/sensors)
        self._pose_x: float = 0.0
        self._pose_y: float = 0.0
        self._pose_yaw: float = 0.0
        self._roll: float = 0.0
        self._pitch: float = 0.0
        self._yaw: float = 0.0
        self._com_height: float = 0.0
        self._is_fallen: bool = False
        self._head_yaw: float = 0.0
        self._head_pitch: float = 0.0

        # 2. Distanze minime ostacoli [m] dai 3 settori della depth camera (10.0 = libero)
        self._dist_left: float = 10.0
        self._dist_center: float = 10.0
        self._dist_right: float = 10.0
        self._gaze_distance: float = 10.0
        self._front_dead_end: bool = False
        self._last_depth_m: np.ndarray | None = None
        self._has_depth: bool = False
        self._last_depth_time: float | None = None
        self._depth_stale_warned: bool = False

        # 2b. Ultimo frame RGB acquisito passivamente da /rgbd_camera/image (per usi futuri/Brain)
        self._last_rgb: np.ndarray | None = None
        self._has_rgb: bool = False
        self._last_rgb_time: float | None = None

        # 3. Ultimo comando dal Brain, watchdog, comando CLI e media mobile esponenziale
        self._last_cmd: BrainCommand | None = None
        self._init_cmd: BrainCommand | None = init_cmd
        self._init_cmd_applied: bool = False
        self._received_brain_cmd: bool = False
        self._last_cmd_time: float | None = None
        self._cmd_timed_out: bool = False
        self._invalid_backend_warned: bool = False
        self._has_sensors: bool = False
        self._first_sensor_time: float | None = None
        self._step_count: int = 0
        self._log_every_n: int = max(1, int(round(rate_hz)))
        self._vx_filt: float = 0.0
        self._vy_filt: float = 0.0
        self._wz_filt: float = 0.0
        self._head_yaw_filt: float = 0.0
        self._head_pitch_filt: float = 0.0

        # 4. Publisher (verso Brain e verso SIM_ROB, topic relativi sotto /robot/...)
        self._percepts_pub = self.create_publisher(Percepts, "percepts", 10)
        self._actuation_pub = self.create_publisher(ActuationMiddle, "actuation_middle", 10)

        # 5. Subscriber (da SIM_ROB, dal Brain e dalla depth camera di Gazebo)
        self.create_subscription(RobotSensors, "sensors", self._on_sensors, 10)
        self.create_subscription(BrainCommand, "commands", self._on_commands, 10)
        self.create_subscription(Image, "/rgbd_camera/image", self._on_rgb_image, 1)
        self.create_subscription(Image, "/rgbd_camera/depth_image", self._on_depth_image, 1)

        # 6. Timer del ciclo principale (30 Hz -> ogni ~0.033 s esegue step())
        self.create_timer(1.0 / rate_hz, self.step)

        self.get_logger().info(
            f"Perceptor avviato (ns={self.get_namespace()}, "
            f"rate={rate_hz:.0f} Hz, alpha={self._alpha:.2f})."
        )

    def _now_sec(self) -> float:
        """Restituisce il tempo corrente del nodo (sim_time se disponibile, else monotonic)."""
        now_ns = self.get_clock().now().nanoseconds
        if now_ns > 0:
            return float(now_ns) * 1e-9
        return time.monotonic()

    def _on_sensors(self, msg: RobotSensors) -> None:
        """Salva posa odometrica, assetto IMU, angoli testa e flag caduta da /robot/sensors."""
        self._has_sensors = True
        t_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if t_sec <= 0.0:
            t_sec = time.monotonic()
        if self._first_sensor_time is None:
            self._first_sensor_time = t_sec

        if (
            self._init_cmd is not None
            and not self._init_cmd_applied
            and not self._received_brain_cmd
            and (t_sec - self._first_sensor_time) >= 1.0
        ):
            self._last_cmd = self._init_cmd
            self._init_cmd_applied = True
            self.get_logger().info(
                f"Comando CLI attivo dopo {t_sec - self._first_sensor_time:.2f}s "
                f"di assestamento: vx={self._init_cmd.cmd_vx:.2f}, "
                f"vy={self._init_cmd.cmd_vy:.2f}, wz={self._init_cmd.cmd_wz:.2f}"
            )

        self._pose_x = float(msg.base_pose.position.x)
        self._pose_y = float(msg.base_pose.position.y)
        bo = msg.base_pose.orientation
        _, _, self._pose_yaw = _quaternione_a_eulero(bo.x, bo.y, bo.z, bo.w)

        im = msg.orientation
        self._roll, self._pitch, self._yaw = _quaternione_a_eulero(im.x, im.y, im.z, im.w)
        self._com_height = float(msg.base_pose.position.z)
        self._is_fallen = bool(msg.is_fallen)

        if len(msg.joint_pos) >= 2:
            self._head_yaw = float(msg.joint_pos[0])
            self._head_pitch = float(msg.joint_pos[1])

    def _on_rgb_image(self, msg: Image) -> None:
        """Acquisisce passivamente l'ultimo frame RGB da /rgbd_camera/image senza elaborarlo."""
        rgb_raw = self._bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        self._last_rgb = np.array(rgb_raw, dtype=np.uint8, copy=True)
        self._has_rgb = True
        self._last_rgb_time = self._now_sec()

    def _on_depth_image(self, msg: Image) -> None:
        """Aggiorna la depth map (32FC1 in m o 16UC1 in mm) e le 3 distanze minime."""
        depth_raw = self._bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        arr = np.asarray(depth_raw)
        if msg.encoding == "16UC1" or arr.dtype == np.uint16:
            depth_m = arr.astype(np.float32) * 0.001
            depth_m[arr == 0] = np.nan
        else:
            depth_m = arr.astype(np.float32)

        self._last_depth_m = depth_m
        self._has_depth = True
        self._last_depth_time = self._now_sec()
        self._depth_stale_warned = False
        self._dist_left, self._dist_center, self._dist_right = _calcolo_distanze_settori(
            depth_m,
            head_yaw=self._head_yaw,
            head_pitch=self._head_pitch,
            trunk_roll=self._roll,
            trunk_pitch=self._pitch,
            com_height=self._com_height,
        )
        self._gaze_distance = _calcolo_profondita_sguardo(
            depth_m,
            head_yaw=self._head_yaw,
            head_pitch=self._head_pitch,
            trunk_roll=self._roll,
            trunk_pitch=self._pitch,
            com_height=self._com_height,
        )
        self._front_dead_end = _rileva_vicolo_cieco_frontale(
            depth_m,
            head_yaw=self._head_yaw,
            head_pitch=self._head_pitch,
            trunk_roll=self._roll,
            trunk_pitch=self._pitch,
            com_height=self._com_height,
        )

    def _on_commands(self, msg: BrainCommand) -> None:
        """Memorizza l'ultimo intento comportamentale inviato dal Brain."""
        self._received_brain_cmd = True
        self._last_cmd = msg
        self._last_cmd_time = self._now_sec()
        self._cmd_timed_out = False

    def percept(self) -> None:
        """Pubblica lo stato ambientale aggregato (Percepts) verso il Brain."""
        msg = Percepts()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "trunk"

        msg.pose_x = self._pose_x
        msg.pose_y = self._pose_y
        msg.pose_yaw = self._pose_yaw

        msg.roll = self._roll
        msg.pitch = self._pitch
        msg.yaw = self._yaw
        msg.com_height = self._com_height
        msg.is_fallen = self._is_fallen

        msg.obstacle_dist_left = self._dist_left
        msg.obstacle_dist_center = self._dist_center
        msg.obstacle_dist_right = self._dist_right
        msg.head_yaw = self._head_yaw
        msg.gaze_distance = self._gaze_distance

        det, (tx, ty, tz), bearing, tdist = _rileva_target_rosso_hsv(
            self._last_rgb,
            self._last_depth_m,
            head_yaw=self._head_yaw,
            head_pitch=self._head_pitch,
        )
        msg.target_detected = det
        msg.target_pos_body.x = tx
        msg.target_pos_body.y = ty
        msg.target_pos_body.z = tz
        msg.target_bearing_yaw = bearing
        msg.target_distance = tdist
        msg.front_dead_end = bool(self._front_dead_end and not det)

        self._percepts_pub.publish(msg)

    def actuation(self) -> None:
        """Filtra i comandi del Brain, applica sicurezza/watchdog e pubblica ActuationMiddle."""
        if self._last_cmd is None:
            return

        cmd = self._last_cmd
        now_s = self._now_sec()
        brain_timed_out = (
            self._received_brain_cmd
            and self._cmd_timeout_s > 0.0
            and self._last_cmd_time is not None
            and (now_s - self._last_cmd_time) > self._cmd_timeout_s
        )
        if brain_timed_out and not self._cmd_timed_out:
            self._cmd_timed_out = True
            self.get_logger().warning(
                f"Watchdog /robot/commands scaduto (>{self._cmd_timeout_s:.2f}s): "
                "velocita' azzerate."
            )

        a = self._alpha
        hy_des = float(np.clip(cmd.head_yaw, -HEAD_YAW_MAX, HEAD_YAW_MAX))
        hp_des = float(np.clip(cmd.head_pitch, HEAD_PITCH_MIN, HEAD_PITCH_MAX))
        self._head_yaw_filt = a * hy_des + (1.0 - a) * self._head_yaw_filt
        self._head_pitch_filt = a * hp_des + (1.0 - a) * self._head_pitch_filt

        if cmd.emergency_stop or self._is_fallen or brain_timed_out:
            self._vx_filt = 0.0
            self._vy_filt = 0.0
            self._wz_filt = 0.0
        else:
            vx_des = float(np.clip(cmd.cmd_vx, VX_MIN, VX_MAX))
            vy_des = float(np.clip(cmd.cmd_vy, -VY_MAX, VY_MAX))
            wz_des = float(np.clip(cmd.cmd_wz, -WZ_MAX, WZ_MAX))

            # Media mobile esponenziale sui riferimenti, poi cap/freno di sicurezza immediato
            self._vx_filt = a * vx_des + (1.0 - a) * self._vx_filt
            self._vy_filt = a * vy_des + (1.0 - a) * self._vy_filt
            self._wz_filt = a * wz_des + (1.0 - a) * self._wz_filt

            if cmd.enable_obstacle_slowdown:
                depth_stale = (
                    not self._has_depth
                    or self._last_depth_time is None
                    or (
                        self._depth_timeout_s > 0.0
                        and (now_s - self._last_depth_time) > self._depth_timeout_s
                    )
                )
                if depth_stale:
                    if not self._depth_stale_warned and (vx_des > 0.0 or abs(vy_des) > 0.0):
                        self._depth_stale_warned = True
                        self.get_logger().warning(
                            "Depth camera assente o scaduta: avanzamento/traslazione bloccati."
                        )
                    self._vx_filt = min(self._vx_filt, 0.0)
                    self._vy_filt = 0.0
                else:
                    scale_front = _calcolo_scala_ostacolo(self._dist_center)
                    head_scale = _calcolo_scala_ostacolo(
                        0.85 - abs(self._head_yaw), stop_dist=0.0, slow_dist=0.50
                    )
                    if self._vx_filt > 0.0:
                        vx_base = (
                            min(max(0.0, vx_des), VX_APPROACH_CAP)
                            if scale_front < 1.0
                            else max(0.0, vx_des)
                        )
                        vx_cap = vx_base * scale_front * head_scale
                        self._vx_filt = min(self._vx_filt, vx_cap)

                    if self._vy_filt > 0.0:
                        vy_cap = max(0.0, vy_des) * _calcolo_scala_ostacolo(self._dist_left)
                        self._vy_filt = min(self._vy_filt, vy_cap)
                    elif self._vy_filt < 0.0:
                        vy_floor = min(0.0, vy_des) * _calcolo_scala_ostacolo(self._dist_right)
                        self._vy_filt = max(self._vy_filt, vy_floor)

        backend = cmd.controller_backend or ActuationMiddle.BACKEND_RL_ONNX
        if backend not in (
            ActuationMiddle.BACKEND_RL_ONNX,
            ActuationMiddle.BACKEND_PINOCCHIO_PD,
        ):
            if not self._invalid_backend_warned:
                self._invalid_backend_warned = True
                self.get_logger().warning(
                    f"controller_backend sconosciuto '{backend}': uso fallback rl_onnx."
                )
            backend = ActuationMiddle.BACKEND_RL_ONNX

        out = ActuationMiddle()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "trunk"
        out.controller_backend = backend
        out.emergency_stop = bool(cmd.emergency_stop or self._is_fallen)

        out.vx = float(np.clip(self._vx_filt, VX_MIN, VX_MAX))
        out.vy = float(np.clip(self._vy_filt, -VY_MAX, VY_MAX))
        out.wz = float(np.clip(self._wz_filt, -WZ_MAX, WZ_MAX))

        out.head_yaw = float(np.clip(self._head_yaw_filt, -HEAD_YAW_MAX, HEAD_YAW_MAX))
        out.head_pitch = float(np.clip(self._head_pitch_filt, HEAD_PITCH_MIN, HEAD_PITCH_MAX))
        out.com_height_offset = float(cmd.com_height_offset)

        out.use_arm_joint_targets = bool(cmd.use_arm_joint_targets)
        out.left_arm_q = list(cmd.left_arm_q)
        out.right_arm_q = list(cmd.right_arm_q)
        out.use_right_hand_ik = bool(cmd.use_right_hand_ik)
        out.right_hand_target_body = cmd.right_hand_target_body

        self._actuation_pub.publish(out)

    def step(self) -> None:
        """Ciclo periodico del Middle layer: aggiorna percezione e attuazione."""
        self.percept()
        self.actuation()
        self._step_count += 1
        if self._has_sensors and self._step_count % self._log_every_n == 0:
            self.get_logger().info(
                f"pos=({self._pose_x:.2f},{self._pose_y:.2f}) | "
                f"ostacoli(sx,c,dx)=({self._dist_left:.2f},{self._dist_center:.2f},"
                f"{self._dist_right:.2f})m | "
                f"vel_out=({self._vx_filt:.2f},{self._vy_filt:.2f},{self._wz_filt:.2f})"
            )

    def send_stop(self) -> None:
        """Invia un comando di arresto sicuro (velocita' nulle) allo spegnimento."""
        out = ActuationMiddle()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "trunk"
        out.controller_backend = ActuationMiddle.BACKEND_RL_ONNX
        out.vx = 0.0
        out.vy = 0.0
        out.wz = 0.0
        self._actuation_pub.publish(out)


def main() -> None:
    """Avvia il nodo ROS 2 Perceptor finche' non viene interrotto con Ctrl+C."""
    parser = argparse.ArgumentParser(description="Nodo ROS 2 Middle layer (Perceptor) Booster K1.")
    parser.add_argument(
        "--namespace",
        default="robot",
        help="Namespace ROS 2 per i topic relativi (default: robot).",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=30.0,
        help="Frequenza del ciclo percept/actuation in Hz (default: 30.0).",
    )
    parser.add_argument(
        "--alpha",
        type=float,
        default=0.2,
        help="Coefficiente media mobile esponenziale sulle velocita' (default: 0.2).",
    )
    parser.add_argument("--vx", type=float, default=0.0, help="Comando CLI forward vx [m/s].")
    parser.add_argument("--vy", type=float, default=0.0, help="Comando CLI lateral vy [m/s].")
    parser.add_argument("--wz", type=float, default=0.0, help="Comando CLI yaw rate wz [rad/s].")
    parser.add_argument("--head-yaw", type=float, default=0.0, help="Comando CLI yaw testa [rad].")
    parser.add_argument(
        "--head-pitch", type=float, default=0.0, help="Comando CLI pitch testa [rad]."
    )
    parser.add_argument(
        "--no-slowdown",
        action="store_true",
        help="Disabilita il rallentamento automatico su ostacolo frontale per test CLI.",
    )
    parser.add_argument(
        "--wall-time",
        action="store_true",
        help="Usa il clock di sistema al posto di /clock (utile per test senza Gazebo).",
    )
    parser.add_argument(
        "--cmd-timeout",
        type=float,
        default=0.5,
        help="Watchdog su /robot/commands [s] (<=0 disattiva, default: 0.5).",
    )
    parser.add_argument(
        "--depth-timeout",
        type=float,
        default=1.0,
        help="Timeout freschezza depth camera [s] (<=0 disattiva, default: 1.0).",
    )
    args = parser.parse_args()

    init_cmd: BrainCommand | None = None
    if any(v != 0.0 for v in (args.vx, args.vy, args.wz, args.head_yaw, args.head_pitch)):
        init_cmd = BrainCommand()
        init_cmd.cmd_vx = float(args.vx)
        init_cmd.cmd_vy = float(args.vy)
        init_cmd.cmd_wz = float(args.wz)
        init_cmd.head_yaw = float(args.head_yaw)
        init_cmd.head_pitch = float(args.head_pitch)
        init_cmd.enable_obstacle_slowdown = not args.no_slowdown

    stop_requested = False

    def _on_signal(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = Perceptor(
        namespace=args.namespace,
        rate_hz=args.rate,
        alpha=args.alpha,
        init_cmd=init_cmd,
        use_sim_time=not args.wall_time,
        cmd_timeout_s=args.cmd_timeout,
        depth_timeout_s=args.depth_timeout,
    )
    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if rclpy.ok():
            node.send_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# MAIN di test del Perceptor
if __name__ == "__main__":
    main()
