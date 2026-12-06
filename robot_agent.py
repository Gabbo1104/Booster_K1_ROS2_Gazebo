"""
RobotBody / RobotAgent
Vedi: architecture.md
Segnali gestiti:
    - in:  stato grezzo da Gazebo (joint_states + IMU) e comandi da Perceptor
    - out: 22 coppie motori (actuation_low @ 500 Hz) e stato sensori per Perceptor
"""

from __future__ import annotations

from pathlib import Path

import numba
import numpy as np
import onnxruntime as ort

# Ordine canonico dei 22 giunti (identico a ros2_controllers.yaml e RobotSensors.msg)
CANONICAL_JOINTS: tuple[str, ...] = (
    "aahead_yaw_joint",
    "aahead_pitch_joint",
    "aaleft_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_elbow_pitch_joint",
    "left_elbow_yaw_joint",
    "aaright_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_elbow_pitch_joint",
    "right_elbow_yaw_joint",
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_pitch_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_pitch_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
)

# Ordine dei 20 giunti usati dalla policy RL k1_walk.onnx (esclusi i 2 giunti testa)
POLICY_JOINTS: tuple[str, ...] = (
    "aaleft_shoulder_pitch_joint",
    "aaright_shoulder_pitch_joint",
    "left_hip_pitch_joint",
    "right_hip_pitch_joint",
    "left_shoulder_roll_joint",
    "right_shoulder_roll_joint",
    "left_hip_roll_joint",
    "right_hip_roll_joint",
    "left_elbow_pitch_joint",
    "right_elbow_pitch_joint",
    "left_hip_yaw_joint",
    "right_hip_yaw_joint",
    "left_elbow_yaw_joint",
    "right_elbow_yaw_joint",
    "left_knee_pitch_joint",
    "right_knee_pitch_joint",
    "left_ankle_pitch_joint",
    "right_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_ankle_roll_joint",
)

# Parametri ufficiali K1WalkControllerCfg (BoosterRobotics/booster_deploy)
DEFAULT_JOINT_POS = np.array(
    [
        0.0,
        0.0,
        0.2,
        -1.25,
        0.0,
        -0.5,
        0.2,
        1.25,
        0.0,
        0.5,
        -0.15,
        0.0,
        0.0,
        0.3,
        -0.15,
        0.0,
        -0.15,
        0.0,
        0.0,
        0.3,
        -0.15,
        0.0,
    ],
    dtype=np.float32,
)

KP = np.array(
    [
        4.0,
        4.0,
        20.0,
        20.0,
        20.0,
        20.0,
        20.0,
        20.0,
        20.0,
        20.0,
        100.0,
        100.0,
        100.0,
        100.0,
        65.0,
        65.0,
        100.0,
        100.0,
        100.0,
        100.0,
        65.0,
        65.0,
    ],
    dtype=np.float32,
)

KD = np.array(
    [
        1.0,
        1.0,
        2.0,
        2.0,
        2.0,
        2.0,
        2.0,
        2.0,
        2.0,
        2.0,
        2.0,
        2.0,
        2.0,
        2.0,
        1.0,
        1.0,
        2.0,
        2.0,
        2.0,
        2.0,
        1.0,
        1.0,
    ],
    dtype=np.float32,
)

EFFORT_LIMIT = np.array(
    [
        6.0,
        6.0,
        14.0,
        14.0,
        14.0,
        14.0,
        14.0,
        14.0,
        14.0,
        14.0,
        30.0,
        20.0,
        15.0,
        35.0,
        24.0,
        15.0,
        30.0,
        20.0,
        15.0,
        35.0,
        24.0,
        15.0,
    ],
    dtype=np.float32,
)


@numba.njit(cache=True)
def _pd_torques(
    q_target: np.ndarray,
    q: np.ndarray,
    dq: np.ndarray,
    kp: np.ndarray,
    kd: np.ndarray,
    limit: np.ndarray,
) -> np.ndarray:
    """Legge PD compilata a 500 Hz con saturazione di coppia."""
    tau = kp * (q_target - q) - kd * dq
    return np.clip(tau, -limit, limit)


@numba.njit(cache=True)
def _projected_gravity_from_xyzw(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Ruota il vettore gravità mondo [0, 0, -1] nel frame del tronco (quaternione ROS xyzw)."""
    # t = 2 * cross([qx, qy, qz], [0, 0, -1])
    tx = -2.0 * qy
    ty = 2.0 * qx
    tz = 0.0
    # v - qw * t + cross([qx, qy, qz], t)
    gx = -qw * tx + (qy * tz - qz * ty)
    gy = -qw * ty + (qz * tx - qx * tz)
    gz = -1.0 - qw * tz + (qx * ty - qy * tx)
    out = np.empty(3, dtype=np.float32)
    out[0] = gx
    out[1] = gy
    out[2] = gz
    return out


class RobotAgent:
    """
    Will expose the simulated robot methods
    """

    def __init__(
        self,
        onnx_path: str | Path = "src/booster_k1_control/models/k1_walk.onnx",
        decimation: int = 10,
        use_rl: bool = False,
    ) -> None:
        self._onnx_path = Path(onnx_path)
        self._decimation = decimation
        self._use_rl = use_rl

        # Mappa indici dei giunti: da ordine canonico (22) a ordine policy ONNX (20)
        self._joint_policy_idx = np.array(
            [CANONICAL_JOINTS.index(name) for name in POLICY_JOINTS], dtype=np.int64
        )

        # Salva l'indice (8) del gomito destro nella lista dei 22 giunti canonici
        # per non cercarlo per nome ad ogni ciclo della policy (50 Hz).
        # Serve per applicare l'offset ufficiale di calibrazione (-0.2) previsto da
        # Booster Robotics in K1LocomotionPolicyCfg: compensa un piccolo scarto di
        # addestramento sul gomito destro mantenendo le braccia simmetriche in camminata.
        self._right_elbow_pitch_idx = CANONICAL_JOINTS.index("right_elbow_pitch_joint")

        # Nel Passo 1 (use_rl=False) non carichiamo ancora ONNX; si attiverà nel Passo 2
        self._ort_session: ort.InferenceSession | None = None
        if self._use_rl:
            self._ort_session = ort.InferenceSession(
                str(self._onnx_path), providers=["CPUExecutionProvider"]
            )

        # Inizializza tutti gli attributi di stato e comando
        self.reset()

    def reset(self) -> None:
        """Riporta sensori, comandi e target dei giunti allo stato iniziale sicuro."""
        self._step_count: int = 0

        # Stato attuale dei 22 giunti (finché Gazebo non invia dati, _has_joints resta False)
        self._q: np.ndarray = DEFAULT_JOINT_POS.copy()
        self._dq: np.ndarray = np.zeros(22, dtype=np.float32)
        self._effort: np.ndarray = np.zeros(22, dtype=np.float32)
        self._has_joints: bool = False

        # Stato IMU tronco: giroscopio fermo [0, 0, 0] e gravità verso il basso [0, 0, -1]
        self._gyro: np.ndarray = np.zeros(3, dtype=np.float32)
        self._proj_gravity: np.ndarray = np.array([0.0, 0.0, -1.0], dtype=np.float32)

        # Comandi ricevuti dall'alto: robot fermo (vx, vy, wz = 0) e testa dritta (0, 0)
        self._cmd_vel: np.ndarray = np.zeros(3, dtype=np.float32)
        self._head_target: np.ndarray = np.zeros(2, dtype=np.float32)
        self._emergency_stop: bool = False

        # Posa desiderata per il controllore PD (parte dalla posa eretta di default)
        self._q_target: np.ndarray = DEFAULT_JOINT_POS.copy()

    def update_joints(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        effort: np.ndarray | None = None,
    ) -> None:
        """Aggiorna posizioni (rad), velocità (rad/s) e coppie opzionali (Nm) dei 22 giunti."""
        self._q = np.asarray(q, dtype=np.float32)
        self._dq = np.asarray(dq, dtype=np.float32)
        if effort is not None:
            self._effort = np.asarray(effort, dtype=np.float32)
        self._has_joints = True

    def update_imu(
        self,
        quat_xyzw: tuple[float, float, float, float] | np.ndarray = (0.0, 0.0, 0.0, 1.0),
        gyro_xyz: tuple[float, float, float] | np.ndarray = (0.0, 0.0, 0.0),
    ) -> None:
        """Aggiorna orientamento (quaternione xyzw) e giroscopio del tronco."""
        qx, qy, qz, qw = quat_xyzw
        self._proj_gravity = _projected_gravity_from_xyzw(
            float(qx), float(qy), float(qz), float(qw)
        )
        self._gyro = np.asarray(gyro_xyz, dtype=np.float32)

    def set_command(
        self,
        vx: float = 0.0,
        vy: float = 0.0,
        wz: float = 0.0,
        head_yaw: float = 0.0,
        head_pitch: float = 0.0,
        emergency_stop: bool = False,
    ) -> None:
        """Imposta velocità desiderata, angoli testa ed eventuale stop di emergenza."""
        self._cmd_vel[0] = vx
        self._cmd_vel[1] = vy
        self._cmd_vel[2] = wz
        self._head_target[0] = head_yaw
        self._head_target[1] = head_pitch
        self._emergency_stop = emergency_stop

    def is_fallen(self, cos_tilt_threshold: float = 0.5) -> bool:
        """Restituisce True se il tronco è inclinato oltre la soglia (0.5 -> ~60 gradi)."""
        # Quando il robot è perfettamente dritto, _proj_gravity[2] vale -1.0.
        # Se si inclina oltre 60° (cos(60°)=0.5), la componente Z sale sopra -0.5.
        return bool(self._proj_gravity[2] > -cos_tilt_threshold)

    def _update_policy_target(self) -> None:
        """Segnaposto per il Passo 2: qui aggiorneremo _q_target con k1_walk.onnx (50 Hz)."""
        pass

    def step(self) -> np.ndarray:
        """Esegue un passo di controllo (500 Hz) e restituisce le 22 coppie [Nm]."""
        if self._emergency_stop or self.is_fallen() or not self._has_joints:
            return np.zeros(22, dtype=np.float32)

        # Aggiorna i 2 giunti della testa (indici 0 e 1 in CANONICAL_JOINTS)
        self._q_target[0] = self._head_target[0]
        self._q_target[1] = self._head_target[1]

        # Nel Passo 2, se use_rl=True, aggiorna gambe e braccia ogni decimation cicli (50 Hz)
        if self._use_rl and (self._step_count % self._decimation == 0):
            self._update_policy_target()

        self._step_count += 1
        return _pd_torques(self._q_target, self._q, self._dq, KP, KD, EFFORT_LIMIT)


if __name__ == "__main__":
    agent = RobotAgent()
    q_test = DEFAULT_JOINT_POS.copy()
    q_test[13] += 0.1  # pieghiamo il ginocchio sinistro di 0.1 rad
    agent.update_joints(q_test, np.zeros(22, dtype=np.float32))
    agent.update_imu()

    coppie = agent.step()
    print("Caduto?", agent.is_fallen())
    print("Coppia ginocchio sx (attesa -10.0 Nm):", float(coppie[13]))
    print("Tutte le 22 coppie:", np.round(coppie, 2))
