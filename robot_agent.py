"""
RobotBody / RobotAgent — Motore matematico puro del livello SIM_ROB.

Vedi anche: ``wiki/architecture.md``, ``wiki/GUIDA_ARCHITETTURA_E_NODI.md``
e ``wiki/MAPPA_METODI_E_TOPIC.md``.

Questo modulo isola tutta la logica matematica e di controllo a basso livello del
robot umanoide bipede Booster K1 (22 DoF) **senza alcun import ROS 2** (``rclpy``):
- E' facile da testare in isolamento con ``pytest`` senza avviare Gazebo.
- Viene istanziato da ``SimRobNode`` (in ``sim_rob.py``), che si occupa di
  leggere i topic ROS 2 da Gazebo/Perceptor e pubblicare le coppie ai motori.

Modalita' operative supportate (selezionate da ``use_rl``):
1. ``use_rl=False`` (Passo 1 — Postura eretta PD a 500 Hz):
   Mantiene la posa eretta sicura ``DEFAULT_JOINT_POS`` su gambe e braccia,
   orientando i 2 giunti della testa secondo i comandi ricevuti.
2. ``use_rl=True`` (Passo 2 — Locomozione RL ONNX a 50 Hz + PD a 500 Hz):
   Ogni ``decimation`` cicli (di default 10, cioe' 500 Hz / 10 = 50 Hz) esegue la
   rete neurale ufficiale ``k1_walk.onnx`` tramite ONNX Runtime per aggiornare i
   target articolari di gambe e braccia; ad ogni ciclo a 500 Hz il regolatore PD
   compilato con Numba converte gli angoli target nelle 22 coppie ai motori.

Segnali gestiti concettualmente:
- in:  stato dei 22 giunti e IMU da Gazebo + comandi ``(vx, vy, wz, testa, estop)``
- out: 22 coppie motori in Nm (``actuation_low`` @ 500 Hz) e flag caduta
"""

from __future__ import annotations

import math  # Funzioni trigonometriche scalari per yaw IMU e correzione rotta
from pathlib import Path  # Risoluzione portabile del percorso del modello ONNX

import numba  # Compilazione JIT LLVM (@njit) per il loop PD 500 Hz sub-microsecondo
import numpy as np  # Calcolo vettoriale ad alte prestazioni su array contigui float32
import onnxruntime as ort  # Esecuzione su CPU della policy RL k1_walk.onnx (senza PyTorch)

# ==============================================================================
# 1. Mappature dei giunti: ordine canonico (22 DoF) vs ordine policy ONNX (20 DoF)
# ==============================================================================

# Ordine canonico dei 22 giunti attuati del Booster K1.
# Deve coincidere esattamente con:
# - ``src/booster_k1_description/config/ros2_controllers.yaml``
# - gli indici di ``RobotSensors.msg``
# - l'array delle 22 coppie inviato su ``/joint_effort_controller/commands``
CANONICAL_JOINTS: tuple[str, ...] = (
    # [0..1] Testa (2 DoF) — controllati direttamente, non dalla policy di camminata
    "aahead_yaw_joint",
    "aahead_pitch_joint",
    # [2..5] Braccio sinistro (4 DoF)
    "aaleft_shoulder_pitch_joint",
    "left_shoulder_roll_joint",
    "left_elbow_pitch_joint",
    "left_elbow_yaw_joint",
    # [6..9] Braccio destro (4 DoF)
    "aaright_shoulder_pitch_joint",
    "right_shoulder_roll_joint",
    "right_elbow_pitch_joint",
    "right_elbow_yaw_joint",
    # [10..15] Gamba sinistra (6 DoF)
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_pitch_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    # [16..21] Gamba destra (6 DoF)
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_pitch_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
)

# Ordine dei 20 giunti atteso in input e restituito in output da ``k1_walk.onnx``.
# Rispetto a ``CANONICAL_JOINTS``:
# 1. Esclude i 2 giunti della testa (che restano liberi di ruotare per guardare il target).
# 2. Alterna sinistra e destra per livello anatomico, seguendo l'ordine esportato da Isaac Lab.
# Per tradurre tra i due ordini usiamo la mappa di indici ``self._joint_policy_idx``.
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

# ==============================================================================
# 2. Parametri fisici e guadagni PD ufficiali (K1WalkControllerCfg)
# ==============================================================================
# Tutti i vettori usano ``np.float32`` per compatibilita' diretta con ONNX Runtime
# e per massimizzare la velocita' SIMD nelle funzioni compilate con Numba.

# Posa articolare di riferimento a riposo/camminata [rad] nell'ordine di CANONICAL_JOINTS.
# Nota biomeccanica: hip_pitch (-0.15) + knee_pitch (+0.30) + ankle_pitch (-0.15) = 0.0,
# quindi le ginocchia sono leggermente flesse (no singolarita') e le suole parallele al suolo.
DEFAULT_JOINT_POS = np.array(
    [
        0.0,  # [0]  aahead_yaw_joint (testa centrata)
        0.0,  # [1]  aahead_pitch_joint
        0.2,  # [2]  aaleft_shoulder_pitch_joint (braccio sx leggermente avanti)
        -1.25,  # [3]  left_shoulder_roll_joint (braccio sx abbassato lungo il fianco)
        0.0,  # [4]  left_elbow_pitch_joint
        -0.5,  # [5]  left_elbow_yaw_joint (avambraccio sx leggermente ruotato)
        0.2,  # [6]  aaright_shoulder_pitch_joint (braccio dx simmetrico)
        1.25,  # [7]  right_shoulder_roll_joint (braccio dx abbassato lungo il fianco)
        0.0,  # [8]  right_elbow_pitch_joint
        0.5,  # [9]  right_elbow_yaw_joint
        -0.15,  # [10] left_hip_pitch_joint (gamba sx: -0.15 + 0.30 - 0.15 = 0.0)
        0.0,  # [11] left_hip_roll_joint
        0.0,  # [12] left_hip_yaw_joint
        0.3,  # [13] left_knee_pitch_joint (ginocchio sx flesso)
        -0.15,  # [14] left_ankle_pitch_joint (piede sx piatto sul terreno)
        0.0,  # [15] left_ankle_roll_joint
        -0.15,  # [16] right_hip_pitch_joint (gamba dx simmetrica)
        0.0,  # [17] right_hip_roll_joint
        0.0,  # [18] right_hip_yaw_joint
        0.3,  # [19] right_knee_pitch_joint
        -0.15,  # [20] right_ankle_pitch_joint
        0.0,  # [21] right_ankle_roll_joint
    ],
    dtype=np.float32,
)

# Rigidezza proporzionale Kp [Nm/rad] ("molla virtuale" verso q_target).
# Bassa su testa (4) e braccia (20), elevata su anche/ginocchia (100) e caviglie (65)
# per sostenere il peso del corpo ed eseguire i passi con precisione.
KP = np.array(
    [
        4.0,  # [0]  testa yaw
        4.0,  # [1]  testa pitch
        20.0,  # [2]  braccio sx: spalla pitch
        20.0,  # [3]  spalla roll
        20.0,  # [4]  gomito pitch
        20.0,  # [5]  gomito yaw
        20.0,  # [6]  braccio dx: spalla pitch
        20.0,  # [7]  spalla roll
        20.0,  # [8]  gomito pitch
        20.0,  # [9]  gomito yaw
        100.0,  # [10] gamba sx: anca pitch
        100.0,  # [11] anca roll
        100.0,  # [12] anca yaw
        100.0,  # [13] ginocchio pitch
        65.0,  # [14] caviglia pitch
        65.0,  # [15] caviglia roll
        100.0,  # [16] gamba dx: anca pitch
        100.0,  # [17] anca roll
        100.0,  # [18] anca yaw
        100.0,  # [19] ginocchio pitch
        65.0,  # [20] caviglia pitch
        65.0,  # [21] caviglia roll
    ],
    dtype=np.float32,
)

# Smorzamento derivativo Kd [Nm*s/rad] ("freno viscoso" proporzionale a -dq).
# Frena il moto dei giunti smorzando vibrazioni e rimbalzi ad alta frequenza.
KD = np.array(
    [
        1.0,  # [0..1] testa
        1.0,
        2.0,  # [2..5] braccio sx
        2.0,
        2.0,
        2.0,
        2.0,  # [6..9] braccio dx
        2.0,
        2.0,
        2.0,
        2.0,  # [10..13] gamba sx (anca e ginocchio)
        2.0,
        2.0,
        2.0,
        1.0,  # [14..15] caviglia sx (smorzamento piu' leggero per seguire il terreno)
        1.0,
        2.0,  # [16..19] gamba dx (anca e ginocchio)
        2.0,
        2.0,
        2.0,
        1.0,  # [20..21] caviglia dx
        1.0,
    ],
    dtype=np.float32,
)

# Limiti massimi di coppia erogabile [Nm] per ciascun motore (saturazione simmetrica +-limit).
# Proteggono gli attuatori fisici ed evitano impulsi di coppia eccessivi nel solver DART.
EFFORT_LIMIT = np.array(
    [
        6.0,  # [0..1] testa (motori leggeri)
        6.0,
        14.0,  # [2..5] braccio sx
        14.0,
        14.0,
        14.0,
        14.0,  # [6..9] braccio dx
        14.0,
        14.0,
        14.0,
        30.0,  # [10] gamba sx: anca pitch
        20.0,  # [11] anca roll
        15.0,  # [12] anca yaw
        35.0,  # [13] ginocchio pitch (coppia massima piu' alta del robot)
        24.0,  # [14] caviglia pitch
        15.0,  # [15] caviglia roll
        30.0,  # [16] gamba dx: anca pitch
        20.0,  # [17] anca roll
        15.0,  # [18] anca yaw
        35.0,  # [19] ginocchio pitch
        24.0,  # [20] caviglia pitch
        15.0,  # [21] caviglia roll
    ],
    dtype=np.float32,
)

# ==============================================================================
# 3. Parametri della policy RL K1LocomotionPolicyCfg e limiti VelocityCommandCfg
# ==============================================================================

# Passo nominale del loop di controllo PD (500 Hz -> 0.002 s): usato insieme a
# ``decimation`` (default 10) per schedulare la policy RL a 50 Hz in tempo di simulazione.
CONTROL_DT: float = 0.002

# Dimensione di un singolo frame di osservazione (69 float):
#   3 (gyro) + 3 (proj_gravity) + 3 (cmd_vel) + 20 (q - q_def) + 20 (dq * 0.1) + 20 (last_action)
OBS_DIM: int = 69
# Lunghezza della finestra storica: 10 frame * 69 = 690 ingressi (0.2 s di memoria a 50 Hz),
# indispensabile perche' una rete MLP senza stato ricorrente deduca dinamica e contatti.
HISTORY_LEN: int = 10
# Fattore di normalizzazione applicato alle velocita' dei giunti [rad/s] nell'osservazione.
OBS_DOF_VEL_SCALE: float = 0.1
# Limiti di saturazione simmetrica su osservazioni in ingresso e azioni grezze in uscita.
CLIP_OBS: float = 100.0
CLIP_ACTION: float = 100.0
# Scala azione: trasforma l'uscita della rete in scostamento [rad] rispetto a DEFAULT_JOINT_POS.
ACTION_SCALE: float = 0.25
# Coefficiente del filtro passa-basso esponenziale sui target (0.2 * vecchio + 0.8 * nuovo):
# ammorbidisce le transizioni a 50 Hz prima che il loop PD a 500 Hz generi le coppie.
ACTION_FILTER: float = 0.8
# Offset ufficiale di calibrazione sul gomito destro prima di moltiplicare per ACTION_SCALE:
# compensa uno scarto di addestramento mantenendo simmetriche le braccia durante la camminata.
RIGHT_ELBOW_ACTION_OFFSET: float = 0.2

# Inviluppo di velocita' visto durante l'addestramento della policy (VelocityCommandCfg).
# Nota l'asimmetria longitudinale: il robot cammina molto piu' veloce in avanti che all'indietro.
VX_MIN: float = -0.3  # Indietro massimo [m/s]
VX_MAX: float = 1.6  # Avanti massimo [m/s]
VY_MAX: float = 0.3  # Camminata laterale massima +-0.3 [m/s]
WZ_MAX: float = 1.8  # Rotazione sul posto (yaw) massima +-1.8 [rad/s]

# Limiti di accelerazione (slew-rate) per step a 50 Hz (dt = 0.02 s):
# evitano strappi istantanei 0 -> vx che sbilanciano il robot alla partenza,
# consentendo pero' una frenata piu' reattiva in decelerazione/inversione.
MAX_DVX_STEP: float = 0.02  # 1.0 m/s^2 a 50 Hz in accelerazione
MAX_DVX_BRAKE_STEP: float = 0.04  # 2.0 m/s^2 a 50 Hz in decelerazione/inversione
MAX_DVY_STEP: float = 0.015  # 0.75 m/s^2 a 50 Hz
MAX_DWZ_STEP: float = 0.06  # 3.0 rad/s^2 a 50 Hz

# Limiti fisici testa, braccia e offset baricentro (coerenti con URDF Booster K1)
HEAD_YAW_MAX: float = 1.012
HEAD_PITCH_MIN: float = -0.314
HEAD_PITCH_MAX: float = 0.794
LEFT_ARM_MIN = np.array([-2.932, -1.642, -1.885, -2.242], dtype=np.float32)
LEFT_ARM_MAX = np.array([1.196, 1.629, 1.885, 0.816], dtype=np.float32)
RIGHT_ARM_MIN = np.array([-2.932, -1.642, -1.885, -0.816], dtype=np.float32)
RIGHT_ARM_MAX = np.array([1.196, 1.629, 1.885, 2.242], dtype=np.float32)
COM_OFFSET_MIN: float = -0.10
COM_OFFSET_MAX: float = 0.02

# Mantenimento rotta (Heading Hold) su yaw IMU quando wz richiesto e' nullo:
# compensa l'assenza dell'angolo assoluto di imbardata nelle 69 osservazioni.
HEADING_KP: float = 1.5  # Guadagno proporzionale correzione rotta [(rad/s)/rad]
HEADING_WZ_MAX: float = 0.5  # Correzione massima di sterzata [rad/s]


# ==============================================================================
# 4. Funzioni matematiche critiche compilate JIT con Numba (@njit)
# ==============================================================================


@numba.njit(cache=True)
def _pd_torques(
    q_target: np.ndarray,
    q: np.ndarray,
    dq: np.ndarray,
    kp: np.ndarray,
    kd: np.ndarray,
    limit: np.ndarray,
) -> np.ndarray:
    """Calcola a 500 Hz le 22 coppie PD con saturazione entro ``[-limit, +limit]``.

    Decorata con ``@numba.njit(cache=True)`` per compilare il ciclo in codice
    macchina nativo LLVM e salvarlo su disco (latenza tipica ~1.8 us).

    Formula implementata:
        ``tau = clip(kp * (q_target - q) - kd * dq, -limit, +limit)``
    - ``kp * (q_target - q)``: richiamo proporzionale verso la posa desiderata.
    - ``- kd * dq``: smorzamento viscoso che frena la velocita' articolare.
    """
    tau = kp * (q_target - q) - kd * dq
    return np.clip(tau, -limit, limit)


@numba.njit(cache=True)
def _projected_gravity_from_xyzw(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Ruota il vettore gravita' mondo ``[0, 0, -1]`` nel frame locale del tronco.

    Usa il quaternione unitario fornito dall'IMU ROS nella convenzione ``(x, y, z, w)``
    applicando la rotazione inversa (coniugato del quaternione) tramite formula
    vettoriale di Rodrigues, senza costruire matrici 3x3 ne' chiamare sin/cos:
    - Robot perfettamente eretto ``(0, 0, 0, 1)`` -> ``[0.0, 0.0, -1.0]``.
    - Robot inclinato di 90 gradi -> la componente ``z`` diventa ``0.0``.
    """
    norm_sq = qx * qx + qy * qy + qz * qz + qw * qw
    out = np.empty(3, dtype=np.float32)
    if not np.isfinite(norm_sq) or norm_sq < 1e-12:
        out[0] = 0.0
        out[1] = 0.0
        out[2] = -1.0
        return out
    inv_norm = 1.0 / math.sqrt(norm_sq)
    qx *= inv_norm
    qy *= inv_norm
    qz *= inv_norm
    qw *= inv_norm
    # t = 2 * cross([qx, qy, qz], [0, 0, -1])
    tx = -2.0 * qy
    ty = 2.0 * qx
    tz = 0.0
    # Rotazione inversa di v=[0, 0, -1]: v - qw * t + cross([qx, qy, qz], t)
    gx = -qw * tx + (qy * tz - qz * ty)
    gy = -qw * ty + (qz * tx - qx * tz)
    gz = -1.0 - qw * tz + (qx * ty - qy * tx)
    out[0] = gx
    out[1] = gy
    out[2] = gz
    return out


def _right_hand_fk(q4: np.ndarray) -> np.ndarray:
    """Cinematica diretta 4-DoF della punta della mano destra nel frame ``trunk``."""
    q0, q1, q2, q3 = float(q4[0]), float(q4[1]), float(q4[2]), float(q4[3])
    c0, s0 = math.cos(q0), math.sin(q0)
    c1, s1 = math.cos(q1), math.sin(q1)
    c2, s2 = math.cos(q2), math.sin(q2)
    c3, s3 = math.cos(q3), math.sin(q3)

    ry0 = np.array([[c0, 0.0, s0], [0.0, 1.0, 0.0], [-s0, 0.0, c0]], dtype=np.float64)
    rx1 = np.array([[1.0, 0.0, 0.0], [0.0, c1, -s1], [0.0, s1, c1]], dtype=np.float64)
    ry2 = np.array([[c2, 0.0, s2], [0.0, 1.0, 0.0], [-s2, 0.0, c2]], dtype=np.float64)
    rz3 = np.array([[c3, -s3, 0.0], [s3, c3, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    p = np.array([0.0, -0.077, 0.1845], dtype=np.float64)
    rot = ry0
    p = p + rot @ np.array([0.0025, -0.068, -0.0135], dtype=np.float64)
    rot = rot @ rx1
    p = p + rot @ np.array([0.0, -0.044428, 0.0], dtype=np.float64)
    rot = rot @ ry2
    p = p + rot @ np.array([0.0, -0.1215, 0.0], dtype=np.float64)
    rot = rot @ rz3
    return p + rot @ np.array([0.0, -0.135, 0.0], dtype=np.float64)


def _solve_right_hand_ik(
    target_xyz: np.ndarray,
    q_init: np.ndarray,
    max_iters: int = 15,
    damping: float = 0.05,
) -> np.ndarray:
    """CLIK Damped Least-Squares a 4 DoF per raggiungere ``target_xyz`` nel frame ``trunk``."""
    target = np.asarray(target_xyz, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(target)):
        return np.asarray(q_init, dtype=np.float32).copy()

    q = np.clip(np.asarray(q_init, dtype=np.float64), RIGHT_ARM_MIN, RIGHT_ARM_MAX)
    q_ref = DEFAULT_JOINT_POS[6:10].astype(np.float64)
    eps = 1e-5
    reg = (damping * damping) * np.eye(3, dtype=np.float64)

    for _ in range(max_iters):
        p_curr = _right_hand_fk(q)
        err = target - p_curr
        if float(np.linalg.norm(err)) < 1e-3:
            break
        jac = np.empty((3, 4), dtype=np.float64)
        for j in range(4):
            q_pert = q.copy()
            q_pert[j] += eps
            jac[:, j] = (_right_hand_fk(q_pert) - p_curr) / eps
        dq = jac.T @ np.linalg.solve(jac @ jac.T + reg, err)
        # Piccolo richiamo posturale verso la posa naturale senza dominare il task cartesiano
        q = q + dq + 0.01 * (q_ref - q)
        q = np.clip(q, RIGHT_ARM_MIN, RIGHT_ARM_MAX)

    return q.astype(np.float32)


# ==============================================================================
# 5. Classe principale RobotAgent
# ==============================================================================


class RobotAgent:
    """Controllore matematico puro del Booster K1 (PD 500 Hz + policy RL 50 Hz).

    Ciclo di utilizzo tipico da parte del nodo ROS 2 (``SimRobNode``):
    1. A ogni messaggio ``/imu/data`` -> ``update_imu(quat_xyzw, gyro_xyz)``
    2. A ogni comando dal Perceptor -> ``set_command(vx, vy, wz, ...)``
    3. A ogni messaggio ``/joint_states`` (500 Hz) -> ``update_joints(...)`` seguito
       da ``torques = step()`` per ottenere le 22 coppie da inviare a Gazebo.
    """

    def __init__(
        self,
        onnx_path: str | Path = "src/booster_k1_control/models/k1_walk.onnx",
        decimation: int = 10,
        use_rl: bool = False,
        kd_scale: float = 1.0,
    ) -> None:
        """Inizializza mappe giunti, eventuale sessione ONNX e stato di sicurezza.

        Args:
            onnx_path: Percorso del modello ``k1_walk.onnx``. Se relativo e non
                trovato nella directory corrente, viene risolto rispetto al file.
            decimation: Rapporto tra frequenza PD (500 Hz) e frequenza policy RL:
                con ``decimation=10``, ``_update_policy_target()`` gira a 50 Hz.
            use_rl: Se ``False`` mantiene solo la postura eretta PD (Passo 1);
                se ``True`` carica ONNX Runtime e attiva la camminata RL (Passo 2).
            kd_scale: Fattore moltiplicativo applicato a ``KD`` nel loop PD Python.
                Usare ``1.0`` nei test standalone, ``0.0`` quando lo smorzamento e'
                gia' integrato implicitamente in C++ da Gazebo DART (zero ritardo).
        """
        # Risoluzione robusta del path ONNX (funziona anche lanciando pytest da altrove)
        resolved_path = Path(onnx_path)
        if not resolved_path.is_absolute() and not resolved_path.exists():
            resolved_path = Path(__file__).resolve().parent / resolved_path
        self._onnx_path = resolved_path
        self._decimation = decimation
        self._use_rl = use_rl
        self._kd: np.ndarray = (KD * float(kd_scale)).astype(np.float32)

        # Pre-calcola la mappa indici da CANONICAL_JOINTS (22) a POLICY_JOINTS (20)
        # e i rispettivi angoli di default per evitare ricerche per nome a 50 Hz.
        self._joint_policy_idx = np.array(
            [CANONICAL_JOINTS.index(name) for name in POLICY_JOINTS], dtype=np.int64
        )
        self._default_policy_pos: np.ndarray = DEFAULT_JOINT_POS[self._joint_policy_idx]

        # Indice (8) di ``right_elbow_pitch_joint`` dentro CANONICAL_JOINTS,
        # usato per sottrarre RIGHT_ELBOW_ACTION_OFFSET in _update_policy_target().
        self._right_elbow_pitch_idx = CANONICAL_JOINTS.index("right_elbow_pitch_joint")

        # Carica la sessione ONNX Runtime solo se la locomozione RL e' abilitata.
        self._ort_session: ort.InferenceSession | None = None
        self._ort_in_name: str = ""
        self._ort_out_name: str = ""
        if self._use_rl:
            self._ort_session = ort.InferenceSession(
                str(self._onnx_path), providers=["CPUExecutionProvider"]
            )
            self._ort_in_name = self._ort_session.get_inputs()[0].name
            self._ort_out_name = self._ort_session.get_outputs()[0].name

        # Inizializza tutti i buffer sensoriali, comandi e memoria temporale RL.
        self.reset()

    def reset(self) -> None:
        """Riporta sensori, comandi, target e storia RL allo stato iniziale sicuro."""
        # Contatore passi a 500 Hz e ultimo sim_time in cui e' stata eseguita la policy RL.
        self._step_count: int = 0
        self._last_policy_sim_time: float | None = None

        # Stato dei 22 giunti nell'ordine CANONICAL_JOINTS.
        # ``_has_joints`` resta False finche' Gazebo non invia il primo /joint_states.
        self._q: np.ndarray = DEFAULT_JOINT_POS.copy()
        self._dq: np.ndarray = np.zeros(22, dtype=np.float32)
        self._effort: np.ndarray = np.zeros(22, dtype=np.float32)
        self._has_joints: bool = False

        # Stato IMU del tronco: giroscopio nullo, gravita' verso -Z e yaw iniziale 0.
        self._gyro: np.ndarray = np.zeros(3, dtype=np.float32)
        self._proj_gravity: np.ndarray = np.array([0.0, 0.0, -1.0], dtype=np.float32)
        self._yaw: float = 0.0
        self._has_imu: bool = False

        # Ultimi comandi ricevuti dal Perceptor: fermo, testa dritta, nessun estop.
        self._cmd_vel: np.ndarray = np.zeros(3, dtype=np.float32)
        self._cmd_vel_filtered: np.ndarray = np.zeros(3, dtype=np.float32)
        self._heading_ref: float | None = None
        self._head_target: np.ndarray = np.zeros(2, dtype=np.float32)
        self._emergency_stop: bool = False
        self._com_height_offset: float = 0.0
        self._use_arm_targets: bool = False
        self._left_arm_target: np.ndarray = DEFAULT_JOINT_POS[2:6].copy()
        self._right_arm_target: np.ndarray = DEFAULT_JOINT_POS[6:10].copy()
        self._use_right_hand_ik: bool = False
        self._last_ik_target: tuple[float, float, float] | None = None

        # Posa desiderata inviata al controllore PD (parte dalla posa di default).
        self._q_target: np.ndarray = DEFAULT_JOINT_POS.copy()

        # Memoria temporale della policy RL:
        # - _obs_history: buffer circolare (10, 69) con gli ultimi 10 frame
        # - _history_initialized: al primo step RL ripete l'osservazione 10 volte
        # - _last_action: ultima uscita grezza della rete (20 float) re-iniettata in obs
        # - _filtered_q_target: stato del filtro esponenziale sui 22 giunti
        self._obs_history: np.ndarray = np.zeros((HISTORY_LEN, OBS_DIM), dtype=np.float32)
        self._history_initialized: bool = False
        self._last_action: np.ndarray = np.zeros(len(POLICY_JOINTS), dtype=np.float32)
        self._filtered_q_target: np.ndarray = DEFAULT_JOINT_POS.copy()

    @property
    def use_rl(self) -> bool:
        """Restituisce ``True`` se il backend attivo e' la policy RL ONNX."""
        return self._use_rl

    def _reset_rl_state(self) -> None:
        """Azzera rampa velocita', memoria storica RL e stato del filtro target."""
        self._cmd_vel_filtered.fill(0.0)
        self._last_action.fill(0.0)
        self._history_initialized = False
        self._heading_ref = None
        self._last_policy_sim_time = None
        self._filtered_q_target[:] = self._q if self._has_joints else DEFAULT_JOINT_POS

    def set_backend(self, backend: str) -> None:
        """Commuta dinamicamente tra backend ``'rl_onnx'`` e ``'pinocchio_pd'``."""
        want_rl = backend == "rl_onnx"
        if want_rl == self._use_rl:
            return
        if want_rl and self._ort_session is None:
            self._ort_session = ort.InferenceSession(
                str(self._onnx_path), providers=["CPUExecutionProvider"]
            )
            self._ort_in_name = self._ort_session.get_inputs()[0].name
            self._ort_out_name = self._ort_session.get_outputs()[0].name
        self._use_rl = want_rl
        self._reset_rl_state()

    def update_joints(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        effort: np.ndarray | None = None,
    ) -> None:
        """Aggiorna posizioni [rad], velocita' [rad/s] e coppie [Nm] dei 22 giunti.

        I vettori in ingresso devono gia' seguire l'ordine ``CANONICAL_JOINTS``.
        Imposta ``_has_joints = True`` abilitando il calcolo delle coppie in ``step()``.
        """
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
        """Aggiorna orientamento del tronco (quaternione ROS ``xyzw``) e giroscopio.

        Calcola subito ``_proj_gravity`` nel frame del tronco (usata per il
        rilevamento caduta e la policy RL) e l'angolo ``_yaw`` per l'Heading Hold.
        """
        qx, qy, qz, qw = quat_xyzw
        fqx, fqy, fqz, fqw = float(qx), float(qy), float(qz), float(qw)
        gx, gy, gz = gyro_xyz
        fgx, fgy, fgz = float(gx), float(gy), float(gz)
        if not (
            math.isfinite(fqx)
            and math.isfinite(fqy)
            and math.isfinite(fqz)
            and math.isfinite(fqw)
            and math.isfinite(fgx)
            and math.isfinite(fgy)
            and math.isfinite(fgz)
        ):
            return

        norm_sq = fqx * fqx + fqy * fqy + fqz * fqz + fqw * fqw
        if norm_sq < 1e-12:
            return
        inv_norm = 1.0 / math.sqrt(norm_sq)
        fqx *= inv_norm
        fqy *= inv_norm
        fqz *= inv_norm
        fqw *= inv_norm

        self._proj_gravity = _projected_gravity_from_xyzw(fqx, fqy, fqz, fqw)
        self._yaw = math.atan2(
            2.0 * (fqw * fqz + fqx * fqy),
            1.0 - 2.0 * (fqy * fqy + fqz * fqz),
        )
        self._has_imu = True
        self._gyro = np.array([fgx, fgy, fgz], dtype=np.float32)

    def set_command(
        self,
        vx: float = 0.0,
        vy: float = 0.0,
        wz: float = 0.0,
        head_yaw: float = 0.0,
        head_pitch: float = 0.0,
        emergency_stop: bool = False,
        controller_backend: str | None = None,
        com_height_offset: float = 0.0,
        use_arm_joint_targets: bool = False,
        left_arm_q: tuple[float, ...] | list[float] | np.ndarray | None = None,
        right_arm_q: tuple[float, ...] | list[float] | np.ndarray | None = None,
        use_right_hand_ik: bool = False,
        right_hand_target_body: tuple[float, float, float] | np.ndarray | None = None,
    ) -> None:
        """Imposta i riferimenti di moto e manipolazione dal Middle layer (Perceptor)."""
        self._cmd_vel[0] = vx
        self._cmd_vel[1] = vy
        self._cmd_vel[2] = wz
        self._head_target[0] = float(np.clip(head_yaw, -HEAD_YAW_MAX, HEAD_YAW_MAX))
        self._head_target[1] = float(np.clip(head_pitch, HEAD_PITCH_MIN, HEAD_PITCH_MAX))
        self._emergency_stop = bool(emergency_stop)

        if not self._emergency_stop and controller_backend in ("rl_onnx", "pinocchio_pd"):
            self.set_backend(controller_backend)

        self._com_height_offset = float(np.clip(com_height_offset, COM_OFFSET_MIN, COM_OFFSET_MAX))
        self._use_arm_targets = bool(use_arm_joint_targets)
        if self._use_arm_targets:
            if left_arm_q is not None and len(left_arm_q) >= 4:
                self._left_arm_target = np.clip(
                    np.asarray(left_arm_q[:4], dtype=np.float32), LEFT_ARM_MIN, LEFT_ARM_MAX
                )
            if right_arm_q is not None and len(right_arm_q) >= 4:
                self._right_arm_target = np.clip(
                    np.asarray(right_arm_q[:4], dtype=np.float32), RIGHT_ARM_MIN, RIGHT_ARM_MAX
                )

        self._use_right_hand_ik = bool(use_right_hand_ik) and not self._use_arm_targets
        if self._use_right_hand_ik and right_hand_target_body is not None:
            t_xyz = (
                float(right_hand_target_body[0]),
                float(right_hand_target_body[1]),
                float(right_hand_target_body[2]),
            )
            if self._last_ik_target is None or any(
                abs(a - b) > 1e-4 for a, b in zip(t_xyz, self._last_ik_target, strict=True)
            ):
                q_seed = self._q[6:10] if self._has_joints else self._right_arm_target
                self._right_arm_target = _solve_right_hand_ik(np.array(t_xyz), q_seed)
                self._last_ik_target = t_xyz
        else:
            self._last_ik_target = None

    def is_fallen(self, cos_tilt_threshold: float = 0.5) -> bool:
        """Restituisce ``True`` se il tronco e' inclinato oltre la soglia di sicurezza.

        Geometricamente ``_proj_gravity[2] = -cos(theta)``, dove ``theta`` e' l'angolo
        tra l'asse verticale del tronco e la verticale del mondo:
        - Da dritto (``theta = 0``): ``_proj_gravity[2] = -1.0``.
        - Oltre 60 gradi (``cos(60) = 0.5``): ``_proj_gravity[2] > -0.5`` -> caduto.
        """
        return bool(self._proj_gravity[2] > -cos_tilt_threshold)

    def _update_policy_target(self) -> None:
        """Esegue un passo della policy RL ``k1_walk.onnx`` a 50 Hz per aggiornare ``_q_target``.

        Fasi eseguite:
        1. Compone il vettore di osservazione corrente (69 float) con i dati IMU,
           i comandi saturati e lo stato dei 20 giunti nell'ordine ``POLICY_JOINTS``.
        2. Aggiorna la finestra storica ``(10, 69)`` ripetendo al primo passo o
           scorrendo di un posto nei passi successivi.
        3. Esegue la rete ONNX ``(1, 690) -> (20,)`` e salva l'azione grezza in
           ``_last_action`` prima di applicare scala e offset.
        4. Proietta le 20 azioni sui 22 giunti canonici, applica l'offset sul gomito
           destro, scala per ``ACTION_SCALE``, filtra con ``ACTION_FILTER`` e aggiorna
           solo ``_q_target[2:]`` per non interferire con i 2 giunti della testa.
        """
        if self._ort_session is None:
            return

        # 1. Costruzione osservazione singola (69 float)
        # Satura i comandi entro l'inviluppo di velocita' visto durante l'addestramento.
        vx_des = float(np.clip(self._cmd_vel[0], VX_MIN, VX_MAX))
        vy_des = float(np.clip(self._cmd_vel[1], -VY_MAX, VY_MAX))
        wz_des = float(np.clip(self._cmd_vel[2], -WZ_MAX, WZ_MAX))

        # Applica una rampa dolce (slew-rate limiting) sui comandi di velocita'
        # per evitare scalini bruschi alla partenza, consentendo una frenata piu' rapida.
        curr_vx = float(self._cmd_vel_filtered[0])
        dvx_lim = (
            MAX_DVX_BRAKE_STEP
            if (abs(vx_des) < abs(curr_vx) or vx_des * curr_vx < 0.0)
            else MAX_DVX_STEP
        )
        self._cmd_vel_filtered[0] += float(np.clip(vx_des - curr_vx, -dvx_lim, dvx_lim))
        self._cmd_vel_filtered[1] += float(
            np.clip(vy_des - float(self._cmd_vel_filtered[1]), -MAX_DVY_STEP, MAX_DVY_STEP)
        )
        self._cmd_vel_filtered[2] += float(
            np.clip(wz_des - float(self._cmd_vel_filtered[2]), -MAX_DWZ_STEP, MAX_DWZ_STEP)
        )

        # Mantenimento rotta (Heading Hold) tramite yaw IMU: attivo sia in marcia che
        # durante tutta la rampa di decelerazione quando wz desiderato e' nullo.
        wants_translation = (
            math.hypot(vx_des, vy_des) > 1e-2
            or math.hypot(float(self._cmd_vel_filtered[0]), float(self._cmd_vel_filtered[1])) > 1e-2
        )
        wants_turn = abs(wz_des) >= 1e-3 or abs(float(self._cmd_vel_filtered[2])) >= 1e-3
        if not self._has_imu or wants_turn or not wants_translation:
            self._heading_ref = self._yaw if self._has_imu else None
            wz_cmd = float(self._cmd_vel_filtered[2])
        else:
            if self._heading_ref is None:
                self._heading_ref = self._yaw
            yaw_err = math.atan2(
                math.sin(self._heading_ref - self._yaw),
                math.cos(self._heading_ref - self._yaw),
            )
            wz_cmd = float(np.clip(HEADING_KP * yaw_err, -HEADING_WZ_MAX, HEADING_WZ_MAX))

        cmd_obs = np.array(
            [self._cmd_vel_filtered[0], self._cmd_vel_filtered[1], wz_cmd],
            dtype=np.float32,
        )
        # La rete osserva lo scostamento dalla posa di default (non gli angoli assoluti)
        # e le velocita' articolari scalate di 0.1 nell'ordine POLICY_JOINTS (20 DoF).
        q_policy = self._q[self._joint_policy_idx] - self._default_policy_pos
        dq_policy = self._dq[self._joint_policy_idx] * OBS_DOF_VEL_SCALE

        obs = np.concatenate(
            (
                self._gyro,  # [0:3]   velocita' angolare tronco (rad/s)
                self._proj_gravity,  # [3:6]   gravita' proiettata nel frame tronco
                cmd_obs,  # [6:9]   comando (vx, vy, wz) filtrato + Heading Hold
                q_policy,  # [9:29]  scostamento posizione 20 giunti policy
                dq_policy,  # [29:49] velocita' 20 giunti * 0.1
                self._last_action,  # [49:69] azione grezza precedente (20 float)
            )
        ).astype(np.float32, copy=False)
        np.clip(obs, -CLIP_OBS, CLIP_OBS, out=obs)

        # 2. Aggiornamento finestra storica (10 x 69):
        #    - primo step (history_init="repeat"): riempie tutti i 10 slot con obs
        #    - step successivi (FIFO): scarta il frame piu' vecchio e accoda obs
        if not self._history_initialized:
            self._obs_history[:] = obs
            self._history_initialized = True
        else:
            self._obs_history[:-1] = self._obs_history[1:]
            self._obs_history[-1] = obs

        # 3. Inferenza ONNX: (1, 690) -> (1, 20)
        # ``np.ascontiguousarray`` garantisce memoria lineare C per ONNX Runtime.
        obs_input = np.ascontiguousarray(self._obs_history.reshape(1, HISTORY_LEN * OBS_DIM))
        raw_action = self._ort_session.run([self._ort_out_name], {self._ort_in_name: obs_input})[
            0
        ].reshape(-1)
        action = np.clip(raw_action.astype(np.float32), -CLIP_ACTION, CLIP_ACTION)
        # Salva l'azione grezza *prima* di scala e offset: e' esattamente cio' che
        # la rete si aspetta al passo successivo nel blocco [49:69] di obs.
        self._last_action = action.copy()

        # 4. Mappatura sui 22 giunti canonici, offset gomito destro e filtro passa-basso
        action_canonical = np.zeros(22, dtype=np.float32)
        action_canonical[self._joint_policy_idx] = action
        # Sottrae 0.2 *prima* di moltiplicare per ACTION_SCALE (0.25 -> -0.05 rad netti).
        action_canonical[self._right_elbow_pitch_idx] -= RIGHT_ELBOW_ACTION_OFFSET

        dof_target = DEFAULT_JOINT_POS + action_canonical * ACTION_SCALE
        # Filtro esponenziale (0.2 * precedente + 0.8 * nuovo) per smussare gli scalini 50 Hz.
        self._filtered_q_target = (
            1.0 - ACTION_FILTER
        ) * self._filtered_q_target + ACTION_FILTER * dof_target

        # Aggiorna solo braccia e gambe (indici 2..21), lasciando 0 e 1 alla testa.
        self._q_target[2:] = self._filtered_q_target[2:]

    def step(self, sim_time: float | None = None) -> np.ndarray:
        """Esegue un passo di controllo a 500 Hz e restituisce le 22 coppie [Nm].

        Args:
            sim_time: Timestamp corrente della simulazione [s] (es. da ``JointState.header.stamp``).
                Se fornito (> 0), la policy RL viene eseguita esattamente ogni
                ``decimation * CONTROL_DT`` secondi di simulazione anche se QoS ``depth=1``
                scarta qualche pacchetto ``/joint_states`` sotto carico grafico.
                Se ``None`` o ``<= 0``, usa il contatore discreto ``_step_count % _decimation``.

        Sicurezza: se ``_emergency_stop`` e' attivo, il robot e' caduto oppure non
        e' ancora arrivato alcun ``/joint_states``, restituisce subito 22 zeri.
        """
        if self._emergency_stop or self.is_fallen():
            self._reset_rl_state()
            return np.zeros(22, dtype=np.float32)
        if not self._has_joints:
            return np.zeros(22, dtype=np.float32)

        # I 2 giunti della testa (indici 0 e 1) seguono sempre direttamente il comando.
        self._q_target[0] = self._head_target[0]
        self._q_target[1] = self._head_target[1]

        # Quando use_rl=True, aggiorna i target di braccia e gambe ogni decimation cicli (50 Hz).
        if self._use_rl:
            if sim_time is not None and sim_time > 0.0:
                policy_dt = self._decimation * CONTROL_DT
                if (
                    self._last_policy_sim_time is None
                    or sim_time < self._last_policy_sim_time
                    or (sim_time - self._last_policy_sim_time) >= (policy_dt - 1e-4)
                ):
                    self._update_policy_target()
                    self._last_policy_sim_time = sim_time
            elif self._step_count % self._decimation == 0:
                self._update_policy_target()
        else:
            self._q_target[2:] = DEFAULT_JOINT_POS[2:]
            if abs(self._com_height_offset) > 1e-5:
                dknee = float(-4.0 * self._com_height_offset)
                for idx in (10, 16):
                    self._q_target[idx] = DEFAULT_JOINT_POS[idx] - 0.5 * dknee
                for idx in (13, 19):
                    self._q_target[idx] = DEFAULT_JOINT_POS[idx] + dknee
                for idx in (14, 20):
                    self._q_target[idx] = DEFAULT_JOINT_POS[idx] - 0.5 * dknee

        # Eventuale override manipolazione braccia / IK cartesiana mano destra
        if self._use_arm_targets:
            self._q_target[2:6] = self._left_arm_target
            self._q_target[6:10] = self._right_arm_target
        elif self._use_right_hand_ik:
            self._q_target[6:10] = self._right_arm_target

        self._step_count += 1
        # A ogni ciclo (500 Hz) calcola le coppie di inseguimento tramite kernel Numba.
        return _pd_torques(self._q_target, self._q, self._dq, KP, self._kd, EFFORT_LIMIT)


# ==============================================================================
# 6. Smoke test standalone (eseguibile senza Gazebo ne' ROS 2)
# ==============================================================================
if __name__ == "__main__":
    # Istanzia l'agente in modalita' PD puro (use_rl=False) e verifica la risposta
    # di richiamo su una singola perturbazione articolare.
    agent = RobotAgent()
    q_test = DEFAULT_JOINT_POS.copy()
    q_test[13] += 0.1  # Piega il ginocchio sinistro (indice 13, KP=100) di +0.1 rad
    agent.update_joints(q_test, np.zeros(22, dtype=np.float32))
    agent.update_imu()  # Tronco perfettamente eretto: quaternione (0, 0, 0, 1)

    # Esegue un passo PD: tau[13] = 100 * (0.3 - 0.4) - 2 * 0 = -10.0 Nm
    coppie = agent.step()
    print("Caduto?", agent.is_fallen())
    print("Coppia ginocchio sx (attesa -10.0 Nm):", float(coppie[13]))
    print("Tutte le 22 coppie:", np.round(coppie, 2))
