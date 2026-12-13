"""Unit test per RobotAgent (Passo 1: controllo PD, sicurezza e reset)."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from robot_agent import (  # noqa: E402
    DEFAULT_JOINT_POS,
    EFFORT_LIMIT,
    HEAD_PITCH_MAX,
    HEAD_PITCH_MIN,
    HEAD_YAW_MAX,
    RobotAgent,
    _projected_gravity_from_xyzw,
    _right_hand_fk,
)


def test_zero_torques_before_first_joint_update() -> None:
    """Prima del primo aggiornamento dei giunti, step() restituisce 22 zeri."""
    agent = RobotAgent()
    tau = agent.step()
    assert tau.shape == (22,)
    assert tau.dtype == np.float32
    assert np.all(tau == 0.0)


def test_zero_torques_at_default_pose() -> None:
    """Alla posa di default con velocità nulle, step() restituisce 22 zeri."""
    agent = RobotAgent()
    agent.update_joints(DEFAULT_JOINT_POS.copy(), np.zeros(22, dtype=np.float32))
    agent.update_imu()
    tau = agent.step()
    assert np.allclose(tau, 0.0)


def test_pd_response_and_effort_saturation() -> None:
    """Verifica legge PD su singolo giunto e saturazione entro EFFORT_LIMIT."""
    agent = RobotAgent()
    dq_zero = np.zeros(22, dtype=np.float32)

    # Errore +0.1 rad sul ginocchio sx (indice 13, KP=100) -> -10.0 Nm
    q_small = DEFAULT_JOINT_POS.copy()
    q_small[13] += 0.1
    agent.update_joints(q_small, dq_zero)
    tau_small = agent.step()
    assert np.isclose(tau_small[13], -10.0, atol=1e-4)

    # Errore grande (+5.0 rad sul ginocchio sx) -> saturazione a -EFFORT_LIMIT[13]
    q_large = DEFAULT_JOINT_POS.copy()
    q_large[13] += 5.0
    agent.update_joints(q_large, dq_zero)
    tau_large = agent.step()
    assert np.isclose(tau_large[13], -EFFORT_LIMIT[13], atol=1e-4)
    assert np.all(np.abs(tau_large) <= EFFORT_LIMIT + 1e-6)


def test_head_command_updates_first_two_joints() -> None:
    """I comandi testa agiscono sui primi 2 giunti (KP=4.0)."""
    agent = RobotAgent()
    agent.update_joints(DEFAULT_JOINT_POS.copy(), np.zeros(22, dtype=np.float32))
    agent.set_command(head_yaw=0.2, head_pitch=-0.1)

    tau = agent.step()
    assert np.isclose(tau[0], 0.8, atol=1e-4)
    assert np.isclose(tau[1], -0.4, atol=1e-4)


def test_is_fallen_and_emergency_stop() -> None:
    """Verifica rilevamento caduta, emergency stop e ripristino con reset()."""
    agent = RobotAgent()
    q_bent = DEFAULT_JOINT_POS.copy()
    q_bent[13] += 0.1
    agent.update_joints(q_bent, np.zeros(22, dtype=np.float32))

    # Dritto (identità xyzw = (0, 0, 0, 1))
    agent.update_imu((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    assert agent.is_fallen() is False
    assert np.isclose(agent.step()[13], -10.0, atol=1e-4)

    # Inclinato di 90° sul rollio -> caduto -> coppie azzerate
    half_sqrt2 = float(np.sqrt(0.5))
    agent.update_imu((half_sqrt2, 0.0, 0.0, half_sqrt2), (0.0, 0.0, 0.0))
    assert agent.is_fallen() is True
    assert np.all(agent.step() == 0.0)

    # Torna dritto, ma con emergency_stop attivo -> coppie ancora azzerate
    agent.update_imu((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    assert agent.is_fallen() is False
    agent.set_command(emergency_stop=True)
    assert np.all(agent.step() == 0.0)

    # Dopo reset(), _has_joints torna False ed emergency_stop torna False
    agent.reset()
    assert np.all(agent.step() == 0.0)
    agent.update_joints(q_bent, np.zeros(22, dtype=np.float32))
    assert np.isclose(agent.step()[13], -10.0, atol=1e-4)


def test_rl_policy_inference_and_decimation() -> None:
    """Verifica inferenza k1_walk.onnx, saturazione coppie e rispetto comandi testa."""
    agent = RobotAgent(use_rl=True)
    agent.update_joints(DEFAULT_JOINT_POS.copy(), np.zeros(22, dtype=np.float32))
    agent.update_imu((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    agent.set_command(vx=0.4, head_yaw=0.2)

    for _ in range(20):
        tau = agent.step()

    assert tau.shape == (22,)
    assert np.all(np.isfinite(tau))
    assert np.all(np.abs(tau) <= EFFORT_LIMIT + 1e-6)
    assert np.any(tau[2:] != 0.0)
    assert np.isclose(tau[0], 0.8, atol=1e-4)


def test_heading_hold_corrects_yaw_drift() -> None:
    """Con wz=0 e deriva a sinistra (yaw > 0), Heading Hold sterza a destra (wz < 0)."""
    agent = RobotAgent(use_rl=True)
    agent.update_joints(DEFAULT_JOINT_POS.copy(), np.zeros(22, dtype=np.float32))
    # Rotta iniziale yaw = 0 rad
    agent.update_imu((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    agent.set_command(vx=0.4, wz=0.0)
    agent.step()

    # Simula deviazione a sinistra di ~11.5 gradi (yaw = +0.2 rad -> sin(0.1), cos(0.1))
    half_yaw = 0.1
    agent.update_imu((0.0, 0.0, float(np.sin(half_yaw)), float(np.cos(half_yaw))), (0.0, 0.0, 0.0))
    for _ in range(agent._decimation):
        agent.step()

    # Slot 8 dell'ultimo frame di osservazione contiene wz_cmd
    wz_obs = float(agent._obs_history[-1, 8])
    assert wz_obs < -0.2


def test_rl_sim_time_scheduling_handles_dropped_packets() -> None:
    """Con pacchetti diradati (200 Hz invece di 500 Hz), la policy gira comunque a 50 Hz sim."""
    agent = RobotAgent(use_rl=True)
    agent.update_joints(DEFAULT_JOINT_POS.copy(), np.zeros(22, dtype=np.float32))
    agent.update_imu((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))
    agent.set_command(vx=0.4)

    policy_updates = 0
    prev_last_action = agent._last_action.copy()
    # Simula 0.10 s a 200 Hz (dt = 0.005 s, come se depth=1 scartasse pacchetti sotto carico GUI)
    for k in range(20):
        t_sim = 1.0 + k * 0.005
        agent.step(sim_time=t_sim)
        if not np.array_equal(agent._last_action, prev_last_action):
            policy_updates += 1
            prev_last_action = agent._last_action.copy()

    # In 0.10 s (t = 1.000, 1.020, 1.040, 1.060, 1.080) la policy deve aggiornarsi 5 volte (50 Hz)
    assert policy_updates == 5


def test_imu_quaternion_guards_and_normalization() -> None:
    """Quaternioni NaN/zero sono ignorati e i non unitari sono normalizzati."""
    g_zero = _projected_gravity_from_xyzw(0.0, 0.0, 0.0, 0.0)
    assert np.allclose(g_zero, [0.0, 0.0, -1.0])
    g_nan = _projected_gravity_from_xyzw(float("nan"), 0.0, 0.0, 1.0)
    assert np.allclose(g_nan, [0.0, 0.0, -1.0])

    agent = RobotAgent()
    agent.update_imu((0.0, 0.0, 0.0, 5.0), (0.1, 0.2, 0.3))
    assert np.allclose(agent._proj_gravity, [0.0, 0.0, -1.0], atol=1e-5)
    assert np.isclose(agent._yaw, 0.0, atol=1e-5)

    # Un quaternione corrotto dopo uno valido non deve sporcare lo stato precedente
    agent.update_imu((0.0, 0.0, 0.0, float("nan")), (9.0, 9.0, 9.0))
    assert np.all(np.isfinite(agent._proj_gravity))
    assert np.isclose(agent._gyro[0], 0.1, atol=1e-5)


def test_head_clamping_rl_reset_after_estop_and_heading_hold_braking() -> None:
    """Verifica clip testa URDF, reset memoria RL su estop e Heading Hold in frenata."""
    agent = RobotAgent(use_rl=True)
    agent.update_joints(DEFAULT_JOINT_POS.copy(), np.zeros(22, dtype=np.float32))
    agent.update_imu((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))

    # 1. Clamping testa ai limiti URDF
    agent.set_command(head_yaw=5.0, head_pitch=-5.0)
    assert np.isclose(agent._head_target[0], HEAD_YAW_MAX)
    assert np.isclose(agent._head_target[1], HEAD_PITCH_MIN)
    agent.set_command(head_pitch=5.0)
    assert np.isclose(agent._head_target[1], HEAD_PITCH_MAX)

    # 2. Avvia camminata dritta e verifica Heading Hold anche con vx_des=0 durante decelerazione
    agent.set_command(vx=0.4, wz=0.0)
    for _ in range(agent._decimation * 5):
        agent.step()
    assert agent._cmd_vel_filtered[0] > 0.05

    # Deriva a sinistra mentre chiediamo arresto (vx=0): il corpo deve ancora correggere rotta
    half_yaw = 0.1
    agent.update_imu((0.0, 0.0, float(np.sin(half_yaw)), float(np.cos(half_yaw))), (0.0, 0.0, 0.0))
    agent.set_command(vx=0.0, wz=0.0)
    for _ in range(agent._decimation):
        agent.step()
    assert float(agent._obs_history[-1, 8]) < -0.2

    # 3. Emergency stop azzera anche la memoria e la rampa RL
    agent.set_command(emergency_stop=True)
    tau = agent.step()
    assert np.all(tau == 0.0)
    assert np.all(agent._cmd_vel_filtered == 0.0)
    assert agent._history_initialized is False


def test_backend_switching_com_offset_arms_and_right_hand_ik() -> None:
    """Verifica switching backend, squat com_height_offset, braccia e IK mano destra."""
    agent = RobotAgent(use_rl=True)
    agent.update_joints(DEFAULT_JOINT_POS.copy(), np.zeros(22, dtype=np.float32))
    agent.update_imu((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0))

    # Passa a pinocchio_pd con abbassamento CoM e target espliciti braccio sx
    agent.set_command(
        controller_backend="pinocchio_pd",
        com_height_offset=-0.05,
        use_arm_joint_targets=True,
        left_arm_q=[-0.4, -1.0, 0.2, -0.3],
    )
    agent.step()
    assert agent.use_rl is False
    # Ginocchio sinistro flesso di piu' rispetto a default (0.3 + 0.2 = 0.5 rad)
    assert agent._q_target[13] > DEFAULT_JOINT_POS[13] + 0.15
    assert np.isclose(agent._q_target[2], -0.4, atol=1e-4)

    # Attiva IK cartesiana mano destra verso un punto raggiungibile nel frame trunk
    target_xyz = (0.22, -0.20, 0.18)
    agent.set_command(
        controller_backend="pinocchio_pd",
        use_arm_joint_targets=False,
        use_right_hand_ik=True,
        right_hand_target_body=target_xyz,
    )
    agent.step()
    achieved = _right_hand_fk(agent._q_target[6:10])
    assert float(np.linalg.norm(achieved - np.array(target_xyz))) < 0.015
