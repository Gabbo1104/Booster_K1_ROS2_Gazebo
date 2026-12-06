"""Unit test per RobotAgent (Passo 1: controllo PD, sicurezza e reset)."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from robot_agent import DEFAULT_JOINT_POS, EFFORT_LIMIT, RobotAgent  # noqa: E402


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
