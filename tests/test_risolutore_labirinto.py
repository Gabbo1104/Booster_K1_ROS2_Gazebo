"""Unit test puri Python (senza ROS 2) per RisolutoreLabirinto."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from risolutore_labirinto import (  # noqa: E402
    STATO_ARRIVATO,
    STATO_ERRORE,
    STATO_IN_CORSO,
    RisolutoreLabirinto,
)


def test_invalid_strategy_raises() -> None:
    with pytest.raises(ValueError):
        RisolutoreLabirinto(strategia="inesistente")


def test_walk_straight_and_center_corridor() -> None:
    solver = RisolutoreLabirinto(seed=42)

    # Corridoio largo e simmetrico -> dritto con wz = 0
    az = solver.calcola_passo(dist_sx=2.0, dist_centro=3.0, dist_dx=2.0)
    assert az.stato == STATO_IN_CORSO
    assert az.comportamento == "walk"
    assert az.vx == pytest.approx(0.45)
    assert az.wz == pytest.approx(0.0)

    # Parete sinistra troppo vicina (< 0.75 m) -> piccola sterzata a destra (wz < 0)
    az_left_wall = solver.calcola_passo(dist_sx=0.40, dist_centro=3.0, dist_dx=1.8)
    assert az_left_wall.comportamento == "walk"
    assert az_left_wall.wz < 0.0

    # Parete destra troppo vicina (< 0.75 m) -> piccola sterzata a sinistra (wz > 0)
    az_right_wall = solver.calcola_passo(dist_sx=1.8, dist_centro=3.0, dist_dx=0.40)
    assert az_right_wall.comportamento == "walk"
    assert az_right_wall.wz > 0.0


def test_turn_max_clearance_and_hysteresis_lock() -> None:
    solver = RisolutoreLabirinto(seed=7)

    # Muro frontale a 0.60 m, molto piu' spazio a destra -> svolta a destra (wz < 0)
    az1 = solver.calcola_passo(dist_sx=0.70, dist_centro=0.60, dist_dx=2.50)
    assert az1.vx == 0.0
    assert az1.wz < 0.0
    assert az1.comportamento == "turn_right"

    # Anche se il rumore fa apparire piu' spazio a sinistra mentre centro=0.90 (< 1.05),
    # l'isteresi mantiene il verso di svolta iniziale (niente oscillazioni!)
    az2 = solver.calcola_passo(dist_sx=3.00, dist_centro=0.90, dist_dx=0.50)
    assert az2.vx == 0.0
    assert az2.wz == az1.wz
    assert az2.comportamento == "turn_right"

    # Quando davanti torna ben libero (>= 1.45 m), riparte dritto
    az3 = solver.calcola_passo(dist_sx=2.00, dist_centro=1.55, dist_dx=2.00)
    assert az3.comportamento == "walk"
    assert az3.vx == pytest.approx(0.45)
    assert solver.direzione_svolta == 0.0


def test_random_strategy_with_seed_and_symmetric_tjunction() -> None:
    s1 = RisolutoreLabirinto(strategia="random", seed=123)
    s2 = RisolutoreLabirinto(strategia="random", seed=123)
    az1 = s1.calcola_passo(dist_sx=3.0, dist_centro=0.5, dist_dx=0.5)
    az2 = s2.calcola_passo(dist_sx=3.0, dist_centro=0.5, dist_dx=0.5)
    assert az1.wz == az2.wz
    assert abs(az1.wz) == pytest.approx(0.85)

    # Bivio a T simmetrico in max_clearance sceglie casualmente +1 o -1
    sym = RisolutoreLabirinto(strategia="max_clearance", seed=99)
    az_sym = sym.calcola_passo(dist_sx=2.00, dist_centro=0.55, dist_dx=2.05)
    assert az_sym.vx == 0.0
    assert abs(az_sym.wz) == pytest.approx(0.85)


def test_fallen_nan_and_target_arrival() -> None:
    solver = RisolutoreLabirinto(seed=1)

    # Caduta -> estop + STATO_ERRORE
    az_fall = solver.calcola_passo(dist_sx=2.0, dist_centro=2.0, dist_dx=2.0, is_fallen=True)
    assert az_fall.stato == STATO_ERRORE
    assert az_fall.comportamento == "estop"
    assert az_fall.vx == 0.0 and az_fall.wz == 0.0

    # Target RGB vicino -> STATO_ARRIVATO
    az_goal = solver.calcola_passo(
        dist_sx=2.0,
        dist_centro=0.85,
        dist_dx=2.0,
        target_visibile=True,
        target_dist=0.50,
    )
    assert az_goal.stato == STATO_ARRIVATO
    assert az_goal.comportamento == "arrived"
    assert az_goal.vx == 0.0 and az_goal.wz == 0.0

    # NaN sul sensore centrale -> trattato come 0.0 m (svolta prudenziale)
    solver.reset()
    az_nan = solver.calcola_passo(dist_sx=2.0, dist_centro=float("nan"), dist_dx=0.5)
    assert az_nan.vx == 0.0
    assert az_nan.wz > 0.0
    assert az_nan.comportamento == "turn_left"


def test_active_head_scan_cardinal_90deg_turn_and_tremaux_backtracking() -> None:
    """Verifica scansione attiva testa, svolta precisa 90° e memoria Trémaux."""
    solver = RisolutoreLabirinto(seed=3)

    # 1. Arrivo nella cella (0,4) -> (1,4) -> (2,4) aggiorna gli archi bidirezionali
    solver.calcola_passo(
        1.5,
        3.0,
        1.5,
        pose_x=0.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.0,
        dist_vista_testa=3.0,
    )
    solver.calcola_passo(
        1.5,
        2.0,
        1.5,
        pose_x=1.5,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.0,
        dist_vista_testa=2.0,
    )
    assert solver.cella_corrente == (1, 4)
    assert solver.visite_archi[((0, 4), 0)] == 1
    assert solver.visite_archi[((1, 4), 2)] == 1

    # 2. Muro frontale a 0.90 m (< 0.96 m) avvia scansione sinistra -> destra
    az_sl = solver.calcola_passo(
        0.85,
        0.90,
        0.85,
        pose_x=3.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.0,
        dist_vista_testa=0.90,
    )
    assert az_sl.comportamento == "scan_left"
    assert az_sl.head_yaw > 0.8
    assert az_sl.vx == 0.0

    # Testa arrivata a sinistra: vede corridoio APERTO (2.8 m)
    solver.calcola_passo(
        0.85,
        0.90,
        0.85,
        pose_x=3.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.85,
        dist_vista_testa=2.8,
    )
    az_sr = solver.calcola_passo(
        0.85,
        0.90,
        0.85,
        pose_x=3.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.85,
        dist_vista_testa=2.8,
    )
    assert az_sr.comportamento == "scan_right"
    assert az_sr.head_yaw < -0.8

    # Testa arrivata a destra: vede muro CHIUSO (0.70 m) -> sceglie sinistra (+90°)
    solver.calcola_passo(
        0.85,
        0.90,
        0.85,
        pose_x=3.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=-0.85,
        dist_vista_testa=0.70,
    )
    az_turn = solver.calcola_passo(
        0.85,
        0.90,
        0.85,
        pose_x=3.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=-0.85,
        dist_vista_testa=0.70,
    )
    assert az_turn.comportamento == "turn_left"
    assert az_turn.wz > 0.0

    # A 62° (vecchio bug uscita diagonale!) deve CONTINUARE a girare verso 90°
    az_mid = solver.calcola_passo(
        1.2,
        1.5,
        0.8,
        pose_x=3.0,
        pose_y=0.0,
        pose_yaw=math.radians(62.0),
        head_yaw_attuale=0.0,
        dist_vista_testa=1.5,
    )
    assert az_mid.comportamento == "turn_left"
    assert az_mid.vx == 0.0

    # A 88° con testa dritta completa la svolta e riprende a camminare!
    az_done = solver.calcola_passo(
        0.8,
        2.5,
        0.8,
        pose_x=3.0,
        pose_y=0.0,
        pose_yaw=math.radians(88.0),
        head_yaw_attuale=0.0,
        dist_vista_testa=2.5,
    )
    assert az_done.comportamento == "walk"
    assert az_done.vx == pytest.approx(0.45)


def test_visual_homing_tracks_red_target() -> None:
    solver = RisolutoreLabirinto(seed=1)

    # Target rosso molto laterale -> ruota sul posto verso il target
    az_rot = solver.calcola_passo(
        1.0, 2.0, 1.0, target_visibile=True, target_yaw=0.60, target_dist=2.0
    )
    assert az_rot.comportamento == "track_turn"
    assert az_rot.vx == 0.0
    assert az_rot.wz > 0.0

    # Target rosso frontale -> cammina verso il target
    az_app = solver.calcola_passo(
        1.0, 2.0, 1.0, target_visibile=True, target_yaw=-0.10, target_dist=1.5
    )
    assert az_app.comportamento == "track_target"
    assert az_app.vx == pytest.approx(0.45)
    assert az_app.wz < 0.0


def test_dead_end_lookahead_and_fast_l_corner() -> None:
    """Verifica Taglio 1 (vicolo cieco marcato visite=2) e Taglio 2 (svolta L senza scan)."""
    # Taglio 1: vicolo cieco frontale rilevato 2 volte di fila -> marca arco chiuso (>= 2)
    s1 = RisolutoreLabirinto(seed=5)
    s1.calcola_passo(
        0.9,
        2.1,
        0.9,
        pose_x=0.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.0,
        dist_vista_testa=2.1,
        vicolo_cieco_frontale=True,
    )
    az_cut = s1.calcola_passo(
        0.9,
        2.1,
        0.9,
        pose_x=0.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.0,
        dist_vista_testa=2.1,
        vicolo_cieco_frontale=True,
    )
    assert s1.visite_archi[((0, 4), 0)] >= 2
    assert az_cut.comportamento == "scan_left"
    assert az_cut.vx == 0.0

    # Taglio 2: curva a L ovvia (sx verde >= 1.38, dx rosso < 1.16) -> salta scan e gira subito!
    s2 = RisolutoreLabirinto(seed=5)
    s2.calcola_passo(
        1.60,
        1.40,
        0.95,
        pose_x=0.0,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.0,
        dist_vista_testa=1.40,
    )
    az_fast = s2.calcola_passo(
        1.05,
        0.90,
        0.85,
        pose_x=0.35,
        pose_y=0.0,
        pose_yaw=0.0,
        head_yaw_attuale=0.0,
        dist_vista_testa=0.90,
    )
    assert az_fast.comportamento == "turn_left"
    assert az_fast.vx == 0.0
    assert az_fast.wz > 0.0
