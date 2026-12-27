"""
Libreria pura Python (zero import ROS 2) per la risoluzione del labirinto.

Architettura:
- Viene chiamata a passi da ``brain.py`` (o in futuro da un nodo foglia ``py_trees``)
  senza ``while True`` bloccanti interni.
- Funziona sia in modalita' classica reattiva (Livello 1, quando ``dist_vista_testa``
  e' ``None``) sia in **modalita' autonoma completa**:
    1. Ingresso veloce negli incroci (``vx_avanti=0.45``, ``soglia_svolta=0.96``).
    2. Scansione attiva con la testa (``head_yaw = ±0.92 rad``) usando ``gaze_distance``
       per distinguere corridoi a 90° aperti dai muri chiusi.
    3. Svolte cardinali precise di 90°/180° su ``pose_yaw`` + allineamento in corsia.
    4. Memoria topologica di Trémaux sugli archi ``(cella, direzione)`` per non ripetere
       vicoli ciechi o loop, piu' inseguimento visivo RGB (``track_target`` / ``arrived``).
"""

# Abilita la valutazione posticipata delle annotazioni di tipo (es. `float | None`).
from __future__ import annotations

# Modulo standard per controlli numerici scalari (`isnan`, `isfinite`) e trigonometria.
import math

# Modulo standard per scegliere casualmente tra opzioni equivalenti sui bivi simmetrici
# o nella strategia `random` (con supporto a `seed` riproducibile per i test).
import random

# Modulo standard per creare contenitori dati leggeri e leggibili (`@dataclass`).
from dataclasses import dataclass

# Costanti di stato restituite da `calcola_passo`:
# mappano 1-a-1 gli stati di un Behavior Tree `py_trees` (RUNNING / SUCCESS / FAILURE).
STATO_IN_CORSO: str = "IN_CORSO"
STATO_ARRIVATO: str = "ARRIVATO"
STATO_ERRORE: str = "ERRORE"

# Assi cardinali del labirinto k1_labyrinth.sdf [rad]: 0:+X, 1:+Y, 2:-X, 3:-Y.
CARDINAL_YAWS: tuple[float, float, float, float] = (
    0.0,
    math.pi * 0.5,
    math.pi,
    -math.pi * 0.5,
)
PASSO_CELLA: float = 1.50

# Strategie supportate per rompere i pareggi / esplorare.
STRATEGIE_VALID = ("max_clearance", "random")

_DELTA_TO_DIR: dict[tuple[int, int], int] = {
    (1, 0): 0,
    (0, 1): 1,
    (-1, 0): 2,
    (0, -1): 3,
}


def _normalizza_angolo(ang: float) -> float:
    """Riporta un angolo qualsiasi in radianti nell'intervallo [-pi, +pi]."""
    return math.atan2(math.sin(ang), math.cos(ang))


@dataclass(slots=True)
class AzioneLabirinto:
    """Comando di alto livello prodotto ad ogni singolo passo del risolutore."""

    # Velocita' lineare avanti/indietro [m/s] nel frame del tronco.
    vx: float = 0.0
    # Velocita' lineare laterale [m/s] nel frame del tronco.
    vy: float = 0.0
    # Velocita' angolare di rotazione [rad/s] (> 0 sinistra, < 0 destra).
    wz: float = 0.0
    # Angoli testa desiderati [rad] per la scansione attiva agli incroci.
    head_yaw: float = 0.0
    head_pitch: float = 0.0
    # Etichetta descrittiva del comportamento attivo (utile per log e debug).
    comportamento: str = "stand"
    # Stato della missione: STATO_IN_CORSO, STATO_ARRIVATO oppure STATO_ERRORE.
    stato: str = STATO_IN_CORSO


def _sanitizza_distanza(dist: float, fallback: float = 10.0) -> float:
    """Converte valori NaN/inf/negativi in una distanza sicura [m].

    - ``NaN`` -> ``0.0`` (prudenza: tratto il dato rotto come ostacolo vicinissimo).
    - ``+inf`` -> ``fallback`` (10.0 m = via libera oltre il range della depth camera).
    - ``-inf`` o negativi -> ``0.0``.
    """
    val = float(dist)
    if math.isnan(val):
        return 0.0
    if not math.isfinite(val):
        return float(fallback) if val > 0.0 else 0.0
    return max(0.0, val)


class RisolutoreLabirinto:
    """Risolutore di labirinto a passi (reattivo, scansione testa, 90°, Trémaux e RGB)."""

    def __init__(
        self,
        vx_avanti: float = 0.45,
        wz_svolta: float = 0.85,
        soglia_svolta: float = 0.96,
        soglia_via_libera: float = 1.45,
        soglia_corridoio_aperto: float = 1.30,
        angolo_scan_testa: float = 0.92,
        soglia_testa_arrivata: float = 0.70,
        max_passi_scan_lato: int = 22,
        dist_sicurezza_lati: float = 0.75,
        guadagno_centratura: float = 0.8,
        guadagno_allineamento_yaw: float = 0.65,
        wz_centratura_max: float = 0.45,
        tolleranza_bivio: float = 0.15,
        dist_arrivo_target: float = 0.65,
        passo_cella: float = PASSO_CELLA,
        strategia: str = "max_clearance",
        seed: int | None = None,
    ) -> None:
        """Inizializza i parametri di navigazione (tarati sulle corsie da 1.36 m).

        Args:
            vx_avanti: Velocita' di crociera nei corridoi liberi [m/s].
            wz_svolta: Velocita' massima di rotazione sul posto [rad/s].
            soglia_svolta: Distanza frontale [m] sotto la quale inizia la scansione/svolta.
            soglia_via_libera: Soglia di isteresi [m] per la modalita' reattiva classica.
            soglia_corridoio_aperto: Profondita' minima [m] lungo ``gaze_distance`` per
                considerare realmente aperto un corridoio laterale a 90°.
            angolo_scan_testa: Ampiezza yaw della testa durante la scansione [rad].
            soglia_testa_arrivata: Angolo minimo reale della testa [rad] per campionare.
            max_passi_scan_lato: Limite passi per lato (~1.1 s a 20 Hz) se la testa rallenta.
            dist_sicurezza_lati: Soglia laterale [m] sotto cui spinge dolcemente verso il centro.
            guadagno_centratura: Forza proporzionale di repulsione dalle pareti laterali.
            guadagno_allineamento_yaw: Guadagno proporzionale di allineamento all'asse cardinale.
            wz_centratura_max: Limite massimo [rad/s] della correzione di centratura/rotta.
            tolleranza_bivio: Fascia [m] oltre la quale una corsia e' chiaramente piu' lunga.
            dist_arrivo_target: Distanza [m] dal target RGB per dichiarare ``STATO_ARRIVATO``.
            passo_cella: Dimensione cella della griglia del labirinto [m].
            strategia: ``"max_clearance"`` (lato piu' aperto) oppure ``"random"``.
            seed: Seed opzionale per il generatore casuale (utile per test deterministici).
        """
        if strategia not in STRATEGIE_VALID:
            raise ValueError(
                f"Strategia '{strategia}' non valida. Valori ammessi: {STRATEGIE_VALID}."
            )

        self._vx_avanti: float = float(vx_avanti)
        self._wz_svolta: float = float(wz_svolta)
        self._soglia_svolta: float = float(soglia_svolta)
        self._soglia_via_libera: float = max(float(soglia_via_libera), float(soglia_svolta))
        self._soglia_corridoio_aperto: float = float(soglia_corridoio_aperto)
        self._angolo_scan_testa: float = float(angolo_scan_testa)
        self._soglia_testa_arrivata: float = float(soglia_testa_arrivata)
        self._max_passi_scan_lato: int = max(1, int(max_passi_scan_lato))
        self._dist_sicurezza_lati: float = float(dist_sicurezza_lati)
        self._guadagno_centratura: float = float(guadagno_centratura)
        self._guadagno_allineamento_yaw: float = float(guadagno_allineamento_yaw)
        self._wz_centratura_max: float = float(wz_centratura_max)
        self._tolleranza_bivio: float = float(tolleranza_bivio)
        self._dist_arrivo_target: float = float(dist_arrivo_target)
        self._passo_cella: float = max(0.5, float(passo_cella))
        self._strategia: str = strategia
        self._rng = random.Random(seed)

        # Inizializza stato interno, memoria di scansione e grafo di Trémaux.
        self.reset()

    def reset(self) -> None:
        """Riporta il risolutore allo stato iniziale (utile su reset/caduta/py_trees)."""
        self._fase: str = "WALK"
        # 0.0 = cammina dritto | +1.0 = gira a sinistra (+wz) | -1.0 = gira a destra (-wz).
        self._direzione_svolta: float = 0.0
        self._target_yaw: float | None = None
        self._stato: str = STATO_IN_CORSO

        # Stato della scansione attiva della testa agli incroci.
        self._scan_steps: int = 0
        self._scan_stable: int = 0
        self._scan_dist_front: float = 0.0
        self._scan_dist_sx: float = 0.0
        self._scan_dist_dx: float = 0.0

        # Memoria topologica di Trémaux: conteggio bidirezionale dei passaggi per (cella, dir).
        self._cella_corrente: tuple[int, int] | None = None
        self._ultima_cella_scansionata: tuple[int, int] | None = None
        self._visite_archi: dict[tuple[tuple[int, int], int], int] = {}

        # Stato lookahead 2D (Taglio 1: vicolo cieco dritto | Taglio 2: curva a L ovvia).
        self._preview_sx_max: float = 0.0
        self._preview_dx_max: float = 0.0
        self._dead_end_streak: int = 0

    @property
    def stato(self) -> str:
        """Restituisce l'ultimo stato della missione."""
        return self._stato

    @property
    def direzione_svolta(self) -> float:
        """Restituisce il verso di svolta attivo (0.0 dritto, +1.0 sx, -1.0 dx)."""
        return self._direzione_svolta

    @property
    def fase(self) -> str:
        """Restituisce la fase interna corrente (WALK/SCAN_LEFT/SCAN_RIGHT/ALIGN_HEAD/TURN)."""
        return self._fase

    @property
    def visite_archi(self) -> dict[tuple[tuple[int, int], int], int]:
        """Restituisce una copia della mappa di visite di Trémaux ``(cella, dir) -> conteggio``."""
        return dict(self._visite_archi)

    @property
    def cella_corrente(self) -> tuple[int, int] | None:
        """Restituisce l'ultima cella quantizzata raggiunta dal robot."""
        return self._cella_corrente

    def _scegli_direzione_svolta(self, dist_sx: float, dist_dx: float) -> float:
        """Sceglie se ruotare a sinistra (+1.0) o a destra (-1.0) in modalita' classica."""
        if self._strategia == "random" or abs(dist_sx - dist_dx) <= self._tolleranza_bivio:
            return self._rng.choice((1.0, -1.0))
        return 1.0 if dist_sx > dist_dx else -1.0

    def _centra_corridoio(self, dist_sx: float, dist_dx: float) -> float:
        """Applica una piccola repulsione dalle pareti laterali troppo vicine."""
        spinta_da_sx = max(0.0, self._dist_sicurezza_lati - dist_sx)
        spinta_da_dx = max(0.0, self._dist_sicurezza_lati - dist_dx)
        wz = self._guadagno_centratura * (spinta_da_dx - spinta_da_sx)
        return max(-self._wz_centratura_max, min(self._wz_centratura_max, wz))

    def _aggiorna_cella_tremaux(
        self, pose_x: float, pose_y: float
    ) -> tuple[tuple[int, int], float]:
        """Aggiorna cella corrente e conteggio bidirezionale degli archi attraversati."""
        ix = int(round(pose_x / self._passo_cella))
        iy = int(round(pose_y / self._passo_cella)) + 4
        cell = (ix, iy)
        cx = ix * self._passo_cella
        cy = (iy - 4) * self._passo_cella
        dist_centro_cella = math.hypot(pose_x - cx, pose_y - cy)

        if self._cella_corrente is None:
            self._cella_corrente = cell
        elif cell != self._cella_corrente and dist_centro_cella <= 0.58:
            prev = self._cella_corrente
            delta = (cell[0] - prev[0], cell[1] - prev[1])
            dir_passo = _DELTA_TO_DIR.get(delta)
            if dir_passo is not None:
                self._visite_archi[(prev, dir_passo)] = (
                    self._visite_archi.get((prev, dir_passo), 0) + 1
                )
                opp = (dir_passo + 2) % 4
                self._visite_archi[(cell, opp)] = self._visite_archi.get((cell, opp), 0) + 1
            self._cella_corrente = cell
            self._ultima_cella_scansionata = None
            self._preview_sx_max = 0.0
            self._preview_dx_max = 0.0
            self._dead_end_streak = 0

        return cell, dist_centro_cella

    def _scegli_uscita_tremaux(self, cell: tuple[int, int], h_dir: int) -> int:
        """Seleziona la direzione cardinale migliore combinando Trémaux e profondita' vista."""
        left_d = (h_dir + 1) % 4
        fwd_d = h_dir
        right_d = (h_dir - 1) % 4
        back_d = (h_dir + 2) % 4

        candidati: list[int] = []
        if self._scan_dist_sx >= self._soglia_corridoio_aperto:
            candidati.append(left_d)
        if self._scan_dist_front >= 1.25:
            candidati.append(fwd_d)
        if self._scan_dist_dx >= self._soglia_corridoio_aperto:
            candidati.append(right_d)
        candidati.append(back_d)

        aperture = {
            left_d: self._scan_dist_sx,
            fwd_d: self._scan_dist_front,
            right_d: self._scan_dist_dx,
            back_d: 1.50,
        }
        bucket_step = max(0.20, self._tolleranza_bivio * 2.0)

        def _chiave(d: int) -> tuple[int, int, int, float] | tuple[int, int, float]:
            visite = self._visite_archi.get((cell, d), 0)
            is_uturn = 1 if (d == back_d and len(candidati) > 1) else 0
            if self._strategia == "random":
                return (visite, is_uturn, self._rng.random())
            depth_bucket = -int(round(aperture[d] / bucket_step))
            return (visite, is_uturn, depth_bucket, self._rng.random())

        return min(candidati, key=_chiave)

    def _calcola_turno_cardinale(self, pose_yaw: float, head_yaw_attuale: float) -> AzioneLabirinto:
        """Esegue rotazione precisa di 90°/180° verso ``self._target_yaw``."""
        target = 0.0 if self._target_yaw is None else self._target_yaw
        err = _normalizza_angolo(target - pose_yaw)

        if abs(err) <= 0.09:
            if abs(head_yaw_attuale) <= 0.25:
                self._fase = "WALK"
                self._direzione_svolta = 0.0
                self._target_yaw = None
                return AzioneLabirinto(
                    vx=self._vx_avanti,
                    wz=0.0,
                    head_yaw=0.0,
                    comportamento="walk",
                    stato=STATO_IN_CORSO,
                )
            return AzioneLabirinto(
                vx=0.0,
                wz=0.0,
                head_yaw=0.0,
                comportamento="align_head",
                stato=STATO_IN_CORSO,
            )

        # Oltre 0.40 rad mantiene il verso iniziale per evitare flip di segno vicino a ±pi (180°).
        if abs(err) > 0.40:
            wz = self._wz_svolta * self._direzione_svolta
        else:
            mag = max(0.32, min(self._wz_svolta, 2.2 * abs(err)))
            wz = math.copysign(mag, err)

        comp = "turn_left" if wz > 0.0 else "turn_right"
        return AzioneLabirinto(
            vx=0.0,
            wz=wz,
            head_yaw=0.0,
            comportamento=comp,
            stato=STATO_IN_CORSO,
        )

    def _calcola_passo_classico(self, d_sx: float, d_c: float, d_dx: float) -> AzioneLabirinto:
        """Modalita' reattiva classica (Livello 1) usata se ``dist_vista_testa`` e' ``None``."""
        if self._direzione_svolta != 0.0 and d_c >= self._soglia_via_libera:
            self._direzione_svolta = 0.0
        if self._direzione_svolta == 0.0 and d_c < self._soglia_svolta:
            self._direzione_svolta = self._scegli_direzione_svolta(d_sx, d_dx)

        self._stato = STATO_IN_CORSO
        if self._direzione_svolta != 0.0:
            comp = "turn_left" if self._direzione_svolta > 0.0 else "turn_right"
            return AzioneLabirinto(
                vx=0.0,
                wz=self._wz_svolta * self._direzione_svolta,
                comportamento=comp,
                stato=STATO_IN_CORSO,
            )

        return AzioneLabirinto(
            vx=self._vx_avanti,
            wz=self._centra_corridoio(d_sx, d_dx),
            comportamento="walk",
            stato=STATO_IN_CORSO,
        )

    def calcola_passo(
        self,
        dist_sx: float,
        dist_centro: float,
        dist_dx: float,
        *,
        is_fallen: bool = False,
        target_visibile: bool = False,
        target_yaw: float = 0.0,
        target_dist: float = 0.0,
        pose_x: float = 0.0,
        pose_y: float = 0.0,
        pose_yaw: float = 0.0,
        head_yaw_attuale: float = 0.0,
        dist_vista_testa: float | None = None,
        vicolo_cieco_frontale: bool = False,
    ) -> AzioneLabirinto:
        """Esegue un singolo passo decisionale (non bloccante) e restituisce l'azione."""
        # 1. Sicurezza prioritaria: in caso di caduta azzera tutto e segnala errore.
        if is_fallen:
            self._fase = "WALK"
            self._direzione_svolta = 0.0
            self._target_yaw = None
            self._stato = STATO_ERRORE
            return AzioneLabirinto(comportamento="estop", stato=STATO_ERRORE)

        # 2. Target RGB (sfera rossa): arrivo o avvicinamento visivo (visual homing).
        if target_visibile and 0.0 < target_dist <= self._dist_arrivo_target:
            self._fase = "WALK"
            self._direzione_svolta = 0.0
            self._target_yaw = None
            self._stato = STATO_ARRIVATO
            return AzioneLabirinto(comportamento="arrived", stato=STATO_ARRIVATO)

        if target_visibile and target_dist > self._dist_arrivo_target:
            self._fase = "WALK"
            self._direzione_svolta = 0.0
            self._target_yaw = None
            self._stato = STATO_IN_CORSO
            if abs(target_yaw) > 0.35:
                wz_track = max(-self._wz_svolta, min(self._wz_svolta, 1.6 * float(target_yaw)))
                return AzioneLabirinto(
                    vx=0.0,
                    wz=wz_track,
                    head_yaw=0.0,
                    comportamento="track_turn",
                    stato=STATO_IN_CORSO,
                )
            wz_track = max(-0.50, min(0.50, 1.2 * float(target_yaw)))
            return AzioneLabirinto(
                vx=self._vx_avanti,
                wz=wz_track,
                head_yaw=0.0,
                comportamento="track_target",
                stato=STATO_IN_CORSO,
            )

        # 3. Pulizia numerica delle tre distanze ricevute dalla depth camera.
        d_sx = _sanitizza_distanza(dist_sx)
        d_c = _sanitizza_distanza(dist_centro)
        d_dx = _sanitizza_distanza(dist_dx)

        # 4. Compatibilita' retroattiva se non viene fornita `dist_vista_testa`.
        if dist_vista_testa is None:
            return self._calcola_passo_classico(d_sx, d_c, d_dx)

        # 5. Modalita' autonoma completa: Trémaux + scansione attiva testa + svolte 90°/180°.
        d_gaze = _sanitizza_distanza(dist_vista_testa)
        cell, dist_centro_cella = self._aggiorna_cella_tremaux(pose_x, pose_y)
        h_dir = int(round(pose_yaw / (math.pi * 0.5))) % 4
        self._stato = STATO_IN_CORSO

        if self._fase == "WALK":
            err_card = _normalizza_angolo(CARDINAL_YAWS[h_dir] - pose_yaw)

            # Accumulo preview laterale in avvicinamento (Taglio 2: curva a L ovvia).
            if 1.02 <= d_c <= 1.85 and abs(head_yaw_attuale) <= 0.18 and abs(err_card) <= 0.22:
                self._preview_sx_max = max(self._preview_sx_max, d_sx)
                self._preview_dx_max = max(self._preview_dx_max, d_dx)

            # Taglio 1: vicolo cieco frontale confermato -> marca ramo chiuso senza entrarci.
            if (
                vicolo_cieco_frontale
                and abs(head_yaw_attuale) <= 0.18
                and abs(err_card) <= 0.22
                and dist_centro_cella <= 0.38
                and self._ultima_cella_scansionata != cell
            ):
                self._dead_end_streak += 1
            else:
                self._dead_end_streak = 0
            taglio_vicolo_cieco = self._dead_end_streak >= 2
            if taglio_vicolo_cieco:
                self._visite_archi[(cell, h_dir)] = max(self._visite_archi.get((cell, h_dir), 0), 2)

            muro_davanti = (
                d_c < self._soglia_svolta and self._ultima_cella_scansionata != cell
            ) or (d_c < 0.68)
            backtrack_incrocio = (
                self._visite_archi.get((cell, h_dir), 0) >= 1
                and dist_centro_cella <= 0.30
                and self._ultima_cella_scansionata != cell
            )
            if muro_davanti or backtrack_incrocio or taglio_vicolo_cieco:
                # Taglio 2: curva a L evidente (un lato rosso chiuso, l'altro verde/blu libero).
                if muro_davanti and not backtrack_incrocio and self._strategia == "max_clearance":
                    left_d = (h_dir + 1) % 4
                    right_d = (h_dir - 1) % 4
                    sx_ovvio = (
                        self._preview_sx_max >= 1.38
                        and 0.0 < self._preview_dx_max < 1.16
                        and (self._preview_sx_max - self._preview_dx_max) >= 0.28
                        and self._visite_archi.get((cell, left_d), 0) == 0
                    )
                    dx_ovvio = (
                        self._preview_dx_max >= 1.38
                        and 0.0 < self._preview_sx_max < 1.16
                        and (self._preview_dx_max - self._preview_sx_max) >= 0.28
                        and self._visite_archi.get((cell, right_d), 0) == 0
                    )
                    if sx_ovvio or dx_ovvio:
                        scelta_rapida = left_d if sx_ovvio else right_d
                        self._ultima_cella_scansionata = cell
                        self._preview_sx_max = 0.0
                        self._preview_dx_max = 0.0
                        self._dead_end_streak = 0
                        self._target_yaw = CARDINAL_YAWS[scelta_rapida]
                        err0 = _normalizza_angolo(self._target_yaw - pose_yaw)
                        self._direzione_svolta = 1.0 if err0 >= 0.0 else -1.0
                        self._fase = "TURN"
                        return self._calcola_turno_cardinale(pose_yaw, head_yaw_attuale)

                self._scan_dist_front = 0.50 if taglio_vicolo_cieco else d_c
                self._preview_sx_max = 0.0
                self._preview_dx_max = 0.0
                self._dead_end_streak = 0
                self._fase = "SCAN_LEFT"
                self._scan_steps = 0
                self._scan_stable = 0
                return AzioneLabirinto(
                    vx=0.0,
                    wz=0.0,
                    head_yaw=self._angolo_scan_testa,
                    comportamento="scan_left",
                    stato=STATO_IN_CORSO,
                )

            wz_align = self._guadagno_allineamento_yaw * err_card if abs(err_card) < 0.45 else 0.0
            wz_tot = max(
                -self._wz_centratura_max,
                min(self._wz_centratura_max, self._centra_corridoio(d_sx, d_dx) + wz_align),
            )
            return AzioneLabirinto(
                vx=self._vx_avanti,
                wz=wz_tot,
                head_yaw=0.0,
                comportamento="walk",
                stato=STATO_IN_CORSO,
            )

        if self._fase == "SCAN_LEFT":
            self._scan_steps += 1
            if head_yaw_attuale >= self._soglia_testa_arrivata:
                self._scan_stable += 1
                self._scan_dist_sx = d_gaze
            if self._scan_stable >= 2 or self._scan_steps >= self._max_passi_scan_lato:
                if self._scan_stable == 0:
                    self._scan_dist_sx = max(d_sx, d_gaze)
                self._fase = "SCAN_RIGHT"
                self._scan_steps = 0
                self._scan_stable = 0
                return AzioneLabirinto(
                    vx=0.0,
                    wz=0.0,
                    head_yaw=-self._angolo_scan_testa,
                    comportamento="scan_right",
                    stato=STATO_IN_CORSO,
                )
            return AzioneLabirinto(
                vx=0.0,
                wz=0.0,
                head_yaw=self._angolo_scan_testa,
                comportamento="scan_left",
                stato=STATO_IN_CORSO,
            )

        if self._fase == "SCAN_RIGHT":
            self._scan_steps += 1
            if head_yaw_attuale <= -self._soglia_testa_arrivata:
                self._scan_stable += 1
                self._scan_dist_dx = d_gaze
            if self._scan_stable >= 2 or self._scan_steps >= self._max_passi_scan_lato:
                if self._scan_stable == 0:
                    self._scan_dist_dx = max(d_dx, d_gaze)
                self._ultima_cella_scansionata = cell
                scelta = self._scegli_uscita_tremaux(cell, h_dir)
                if scelta == h_dir:
                    self._fase = "ALIGN_HEAD"
                    self._direzione_svolta = 0.0
                    self._target_yaw = None
                    return AzioneLabirinto(
                        vx=0.0,
                        wz=0.0,
                        head_yaw=0.0,
                        comportamento="align_head",
                        stato=STATO_IN_CORSO,
                    )
                self._target_yaw = CARDINAL_YAWS[scelta]
                err0 = _normalizza_angolo(self._target_yaw - pose_yaw)
                self._direzione_svolta = 1.0 if err0 >= 0.0 else -1.0
                self._fase = "TURN"
                return self._calcola_turno_cardinale(pose_yaw, head_yaw_attuale)
            return AzioneLabirinto(
                vx=0.0,
                wz=0.0,
                head_yaw=-self._angolo_scan_testa,
                comportamento="scan_right",
                stato=STATO_IN_CORSO,
            )

        if self._fase == "ALIGN_HEAD":
            if abs(head_yaw_attuale) <= 0.25:
                self._fase = "WALK"
                return AzioneLabirinto(
                    vx=self._vx_avanti,
                    wz=0.0,
                    head_yaw=0.0,
                    comportamento="walk",
                    stato=STATO_IN_CORSO,
                )
            return AzioneLabirinto(
                vx=0.0,
                wz=0.0,
                head_yaw=0.0,
                comportamento="align_head",
                stato=STATO_IN_CORSO,
            )

        # self._fase == "TURN"
        return self._calcola_turno_cardinale(pose_yaw, head_yaw_attuale)
