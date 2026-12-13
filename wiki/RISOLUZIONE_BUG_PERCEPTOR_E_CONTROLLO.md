# Risoluzione Bug `perceptor.py`, `sim_rob.py` e `robot_agent.py` — Booster K1 (`ROS 2 Lyrical` + `Gazebo Sim 10`)

Documento di riepilogo dei **9 bug risolti** sullo stack di percezione e controllo del Booster K1 (più la nota su `brain.py`, lasciato invariato in attesa del partner), ordinati per criticità (`CRITICA` → `ALTA` → `MEDIA`), con analisi della causa, soluzione adottata, **codice precedente** (*Prima*) e **codice finale corretto** (*Dopo*).

Per i bug delle Fasi 0–3 dell'infrastruttura Gazebo/URDF/CI, vedi [`RISOLUZIONE_BUG.md`](./RISOLUZIONE_BUG.md).

---

## Indice per Criticità

| ID | Criticità | Area / File | Stato |
| :--- | :--- | :--- | :--- |
| [#1](#bug-1--critica) | `CRITICA` | [`perceptor.py`](../perceptor.py) (`_calcolo_distanze_settori` 3D vs fascia fissa `50:115`) | Risolto |
| [#2](#bug-2--critica) | `CRITICA` | [`perceptor.py`](../perceptor.py) + [`sim_rob.py`](../sim_rob.py) (watchdog assente e `SIGINT`/`RCLError`) | Risolto |
| [#3](#bug-3--critica) | `CRITICA` | [`perceptor.py`](../perceptor.py) + [`robot_agent.py`](../robot_agent.py) (freno anticollisione, corridoio spalle, `vy`, `head_yaw`) | Risolto |
| [#4](#bug-4--alta-in-sospeso) | `ALTA` | [`brain.py`](../brain.py) (scheletro MQTT non ancora convertito a ROS 2) | Lasciato intatto per partner |
| [#5](#bug-5--alta) | `ALTA` | [`sim_rob.py`](../sim_rob.py) + [`perceptor.py`](../perceptor.py) (disallineamento `wall_time` vs `use_sim_time` e settling) | Risolto |
| [#6](#bug-6--alta) | `ALTA` | [`sim_rob.py`](../sim_rob.py) + [`robot_agent.py`](../robot_agent.py) + [`perceptor.py`](../perceptor.py) (`controller_backend`, `com_height_offset`, braccia, IK) | Risolto |
| [#7](#bug-7--alta) | `ALTA` | [`perceptor.py`](../perceptor.py) (timeout depth camera bloccata/assente e formato `16UC1`) | Risolto |
| [#8](#bug-8--media) | `MEDIA` | [`sim_rob.py`](../sim_rob.py) (`JointState` > 22 giunti con `velocity`/`effort` vuoti o nomi incompleti) | Risolto |
| [#9](#bug-9--media) | `MEDIA` | [`robot_agent.py`](../robot_agent.py) (reset stato RL su `estop`/caduta, *Heading Hold* in frenata, clip testa) | Risolto |
| [#10](#bug-10--media) | `MEDIA` | [`perceptor.py`](../perceptor.py) + [`robot_agent.py`](../robot_agent.py) + [`tests/`](../tests) (quaternioni `NaN`/non unitari, assenza test `perceptor.py`) | Risolto |

---

## Bug #1 — CRITICA

### Fascia pixel fissa `row_min=50, row_max=115` cieca agli ostacoli bassi (muri arena) e falsi ostacoli abbassando la testa

- **File coinvolti**: [`perceptor.py`](../perceptor.py), [`src/booster_k1_sim/worlds/k1_arena.sdf`](../src/booster_k1_sim/worlds/k1_arena.sdf), [`src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro).
- **Problema riscontrato**: Con `row_min=50, row_max=115`, `head_pitch=0` e tilt fisso camera `0.264592 rad` (`15.16°`), il bordo inferiore della ROI puntava `12.36°` sotto l'orizzonte (`tan ≈ 0.219`). Da un'altezza camera di `~0.89 m`:
  1. Sotto `~2.24 m` di distanza i 4 muri perimetrali `arena_wall_*` (alti `0.40 m`) sparivano completamente sotto la riga `115`, facendo leggere la depth del pavimento dietro il muro (`~3.8–4.0 m`).
  2. Se il Brain abbassava `head_pitch >= +0.35 rad`, la riga `114` intersecava il pavimento piatto davanti ai piedi generando un falso ostacolo continuo.
  3. I pixel a `inf` del cielo causavano inoltre un `RuntimeWarning: invalid value encountered in multiply` durante la moltiplicazione per `sin_y = 0.0`.
- **Soluzione adottata**: Sostituito il taglio 2D fisso con deproiezione 3D completa su tutta l'immagine (`0..240`), filtraggio preventivo dei pixel invalidi (`valid_roi`), trasformazione cinematica `rgbd_camera -> aahead_pitch_link -> aahead_yaw_link -> trunk` + compensazione assetto IMU (`trunk_roll`, `trunk_pitch`, `com_height`) per calcolare `z_world`, tenendo solo i punti reali di ostacolo `0.10 <= z_world <= 1.30 m` ed escludendo il pavimento. I 3 settori vengono poi divisi nel frame `trunk` con semi-larghezza minima `BODY_HALF_CORRIDOR = 0.22 m` per proteggere spalle e braccia.

**Prima (`perceptor.py`):**

```python
def _calcolo_distanze_settori(
    depth_m: np.ndarray,
    row_min: int = 50,
    row_max: int = 115,
    d_min: float = 0.15,
    d_max: float = 10.0,
) -> tuple[float, float, float]:
    if depth_m.ndim != 2 or depth_m.shape[1] < 3:
        return d_max, d_max, d_max

    r_start = max(0, row_min)
    r_end = min(depth_m.shape[0], row_max)
    roi = depth_m[r_start:r_end, :]

    sezione = roi.shape[1] // 3
    settori = (roi[:, :sezione], roi[:, sezione : sezione * 2], roi[:, sezione * 2 :])
    distanze: list[float] = []
    for settore in settori:
        mask = np.isfinite(settore) & (settore >= d_min) & (settore <= d_max)
        validi = settore[mask]
        distanze.append(float(d_max) if validi.size == 0 else float(np.percentile(validi, 5.0)))
    return distanze[0], distanze[1], distanze[2]
```

**Dopo (`perceptor.py`):**

```python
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
    if depth_m.ndim != 2 or depth_m.shape[0] < 1 or depth_m.shape[1] < 3:
        return d_max, d_max, d_max

    h_img, w_img = depth_m.shape
    r_start = max(0, row_min)
    r_end = min(h_img, row_max)
    roi = depth_m[r_start:r_end, :]
    valid_roi = np.isfinite(roi) & (roi >= d_min) & (roi < d_max - 1e-3)
    roi_safe = np.where(valid_roi, roi, np.float32(0.0))

    # Deproiezione 3D -> catena testa URDF -> quota z_world compensata con roll/pitch IMU
    ...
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
    half_w = np.maximum(BODY_HALF_CORRIDOR, 0.315 * x_body)
    sector_masks = (
        valid_base & (y_body > half_w),
        valid_base & (np.abs(y_body) <= half_w),
        valid_base & (y_body < -half_w),
    )
    ...
```

---

## Bug #2 — CRITICA

### Watchdog ("uomo morto") assente e `send_stop()` / `send_zero_torques()` bloccati su `Ctrl+C` (`RCLError`)

- **File coinvolti**: [`perceptor.py`](../perceptor.py), [`sim_rob.py`](../sim_rob.py).
- **Problema riscontrato**:
  1. Né `Perceptor` (su `/robot/commands`) né `SimRobNode` (su `/robot/actuation_middle`) controllavano la scadenza dei comandi: un crash di `brain.py` o `perceptor.py` lasciava camminare il robot all'infinito con l'ultima velocità ricevuta.
  2. Premendo `Ctrl+C`, il signal handler predefinito di `rclpy` invalidava il contesto prima del `finally:`, lanciando `RCLError` dentro `rclpy.spin(node)` e saltando sia `node.send_stop()` sia `node.send_zero_torques()` (perché `rclpy.ok()` era già `False`).
- **Soluzione adottata**:
  1. Aggiunti watchdog configurabili (`cmd_timeout_s = 0.5 s` di default) sia in `Perceptor.actuation()` sia in `SimRobNode._on_joint_states()`, che azzerano le velocità appena scade il timeout.
  2. In entrambi i `main()`, disabilitato il signal handler interno di `rclpy` con `SignalHandlerOptions.NO`, gestiti `SIGINT`/`SIGTERM` con flag locale `stop_requested` e ciclo `rclpy.spin_once(..., timeout_sec=0.1)`, così `send_stop()` e `send_zero_torques()` vengono eseguiti a contesto ancora valido.

**Prima (`perceptor.py` & `sim_rob.py`):**

```python
    rclpy.init()
    node = Perceptor(namespace=args.namespace, rate_hz=args.rate, alpha=args.alpha)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
```

**Dopo (`perceptor.py` — analogo in `sim_rob.py`):**

```python
    stop_requested = False

    def _on_signal(_signum: int, _frame: object) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = Perceptor(..., use_sim_time=not args.wall_time, cmd_timeout_s=args.cmd_timeout, ...)
    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if rclpy.ok():
            node.send_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
```

```python
# Watchdog in Perceptor.actuation() e in SimRobNode._on_joint_states()
        brain_timed_out = (
            self._received_brain_cmd
            and self._cmd_timeout_s > 0.0
            and self._last_cmd_time is not None
            and (now_s - self._last_cmd_time) > self._cmd_timeout_s
        )
        ...
        if cmd.emergency_stop or self._is_fallen or brain_timed_out:
            self._vx_filt = 0.0
            self._vy_filt = 0.0
            self._wz_filt = 0.0
```

---

## Bug #3 — CRITICA

### Freno anticollisione in `actuation()` aggirabile per coda EMA, assenza protezione `vy` e rotazione testa (`head_yaw`)

- **File coinvolti**: [`perceptor.py`](../perceptor.py), [`robot_agent.py`](../robot_agent.py).
- **Problema riscontrato**:
  1. Lo slowdown era applicato *prima* del filtro EMA (`alpha=0.2`), lasciando una coda esponenziale di avanzamento residuo anche a distanza `<= 0.45 m`, sommata alla rampa `MAX_DVX_STEP = 0.02` in `RobotAgent` (spazio di arresto insufficiente da `VX_MAX = 1.6 m/s`).
  2. La traslazione laterale `vy` non era mai frenata su `dist_left`/`dist_right`.
  3. Se `head_yaw` guardava molto di lato, la camera non osservava più il corridoio frontale durante `vx > 0`.
- **Soluzione adottata**:
  1. In `Perceptor.actuation()`, il filtro EMA ammorbidisce i riferimenti e *successivamente* viene applicato un tetto rigido di sicurezza immediato (`self._vx_filt = min(self._vx_filt, vx_cap)` con tetto `VX_APPROACH_CAP = 1.20 m/s`), azzerando subito sotto `stop_dist = 0.45 m`.
  2. Aggiunta frenata simmetrica su `vy` usando `dist_left` (`vy > 0`) e `dist_right` (`vy < 0`), più riduzione `head_scale` su `abs(self._head_yaw)` (blocco a `0.0` oltre `0.85 rad`).
  3. In `RobotAgent`, aggiunta decelerazione dedicata `MAX_DVX_BRAKE_STEP = 0.04` (`2.0 m/s²` a 50 Hz).
  4. Impostato `out.emergency_stop = bool(cmd.emergency_stop or self._is_fallen)` su `ActuationMiddle`.

**Prima (`perceptor.py`):**

```python
            if cmd.enable_obstacle_slowdown and vx_des > 0.0:
                vx_des *= _calcolo_scala_ostacolo(self._dist_center)

            a = self._alpha
            self._vx_filt = a * vx_des + (1.0 - a) * self._vx_filt
            self._vy_filt = a * vy_des + (1.0 - a) * self._vy_filt
            self._wz_filt = a * wz_des + (1.0 - a) * self._wz_filt
```

**Dopo (`perceptor.py`):**

```python
            self._vx_filt = a * vx_des + (1.0 - a) * self._vx_filt
            self._vy_filt = a * vy_des + (1.0 - a) * self._vy_filt
            self._wz_filt = a * wz_des + (1.0 - a) * self._wz_filt

            if cmd.enable_obstacle_slowdown:
                ...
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
                    self._vx_filt = min(self._vx_filt, vx_base * scale_front * head_scale)
                if self._vy_filt > 0.0:
                    self._vy_filt = min(
                        self._vy_filt, max(0.0, vy_des) * _calcolo_scala_ostacolo(self._dist_left)
                    )
                elif self._vy_filt < 0.0:
                    self._vy_filt = max(
                        self._vy_filt, min(0.0, vy_des) * _calcolo_scala_ostacolo(self._dist_right)
                    )
```

---

## Bug #4 — ALTA *(In sospeso)*

### `brain.py` ancora basato su MQTT (`paho-mqtt` + stringhe CSV)

- **File coinvolto**: [`brain.py`](../brain.py).
- **Stato**: **Lasciato intenzionalmente intatto** su richiesta esplicita dell'utente per completare la conversione ROS 2 insieme al partner nella Fase 6. Verrà aggiornato per sottoscriversi a `/robot/percepts` (`Percepts.msg`) e pubblicare su `/robot/commands` (`BrainCommand.msg`).

---

## Bug #5 — ALTA

### Disallineamento `wall_time` vs `use_sim_time` e mancato rispetto del settling iniziale da comandi esterni

- **File coinvolti**: [`sim_rob.py`](../sim_rob.py), [`perceptor.py`](../perceptor.py).
- **Problema riscontrato**: `SimRobNode` e `Perceptor` usavano il clock di sistema invece di `/clock`: `Perceptor` applicava `--vx` dopo `1.0 s` wall-clock (~`0.35 s` di `sim_time` sotto carico grafico), mentre `SimRobNode` lasciava passare quel comando subito dentro `_on_actuation_middle`, aggirando la fase di assestamento di `1.0 s` post-spawn. Inoltre i timestamp di `RobotSensors` erano in `wall_time`.
- **Soluzione adottata**: Abilitato `use_sim_time=True` di default da CLI in entrambi i nodi (con flag `--wall-time` opzionale e default `False` nel costruttore Python per compatibilità test senza `/clock`); aggiunto helper `_now_sec()`; inoltrato il timestamp simulato dei `JointState` in `RobotSensors`; e in `SimRobNode._on_actuation_middle` trattenute le velocità (`allow_motion=False`) finché non trascorre `1.0 s` di `sim_time` dal primo `/joint_states`.

**Prima (`sim_rob.py`):**

```python
    def _on_actuation_middle(self, msg: ActuationMiddle) -> None:
        self._received_middle_cmd = True
        self._agent.set_command(vx=msg.vx, vy=msg.vy, wz=msg.wz, ...)
```

**Dopo (`sim_rob.py`):**

```python
    def _on_actuation_middle(self, msg: ActuationMiddle) -> None:
        self._received_middle_cmd = True
        self._last_middle_cmd_time = self._now_sec()
        self._middle_timed_out = False
        self._pending_middle_msg = msg

        allow_motion = not (self._first_joint_sim_time is not None and not self._settled)
        self._apply_middle_msg(msg, allow_motion=allow_motion)
```

---

## Bug #6 — ALTA

### Campi `controller_backend`, `com_height_offset`, target braccia e IK mano destra silenziosamente ignorati

- **File coinvolti**: [`sim_rob.py`](../sim_rob.py), [`robot_agent.py`](../robot_agent.py), [`perceptor.py`](../perceptor.py).
- **Problema riscontrato**: `Perceptor.actuation()` trasmetteva tutti i campi di `ActuationMiddle`, ma `SimRobNode` passava a `RobotAgent.set_command()` solo `(vx, vy, wz, head_yaw, head_pitch, emergency_stop)` e pubblicava sempre il valore statico `self._use_rl`.
- **Soluzione adottata**:
  1. Validato `controller_backend` in `Perceptor.actuation()` con fallback a `BACKEND_RL_ONNX`.
  2. Esteso `SimRobNode._apply_middle_msg()` per inoltrare tutti i campi (evitando cambi backend quando `emergency_stop=True`) e aggiornato `msg.active_backend` in `_publish_sensors()` leggendo `self._agent.use_rl`.
  3. Implementato in `RobotAgent`: `set_backend()` dinamico tra `"rl_onnx"` e `"pinocchio_pd"`, gestione di `com_height_offset` (squat bilanciato su anche/ginocchia/caviglie in modalità PD), `use_arm_joint_targets` con limiti URDF e `use_right_hand_ik` tramite cinematica diretta/CLIK 4-DoF pura NumPy (`_right_hand_fk`, `_solve_right_hand_ik`, verificata a differenza `0.0` contro Pinocchio).

**Prima (`sim_rob.py` & `robot_agent.py`):**

```python
# sim_rob.py
    def _on_actuation_middle(self, msg: ActuationMiddle) -> None:
        self._received_middle_cmd = True
        self._agent.set_command(
            vx=msg.vx, vy=msg.vy, wz=msg.wz,
            head_yaw=msg.head_yaw, head_pitch=msg.head_pitch,
            emergency_stop=msg.emergency_stop,
        )
```

**Dopo (`sim_rob.py` & `robot_agent.py`):**

```python
# sim_rob.py
    def _apply_middle_msg(self, msg: ActuationMiddle, allow_motion: bool = True) -> None:
        self._agent.set_command(
            vx=float(msg.vx) if allow_motion else 0.0,
            vy=float(msg.vy) if allow_motion else 0.0,
            wz=float(msg.wz) if allow_motion else 0.0,
            head_yaw=float(msg.head_yaw),
            head_pitch=float(msg.head_pitch),
            emergency_stop=bool(msg.emergency_stop),
            controller_backend=None if msg.emergency_stop else (msg.controller_backend or None),
            com_height_offset=float(msg.com_height_offset),
            use_arm_joint_targets=bool(msg.use_arm_joint_targets),
            left_arm_q=list(msg.left_arm_q),
            right_arm_q=list(msg.right_arm_q),
            use_right_hand_ik=bool(msg.use_right_hand_ik),
            right_hand_target_body=(
                float(msg.right_hand_target_body.x),
                float(msg.right_hand_target_body.y),
                float(msg.right_hand_target_body.z),
            ),
        )
```

---

## Bug #7 — ALTA

### Nessun timeout su depth camera assente/congelata e mancata conversione `16UC1` (mm → m)

- **File coinvolti**: [`perceptor.py`](../perceptor.py).
- **Problema riscontrato**: Se `/rgbd_camera/depth_image` non era ancora arrivato o smetteva di arrivare, `_dist_*` restavano `10.0 m` ("via libera"). Inoltre un sensore reale `16UC1` in millimetri restituiva valori `>> 10.0` che venivano scartati tutti come fuori `[0.15, 10.0]`, simulando sempre strada libera.
- **Soluzione adottata**: In `_on_depth_image()`, aggiunta conversione automatica `uint16`/`16UC1` da millimetri a metri (`* 0.001`, con `0 -> NaN`) e tracciamento di `_has_depth` / `_last_depth_time`. In `actuation()`, se `depth_stale` è vero con `enable_obstacle_slowdown=True`, avanzamento (`vx > 0`) e movimento laterale (`vy`) vengono bloccati.

**Prima (`perceptor.py`):**

```python
    def _on_depth_image(self, msg: Image) -> None:
        depth_raw = self._bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        depth_m = np.asarray(depth_raw, dtype=np.float32)
        self._dist_left, self._dist_center, self._dist_right = _calcolo_distanze_settori(depth_m)
```

**Dopo (`perceptor.py`):**

```python
    def _on_depth_image(self, msg: Image) -> None:
        depth_raw = self._bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        arr = np.asarray(depth_raw)
        if msg.encoding == "16UC1" or arr.dtype == np.uint16:
            depth_m = arr.astype(np.float32) * 0.001
            depth_m[arr == 0] = np.nan
        else:
            depth_m = arr.astype(np.float32)

        self._has_depth = True
        self._last_depth_time = self._now_sec()
        self._depth_stale_warned = False
        self._dist_left, self._dist_center, self._dist_right = _calcolo_distanze_settori(...)
```

---

## Bug #8 — MEDIA

### Possibile `IndexError` / `ValueError` in `SimRobNode._on_joint_states` con >22 giunti o `velocity`/`effort` vuoti

- **File coinvolti**: [`sim_rob.py`](../sim_rob.py).
- **Problema riscontrato**: Quando `len(msg.velocity) < len(msg.position)` (es. `velocity=[]`), `dq` veniva allocato di lunghezza fissa `22` ma poi indicizzato con `_joint_idx`: se il messaggio conteneva più di 22 giunti, un indice `>= 22` provocava `IndexError`. Se mancava un giunto atteso, `msg.name.index(name)` sollevava `ValueError`.
- **Soluzione adottata**: Costruita la mappa `name_to_idx` verificando la presenza di tutti i `CANONICAL_JOINTS` prima dell'indicizzazione (con warning singolo e `return` se incompleto) e allocati `dq_raw` ed `effort_raw` della stessa lunghezza `n_msg = len(msg.position)`.

**Prima (`sim_rob.py`):**

```python
        if not self._has_joints:
            if tuple(msg.name) != CANONICAL_JOINTS:
                self._joint_idx = np.array(
                    [msg.name.index(name) for name in CANONICAL_JOINTS], dtype=np.int64
                )
        q = np.asarray(msg.position, dtype=np.float32)
        dq = np.asarray(msg.velocity, dtype=np.float32) if len(msg.velocity) >= 22 else np.zeros(22, dtype=np.float32)
        if self._joint_idx is not None:
            q = q[self._joint_idx]
            dq = dq[self._joint_idx]
```

**Dopo (`sim_rob.py`):**

```python
        n_msg = len(msg.position)
        if n_msg < 22:
            return
        if msg.name:
            names_tuple = tuple(msg.name)
            if names_tuple != self._last_joint_names:
                if names_tuple[:22] == CANONICAL_JOINTS and n_msg == 22:
                    self._joint_idx = None
                else:
                    name_to_idx = {name: idx for idx, name in enumerate(names_tuple)}
                    missing = [name for name in CANONICAL_JOINTS if name not in name_to_idx]
                    if missing:
                        ...
                        return
                    self._joint_idx = np.array([name_to_idx[name] for name in CANONICAL_JOINTS], dtype=np.int64)
                self._last_joint_names = names_tuple
        q_raw = np.asarray(msg.position, dtype=np.float32)
        dq_raw = np.asarray(msg.velocity, dtype=np.float32) if len(msg.velocity) == n_msg else np.zeros(n_msg, dtype=np.float32)
        effort_raw = np.asarray(msg.effort, dtype=np.float32) if len(msg.effort) == n_msg else np.zeros(n_msg, dtype=np.float32)
```

---

## Bug #9 — MEDIA

### Mancato reset stato RL su `estop`/caduta, *Heading Hold* spento in decelerazione e mancato clip testa

- **File coinvolti**: [`robot_agent.py`](../robot_agent.py).
- **Problema riscontrato**:
  1. Dopo `emergency_stop` o `is_fallen()`, `_cmd_vel_filtered`, `_obs_history`, `_last_action` e `_filtered_q_target` restavano sporchi.
  2. In `_update_policy_target()`, `wants_translation` controllava solo il comando desiderato `vx_des, vy_des`: quando il robot decelerava (`vx_des = 0`, ma `_cmd_vel_filtered > 0`), l'*Heading Hold* si disattivava durante la frenata.
  3. `head_yaw` e `head_pitch` non venivano saturati ai limiti URDF in `set_command()`.
- **Soluzione adottata**: Aggiunto `_reset_rl_state()` invocato su `emergency_stop` o caduta, esteso `wants_translation` a includere `self._cmd_vel_filtered`, e saturati `head_yaw`/`head_pitch` entro `[-HEAD_YAW_MAX, HEAD_YAW_MAX]` e `[HEAD_PITCH_MIN, HEAD_PITCH_MAX]`.

**Prima (`robot_agent.py`):**

```python
        self._head_target[0] = head_yaw
        self._head_target[1] = head_pitch
        ...
        wants_translation = math.hypot(vx_des, vy_des) > 1e-2
        ...
        if self._emergency_stop or self.is_fallen() or not self._has_joints:
            return np.zeros(22, dtype=np.float32)
```

**Dopo (`robot_agent.py`):**

```python
        self._head_target[0] = float(np.clip(head_yaw, -HEAD_YAW_MAX, HEAD_YAW_MAX))
        self._head_target[1] = float(np.clip(head_pitch, HEAD_PITCH_MIN, HEAD_PITCH_MAX))
        ...
        wants_translation = (
            math.hypot(vx_des, vy_des) > 1e-2
            or math.hypot(float(self._cmd_vel_filtered[0]), float(self._cmd_vel_filtered[1])) > 1e-2
        )
        ...
        if self._emergency_stop or self.is_fallen():
            self._reset_rl_state()
            return np.zeros(22, dtype=np.float32)
        if not self._has_joints:
            return np.zeros(22, dtype=np.float32)
```

---

## Bug #10 — MEDIA

### Quaternioni `NaN`/quasi-nulli/non unitari e assenza di test dedicati per `perceptor.py`

- **File coinvolti**: [`perceptor.py`](../perceptor.py), [`robot_agent.py`](../robot_agent.py), [`tests/test_perceptor.py`](../tests/test_perceptor.py), [`tests/test_robot_agent.py`](../tests/test_robot_agent.py), [`tests/test_sim_rob.py`](../tests/test_sim_rob.py), [`tests/test_codebase_integrity.py`](../tests/test_codebase_integrity.py).
- **Problema riscontrato**: `_quaternione_a_eulero` non intercettava `NaN`/`inf` né norme infinitesimali (`< 1e-12`); `_projected_gravity_from_xyzw` e `update_imu` non normalizzavano né filtravano componenti non finiti; infine `perceptor.py` non aveva test automatici né controlli topic in `test_codebase_integrity.py`.
- **Soluzione adottata**: Aggiunte guardie `isfinite` + soglia `1e-12` + normalizzazione quaternione in entrambi i moduli; creato [`tests/test_perceptor.py`](../tests/test_perceptor.py) e aggiunti casi di regressione dedicati in [`tests/test_robot_agent.py`](../tests/test_robot_agent.py), [`tests/test_sim_rob.py`](../tests/test_sim_rob.py) e [`tests/test_codebase_integrity.py`](../tests/test_codebase_integrity.py).

**Prima (`perceptor.py`):**

```python
def _quaternione_a_eulero(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    controllo = (qx * qx) + (qy * qy) + (qz * qz) + (qw * qw)
    if controllo == 0:
        return 0.0, 0.0, 0.0
    r, p, y = Rotation.from_quat([qx, qy, qz, qw]).as_euler("xyz", degrees=False)
    return float(r), float(p), float(y)
```

**Dopo (`perceptor.py`):**

```python
def _quaternione_a_eulero(qx: float, qy: float, qz: float, qw: float) -> tuple[float, float, float]:
    if not (math.isfinite(qx) and math.isfinite(qy) and math.isfinite(qz) and math.isfinite(qw)):
        return 0.0, 0.0, 0.0
    controllo = (qx * qx) + (qy * qy) + (qz * qz) + (qw * qw)
    if controllo < 1e-12:
        return 0.0, 0.0, 0.0
    r, p, y = Rotation.from_quat([qx, qy, qz, qw]).as_euler("xyz", degrees=False)
    return float(r), float(p), float(y)
```

---

## Verifiche Eseguite

1. **Ruff format e lint** (`perceptor.py sim_rob.py robot_agent.py tests scripts src`):
   - `9 files left unchanged`, `All checks passed!`.
2. **Test suite `pytest` in modalità CI (senza ROS 2)**:
   - `18 passed, 2 skipped in 5.24s` (`test_codebase_integrity.py` + `test_robot_agent.py` verdi; `test_sim_rob.py` e `test_perceptor.py` saltati pulitamente per assenza `rclpy`).
3. **Test suite `pytest` completa (con ROS 2 Lyrical + workspace)**:
   - `24 passed in 6.88s` (inclusi i nuovi test 3D pavimento/muro basso/spalle, `16UC1`, frenata istantanea, `vy`, `head_yaw`, watchdog, IK mano destra e `JointState` > 22 giunti).
4. **Controllo assenza warning su pixel `inf` (`-W error`)**:
   - `_calcolo_distanze_settori(np.full((240, 320), np.inf, dtype=np.float32))` → `(10.0, 10.0, 10.0)` senza alcun `RuntimeWarning` (`INF_NO_WARNING_OK`).
5. **Simulazione end-to-end headless in Gazebo Sim 10 (`sim_rob.py` + `perceptor.py --vx 0.4`, `12.0 s` di `sim_time`)**:
   - `settled_zero_ok=True`: nessun comando di moto prima di `1.0 s` di `sim_time`.
   - `any_fallen=False`: il robot resta stabile per tutta la prova (`z ≈ 0.54 m`).
   - `saw_slowdown=True`: rallentamento progressivo fino a `final_x = 1.243 m`, `final_dc = 0.748 m`, `final_vx = 0.159 m/s` davanti al primo ostacolo nel corridoio spalla sinistra (sfera a `y = 0.20..0.50 m`).
   - `CLEAN_SIGINT_OK` su spegnimento (`kill -INT`): zero traceback `RCLError` nei log di `perceptor.py` e `sim_rob.py`, e nessun processo residuo.
