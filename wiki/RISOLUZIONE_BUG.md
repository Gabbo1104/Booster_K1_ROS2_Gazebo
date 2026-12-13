# Risoluzione Bug della Codebase — Booster K1 (`ROS 2 Lyrical` + `Gazebo Sim 10`)

Documento di riepilogo di tutti i **13 bug** rilevati durante l'audit delle Fasi 0–3, ordinati per criticità (`CRITICA` → `ALTA` → `MEDIA` → `BASSA`), con analisi della causa, soluzione adottata, **codice precedente** e **codice finale corretto**.

> Per i **9 bug** risolti successivamente su `perceptor.py`, `sim_rob.py` e `robot_agent.py` (Fasi 4–5), vedi [`RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md`](./RISOLUZIONE_BUG_PERCEPTOR_E_CONTROLLO.md).

---

## Indice per Criticità

| ID | Criticità | Area / File | Stato |
| :--- | :--- | :--- | :--- |
| [#1](#bug-1--critica) | `CRITICA` | `ros2_controllers.yaml` + `k1_22dof_gazebo.urdf.xacro` + `CMakeLists.txt` + `bringup.launch.py` (`gz_ros2_control` `params_file`) | Risolto |
| [#2](#bug-2--critica) | `CRITICA` | `scripts/export_k1_onnx.py` (`ModuleNotFoundError: torch` nella `.venv`) | Risolto |
| [#3](#bug-3--alta) | `ALTA` | `scripts/export_k1_onnx.py` (dead code `relu`/`elu` e parsing MLP fragile) | Risolto |
| [#4](#bug-4--alta) | `ALTA` | `src/booster_k1_description/package.xml` + `CMakeLists.txt` + hook `.dsv.in` (`GZ_SIM_RESOURCE_PATH`) | Risolto |
| [#5](#bug-5--alta) | `ALTA` | `.github/workflows/ci.yml` (CI incompleta su `.xacro`/`.sdf`/`.yaml`, `ruff format` e `pytest`) | Risolto |
| [#6](#bug-6--alta) | `ALTA` | `src/booster_k1_sim/config/ros_gz_bridge.yaml` + `bringup.launch.py` (`/booster_k1/sim_poses` vuoto $\to$ `/booster_k1/odom`) | Risolto |
| [#7](#bug-7--media) | `MEDIA` | `scripts/bootstrap.sh` + `README.md` (`install/setup.bash` e `.venv` durante `colcon build`) | Risolto |
| [#8](#bug-8--media) | `MEDIA` | `src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro` (`<frame_id>`, TF camera, IMU in `ros2_control`, `OdometryPublisher`) | Risolto |
| [#9](#bug-9--media) | `MEDIA` | `src/booster_k1_sim/launch/bringup.launch.py` + `ros2_controllers.yaml` (`spawn_z=0.555` e ordine canonico `/joint_states`) | Risolto |
| [#10](#bug-10--media) | `MEDIA` | `src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro` (`trunk` box) + `requirements.txt` (version pinning) | Risolto |
| [#11](#bug-11--bassa) | `BASSA` | `.vscode/settings.json` + `pyproject.toml` + `tests/test_codebase_integrity.py` | Risolto |
| [#12](#bug-12--bassa) | `BASSA` | `src/booster_k1_interfaces/msg/BrainCommand.msg`, `ActuationMiddle.msg`, `RobotSensors.msg` | Risolto |
| [#13](#bug-13--bassa) | `BASSA` | `LEGGERE.md`, `PLAN.md`, `PROGRES.md` (allineamento versioni, commit hash e script reali) | Risolto |

---

## Bug #1 — CRITICA

### `gz_ros2_control` su ROS 2 Lyrical: fallimento in init di `joint_effort_controller` senza `--param-file` sullo `spawner`

- **File coinvolti**: [`src/booster_k1_description/config/ros2_controllers.yaml`](../src/booster_k1_description/config/ros2_controllers.yaml), [`src/booster_k1_description/cm_params_files.yaml.in`](../src/booster_k1_description/cm_params_files.yaml.in), [`src/booster_k1_description/CMakeLists.txt`](../src/booster_k1_description/CMakeLists.txt), [`src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro), [`src/booster_k1_sim/launch/bringup.launch.py`](../src/booster_k1_sim/launch/bringup.launch.py).
- **Problema riscontrato**: In ROS 2 Lyrical, `<parameters>` dentro `GazeboSimROS2ControlPlugin` passa `--params-file` solo al nodo `controller_manager` e non ai nodi dei singoli controller caricati dinamicamente (`'--ros-args --param use_sim_time:=true'`). Invocando `spawner joint_effort_controller` senza `--param-file` si ottiene `FATAL: Failed loading controller joint_effort_controller` (`parameter 'joints' is not initialized`). Inoltre, lanciare due `spawner` separati in sequenza introduceva un timeout di `10 s` sulla prima chiamata a `/controller_manager/list_controllers` (`+21.67 s` per attivare entrambi).
- **Soluzione adottata**:
  1. Generato via CMake `cm_params_files.yaml` (da [`cm_params_files.yaml.in`](../src/booster_k1_description/cm_params_files.yaml.in)) con `<controller>.params_file` per `joint_state_broadcaster` e `joint_effort_controller`, passato al plugin `GazeboSimROS2ControlPlugin` tramite un secondo `<parameters>$(arg cm_params_files_yaml)</parameters>`, così anche uno `spawner` lanciato manualmente senza `--param-file` riceve i parametri dal `controller_manager`.
  2. Aggiunta la configurazione completa di `joint_state_broadcaster` in `ros2_controllers.yaml` e unificati i due spawner in un solo nodo `spawner` in `bringup.launch.py` con `--param-file` esplicito.

**Codice precedente (`k1_22dof_gazebo.urdf.xacro` + `bringup.launch.py`):**

```xml
<!-- src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro -->
<robot name="booster_k1" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="controllers_yaml" default="$(find booster_k1_description)/config/ros2_controllers.yaml" />
...
  <gazebo>
    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
      <parameters>$(arg controllers_yaml)</parameters>
    </plugin>
  </gazebo>
```

```python
# src/booster_k1_sim/launch/bringup.launch.py (due spawner separati)
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_joint_state_broadcaster",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager", ...],
    )
    jec_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_joint_effort_controller",
        arguments=["joint_effort_controller", "--controller-manager", "/controller_manager", ...],
    )
```

**Codice finale corretto (`cm_params_files.yaml.in` + `CMakeLists.txt` + `k1_22dof_gazebo.urdf.xacro` + `bringup.launch.py`):**

```yaml
# src/booster_k1_description/cm_params_files.yaml.in
controller_manager:
  ros__parameters:
    joint_state_broadcaster:
      params_file:
        - "@INSTALLED_CONTROLLERS_YAML@"
    joint_effort_controller:
      params_file:
        - "@INSTALLED_CONTROLLERS_YAML@"
```

```xml
<!-- src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro -->
<robot name="booster_k1" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="controllers_yaml" default="$(find booster_k1_description)/config/ros2_controllers.yaml" />
  <xacro:arg name="cm_params_files_yaml" default="$(find booster_k1_description)/cm_params_files.yaml" />
...
  <gazebo>
    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">
      <parameters>$(arg controllers_yaml)</parameters>
      <parameters>$(arg cm_params_files_yaml)</parameters>
    </plugin>
  </gazebo>
```

```python
# src/booster_k1_sim/launch/bringup.launch.py
    controllers_spawner = Node(
        package="controller_manager",
        executable="spawner",
        name="spawner_controllers",
        output="screen",
        arguments=[
            "joint_state_broadcaster",
            "joint_effort_controller",
            "--controller-manager",
            "/controller_manager",
            "--param-file",
            controllers_yaml_path,
            "--controller-manager-timeout",
            "30",
        ],
    )
```

---

## Bug #2 — CRITICA

### Crash immediato `ModuleNotFoundError: No module named 'torch'` in `scripts/export_k1_onnx.py`

- **File coinvolto**: [`scripts/export_k1_onnx.py`](../scripts/export_k1_onnx.py).
- **Problema riscontrato**: `import torch` era eseguito a livello di modulo (riga 13), mentre `torch` è intenzionalmente escluso da [`requirements.txt`](../requirements.txt) e [`scripts/bootstrap.sh`](../scripts/bootstrap.sh) ricrea `.venv` con `--clear`. Di conseguenza anche `python scripts/export_k1_onnx.py --help` o l'import del modulo nei test falliva immediatamente con `ModuleNotFoundError`.
- **Soluzione adottata**: Aggiunto il blocco **PEP 723** (`# /// script`) con indice `pytorch-cpu` per esecuzione isolata con `uv run scripts/export_k1_onnx.py`; reso lazy/opzionale `import torch` usando `TYPE_CHECKING` per i type hints e gestita l'assenza in `export_and_validate()` con un messaggio esplicito su `stderr` e codice di uscita `1`.

**Codice precedente (`scripts/export_k1_onnx.py`):**

```python
import numpy as np
import onnx
import onnxruntime as ort
import torch


def _infer_input_dim(actor: torch.nn.Module) -> int:
```

**Codice finale corretto (`scripts/export_k1_onnx.py`):**

```python
#!/usr/bin/env python3
# /// script
# requires-python = ">=3.14"
# dependencies = [
#     "numpy>=2.5,<3.0",
#     "onnx>=1.23,<2.0",
#     "onnxruntime>=1.32,<2.0",
#     "torch",
# ]
#
# [[tool.uv.index]]
# name = "pytorch-cpu"
# url = "https://download.pytorch.org/whl/cpu"
# explicit = true
#
# [tool.uv.sources]
# torch = { index = "pytorch-cpu" }
# ///
...
from typing import TYPE_CHECKING

import numpy as np
import onnx
import onnxruntime as ort

try:
    import torch
except ModuleNotFoundError:
    torch = None  # type: ignore[assignment]

if TYPE_CHECKING:
    import torch as torch_typing


def export_and_validate(pt_path: Path, onnx_path: Path) -> None:
    if torch is None:
        raise RuntimeError(
            "PyTorch non è installato nell'ambiente corrente (.venv di runtime). "
            "Esegui questo script con: uv run scripts/export_k1_onnx.py"
        )
```

---

## Bug #3 — ALTA

### Dead code `"elu" not in "relu"` e parsing MLP fragile in `_build_eager_mlp_from_actor`

- **File coinvolto**: [`scripts/export_k1_onnx.py`](../scripts/export_k1_onnx.py).
- **Problema riscontrato**:
  1. La condizione `if "relu" in code_str.lower() and "elu" not in code_str.lower():` era sempre falsa perché la sottostringa `"elu"` è contenuta dentro `"relu"` (`"elu" in "relu" == True`): qualunque MLP ReLU veniva ricostruito silenziosamente con `torch.nn.ELU`.
  2. `layer_indices` assumeva chiavi a due livelli (`prefix.<int>.weight`); con moduli annidati (`actor.mlp.0.weight`) produceva una rete vuota.
  3. `next(k for k in buffers if "mean" in k.lower())` lanciava `StopIteration` se le statistiche stavano in `params` o avevano nomi diversi.
- **Soluzione adottata**: Estratto il rilevamento dell'attivazione in `_detect_activation_name()` con regex word-boundary (`\brelu\b`, `\bsilu\b`, `\btanh\b`, `\belu\b`); raccolti tutti i layer `Linear` tramite filtraggio su `.weight` (`v.ndim == 2` + `.bias` corrispondente) e ordinamento naturale `_natural_layer_key()`; usata ricerca sicura con `next(..., None)` su `{**buffers, **params}`.

**Codice precedente (`scripts/export_k1_onnx.py`):**

```python
            if has_norm:
                mean_key = next(k for k in buffers if "mean" in k.lower())
                var_or_std_key = next(
                    k for k in buffers if "std" in k.lower() or "var" in k.lower()
                )
...
            layer_indices = sorted(
                {
                    int(k.split(".")[1])
                    for k in params
                    if k.endswith(".weight") and k.split(".")[1].isdigit()
                }
            )
            layers: list[torch.nn.Module] = []
            act_cls: type[torch.nn.Module] = torch.nn.ELU
            if "relu" in code_str.lower() and "elu" not in code_str.lower():
                act_cls = torch.nn.ReLU
            elif "tanh" in code_str.lower() and "elu" not in code_str.lower():
                act_cls = torch.nn.Tanh
            elif "silu" in code_str.lower():
                act_cls = torch.nn.SiLU

            prefix = next(iter(k for k in params if k.endswith(".weight"))).split(".")[0]
            for idx, layer_idx in enumerate(layer_indices):
                w = params[f"{prefix}.{layer_idx}.weight"].detach().clone().float()
                b = params[f"{prefix}.{layer_idx}.bias"].detach().clone().float()
```

**Codice finale corretto (`scripts/export_k1_onnx.py`):**

```python
def _detect_activation_name(code_str: str) -> str:
    """Detect MLP activation function from TorchScript code using word boundaries."""
    lowered = code_str.lower()
    if re.search(r"\brelu\b", lowered):
        return "relu"
    if re.search(r"\bsilu\b", lowered):
        return "silu"
    if re.search(r"\btanh\b", lowered):
        return "tanh"
    if re.search(r"\belu\b", lowered):
        return "elu"
    return "elu"


def _natural_layer_key(weight_key: str) -> tuple[int | str, ...]:
    stem = weight_key.removesuffix(".weight")
    return tuple(int(part) if part.isdigit() else part for part in stem.split("."))
...
    act_cls = act_map[_detect_activation_name(code_str)]
    linear_weight_keys = sorted(
        (
            k
            for k, v in params.items()
            if k.endswith(".weight") and v.ndim == 2 and f"{k.removesuffix('.weight')}.bias" in params
        ),
        key=_natural_layer_key,
    )
    if not linear_weight_keys:
        raise RuntimeError("No Linear layers found in actor parameters")
```

---

## Bug #4 — ALTA

### `booster_k1_description` non esportava i path delle mesh STL per Gazebo Sim

- **File coinvolti**: [`src/booster_k1_description/package.xml`](../src/booster_k1_description/package.xml), [`src/booster_k1_description/CMakeLists.txt`](../src/booster_k1_description/CMakeLists.txt), [`src/booster_k1_description/hooks/booster_k1_description.dsv.in`](../src/booster_k1_description/hooks/booster_k1_description.dsv.in).
- **Problema riscontrato**: `gz sdf -p` converte `package://booster_k1_description/meshes/*.STL` in `model://booster_k1_description/meshes/*.STL`, ma `package.xml` esponeva solo `<build_type>ament_cmake</build_type>` e non aveva alcun hook `GZ_SIM_RESOURCE_PATH`. Fuori da `bringup.launch.py`, Gazebo falliva il caricamento delle 24 mesh STL.
- **Soluzione adottata**: Aggiunti `<gazebo_ros gazebo_model_path="${prefix}/.."/>` e `<gazebo_ros gazebo_media_path="${prefix}/.."/>` in `package.xml` e registrato un environment hook `.dsv.in` in `CMakeLists.txt` che aggiunge `share` a `GZ_SIM_RESOURCE_PATH`.

**Codice precedente (`src/booster_k1_description/package.xml`):**

```xml
  <export>
    <build_type>ament_cmake</build_type>
  </export>
```

**Codice finale corretto (`src/booster_k1_description/package.xml` + `hooks/booster_k1_description.dsv.in` + `CMakeLists.txt`):**

```xml
<!-- src/booster_k1_description/package.xml -->
  <export>
    <build_type>ament_cmake</build_type>
    <gazebo_ros gazebo_model_path="${prefix}/.."/>
    <gazebo_ros gazebo_media_path="${prefix}/.."/>
  </export>
```

```text
# src/booster_k1_description/hooks/booster_k1_description.dsv.in
prepend-non-duplicate;GZ_SIM_RESOURCE_PATH;share
```

```cmake
# src/booster_k1_description/CMakeLists.txt
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/booster_k1_description.dsv.in")
```

---

## Bug #5 — ALTA

### Workflow GitHub CI incompleto (`.xacro`/`.sdf`/`.yaml`, `ruff format --check`, `pytest` e versione Ruff)

- **File coinvolto**: [`.github/workflows/ci.yml`](../.github/workflows/ci.yml).
- **Problema riscontrato**: La CI controllava solo `ruff check` (non `ruff format --check`, richiesto dalla PR checklist) senza fissare la versione di `ruff`, validava solo `*.urdf` e `*.xml` (ignorando `.xacro`, `.sdf` e `.yaml`) e non eseguiva `pytest`.
- **Soluzione adottata**: Aggiornata la CI con `uvx ruff@0.17.6 format --check .`, `uvx ruff@0.17.6 check .` e l'esecuzione della suite [`tests/test_codebase_integrity.py`](../tests/test_codebase_integrity.py) via `pytest -v`, che valida anche `.xacro`, `.sdf`, `.yaml`, la coerenza dei 22 giunti e il modello ONNX.

**Codice precedente (`.github/workflows/ci.yml`):**

```yaml
      - name: Run Ruff lint check
        run: uvx ruff check scripts/ src/

      - name: Validate URDF/XML syntax and ONNX model
        run: |
          uv run --no-project --python 3.14 --with onnx python -c "
          import glob, pathlib, xml.etree.ElementTree as ET
          import onnx

          xml_files = sorted(glob.glob('src/**/*.urdf', recursive=True) + glob.glob('src/**/*.xml', recursive=True))
...
```

**Codice finale corretto (`.github/workflows/ci.yml`):**

```yaml
      - name: Run Ruff format and lint checks
        run: |
          uvx ruff@0.17.6 format --check .
          uvx ruff@0.17.6 check .

      - name: Run pytest integrity & asset suite
        run: |
          uv run --no-project --python 3.14 \
            --with pytest \
            --with numpy \
            --with onnx \
            --with onnxruntime \
            --with pyyaml \
            pytest -v
```

---

## Bug #6 — ALTA

> [!NOTE]
> **Aggiornamento successivo (2026-12-08)**: il topic `/booster_k1/odom` (insieme agli altri topic `/booster_k1/*`) è stato successivamente generalizzato in `/robot/odom` (topic relativi sotto `namespace="robot"`) per rendere l'architettura riutilizzabile su altri robot.

### `/booster_k1/sim_poses` (`TFMessage`) con `child_frame_id == ""` e mancanza di odometria per `RobotSensors`

- **File coinvolti**: [`src/booster_k1_sim/config/ros_gz_bridge.yaml`](../src/booster_k1_sim/config/ros_gz_bridge.yaml), [`src/booster_k1_sim/package.xml`](../src/booster_k1_sim/package.xml), [`src/booster_k1_sim/launch/bringup.launch.py`](../src/booster_k1_sim/launch/bringup.launch.py), [`src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro).
- **Problema riscontrato**: Nel test headless della Fase 3, tutti i `TransformStamped` su `/booster_k1/sim_poses` (bridge di `/world/k1_arena/dynamic_pose/info` in `TFMessage`) arrivavano con `child_frame_id == ""`, impedendo l'identificazione della posa di `booster_k1`, e mancava del tutto il topic `nav_msgs/Odometry` con il twist lineare/angolare del tronco. Inoltre `parameter_bridge` in ROS 2 Lyrical presentava una race in chiusura su `SIGINT` (aggiunto anche `sigterm_timeout="5"` / `sigkill_timeout="5"` sui bridge in `bringup.launch.py`).
- **Soluzione adottata**: Aggiunto il plugin `gz::sim::systems::OdometryPublisher` in `k1_22dof_gazebo.urdf.xacro` (`odom -> trunk`, `dimensions=3`, `200 Hz`) e sostituito `/booster_k1/sim_poses` in `ros_gz_bridge.yaml` con il bridge `/booster_k1/odom` (`nav_msgs/msg/Odometry` $\leftrightarrow$ `gz.msgs.Odometry`), aggiornando `package.xml` da `tf2_msgs` a `nav_msgs`.

**Codice precedente (`src/booster_k1_sim/config/ros_gz_bridge.yaml` + `src/booster_k1_sim/package.xml`):**

```yaml
- ros_topic_name: "/booster_k1/sim_poses"
  gz_topic_name: "/world/k1_arena/dynamic_pose/info"
  ros_type_name: "tf2_msgs/msg/TFMessage"
  gz_type_name: "gz.msgs.Pose_V"
  lazy: true
  direction: GZ_TO_ROS
```

```xml
  <exec_depend>tf2_msgs</exec_depend>
```

**Codice finale corretto (`src/booster_k1_sim/config/ros_gz_bridge.yaml` + `src/booster_k1_sim/package.xml` + `bringup.launch.py`):**

```yaml
- ros_topic_name: "/booster_k1/odom"
  gz_topic_name: "/booster_k1/odom"
  ros_type_name: "nav_msgs/msg/Odometry"
  gz_type_name: "gz.msgs.Odometry"
  lazy: false
  direction: GZ_TO_ROS
```

```xml
  <exec_depend>nav_msgs</exec_depend>
```

```python
    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        sigterm_timeout="5",
        sigkill_timeout="5",
        parameters=[{"config_file": bridge_yaml_path, "use_sim_time": use_sim_time}],
    )
```

---

## Bug #7 — MEDIA

### `bootstrap.sh` e `README.md`: `install/setup.bash` assente nei comandi terminale e `colcon build` fuori da `.venv`

- **File coinvolti**: [`scripts/bootstrap.sh`](../scripts/bootstrap.sh), [`README.md`](../README.md).
- **Problema riscontrato**: I comandi suggeriti per ogni nuovo terminale omettevano `source install/setup.bash`, lasciando i pacchetti custom del workspace irraggiungibili; inoltre `bootstrap.sh` eseguiva `colcon build --symlink-install` senza aver prima attivato `.venv/bin/activate`, rischiando di generare entry-point Python (`ament_python` in Fase 4) legati al `/usr/bin/python3` di sistema invece che a `.venv/bin/python`.
- **Soluzione adottata**: Attivato `.venv/bin/activate` prima di `colcon build` in `bootstrap.sh` e aggiunto `source install/setup.bash` sia al riepilogo finale di `bootstrap.sh` sia al `README.md`.

**Codice precedente (`scripts/bootstrap.sh` + `README.md`):**

```bash
# scripts/bootstrap.sh
if find src -maxdepth 2 -name "package.xml" | grep -q .; then
  colcon build --symlink-install
  echo "Build ROS 2 completata! Ricorda: source install/setup.bash"
...
echo "Setup completato! In ogni nuovo terminale esegui:"
echo "  source /opt/ros/lyrical/setup.bash"
echo "  source .venv/bin/activate"
echo "  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
```

```bash
# README.md
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

**Codice finale corretto (`scripts/bootstrap.sh` + `README.md`):**

```bash
# scripts/bootstrap.sh
if find src -maxdepth 2 -name "package.xml" | grep -q .; then
  set +u
  source .venv/bin/activate
  set -u
  colcon build --symlink-install
  echo "Build ROS 2 completata! Ricorda: source install/setup.bash"
...
echo "Setup completato! In ogni nuovo terminale esegui:"
echo "  source /opt/ros/lyrical/setup.bash"
echo "  source .venv/bin/activate"
echo "  source install/setup.bash"
echo "  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
```

```bash
# README.md
source /opt/ros/lyrical/setup.bash
source .venv/bin/activate
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

---

## Bug #8 — MEDIA

### Warning SDF `<gz_frame_id>`, IMU ignorato da `gz_ros2_control`, frame camera TF e mancanza di `OdometryPublisher`

- **File coinvolto**: [`src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro).
- **Problema riscontrato**:
  1. `<gz_frame_id>` su `trunk_imu` e `rgbd_camera` è deprecato in `gz-sensors` e generava 2 `Warning [Utils.cc:132] ... XML Element[gz_frame_id] not defined in SDF` a ogni `gz sdf -p` e avvio di Gazebo.
  2. `<ros2_control>` non dichiarava `<sensor name="trunk_imu">`, causando `[WARN] [gz_ros_control]: IMU sensor 'trunk_imu' not found in hardware_info, skipping`.
  3. Mancavano sia il link TF `head_realsense_gz_link` allineato agli assi Gazebo (`+X` avanti) sia il plugin `OdometryPublisher`.
- **Soluzione adottata**: Sostituito `<gz_frame_id>` con `<frame_id>`, aggiunto `<sensor name="trunk_imu">` con le 10 `state_interface` in `<ros2_control>`, aggiunto il frame fisso `head_realsense_gz_link` (`rpy="0 0.264592 0"`) e integrato il plugin `gz::sim::systems::OdometryPublisher`.

**Codice precedente (`src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro`):**

```xml
  <gazebo reference="trunk">
    <sensor name="trunk_imu" type="imu">
      <always_on>true</always_on>
      <update_rate>500</update_rate>
      <visualize>false</visualize>
      <topic>imu/data</topic>
      <gz_frame_id>trunk</gz_frame_id>
    </sensor>
  </gazebo>
  <gazebo reference="aahead_pitch_link">
    <sensor name="rgbd_camera" type="rgbd_camera">
      <pose>0.053617 -0.0115 0.10231 0 0.264592 0</pose>
      ...
      <gz_frame_id>head_realsense_rgb_link</gz_frame_id>
```

**Codice finale corretto (`src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro`):**

```xml
  <link name="head_realsense_gz_link" />
  <joint name="head_realsense_gz_joint" type="fixed">
    <origin xyz="0.053617 -0.0115 0.10231" rpy="0 0.264592 0" />
    <parent link="aahead_pitch_link" />
    <child link="head_realsense_gz_link" />
  </joint>
  ...
    <sensor name="trunk_imu">
      <state_interface name="orientation.x" />
      <state_interface name="orientation.y" />
      <state_interface name="orientation.z" />
      <state_interface name="orientation.w" />
      <state_interface name="angular_velocity.x" />
      <state_interface name="angular_velocity.y" />
      <state_interface name="angular_velocity.z" />
      <state_interface name="linear_acceleration.x" />
      <state_interface name="linear_acceleration.y" />
      <state_interface name="linear_acceleration.z" />
    </sensor>
  </ros2_control>
  ...
  <gazebo>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame>
      <robot_base_frame>trunk</robot_base_frame>
      <odom_publish_frequency>200</odom_publish_frequency>
      <odom_topic>/booster_k1/odom</odom_topic>
      <dimensions>3</dimensions>
    </plugin>
  </gazebo>
  <gazebo reference="trunk">
    <sensor name="trunk_imu" type="imu">
      ...
      <frame_id>trunk</frame_id>
    </sensor>
  </gazebo>
  <gazebo reference="aahead_pitch_link">
    <sensor name="rgbd_camera" type="rgbd_camera">
      ...
      <frame_id>head_realsense_rgb_link</frame_id>
```

---

## Bug #9 — MEDIA

### Compenetrazione suola-terreno a `spawn_z = 0.55` e `/joint_states` pubblicato in ordine alfabetico

- **File coinvolti**: [`src/booster_k1_sim/launch/bringup.launch.py`](../src/booster_k1_sim/launch/bringup.launch.py), [`src/booster_k1_description/config/ros2_controllers.yaml`](../src/booster_k1_description/config/ros2_controllers.yaml).
- **Problema riscontrato**:
  1. A `q = 0` (istante dello spawn SDF), il fondo del box suola è a `z = -0.55169 m` rispetto al `trunk`: con `spawn_z = 0.55` le suole compenetravano il terreno di `1.69 mm`.
  2. Senza la sezione `joint_state_broadcaster` (`interfaces` + `joints`) in `ros2_controllers.yaml`, `/joint_states` veniva pubblicato nell'ordine alfabetico interno di `BoosterK1System` (`aahead_pitch_joint`, `aahead_yaw_joint`, ...) invece che nell'ordine canonico del Booster K1.
- **Soluzione adottata**: Impostato `spawn_z` di default a `"0.555"` in `bringup.launch.py` e aggiunta la sezione `joint_state_broadcaster.ros__parameters` con `interfaces: [position, velocity, effort]` e la lista `joints` nell'ordine canonico a 22 giunti in `ros2_controllers.yaml`.

**Codice precedente (`bringup.launch.py` + `ros2_controllers.yaml`):**

```text
            DeclareLaunchArgument(
                "spawn_z",
                default_value="0.55",
                description="Initial trunk spawn height [m] above ground plane.",
            ),
```

```yaml
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

    joint_effort_controller:
      type: forward_command_controller/ForwardCommandController

joint_effort_controller:
```

**Codice finale corretto (`bringup.launch.py` + `ros2_controllers.yaml`):**

```text
            DeclareLaunchArgument(
                "spawn_z",
                default_value="0.555",
                description="Initial trunk spawn height [m] above ground plane.",
            ),
```

```yaml
joint_state_broadcaster:
  ros__parameters:
    interfaces:
      - position
      - velocity
      - effort
    joints:
      - aahead_yaw_joint
      ...
      - right_ankle_roll_joint
```

---

## Bug #10 — MEDIA

### Box collisione `trunk` leggermente disallineato da MJCF e `requirements.txt` senza pinning versioni

- **File coinvolti**: [`src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro`](../src/booster_k1_description/urdf/k1_22dof_gazebo.urdf.xacro), [`requirements.txt`](../requirements.txt).
- **Problema riscontrato**: In `K1_22dof.xml` (MJCF) il box collisione del `trunk` ha half-extents `0.06 0.08 0.1` (`0.12 0.16 0.2` full), mentre nello Xacro aveva `0.12 0.18 0.2`; inoltre `requirements.txt` era completamente privo di vincoli di versione, esponendo `bootstrap.sh` a rotture ABI con `rclpy`/`cv_bridge` di ROS 2 Lyrical su Python 3.14.
- **Soluzione adottata**: Corretto `<box size="0.12 0.16 0.2" />` nello Xacro e aggiunti range compatibili verificati (incluso `numpy>=2.5,<3.0` e `ruff==0.17.6`) in `requirements.txt`.

**Codice precedente (`k1_22dof_gazebo.urdf.xacro` + `requirements.txt`):**

```xml
    <collision>
      <origin xyz="0 0 0.1" rpy="0 0 0" />
      <geometry>
        <box size="0.12 0.18 0.2" />
      </geometry>
    </collision>
```

```text
onnxruntime
onnx
pin
numba
...
ruff
```

**Codice finale corretto (`k1_22dof_gazebo.urdf.xacro` + `requirements.txt`):**

```xml
    <collision>
      <origin xyz="0 0 0.1" rpy="0 0 0" />
      <geometry>
        <box size="0.12 0.16 0.2" />
      </geometry>
    </collision>
```

```text
numpy>=2.5,<3.0
onnxruntime>=1.32,<2.0
onnx>=1.23,<2.0
pin>=4.1,<5.0
numba>=0.68,<1.0
scipy>=1.18,<2.0
py-trees>=2.6,<3.0
fastapi>=0.165,<1.0
uvicorn>=0.55,<1.0
uvloop>=0.23,<1.0
websockets>=17.4,<18.0
pytest>=9.2,<10.0
httpx>=0.29,<1.0
ruff==0.17.6
```

---

## Bug #11 — BASSA

### `pytest` con exit code 5 (`testpaths` mancante) ed `extraPaths` VS Code incompleto

- **File coinvolti**: [`pyproject.toml`](../pyproject.toml), [`.vscode/settings.json`](../.vscode/settings.json), [`tests/test_codebase_integrity.py`](../tests/test_codebase_integrity.py).
- **Problema riscontrato**: `testpaths = ["src/booster_k1_control/test"]` puntava a una directory non ancora esistente, facendo uscire `.venv/bin/pytest` con `PytestConfigWarning` ed exit code `5`; inoltre Pylance non vedeva i binding Python generati di `booster_k1_interfaces`.
- **Soluzione adottata**: Impostato `testpaths = ["tests"]` in `pyproject.toml`, aggiunti i percorsi `booster_k1_interfaces` e `booster_k1_control` in `.vscode/settings.json` e creata la suite [`tests/test_codebase_integrity.py`](../tests/test_codebase_integrity.py).

**Codice precedente (`pyproject.toml` + `.vscode/settings.json`):**

```toml
[tool.pytest.ini_options]
testpaths = ["src/booster_k1_control/test"]
```

```json
    "python.analysis.extraPaths": [
        "/opt/ros/lyrical/lib/python3.14/site-packages"
    ],
```

**Codice finale corretto (`pyproject.toml` + `.vscode/settings.json`):**

```toml
[tool.pytest.ini_options]
testpaths = ["tests"]
```

```json
    "python.analysis.extraPaths": [
        "/opt/ros/lyrical/lib/python3.14/site-packages",
        "${workspaceFolder}/install/booster_k1_interfaces/lib/python3.14/site-packages",
        "${workspaceFolder}/src/booster_k1_control"
    ],
```

---

## Bug #12 — BASSA

### Costanti `BACKEND_*` isolate in `Goal.msg` e overhead di `string[22] joint_names` in `RobotSensors.msg`

- **File coinvolti**: [`src/booster_k1_interfaces/msg/BrainCommand.msg`](../src/booster_k1_interfaces/msg/BrainCommand.msg), [`src/booster_k1_interfaces/msg/ActuationMiddle.msg`](../src/booster_k1_interfaces/msg/ActuationMiddle.msg), [`src/booster_k1_interfaces/msg/RobotSensors.msg`](../src/booster_k1_interfaces/msg/RobotSensors.msg).
- **Problema riscontrato**: I nodi `Perceptor` e `RobotBody` dovevano importare `Goal.msg` (contratto UI $\to$ Brain) per usare le costanti `BACKEND_RL_ONNX` / `BACKEND_PINOCCHIO_PD`, mentre `RobotSensors.msg` serializzava 22 stringhe `joint_names` a 100–200 Hz nonostante l'ordine canonico fosse già fisso per contratto.
- **Soluzione adottata**: Aggiunte le costanti `BACKEND_RL_ONNX` e `BACKEND_PINOCCHIO_PD` in `BrainCommand.msg`, `ActuationMiddle.msg` e `RobotSensors.msg`, e rimosso il campo ridondante `string[22] joint_names` da `RobotSensors.msg`.

**Codice precedente (`RobotSensors.msg`):**

```text
uint8 NUM_JOINTS=22

std_msgs/Header header

# Canonical 22-DoF joint order (2 head + 4 left arm + 4 right arm + 6 left leg + 6 right leg)
string[22] joint_names
float64[22] joint_pos
float64[22] joint_vel
float64[22] joint_effort
```

**Codice finale corretto (`RobotSensors.msg` + `BrainCommand.msg` / `ActuationMiddle.msg`):**

```text
uint8 NUM_JOINTS=22

string BACKEND_RL_ONNX="rl_onnx"
string BACKEND_PINOCCHIO_PD="pinocchio_pd"

std_msgs/Header header

# Canonical 22-DoF joint order (2 head + 4 left arm + 4 right arm + 6 left leg + 6 right leg)
float64[22] joint_pos
float64[22] joint_vel
float64[22] joint_effort
```

---

## Bug #13 — BASSA

### Incongruenze minori nella documentazione (`LEGGERE.md`, `PLAN.md`, `PROGRES.md`)

- **File coinvolti**: [`LEGGERE.md`](./LEGGERE.md), [`PLAN.md`](./PLAN.md), [`PROGRES.md`](./PROGRES.md).
- **Problema riscontrato**: `LEGGERE.md` Sez. 2 indicava ancora *"Al momento sono state completate le Fasi 0 e 1"*; `PLAN.md` e `PROGRES.md` riportavano `Gazebo Sim 10.7.0` al posto di `10.5.0`; `PROGRES.md` citava il commit `da93234` anziché `beb6f62`; `PLAN.md` L77 citava script inesistenti (`scripts/setup_env.sh`, `scripts/run_all.sh`).
- **Soluzione adottata**: Allineati tutti i riferimenti alle versioni reali (`Gazebo Sim 10.5.0`), al commit baseline (`beb6f62`), agli script esistenti (`scripts/bootstrap.sh`, `scripts/export_k1_onnx.py`), e alle modifiche introdotte con i bugfix (`spawn_z=0.555`, `/booster_k1/odom`, `RobotSensors.msg`, `cm_params_files.yaml`).

**Codice precedente (`PLAN.md` L7, L77, L94 + `PROGRES.md` L10, L13):**

```markdown
<!-- PLAN.md -->
... **Gazebo Sim 10.7.0** ...
- **`scripts/setup_env.sh`**, **`scripts/export_k1_onnx.py`**, **`scripts/run_all.sh`**, **`pyproject.toml`**, **`requirements.txt`**.
- `launch/bringup.launch.py`: ... spawn del Booster K1 a $z = 0.55\text{ m}$.

<!-- PROGRES.md -->
- Sistema rilevato: Ubuntu 26.04.1 LTS, **ROS 2 Lyrical** (`/opt/ros/lyrical`, Python 3.14), **Gazebo Sim 10.7.0**, ...
- ... commit baseline (`da93234`) ...
```

**Codice finale corretto (`PLAN.md` + `PROGRES.md`):**

```markdown
<!-- PLAN.md -->
... **Gazebo Sim 10.5.0** ...
- **`scripts/bootstrap.sh`**, **`scripts/export_k1_onnx.py`**, **`pyproject.toml`**, **`requirements.txt`**.
- `launch/bringup.launch.py`: ... spawn del Booster K1 a $z = 0.555\text{ m}$.

<!-- PROGRES.md -->
- Sistema rilevato: Ubuntu 26.04.1 LTS, **ROS 2 Lyrical** (`/opt/ros/lyrical`, Python 3.14), **Gazebo Sim 10.5.0**, ...
- ... commit baseline (`beb6f62`) ...
```

---

## Verifica Finale Post-Fix

Tutti i controlli eseguiti dopo le correzioni:

- **Ruff**: `.venv/bin/ruff format --check .` e `.venv/bin/ruff check .` verdi (0 errori).
- **`export_k1_onnx.py` senza `torch` nella `.venv`**: `--help` esce con `0`; esecuzione senza argomenti stampa messaggio guidato su `stderr` ed esce con `1`.
- **`pytest`**: `5 passed` (`tests/test_codebase_integrity.py`, 0 warning).
- **`gz sdf -p` su `k1_22dof_gazebo.urdf.xacro`**: `0` warning (`gz_frame_id` eliminati).
- **`colcon build --symlink-install` & `colcon test`**: 3 pacchetti compilati, **12 test, 0 errori, 0 failure, 0 skipped**.
- **Simulazione live headless (`ros2 launch booster_k1_sim bringup.launch.py headless:=true`)**:
  - `joint_state_broadcaster` e `joint_effort_controller` entrambi `active` in **`+8.54 s`** (prima `+21.67 s`).
  - `/joint_states`: **22 giunti nell'ordine canonico esatto** (`aahead_yaw_joint` $\to$ `right_ankle_roll_joint`) a **`500.0 Hz`**, senza warning di parametri vuoti.
  - `/booster_k1/odom`: **`166.7 Hz`**, `frame_id='odom'`, `child_frame_id='trunk'`, `z0 = 0.5548 m`.
  - `/imu/data`: `frame_id='trunk'`, quaternione unitario (`norm=1.000000`), sensore `trunk_imu` riconosciuto da `gz_ros_control` senza warning.
