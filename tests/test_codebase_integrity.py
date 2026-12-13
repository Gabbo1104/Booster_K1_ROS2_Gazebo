"""Repository integrity, asset, and regression tests (ROS-independent)."""

from __future__ import annotations

import importlib.util
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
import yaml

ROOT_DIR = Path(__file__).resolve().parent.parent


def _load_export_module():
    script_path = ROOT_DIR / "scripts" / "export_k1_onnx.py"
    spec = importlib.util.spec_from_file_location("export_k1_onnx", script_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_export_script_activation_detection():
    mod = _load_export_module()
    assert mod._detect_activation_name("x = torch.relu(self.l0(obs))") == "relu"
    assert mod._detect_activation_name("x = torch.elu(self.l0(obs), 1.0)") == "elu"
    assert mod._detect_activation_name("x = F.silu(self.l0(obs))") == "silu"
    assert mod._detect_activation_name("x = torch.tanh(self.l0(obs))") == "tanh"


def test_export_script_help_runs_without_torch():
    res = subprocess.run(
        [sys.executable, str(ROOT_DIR / "scripts" / "export_k1_onnx.py"), "--help"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert res.returncode == 0
    assert "--onnx" in res.stdout


def test_xml_and_yaml_assets_are_well_formed():
    src_dir = ROOT_DIR / "src"
    xml_patterns = ("*.urdf", "*.xacro", "*.xml", "*.sdf")
    xml_files = sorted(p for pat in xml_patterns for p in src_dir.rglob(pat))
    assert xml_files, "Expected URDF/Xacro/XML/SDF files under src/"
    for path in xml_files:
        ET.parse(path)

    yaml_files = sorted(p for pat in ("*.yaml", "*.yml") for p in src_dir.rglob(pat))
    assert yaml_files, "Expected YAML config files under src/"
    for path in yaml_files:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        assert data is not None, f"Empty YAML file: {path}"


def test_controllers_yaml_canonical_22_joints_match():
    cfg_path = ROOT_DIR / "src" / "booster_k1_description" / "config" / "ros2_controllers.yaml"
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    jsb_joints = cfg["joint_state_broadcaster"]["ros__parameters"]["joints"]
    jec_joints = cfg["joint_effort_controller"]["ros__parameters"]["joints"]
    assert len(jsb_joints) == 22
    assert jsb_joints == jec_joints


def test_k1_walk_onnx_model_and_inference():
    onnx_path = ROOT_DIR / "src" / "booster_k1_control" / "models" / "k1_walk.onnx"
    assert onnx_path.is_file()
    model = onnx.load(str(onnx_path))
    onnx.checker.check_model(model)

    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    in_meta = sess.get_inputs()[0]
    out_meta = sess.get_outputs()[0]
    assert in_meta.shape == [1, 690]
    assert out_meta.shape == [1, 20]

    zeros = np.zeros((1, 690), dtype=np.float32)
    actions = sess.run([out_meta.name], {in_meta.name: zeros})[0]
    assert actions.shape == (1, 20)
    assert np.all(np.isfinite(actions))


def test_no_hardcoded_booster_k1_topics():
    """Verifica l'assenza di topic ROS 2 con prefisso '/booster_k1/' nel codice e nei config."""
    msg_files = sorted((ROOT_DIR / "src" / "booster_k1_interfaces" / "msg").glob("*.msg"))
    files_to_check = [
        ROOT_DIR / "sim_rob.py",
        ROOT_DIR / "perceptor.py",
        ROOT_DIR / "src" / "booster_k1_sim" / "config" / "ros_gz_bridge.yaml",
        ROOT_DIR / "src" / "booster_k1_description" / "urdf" / "k1_22dof_gazebo.urdf.xacro",
        *msg_files,
    ]
    for path in files_to_check:
        content = path.read_text(encoding="utf-8")
        assert "/booster_k1/" not in content, f"Found '/booster_k1/' topic in {path}"


def test_gazebo_xacro_rotor_armature_and_valid_inertias():
    """Verifica massa totale, disuguaglianza triangolare 3D e inerzie rotori in Gazebo Xacro."""
    xacro_path = ROOT_DIR / "src" / "booster_k1_description" / "urdf" / "k1_22dof_gazebo.urdf.xacro"
    root = ET.parse(xacro_path).getroot()

    total_mass = 0.0
    link_inertias: dict[str, tuple[float, float, float]] = {}

    for link in root.findall("link"):
        inertial = link.find("inertial")
        if inertial is None:
            continue
        mass_elem = inertial.find("mass")
        inertia_elem = inertial.find("inertia")
        assert mass_elem is not None and inertia_elem is not None
        total_mass += float(mass_elem.attrib["value"])

        ixx = float(inertia_elem.attrib["ixx"])
        iyy = float(inertia_elem.attrib["iyy"])
        izz = float(inertia_elem.attrib["izz"])
        ixy = float(inertia_elem.attrib["ixy"])
        ixz = float(inertia_elem.attrib["ixz"])
        iyz = float(inertia_elem.attrib["iyz"])
        tensor = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=np.float64)
        eigs = np.sort(np.linalg.eigvalsh(tensor))
        assert eigs[0] > 0.0, f"Non-positive inertia eigenvalue on {link.attrib['name']}: {eigs}"
        assert eigs[0] + eigs[1] > eigs[2], (
            f"Triangle inequality failed on {link.attrib['name']}: {eigs}"
        )
        link_inertias[link.attrib["name"]] = (ixx, iyy, izz)

    assert np.isclose(total_mass, 19.666, atol=1e-3)
    for side in ("left", "right"):
        assert link_inertias[f"{side}_knee_pitch_link"][1] > 0.04
        assert link_inertias[f"{side}_ankle_roll_link"][0] > 0.03
        assert link_inertias[f"{side}_ankle_roll_link"][1] > 0.03
