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
"""Export Booster K1 TorchScript walking policy (k1_walk.pt) to ONNX and validate."""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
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


def _infer_input_dim(actor: torch_typing.nn.Module) -> int:
    for _, param in actor.named_parameters():
        if param.ndim == 2:
            return int(param.shape[1])
    for _, buf in actor.named_buffers():
        if buf.ndim == 1 and buf.numel() > 20:
            return int(buf.numel())
    raise RuntimeError("Unable to infer actor input dimension from parameters/buffers")


def _build_eager_mlp_from_actor(actor: torch_typing.jit.ScriptModule) -> torch_typing.nn.Module:
    """Reconstruct an eager PyTorch module if TorchScript direct ONNX export is unsupported."""
    assert torch is not None
    code_str = actor.code
    params = dict(actor.named_parameters())
    buffers = dict(actor.named_buffers())
    all_tensors = {**buffers, **params}
    print("Actor TorchScript code:\n" + code_str)
    print("Actor params:", {k: tuple(v.shape) for k, v in params.items()})
    print("Actor buffers:", {k: tuple(v.shape) for k, v in buffers.items()})

    act_map: dict[str, type[torch_typing.nn.Module]] = {
        "elu": torch.nn.ELU,
        "relu": torch.nn.ReLU,
        "tanh": torch.nn.Tanh,
        "silu": torch.nn.SiLU,
    }
    act_cls = act_map[_detect_activation_name(code_str)]

    linear_weight_keys = sorted(
        (
            k
            for k, v in params.items()
            if k.endswith(".weight")
            and v.ndim == 2
            and f"{k.removesuffix('.weight')}.bias" in params
        ),
        key=_natural_layer_key,
    )
    if not linear_weight_keys:
        raise RuntimeError("No Linear layers found in actor parameters")

    class EagerActor(torch.nn.Module):
        def __init__(self) -> None:
            super().__init__()
            mean_key = next((k for k in all_tensors if "mean" in k.lower()), None)
            var_or_std_key = next(
                (k for k in all_tensors if "std" in k.lower() or "var" in k.lower()),
                None,
            )
            self.has_norm = mean_key is not None and var_or_std_key is not None
            if self.has_norm:
                assert mean_key is not None and var_or_std_key is not None
                self.register_buffer("mean", all_tensors[mean_key].detach().clone().float())
                scale = all_tensors[var_or_std_key].detach().clone().float()
                if "var" in var_or_std_key.lower():
                    scale = torch.sqrt(scale + 1e-8)
                self.register_buffer("std", scale)

            layers: list[torch_typing.nn.Module] = []
            for idx, weight_key in enumerate(linear_weight_keys):
                bias_key = f"{weight_key.removesuffix('.weight')}.bias"
                w = params[weight_key].detach().clone().float()
                b = params[bias_key].detach().clone().float()
                lin = torch.nn.Linear(w.shape[1], w.shape[0])
                with torch.no_grad():
                    lin.weight.copy_(w)
                    lin.bias.copy_(b)
                layers.append(lin)
                if idx < len(linear_weight_keys) - 1:
                    layers.append(act_cls())
            self.net = torch.nn.Sequential(*layers)

        def forward(self, obs: torch_typing.Tensor) -> torch_typing.Tensor:
            x = obs
            if self.has_norm:
                x = (x - self.mean) / torch.clamp(self.std, min=1e-6)
            return self.net(x)

    return EagerActor().eval()


def export_and_validate(pt_path: Path, onnx_path: Path) -> None:
    if torch is None:
        raise RuntimeError(
            "PyTorch non è installato nell'ambiente corrente (.venv di runtime). "
            "Esegui questo script con: uv run scripts/export_k1_onnx.py"
        )

    if not pt_path.is_file():
        raise FileNotFoundError(f"TorchScript checkpoint not found: {pt_path}")

    model = torch.jit.load(str(pt_path), map_location="cpu").eval()
    actor = model.actor if hasattr(model, "actor") else model
    in_dim = _infer_input_dim(actor)
    dummy_input = torch.zeros((1, in_dim), dtype=torch.float32)

    onnx_path.parent.mkdir(parents=True, exist_ok=True)
    exported = False

    # Attempt legacy/direct export first (dynamo=False for ScriptModule compatibility)
    try:
        torch.onnx.export(
            actor,
            (dummy_input,),
            str(onnx_path),
            input_names=["obs"],
            output_names=["actions"],
            opset_version=17,
            do_constant_folding=True,
            dynamo=False,
        )
        exported = True
        print("Exported directly from TorchScript actor with dynamo=False.")
    except Exception as exc:
        print(f"Direct TorchScript ONNX export failed ({type(exc).__name__}: {exc})")

    if not exported:
        eager_actor = _build_eager_mlp_from_actor(actor)
        with torch.no_grad():
            ts_ref = actor(dummy_input).cpu().numpy()
            eager_ref = eager_actor(dummy_input).cpu().numpy()
            eager_diff = float(np.max(np.abs(ts_ref - eager_ref)))
        print(f"Eager reconstruction max_abs_diff on zero input: {eager_diff:.3e}")
        if eager_diff > 1e-5:
            raise RuntimeError(
                f"Eager reconstruction diverged from TorchScript actor: {eager_diff}"
            )
        torch.onnx.export(
            eager_actor,
            (dummy_input,),
            str(onnx_path),
            input_names=["obs"],
            output_names=["actions"],
            opset_version=17,
            do_constant_folding=True,
            dynamo=False,
        )
        print("Exported from validated eager reconstruction.")

    onnx_model = onnx.load(str(onnx_path))
    onnx.checker.check_model(onnx_model)

    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    out_name = sess.get_outputs()[0].name

    rng = np.random.default_rng(42)
    test_batch = rng.normal(0.0, 0.5, size=(16, in_dim)).astype(np.float32)
    max_diff = 0.0
    with torch.inference_mode():
        for i in range(test_batch.shape[0]):
            sample = test_batch[i : i + 1]
            ts_out = actor(torch.from_numpy(sample)).cpu().numpy().reshape(-1)
            ort_out = sess.run([out_name], {in_name: sample})[0].reshape(-1)
            diff = float(np.max(np.abs(ts_out - ort_out)))
            max_diff = max(max_diff, diff)

    print(
        f"ONNX validated OK: {onnx_path} | input=(1, {in_dim}) | "
        f"output={sess.get_outputs()[0].shape} | max_abs_diff={max_diff:.3e}"
    )
    if max_diff >= 1e-5:
        raise AssertionError(f"ONNX validation failed: max_abs_diff={max_diff} >= 1e-5")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--pt",
        type=Path,
        default=Path("src/booster_k1_control/models/k1_walk.pt"),
        help="Input TorchScript checkpoint path",
    )
    parser.add_argument(
        "--onnx",
        type=Path,
        default=Path("src/booster_k1_control/models/k1_walk.onnx"),
        help="Output ONNX model path",
    )
    args = parser.parse_args()
    try:
        export_and_validate(args.pt, args.onnx)
    except Exception as exc:
        print(f"ERRORE: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
