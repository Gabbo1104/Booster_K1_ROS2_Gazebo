#!/usr/bin/env python3
"""Export Booster K1 TorchScript walking policy (k1_walk.pt) to ONNX and validate."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import onnx
import onnxruntime as ort
import torch


def _infer_input_dim(actor: torch.nn.Module) -> int:
    for _, param in actor.named_parameters():
        if param.ndim == 2:
            return int(param.shape[1])
    for _, buf in actor.named_buffers():
        if buf.ndim == 1 and buf.numel() > 20:
            return int(buf.numel())
    raise RuntimeError("Unable to infer actor input dimension from parameters/buffers")


def _build_eager_mlp_from_actor(actor: torch.jit.ScriptModule) -> torch.nn.Module:
    """Reconstruct an eager PyTorch module if TorchScript direct ONNX export is unsupported."""
    code_str = actor.code
    params = dict(actor.named_parameters())
    buffers = dict(actor.named_buffers())
    print("Actor TorchScript code:\n" + code_str)
    print("Actor params:", {k: tuple(v.shape) for k, v in params.items()})
    print("Actor buffers:", {k: tuple(v.shape) for k, v in buffers.items()})

    # Detect sequential MLP (mlp.0, mlp.2, ...) with optional normalizer (_mean/_std)
    class EagerActor(torch.nn.Module):
        def __init__(self) -> None:
            super().__init__()
            has_norm = any("normalizer" in k or "obs_rms" in k for k in {**params, **buffers})
            self.has_norm = has_norm
            if has_norm:
                mean_key = next(k for k in buffers if "mean" in k.lower())
                var_or_std_key = next(
                    k for k in buffers if "std" in k.lower() or "var" in k.lower()
                )
                self.register_buffer("mean", buffers[mean_key].detach().clone().float())
                scale = buffers[var_or_std_key].detach().clone().float()
                if "var" in var_or_std_key.lower():
                    scale = torch.sqrt(scale + 1e-8)
                self.register_buffer("std", scale)

            # Collect linear layers sorted by index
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
                lin = torch.nn.Linear(w.shape[1], w.shape[0])
                with torch.no_grad():
                    lin.weight.copy_(w)
                    lin.bias.copy_(b)
                layers.append(lin)
                if idx < len(layer_indices) - 1:
                    layers.append(act_cls())
            self.net = torch.nn.Sequential(*layers)

        def forward(self, obs: torch.Tensor) -> torch.Tensor:
            x = obs
            if self.has_norm:
                x = (x - self.mean) / torch.clamp(self.std, min=1e-6)
            return self.net(x)

    return EagerActor().eval()


def export_and_validate(pt_path: Path, onnx_path: Path) -> None:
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
    export_and_validate(args.pt, args.onnx)
    return 0


if __name__ == "__main__":
    sys.exit(main())
