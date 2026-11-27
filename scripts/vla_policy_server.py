"""GPU/host VLA policy inference server bridging `wnh` to Jetson `rebot_console`.

Supports both the `b601_npz` wire protocol (compatible with b601_isaac_vla
`serve_pi05_lora_eval.py` / `serve_smolvla_eval.py` / `serve_purple_comparison.py`)
and the compact `json_b64` JPEG-in-JSON protocol, plus `--mode mock` for
network/pipeline smoke testing without GPU weights.
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import os
import time
import traceback
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import numpy as np


def _decode_image_b64(encoded):
    from PIL import Image

    raw = base64.b64decode(encoded)
    with Image.open(io.BytesIO(raw)) as img:
        return np.ascontiguousarray(img.convert("RGB"), dtype=np.uint8)


def _extract_observation(content_type, body):
    if "application/json" in (content_type or "").lower():
        data = json.loads(body.decode("utf-8"))
        model = str(data.get("model", "default"))
        seed = int(data.get("seed", 0))
        reset = bool(data.get("reset", False))
        task = str(data["task"])
        state = np.asarray(data["state"], dtype=np.float32)
        images = {}
        for cam, b64_payload in (data.get("images") or {}).items():
            images[cam] = _decode_image_b64(b64_payload)
        return {"model": model, "seed": seed, "reset": reset, "task": task, "state": state, "images": images}

    with np.load(io.BytesIO(body), allow_pickle=False) as z:
        images = {}
        for cam in ("external", "front", "wrist"):
            if cam in z:
                arr = z[cam].copy()
                if arr.ndim != 3 or arr.shape[2] != 3 or arr.dtype != np.uint8:
                    raise ValueError(f"Invalid RGB observation for {cam}: {arr.shape} {arr.dtype}")
                images[cam] = arr
        return {
            "model": str(z["model"].item()),
            "seed": int(z["seed"]),
            "reset": bool(z["reset"]),
            "task": str(z["task"].item()),
            "state": np.asarray(z["state"].copy(), dtype=np.float32),
            "images": images,
        }


class MockPolicyBackend:
    """Zero-GPU policy backend that holds current joint state smoothly for pipeline tests."""

    def __init__(self, chunk_size=50):
        self.chunk_size = chunk_size
        self.model_name = "mock"

    def camera_keys(self):
        return ["external", "wrist"]

    def predict(self, obs):
        state = np.asarray(obs["state"], dtype=np.float32)
        if state.shape != (7,) or not np.isfinite(state).all():
            raise ValueError("Invalid state vector; expected finite (7,)")
        chunk = np.tile(state[None, :], (self.chunk_size, 1))
        return chunk


class LeRobotPolicyBackend:
    """Loads a trained SmolVLA, ACT, or PI05/PI05-LoRA checkpoint in offline mode."""

    def __init__(
        self,
        checkpoint,
        policy_type="auto",
        device="cuda",
        threads=2,
        base_model=None,
        tokenizer=None,
        vlm_model=None,
    ):
        os.environ.update(
            HF_HUB_OFFLINE="1",
            TRANSFORMERS_OFFLINE="1",
            HF_DATASETS_OFFLINE="1",
            TOKENIZERS_PARALLELISM="false",
        )
        import torch
        from lerobot.policies.factory import make_pre_post_processors

        self.torch = torch
        self.device = device
        self.checkpoint = Path(checkpoint).resolve()
        self.model_name = self.checkpoint.name
        torch.set_num_threads(threads)
        torch.set_num_interop_threads(1)

        cfg_path = self.checkpoint / "config.json"
        raw_cfg = json.loads(cfg_path.read_text(encoding="utf-8")) if cfg_path.is_file() else {}
        detected = raw_cfg.get("type", "")
        if policy_type == "auto":
            if (self.checkpoint / "adapter_model.safetensors").is_file() or detected == "pi05":
                policy_type = "pi05_lora" if (self.checkpoint / "adapter_model.safetensors").is_file() else "pi05"
            elif detected in ("smolvla", "act"):
                policy_type = detected
            else:
                raise ValueError(f"Cannot auto-detect policy_type from {self.checkpoint}")

        self.policy_type = policy_type
        if policy_type == "smolvla":
            from lerobot.policies.smolvla.configuration_smolvla import SmolVLAConfig
            from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

            cfg = SmolVLAConfig.from_pretrained(str(self.checkpoint), local_files_only=True)
            cfg.device = device
            cfg.load_vlm_weights = False
            cfg.compile_model = False
            if vlm_model:
                cfg.vlm_model_name = str(Path(vlm_model).resolve())
            self.policy = SmolVLAPolicy.from_pretrained(
                str(self.checkpoint), config=cfg, strict=True, local_files_only=True
            ).to(device).eval()
        elif policy_type == "act":
            from lerobot.policies.act.configuration_act import ACTConfig
            from lerobot.policies.act.modeling_act import ACTPolicy

            cfg = ACTConfig.from_pretrained(str(self.checkpoint), local_files_only=True)
            cfg.device = device
            cfg.pretrained_backbone_weights = None
            self.policy = ACTPolicy.from_pretrained(
                str(self.checkpoint), config=cfg, strict=True, local_files_only=True
            ).to(device).eval()
        elif policy_type in ("pi05", "pi05_lora"):
            from lerobot.policies.pi05.configuration_pi05 import PI05Config
            from lerobot.policies.pi05.modeling_pi05 import PI05Policy
            from safetensors.torch import load_file

            cfg = PI05Config.from_pretrained(str(self.checkpoint), local_files_only=True)
            cfg.device = device
            cfg.compile_model = False
            if tokenizer:
                cfg.text_tokenizer_name = str(Path(tokenizer).resolve())
            if policy_type == "pi05_lora":
                from peft import PeftModel

                if not base_model:
                    raise ValueError("--base-model is required for pi05_lora")
                base_weights = load_file(str(Path(base_model) / "model.safetensors"), device="cpu")
                base = PI05Policy(cfg)
                base.load_state_dict(base._convert_openpi_state_dict(base_weights), strict=True)
                base = base.to(device)
                self.policy = PeftModel.from_pretrained(
                    base, str(self.checkpoint), adapter_name="default", is_trainable=False
                )
                self.policy.set_adapter("default")
                self.policy.eval()
            else:
                self.policy = PI05Policy.from_pretrained(
                    str(self.checkpoint), config=cfg, strict=True, local_files_only=True
                ).to(device).eval()
        else:
            raise ValueError(f"Unsupported policy_type: {policy_type}")

        self.cfg = cfg
        self.pre, self.post = make_pre_post_processors(
            cfg,
            pretrained_path=str(self.checkpoint),
            preprocessor_overrides={"device_processor": {"device": device}},
        )
        self.expected_image_keys = [
            key for key in (getattr(cfg, "input_features", None) or {}) if key.startswith("observation.images.")
        ]

    def camera_keys(self):
        return [key.split("observation.images.", 1)[1] for key in self.expected_image_keys]

    def predict(self, obs):
        torch = self.torch
        if obs["reset"]:
            torch.manual_seed(obs["seed"])
            if self.device == "cuda":
                torch.cuda.manual_seed_all(obs["seed"])
            self.policy.reset()

        batch = {
            "observation.state": torch.from_numpy(obs["state"]).float().unsqueeze(0),
            "task": [obs["task"]],
        }
        incoming = obs["images"]
        for full_key in self.expected_image_keys:
            cam = full_key.split("observation.images.", 1)[1]
            arr = incoming.get(cam)
            if arr is None and cam == "external":
                arr = incoming.get("front")
            elif arr is None and cam == "front":
                arr = incoming.get("external")
            if arr is None:
                raise ValueError(f"Missing required camera observation: {cam}")
            batch[full_key] = torch.from_numpy(arr).permute(2, 0, 1).float().div(255.0).unsqueeze(0)

        with torch.inference_mode():
            normalized = self.pre(batch)
            chunk = self.policy.predict_action_chunk(normalized)
            actions = self.post(chunk).detach().float().cpu().numpy()[0]
        if actions.ndim != 2 or actions.shape[1] != 7 or not np.isfinite(actions).all():
            raise ValueError(f"Invalid model output action shape: {actions.shape}")
        return actions


def make_policy_http_server(backend, host="127.0.0.1", port=18065, device="cpu"):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _send_json(self, obj, status=200):
            payload = json.dumps(obj).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def do_GET(self):
            if self.path not in ("/", "/health"):
                self._send_json({"error": "Not found"}, 404)
                return
            self._send_json(
                {
                    "status": "ready",
                    "model": getattr(backend, "model_name", "unknown"),
                    "device": device,
                    "camera_keys": backend.camera_keys(),
                }
            )

        def do_POST(self):
            if self.path not in ("/", "/predict"):
                self._send_json({"error": "Not found"}, 404)
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size < 16_000_000:
                    raise ValueError("Invalid payload length")
                obs = _extract_observation(self.headers.get("Content-Type"), self.rfile.read(size))
                started = time.perf_counter()
                actions = backend.predict(obs)
                elapsed = time.perf_counter() - started
                self._send_json(
                    {
                        "actions": actions.tolist(),
                        "inference_s": elapsed,
                        "model": obs["model"] or getattr(backend, "model_name", "unknown"),
                        "device": device,
                    }
                )
            except Exception as exc:
                traceback.print_exc()
                self._send_json({"error": str(exc)}, 500)

    return HTTPServer((host, port), Handler)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["lerobot", "mock"], default="lerobot")
    parser.add_argument("--checkpoint", type=Path)
    parser.add_argument("--policy-type", choices=["auto", "smolvla", "pi05", "pi05_lora", "act"], default="auto")
    parser.add_argument("--base-model", type=Path)
    parser.add_argument("--tokenizer", type=Path)
    parser.add_argument("--vlm-model", type=Path)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=18065)
    parser.add_argument("--device", choices=["cuda", "cpu"], default="cuda")
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args(argv)

    if args.mode == "mock":
        backend = MockPolicyBackend()
        device = "cpu"
    else:
        if not args.checkpoint:
            parser.error("--checkpoint is required when --mode lerobot")
        backend = LeRobotPolicyBackend(
            args.checkpoint,
            policy_type=args.policy_type,
            device=args.device,
            threads=args.threads,
            base_model=args.base_model,
            tokenizer=args.tokenizer,
            vlm_model=args.vlm_model,
        )
        device = args.device

    server = make_policy_http_server(backend, host=args.host, port=args.port, device=device)
    print(f"B601 VLA policy server ready on http://{args.host}:{server.server_port} (mode={args.mode})", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
