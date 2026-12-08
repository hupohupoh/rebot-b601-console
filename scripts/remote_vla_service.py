"""Manage B601 policy processes in dedicated systemd user units on wmh."""
import json
import os
from pathlib import Path
import re
import shlex
import socket
import subprocess
import sys


ROOT = Path("/data/user/wangminghang/sirui_pj/b601_isaac_vla")
SERVICE = {
    "smolvla_005000": (18067, "GPU-bf53881d-a9d1-82aa-a19a-8270c710694c", 6144,
                      "smolvla-train-py312", "smolvla_gpu3_trial_BLbx3ljh/serve.py"),
    "pi05_005000": (18066, "GPU-7b752a3c-f3ce-5a6a-ce21-e884d218280d", 16384,
                    "pi05-lora-py312", "gpu4_vla_eval_20261127/serve_measured.py"),
    "pi05_v3_001500": (18068, "GPU-7b752a3c-f3ce-5a6a-ce21-e884d218280d", 12288,
                       "pi05-lora-py312", "real_pi05_full/serve_v3_001500.py"),
    "pi05_v3_002500": (18069, "GPU-7b752a3c-f3ce-5a6a-ce21-e884d218280d", 12288,
                       "pi05-lora-py312", "real_pi05_full/serve_v3_002500.py"),
}


def run(*args, **kwargs):
    return subprocess.run(args, capture_output=True, text=True, timeout=20, **kwargs)


def gpu_inventory(model):
    result = run("nvidia-smi", "--query-gpu=index,name,uuid,memory.total,memory.used,memory.free,utilization.gpu",
                 "--format=csv,noheader,nounits", check=True)
    rows = []
    for line in result.stdout.splitlines():
        index, name, uuid, total, used, free, load = (field.strip() for field in line.split(","))
        rows.append({"index": int(index), "name": name, "uuid": uuid,
                     "total_mib": int(total), "used_mib": int(used), "free_mib": int(free),
                     "utilization": int(load) if load.isdecimal() else None})
    return {"gpus": rows, "default_gpu": SERVICE[model][1], "min_free_mib": SERVICE[model][2]}


def select_gpu(model, requested):
    inventory = gpu_inventory(model)
    uuid = requested or inventory["default_gpu"]
    card = next((row for row in inventory["gpus"] if row["uuid"] == uuid), None)
    if not card:
        raise ValueError("服务器找不到所选显卡")
    minimum = inventory["min_free_mib"]
    if card["free_mib"] < minimum:
        raise RuntimeError(f"GPU {card['index']} 空闲显存 {card['free_mib']} MiB，启动至少需要 {minimum} MiB")
    return uuid


def state(unit):
    result = run("systemctl", "--user", "show", unit, "-p", "LoadState", "-p", "ActiveState", "-p", "Result",
                 "-p", "Environment")
    fields = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
    if fields.get("LoadState") == "not-found":
        return {"owned": False, "active": "inactive", "error": None}
    if not fields or result.returncode:
        raise RuntimeError(result.stderr.strip() or "无法查询用户服务")
    active = fields.get("ActiveState")
    if active in ("activating", "active", "deactivating"):
        environment = dict(token.split("=", 1) for token in shlex.split(fields.get("Environment", "")) if "=" in token)
        return {"owned": True, "active": active, "error": None, "gpu_uuid": environment.get("REBOT_GPU_UUID")}
    if active == "failed":
        detail = run("journalctl", "--user", "-u", unit, "-n", "8", "-o", "cat", "--no-pager")
        for line in reversed(detail.stdout.splitlines()):
            if line.startswith('{"error":'):
                return {"owned": False, "active": active, "error": json.loads(line)["error"]}
        return {"owned": False, "active": active, "error": detail.stdout.strip()[-900:] or fields.get("Result")}
    return {"owned": False, "active": "inactive", "error": None}


def launch(model):
    _, _, _, env, script = SERVICE[model]
    gpu = select_gpu(model, os.environ.get("REBOT_GPU_UUID"))
    os.environ.update(CUDA_VISIBLE_DEVICES=gpu, HF_HUB_OFFLINE="1", HF_DATASETS_OFFLINE="1",
                      TRANSFORMERS_OFFLINE="1", TOKENIZERS_PARALLELISM="false",
                      OMP_NUM_THREADS="2", MKL_NUM_THREADS="2", OPENBLAS_NUM_THREADS="1")
    os.chdir(ROOT)
    os.execvp("flock", ["flock", "-n", "-F", str(ROOT / "logs" / (gpu + ".lock")),
                        str(ROOT / "environments" / env / "bin/python"), "-u", str(ROOT / "reports" / script)])


def manage(action, model, requested_gpu):
    if action == "gpus":
        return gpu_inventory(model)
    unit = "rebot-workbench-" + model.replace("_", "-") + ".service"
    current = state(unit)
    if action == "status":
        return current
    if action == "stop":
        if not current["owned"]:
            return current
        run("systemctl", "--user", "stop", unit, check=True)
        return state(unit)
    if current["owned"]:
        return current
    # Probe the remote port before launching so an externally started service is left alone.
    try:
        with socket.create_connection(("127.0.0.1", SERVICE[model][0]), timeout=1):
            return {"active": "external", "owned": False, "error": None}
    except ConnectionRefusedError:
        pass
    if current["active"] == "failed":
        run("systemctl", "--user", "reset-failed", unit, check=True)
    gpu = select_gpu(model, requested_gpu)
    target = Path.home() / ".local/state/rebot-workbench/remote_vla_service.py"
    target.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    # The SSH entry point runs from stdin. systemd needs a file of its own.
    temporary = target.with_name(target.name + "." + str(os.getpid()))
    source = globals().get("SOURCE") or Path(__file__).read_text(encoding="utf-8")
    temporary.write_text("SOURCE = " + ascii(source) + "\n" + source, encoding="utf-8")
    temporary.replace(target)
    run("systemd-run", "--user", "--quiet", "--unit", unit, "--property=Type=exec",
        "--property=TimeoutStopSec=8s", "--setenv=REBOT_GPU_UUID=" + gpu,
        sys.executable, str(target), "launch", model, check=True)
    return state(unit)


if __name__ == "__main__":
    try:
        action, model, *gpu = sys.argv[1:]
        if model not in SERVICE or action not in ("status", "start", "stop", "launch", "gpus"):
            raise ValueError("未知模型服务或操作")
        if gpu and (action != "start" or len(gpu) != 1 or not re.fullmatch(r"GPU-[0-9a-f-]{36}", gpu[0])):
            raise ValueError("显卡编号无效")
        if action == "launch":
            launch(model)
        print(json.dumps(manage(action, model, gpu[0] if gpu else None), ensure_ascii=False))
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(json.dumps({"error": getattr(exc, "stderr", None) or str(exc)}, ensure_ascii=False))
        sys.exit(1)
