"""Read-only GPU preflight and selection of an installer-owned replacement prefix."""
import json
import os
from pathlib import Path
import re
import subprocess

if __package__:
    from .deploy_env_state import can_resume, prefix_id, private_python, receipt
else:
    from deploy_env_state import can_resume, prefix_id, private_python, receipt


TORCH, VISION, CUDA_WHEEL = "2.7.1", "0.22.1", "cu126"
GPU_PACKAGES = f"torch {TORCH} + torchvision {VISION} ({CUDA_WHEEL})"
GPU_SPACE_GIB = 16


def nvidia_present():
    for path in Path("/sys/bus/pci/devices").glob("*/vendor"):
        try:
            if path.read_text().strip() == "0x10de" and path.with_name("class").read_text()[2:4] in ("03", "12"):
                return True
        except OSError:
            continue
    return Path("/dev/nvidiactl").exists()


def device(backend):
    if backend == "cpu":
        return None
    try:
        r = subprocess.run(["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"],
                           capture_output=True, text=True, timeout=8)
    except (OSError, subprocess.TimeoutExpired):
        r = None
    if r and r.returncode == 0:
        rows = [line.rsplit(",", 1) for line in r.stdout.splitlines() if line.strip()]
        if rows and all(len(row) == 2 and re.fullmatch(r"\d+(?:\.\d+)+", row[1].strip()) for row in rows):
            if os.environ.get("CUDA_VISIBLE_DEVICES", "0").strip() in ("", "-1"):
                raise ValueError("CUDA devices are hidden by CUDA_VISIBLE_DEVICES. No environment changed.")
            return {"name": rows[0][0].strip(), "driver": rows[0][1].strip()}
    if backend == "nvjpeg" or nvidia_present():
        raise ValueError("NVIDIA GPU/driver is not available to nvidia-smi. Check the host driver; nothing was installed.")
    return None


def check_install_driver(gpu):
    # NVIDIA's published Linux x86_64 minor-compatibility floor for CUDA 12.x.
    if tuple(map(int, gpu["driver"].split("."))) < (525, 60, 13):
        raise ValueError(f"Driver {gpu['driver']} is too old for the cu126 wheels (minimum 525.60.13). "
                         "Arrange driver maintenance separately; no system packages were changed.")


# Run in the candidate interpreter, including on a robot whose old Collector
# predates GPU support. The final gate still uses the selected release's actual recorder.
JPEG_TEST = """
import json
try:
    import torch
    if tuple(map(int, (torch.version.cuda or '0.0').split('.')[:2])) < (11, 6):
        raise ImportError(f'torch {torch.__version__} has CUDA build {torch.version.cuda}; need >= 11.6')
    # init() reports *why* CUDA is unavailable, unlike is_available(). An
    # installed wheel requiring a newer driver is repairable with our pins;
    # inaccessible/busy devices are not fixed by downloading another wheel.
    torch.cuda.init()
    import cv2
    import numpy as np
    from torchvision.io import decode_jpeg
    ok, blob = cv2.imencode('.jpg', np.full((32, 32, 3), 120, np.uint8))
    if not ok: raise RuntimeError('synthetic JPEG encoding failed')
    image, = decode_jpeg([torch.from_numpy(blob.ravel())], mode='RGB', device='cuda:0')
    if not image.is_cuda or tuple(image.shape) != (3, 32, 32) or not (image.cpu().numpy() == 120).all():
        raise RuntimeError('incorrect nvJPEG output')
    result = ('ok', '')
except Exception as exc:
    msg = str(exc).splitlines()[0][:250] if str(exc) else type(exc).__name__
    blocked = any(s in msg.lower() for s in ('out of memory', 'not visible', 'permission denied',
                  'busy', 'no cuda gpus', 'no cuda-capable device', 'found no nvidia driver',
                  'cuda unknown error', 'system not yet initialized'))
    result = ('blocked' if blocked else 'packages', msg)
print(json.dumps(result))
"""


def probe_jpeg(prefix):
    env = dict(os.environ, LD_LIBRARY_PATH=f"{prefix}/lib:{os.environ.get('LD_LIBRARY_PATH', '')}",
               OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", CUDA_CACHE_DISABLE="1")
    try:
        r = subprocess.run([prefix / "bin/python", "-I", "-B", "-c", JPEG_TEST], cwd="/", env=env,
                           stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30, check=True)
        status, why = json.loads(r.stdout.strip().splitlines()[-1])
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        raise ValueError("nvJPEG preflight could not run in the recorder Python (crash, timeout or invalid output).") from None
    if status == "blocked":
        raise ValueError(f"nvJPEG device unavailable: {why}.")
    if status not in ("ok", "packages"):
        raise ValueError("Unknown nvJPEG probe result.")
    return why if status == "packages" else ""


def repair_operation(target, rec, owner, source):
    """Classify this install receipt identically at preflight and activation."""
    if (not rec or rec.get("recovery_for") != owner or rec["spec"].get("clone") != source
            or rec["spec"].get("backend") != "nvjpeg"):
        return None
    if rec["status"] != "ready":
        return "resume" if can_resume(target, rec) else None
    return "check" if private_python(target) and prefix_id(target) == rec.get("prefix_id") else None


def repair_target(active, source):
    """Reuse only proven GPU installs for this exact source and active environment."""
    for n in range(1, 101):
        target = active.with_name("collector_nvjpeg" + (f"_{n}" if n > 1 else ""))
        if target in (active, source) or target.is_symlink():
            continue
        rec = receipt(target)
        if not rec and not os.path.lexists(target):
            return target, "create"
        op = repair_operation(target, rec, str(active), str(source) if source else None)
        if op == "resume" or (op == "check" and not probe_jpeg(target)):
            return target, op
    raise ValueError("No free private GPU environment name. Review old installer receipts.")
