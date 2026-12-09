# One-command Collector environment setup

[简体中文](ENVIRONMENT_SETUP_zh.md). Deploying from a workstation? Start with the [one-terminal deployment guide](NEW_ROBOT_DEPLOYMENT.md) for a new robot, an upgrade, or a change of computer or network. It handles SSH access and the recording directory. The helper below only sets up the Python environment.

For an existing deployment with a broken GPU decoder, use the [workstation wizard's automatic nvJPEG repair](NEW_ROBOT_DEPLOYMENT.md#gpu-repair). The manual helper below never repairs another environment in place; its `--check` is read-only.

Run from the Collector directory **on the robot**. Requires Linux x86_64,
Conda, and an existing ROS 2 Jazzy installation. Python 3.12 is used. This is
not a Jetson/Thor ARM installer.

```bash
python3 scripts/setup_collector_env.py
```

Creates an isolated environment named `collector`. `auto` chooses NVIDIA
CUDA packages when `nvidia-smi` detects an available device, otherwise CPU
packages. A failed GPU installation/probe fails visibly; it is not silently
reported as GPU success.

```bash
# New GPU environment, fail when NVIDIA hardware/driver is unavailable
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg

# CPU-only environment
python3 scripts/setup_collector_env.py --name collector_cpu --backend cpu

# Clone existing dependencies without modifying the source environment
python3 scripts/setup_collector_env.py --name collector_gpu --clone lerobot --backend nvjpeg

# Preview without installing or writing files
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg --dry-run

# Verify an existing environment without changing its packages/configuration
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg --check

python3 scripts/setup_collector_env.py --help
```

Use `--conda /path/bin/conda` or `--ros-setup /path/setup.bash` for nonstandard
installations. The target is `<conda-base>/envs/<name>`; `--clone` accepts an
environment name or absolute prefix.

## Safety and recovery

Existing environments are never overwritten. `base`, `lerobot`, `robot_env`, `robot_env_v3` and `cuda_env` may be checked, not used as install targets. Concurrent installers for the same target are rejected.

The wizard shows `Package access` before final confirmation. At a network-enabled site it runs one normal Conda clone: cached packages are reused, missing ones fetched without a failed offline trial. The standalone installer asks `download/offline` before changing packages; for unattended use pass `--package-access site` or `--package-access offline`. A site-level offline setting always wins. In offline mode Conda uses only its local cache; pip uses already-installed packages or pinned binary wheels from local directories in `PIP_FIND_LINKS` (no indexes, source builds, dependency downloads or online retry). In that mode preload transitive dependencies separately: `pip check` still verifies them all. A missing cache is reported once; permission, disk, package-source and validation failures stay visible.

For a deployment retry, prefer [the workstation wizard](NEW_ROBOT_DEPLOYMENT.md#clone-recovery). When running the helper directly, append `--resume` to the identical original command only for an installer-owned failure. A completed creation resumes at package installation; a failed creation with an absent target starts from scratch. Ambiguous legacy directories are not changed. A nonempty partial directory from the current creation attempt is preserved under the printed `.collector-incomplete-*/prefix` path; it is not an active environment and may consume disk space.

The script does not install Conda, ROS, SDKs, NVIDIA drivers, factory teleop or
DAgger dependencies. It does not change system packages, restart services,
read hardware cameras, publish motion commands or edit shell startup files.

<a id="conda-downloads"></a>
## Downloading Python with Conda

After approval, a **fresh** environment using only public conda-forge compares upstream and the [Tsinghua mirror](https://mirrors.tuna.tsinghua.edu.cn/help/anaconda/) from the robot. Each HTTPS request reads at most 256 KiB, with a five-second transfer limit. Both request the same public base-Python archive, or the Linux package index if its archive URL is unavailable. The terminal prints both measured rates next to **Conda download route:**. Tsinghua wins if it is more than 25% faster or only it responds. A close race or two unusable samples leaves Conda on its original channel.

The choice applies only to this environment creation; it does not edit Conda configuration or switch a running download. Clones, offline installs, checks, previews, custom channels and restricted channel policies do not run this comparison. A package or integrity failure after selection is reported by Conda, not hidden by a second install.

<a id="torch-downloads"></a>
## Automatic Torch downloads

Use the usual deployment command. After you confirm online package access, the **robot**, not the workstation, checks which CPU or CUDA wheels are missing. It samples at most 512 KiB of the same real wheel over HTTPS on both routes. It prefers official unless [Nanjing University (NJU)](https://help.mirrors.nju.edu.cn/pytorch/) is more than 25% faster or only NJU responds. If neither sample is usable, it tries official first. The terminal reports `Torch download route:` and both sample rates. No country, ping or public IP lookup is required.

- Only missing Torch, torchvision, optional torchaudio and pinned CUDA libraries/Triton are fetched. Triton's NJU PyTorch index points overseas, so the domestic route uses the identical file on [NJU PyPI](https://help.mirror.nju.edu.cn/pypi/?mirror=NJU).
- Wheels are staged on the Conda volume and checked against the [release's upstream SHA-256 and size](../scripts/torch_wheels.json) before pip runs. A timeout, missing file or truncated transfer can retry that wheel on the other route. A hash mismatch stops installation. Global pip configuration and Conda channels are unchanged.
- No speed tests for `--check`, `--dry-run`, offline/no-index installs or a fully satisfied Torch stack. Other Collector packages still follow site configuration. An installation already running does not switch routes mid-flight; do not start a second installer alongside it.

## Packages and checks

Pinned capture baseline: LeRobot 0.6.0, torch 2.7.1, torchvision 0.22.1,
datasets 4.8.5, PyArrow 25.0.0, PyAV 15.1.0, NumPy 2.2.6 and OpenCV headless
4.13.0.92. CUDA uses `cu126`, CPU uses `cpu`, following the
[official PyTorch pairing](https://pytorch.org/get-started/previous-versions/#v2-7-1).
Transitive dependencies are still resolved by pip; this is not a complete
offline lockfile. Training extras and torchcodec are not needed or installed.

**Clones only:** if TorchAudio is already present, its build is aligned with
torch (`2.7.1+cu126` or `2.7.1+cpu`). If the clone contains Streamlit, its
version is kept: prefer PyArrow `25.0.0`; use `25.0.1` only when Streamlit
excludes the baseline and accepts the patch (e.g. Streamlit `1.66.1`). If
neither pin fits, stop; do not remove Streamlit or ignore `pip check`. Neither
optional package is added to an environment that did not have it. These pins
are recorded before pip runs, so an interrupted repair can resume. The factory
clone source is read-only. If audio is present we also test its native import.

The preflight requires at least 16 GiB free for GPU or 6 GiB for CPU. This is
a minimum check, not a quota; large clone sources may need more space.

Checks include `pip check`, real recorder/ROS imports, an actual GPU JPEG
probe when selected, and saving/decoding a tiny synthetic LeRobot dataset in
a temporary directory. No ROS node is created. These checks do not certify
real camera synchronization, VR controls, DAgger, depth video or hardware
video encoding. JPEG decoding and NVENC/VAAPI video encoding remain separate.

## Use the environment

A successful installation sets `LEROBOT_PY` in that environment's Conda
configuration only. Reactivate it, retaining your usual mode/task options:

```bash
conda activate collector_gpu
JPEG_DECODER=nvjpeg TASK_TEXT="Pick up the water bottle." \
bash start_lerobot_official_collect.sh pick_water
```

Or specify the interpreter without activation:

```bash
LEROBOT_PY=/home/ubuntu/miniconda3/envs/collector_gpu/bin/python \
JPEG_DECODER=nvjpeg TASK_TEXT="Pick up the water bottle." \
bash start_lerobot_official_collect.sh pick_water
```

Adjust the path for your Conda installation. `nvjpeg` requires GPU success;
the recorder's default `auto` permits CPU fallback at startup. Keep
`ROBOT_PY` pointing to the existing factory `robot_env` for VR/camera helpers.
`--check` does not configure `LEROBOT_PY` for externally created environments;
use the explicit path in that case.

## Validation scope

Current merge tests and limitations are recorded in [VALIDATION](VALIDATION.md).
Environment probes use synthetic inputs and do not certify real teleoperation or DAgger motion.
