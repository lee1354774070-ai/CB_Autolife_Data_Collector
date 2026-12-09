# Configure the recording environment

[简体中文](ENVIRONMENT_SETUP_zh.md) · [Deploy a robot](NEW_ROBOT_DEPLOYMENT.md) · [All parameters](PARAMETER_REFERENCE.md)

For a new robot or an upgrade, **use the workstation wizard**. Use the robot-side commands below only when a site administrator needs to prepare or check a separate recording environment.

```bash
python3 scripts/deploy_collector.py --shell
```

## Select a backend

| Option | Use it for |
|---|---|
| `--backend auto` | Default: use a compatible NVIDIA environment when available, otherwise CPU. |
| `--backend nvjpeg` | Require NVIDIA JPEG decoding. If the GPU check fails, resolve the driver/environment issue before using this option. |
| `--backend cpu` | Use CPU decoding, including robots without a supported NVIDIA device. |

The environment **name** does not select a backend. Use `JPEG_DECODER` when recording to choose the image decoder; use `VIDEO_ACCELERATOR` separately to choose the RGB video encoder. To require GPU decoding during an existing site's upgrade, run this on the workstation:

```bash
python3 scripts/deploy_collector.py --mode upgrade --backend nvjpeg --shell
```

<a id="conda-downloads"></a>
## Downloading Python and Conda packages

For a **fresh online environment using public conda-forge**, keep the default settings. On the robot, look for `Conda download route:` to see whether it uses upstream or the Tsinghua mirror. You do not need to select a country or change `.condarc`. A clone, a custom/restricted channel or an offline site keeps its own sources. An active download does not change route mid-transfer.

<a id="torch-downloads"></a>
## Downloading Torch

For eligible missing Torch wheels, look for `Torch download route:` (official or NJU). This choice is separate from Conda's. At offline sites preload all matching Conda packages and Python wheels; `--package-access offline` disables downloads. For an interrupted deployment, wait until the old installer exits and [rerun the workstation wizard](NEW_ROBOT_DEPLOYMENT.md#clone-recovery).

## Manual environment setup on the robot

Use Linux x86_64 with Conda and ROS 2 Jazzy already available. Check free space on the Conda volume: at least 6 GiB for CPU or 16 GiB for GPU; large clones can require more. Choose a **new** environment name rather than the factory environment. These examples are alternatives, not a sequence to install all environments.

```bash
cd "$HOME/CB_Autolife_Data_Collector"
python3 scripts/setup_collector_env.py --help
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg --dry-run
```

```bash
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg
```

```bash
python3 scripts/setup_collector_env.py --name collector_cpu --backend cpu
```

`--clone NAME_OR_PREFIX` uses an existing compatible environment as a source. `--conda /absolute/path/to/conda` and `--ros-setup /absolute/path/to/setup.bash` override unusual locations. For the manual installer, `--package-access site` permits downloads subject to site policy. `--resume` retries an incomplete managed install with the same options.

To **check** a previously created GPU environment and print its interpreter without reinstalling:

```bash
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg --check
conda run -n collector_gpu python -c 'import sys; print(sys.executable)'
```

For an ordinary deployed robot, load the saved site and use the interpreter it names. Run the [stationary two-episode test](NEW_ROBOT_DEPLOYMENT.md#stationary).

```bash
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
printf '%s\n' "$LEROBOT_PY"
"$LEROBOT_PY" --version
```
