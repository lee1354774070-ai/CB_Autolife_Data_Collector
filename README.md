# AutoLife Data Collector

[简体中文](README_zh.md) · [Deployment and acceptance](docs/NEW_ROBOT_DEPLOYMENT.md) · [Operator guide](docs/COLLECTOR_USAGE.md) · [All parameters](docs/PARAMETER_REFERENCE.md)

Record synchronized RGB, robot feedback and actions as official LeRobot v3 datasets. The same release supports AutoLife S2 and S3; available cameras, SDK and hand sensors depend on the individual robot.

<a id="setup"></a>
## Deploy from one workstation terminal

Start on a computer that can reach the robot by SSH. You need Git, Python 3 and OpenSSH; no workstation ROS, Conda or existing SSH key is required.

```bash
git clone https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
python3 scripts/deploy_collector.py --shell
```

Already cloned? Run `git pull --ff-only` inside your checkout. At `Enter your robot's IP address:`, enter just the IP (default: `ubuntu`, port `22`). Verify the SSH fingerprint on first contact. New robot: review the proposed installation. Existing robot: choose **once** from `connect/keep/main/other/exit`. Enter opens SSH only; `keep` updates the current branch; `main` switches to main; `other` lists branches.

**Freshly imaged robot with the SDK in Docker?** Use the same command. On the supported Ubuntu 24.04 x86_64 factory layout, the wizard prepares ROS and Conda on the **host**, imports the robot's own camera SDK into the private recorder, and checks live RGB separately from the synthetic dataset test. No container restart or password change. [What to enter](docs/NEW_ROBOT_DEPLOYMENT.md#factory-host).

**GPU JPEG needs no separate installation command.** On a compatible NVIDIA robot the wizard tests actual nvJPEG pixels, reuses a working recorder, or prepares a separate GPU environment after the final confirmation. It never patches the factory environment, installs a driver or silently switches a required GPU decoder to CPU. To require a GPU even when detection finds none: `python3 scripts/deploy_collector.py --mode upgrade --backend nvjpeg --shell`. [GPU repair and recovery](docs/NEW_ROBOT_DEPLOYMENT.md#gpu-repair).

For a fresh public conda-forge environment the robot [compares upstream and Tsinghua](docs/ENVIRONMENT_SETUP.md#conda-downloads) before downloading Python. Missing Torch wheels use a [separate official/NJU comparison](docs/ENVIRONMENT_SETUP.md#torch-downloads). No country or mirror input is needed; offline installs do not probe.

With explicit `--mode upgrade`, the prompt is `(keep/main/other/exit) [keep]`. A verified switch removes only the former **robot-local** branch name; the commit remains recoverable. [Branch selection and checks](docs/NEW_ROBOT_DEPLOYMENT.md#existing-robot).

| Situation | Workstation command from this repository |
|---|---|
| [New robot](docs/NEW_ROBOT_DEPLOYMENT.md#new-robot) | `python3 scripts/deploy_collector.py --mode install --shell` |
| [Upgrade a deployed, idle robot](docs/NEW_ROBOT_DEPLOYMENT.md#existing-robot) | `python3 scripts/deploy_collector.py --mode upgrade --shell` |
| [New workstation or IP; do not change the collector](docs/NEW_ROBOT_DEPLOYMENT.md#existing-access) | `python3 scripts/deploy_collector.py --mode connect --shell` |
| Preview without connecting or writing anything | `python3 scripts/deploy_collector.py --dry-run` |

At `Is this the target robot? (yes/edit/exit) [yes]:` check the displayed hostname, robot ID and SSH address. **Enter or `yes` approves**, `edit` changes the target or settings, and `exit` cancels. This is separate from OpenSSH’s first-contact fingerprint check.

**Recording directory (install and upgrade):** the wizard shows the current location and the recommended `$HOME/collector_data` on the robot. At `Desired recording directory [/home/ubuntu/collector_data]:`, press **Enter** for the recommendation, type **`keep`** to continue using the current location, or enter another absolute robot path. No NAS or manual configuration is required. Check the filesystem and free space before confirming. Changing the directory sets the default for future recordings; it does not move existing datasets. SSH-only `connect` does not change storage.

**Deployment result:** `COLLECTOR DEPLOYMENT SUCCESSFUL` means the displayed commit was activated and the synthetic LeRobot write/read check passed. On failure, `COLLECTOR DEPLOYMENT FAILED` gives the `Step:` and `Reason:`. Neither SSH access nor a package installer’s success message proves deployment. With `--shell`, run the [stationary two-episode acceptance check](docs/NEW_ROBOT_DEPLOYMENT.md#stationary) separately.

After installation or upgrade, a read-only teleop input check runs automatically. No headset or movement is required. To repeat it from the workstation, run `python3 scripts/deploy_collector.py --check-teleop`. `NOT VERIFIED` does not undo deployment, start recording or change the default keyboard controls.

**Resuming a failed first install?** On the workstation run `git pull --ff-only`, then the same `python3 scripts/deploy_collector.py --shell` command. If Conda finished cloning, the wizard resumes the private environment, including the TorchAudio and Streamlit/PyArrow conflicts seen on 367. Do not delete the environment or data. `Package access: SITE` reuses Conda's cache and fetches missing packages after confirmation; `OFFLINE` never downloads or retries online. See [clone recovery](docs/NEW_ROBOT_DEPLOYMENT.md#clone-recovery).

## Collect from your workstation

From this checkout on the **operator's computer**, not inside SSH:

```bash
python3 scripts/start_collection.py
```

Enter the robot IP, choose a mode, dataset name and task, then review the robot ID, chassis and output path. Type `yes` to launch the existing robot Collector in the same terminal. Chinese cues play on the **computer**; no browser or second terminal. Test the local voice without a robot with `python3 scripts/start_collection.py --test-speech`. The [operator guide](docs/COLLECTOR_USAGE.md#workstation) covers options and controls. Direct SSH followed by the original robot-side Bash command still works unchanged.

<a id="parameters"></a>
<a id="action-modes"></a>
## Configure a recording

Set variables **before** `bash start_lerobot_official_collect.sh`. The argument after the script is the dataset directory name; `TASK_TEXT` is the instruction saved in the data. First verify the mount, robot ID, camera list and schema.

| Setting | What it changes |
|---|---|
| `ROBOT_TYPE` | S2: `autolife_s2` (default). S3: `autolife_s3`. Start with a new dataset directory. To append later, reuse that directory with the same robot type, schema and FPS. |
| `WITH_DEPTH` | Default 0: head RGB and two wrist RGB streams. 1 also records head depth. |
| `WITH_HEAD`, `WITH_UPPER_WAIST`, `WITH_WAIST` | Add 3 head, 2 upper-waist **or** 4 full leg/waist dimensions to the 16 arm/gripper dimensions. Do not enable both waist switches. |
| `WITH_EEF_STATE`, `WITH_EEF_ACTION` | Append measured or target dual-arm end-effector pose independently. |
| `WITH_FORCE`, `WITH_TACTILE` | Optional passive hand observations on equipped robots, including DAgger. The tactile event threshold annotates measurements; it does not limit gripper force. |
| `ACTION_MODE` | Factory modes normally use `status_target`; DAgger uses `joint` commands. The recorder does not load or constrain an inference model. |
| `COLLECT_FPS`, `SYNC_REFERENCE_CAMERA`, `MAX_SYNC_DELTA_SEC` | Normally 30 FPS, `hand_left` and 0.03 s. Do not loosen synchronization to hide a stalled camera. |
| `OUTPUT_BASE_DIR`, `BACKGROUND_SAVE` | Defaults to `$HOME/collector_data` on the robot unless explicitly configured. A queued save is not a durable save; wait for confirmation before shutdown. |

In the **robot shell**, after deployment and acceptance:

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
bash start_lerobot_official_collect.sh WITH_DEPTH --help
COLLECTOR_MODE=keyboard ACTION_MODE=status_target TASK_TEXT='Pick up the water bottle.' \
bash start_lerobot_official_collect.sh hotel_water
```

<a id="modes"></a>
## Choose the teleoperation mode

| Mode | Teleoperation and recording controls |
|---|---|
| <a id="keyboard"></a>`keyboard` | Factory teleoperation, keyboard recording: Enter starts, S saves, D discards, F seals, Q finalizes and exits. |
| <a id="vr"></a>`vr` | Factory headset app, not the V4 webpage. Hold both grips: A starts, B saves, Y discards. Use the factory reset interface when required. |
| <a id="subtask"></a>`subtask` | Same factory app. Define ordered stages in `SUBTASKS_JSON`; short B marks, final mark saves, hold B then release to save early. |
| <a id="dagger"></a>`dagger` | [Resident V4 gateway](docs/DAGGER_GATEWAY.md), headset HTTPS 8447. Start the recorder to log one episode. Either Grip takes over immediately; release holds. B saves success; tap Y to discard or hold Y and release to save failure. |

See [four runnable configurations, buttons and DAgger preflight](docs/COLLECTOR_USAGE.md). Do not start two controllers or two writers on the same output. A second workstation can restore SSH access without owning the recorder.

<a id="data"></a>
<a id="recovery"></a>
<a id="first-frame-extraction"></a>
<a id="conversion"></a>
## Data and recovery

Each task directory holds `dataset/` and sibling session `logs/`. The dataset contains metadata, per-frame Parquet, per-camera videos and first-frame PNGs. Resume with the same output parent, dataset name, schema and FPS after the previous process exits. Different task texts can share a dataset. Do not manually concatenate MP4 or Parquet files. Preserve invalidation and save receipts when debugging.

[Save, resume, inspect and convert datasets](docs/COLLECTOR_USAGE.md) · [Offline tools](tools/data/)

<a id="references"></a>
## References

[Technical design](docs/INSTRUCTION.md) · [Environment installer](docs/ENVIRONMENT_SETUP.md) · [GPU JPEG decoding (中文)](docs/GPU_JPEG_zh.md) · [GPU video encoding (中文)](docs/GPU_ENCODING_zh.md) · [VR feedback](docs/VR_FEEDBACK.md)

## Repository map

| Area | Start here |
|---|---|
| Acquisition | [Recorder](record_lerobot_official.py), [camera inputs and alignment](collector/sensors/), [feature schema](collector/schema/), [storage transactions and encoding](collector/storage/) |
| Factory teleoperation | [VR button input](vr_collector_control.py), [feedback and reset](collector/teleoperation/), [ordered subtask annotations](subtask_annotations.py) |
| DAgger | [One episode](dagger/session.py), [authority and publisher protocol](dagger/gateway/), [robot-side headset adapter](dagger/v4/), [reviewed third-party source](vendor/) |
| Operations | [Deployment wizard](scripts/deploy_collector.py), [offline dataset tools](tools/data/), [diagnostics](tools/diagnostics/), [tests by subsystem](tests/) |
