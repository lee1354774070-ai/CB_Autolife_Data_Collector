# Deploy the Collector from one terminal

[简体中文](NEW_ROBOT_DEPLOYMENT_zh.md) · [Recording](COLLECTOR_USAGE.md) · [All options](PARAMETER_REFERENCE.md)

Start on the **workstation**, not inside a robot container. You need the robot’s current IP, an authorized SSH account and its trusted host fingerprint. No NAS or existing workstation key is required. Use the network that can reach the robot; the workstation alone needs access to the Git repository.

<a id="wizard"></a>
## 1. Prepare the workstation

Use Bash on Linux, macOS or WSL Ubuntu; check Python 3.9 or newer, Git and OpenSSH. On Ubuntu or WSL, install missing tools with:

```bash
sudo apt-get update && sudo apt-get install -y bash python3 git openssh-client
```

On Windows without WSL, run `wsl --install -d Ubuntu` in administrator PowerShell, then use an Ubuntu terminal. On macOS, use `xcode-select --install` if Git is missing. In the terminal you will use for deployment:

```bash
python3 -c 'import sys; assert sys.version_info >= (3, 9); print(sys.version)'
git --version
ssh -V
```

First time on this computer:

```bash
git clone --branch main https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
```

Already cloned? Instead enter your existing repository and run `git status --short --branch` and `git pull --ff-only`. Resolve local differences before deploying. The wizard sends the displayed **committed version**, not uncommitted edits.

<a id="new-robot"></a>
## 2A. Install on a new robot

```bash
python3 scripts/deploy_collector.py --shell
```

| Prompt | What to enter |
|---|---|
| `Enter your robot's IP address:` | Enter just the current IP. Default account `ubuntu`, port `22`. For another account/port, add `--user` or `--port` to the command. |
| SSH fingerprint and password | On first contact, compare the SHA256 fingerprint with a trusted record; type `yes` only if it matches. Enter the robot account password here if asked (nothing is echoed). Stop on an unexpected key change. |
| Robot ID and model | Enter the number on the chassis only if asked. For model, read the physical label: `s2` records `autolife_s2`; `s3` records `autolife_s3`. Do not infer model from ID. |
| Camera, ROS and Python | Normally leave the detected values. If asked for Conda, enter its robot-side executable path. For a helper Python, use the working factory interpreter or `-` to omit optional helpers. Use `--advanced` for a site-specific override. |
| `Desired recording directory [/home/ubuntu/collector_data]:` | Enter selects the recommended directory on the robot; `keep` retains the current path. Or type an absolute directory on a verified mounted data disk. `list` shows candidate mounts; `quit` cancels. Check the actual disk and free space. If missing, the chosen directory is created after approval. No existing data is moved. |
| `Package access` | For online installs, check that downloads are permitted. An offline site needs all required packages in local caches. The fresh online conda-forge install chooses an eligible download route automatically. |
| `S3 wrist USB` | Check the [wrist layout](#wrist-ports). If prompted, `yes` approves the sensor rule; Enter skips it. Still confirm the target below. |
| `Is this the target robot? (yes/edit/exit) [yes]:` | Check hostname, ID, chassis, release, data path and interpreter. Enter or `yes` approves, `edit` revises the address/settings, `exit` cancels. |
| Workstation key passphrase | When asked, follow local key policy. This passphrase is not the robot password. Keep the private key on this computer. |

<a id="factory-host"></a>
### Fresh image with the factory SDK in Docker

Use the same command on supported **Ubuntu 24.04 x86_64** robots. The host needs system Python 3.12, curl, authorized sudo and local access to Docker. Have the site verify that the factory arm and media containers are running with shared host network/IPC and that system/package sources are reachable.

If offered host preparation, review the robot identity, proposed ROS packages and Conda location before confirming. Enter the robot sudo password if requested. A second preview covers the Collector software, chassis and data path; verify it separately. Enter the host shell after completion, not the container.

<a id="clone-recovery"></a>
### Resume an interrupted install

Wait for the previous installer to exit. In the **same workstation checkout**, update and rerun. Check the proposed target and environment; do not delete a partial environment or install packages into a factory environment to retry.

```bash
git pull --ff-only
python3 scripts/deploy_collector.py --shell
```

<a id="existing-robot"></a>
## 2B. Upgrade an existing Collector

Let the operator finish, save and exit. From the workstation checkout on the intended release:

```bash
git pull --ff-only
git fetch origin
python3 scripts/deploy_collector.py --mode upgrade --shell
```

Without `--mode`, the existing-robot menu is `connect/keep/main/other/exit`: Enter selects SSH access only. Explicit upgrade shows `(keep/main/other/exit) [keep]`:

- `keep` updates the current branch. `main` switches to main. `other` lists available branches; enter the displayed number or name. `exit` cancels.
- Check the source branch/SHA and destination before approving. The destination must fast-forward. If no matching workstation branch exists, select an explicit source. A successful switch removes the old **robot-local branch name**, not the GitHub branch; its commit can be inspected as `refs/collector/rollback/<old-sha>`.
- To reuse the same recordings, enter `keep` at the **separate storage question**. Stop the recording normally before upgrading.
- `keep`, `main` and `other` preserve unrelated local edits and untracked files (including `.bak`). If the release also changes a locally edited regular file, review the listed paths: enter `backup` to keep the originals under the printed `~/.collector-upgrade-backups/` directory and install the release versions. Enter or `cancel` leaves them unchanged. Backups are not reapplied automatically.
- Resolve overlapping staged changes, deletions, links, untracked/ignored files in the way, or a diverged destination branch separately. The wizard does not force, clean, or stop active collectors. For direct launches, a configured `ROBOT_PY` is read from the site file; a value explicitly set in your shell takes priority.

<a id="gpu-repair"></a>
### Require GPU JPEG decoding

```bash
python3 scripts/deploy_collector.py --mode upgrade --backend nvjpeg --shell
```

Use this on a compatible NVIDIA robot if CPU fallback is unacceptable. Confirm the proposed environment and check the decoder result. `--backend cpu` selects a CPU environment instead. Video encoding is a separate recording option (`VIDEO_ACCELERATOR`). See [environment and download options](ENVIRONMENT_SETUP.md).

<a id="existing-access"></a>
## 2C. New workstation or changed IP: connect without upgrading

```bash
python3 scripts/deploy_collector.py --mode connect --shell
```

Enter the **current** robot IP. Each workstation uses its own key; the wizard reuses it or offers to create one, and adds the public half. Existing workstations keep access. If only the IP changed and your key is already authorized, SSH to the new IP directly; check the fingerprint. Use `--prepare-key` to display a public key for administrator registration, or `--identity` to select another private key.

<a id="after-install"></a>
## 3. Check the result

`COLLECTOR DEPLOYMENT SUCCESSFUL` confirms the software and synthetic LeRobot data round trip. For `COLLECTOR DEPLOYMENT FAILED` follow the reported `Step` and `Reason`. `--shell` leaves you in the robot shell after success; type `exit` to return. Treat live input results separately: `NOT VERIFIED` means the required input was not confirmed.

<a id="live-input"></a>
### Observe live inputs

From the **workstation** you can repeat the passive check independently. No physical operation is needed just to run it. To check factory button delivery, have the operator connect the headset; silence is not proof that buttons work.

```bash
python3 scripts/deploy_collector.py --check-teleop --teleop-seconds 10
```

In a **robot shell**, load the site and verify writable space and a real joint packet before recording:

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
hostname
findmnt -T "$OUTPUT_BASE_DIR" -o TARGET,SOURCE,FSTYPE
df -h "$OUTPUT_BASE_DIR" /dev/shm
test -x "$LEROBOT_PY" && test -w "$OUTPUT_BASE_DIR"
export CYCLONEDDS_URI="${COLLECT_CYCLONEDDS_URI:-${CYCLONEDDS_URI:-}}"
topic="/topic_arm_whole_body_and_gripper_current_joints_status_${ROS_DOMAIN_ID}_${ROBOT_ID}"
timeout 10s ros2 topic echo "$topic" --once
```

<a id="wrist-ports"></a>
### S3 wrist USB: original and rewired robots

Use the usual `python3 scripts/deploy_collector.py --shell` on the **workstation**.
For an existing robot choose `keep`, `main` or `other` to upgrade. No separate topology flag is needed.
S2, SSH-only `connect`, `--dry-run` and `--check-teleop` do not configure these ports.

| Preview | Wrist cameras (left / right) | Tactile pairs (left / right) | Force (left / right) |
|---|---|---|---|
| `original` | 6.3.1 / 6.4.1 | 6.3.2+6.3.3 / 6.4.2+6.4.3 | 6.3.4 / 6.4.4 |
| `rewired` | 8.1 / 7.1 | 8.2+8.3 / 7.2+7.3 | 8.4 / 7.4 |

- **All six sensor ports match**: proceed without changing rules.
- **Proposed: install / refresh**: stop recording, teleoperation and control tasks. Verify camera sides, tactile connector order and both force serials against labels or a known-good inventory. Only then answer `yes` at `(yes/skip) [skip]`. Confirm the robot next. After software checks, enter the robot sudo password if asked. Enter at the wrist prompt skips the rule, not deployment.
- **NOT VERIFIED**: do not rely on hand data. Check the USB connections, factory camera paths in `~/autolife_config_v3/media/sdk-source.json` and existing aliases. Do not guess sides from tty numbers. Partial or conflicting factory mappings are not overwritten. For a mismatched helper version, update both ends from the same release. Retry the upgrade after fixing the cause.

The rule persists across reboots. No ARM restart is performed. If ARM still reports a closed publisher, arrange supervised maintenance with the site operator before a restart. A software receipt or matching port names do not verify live sensor samples.

**Optional read-only check in the robot shell:**

```bash
cd "$HOME/CB_Autolife_Data_Collector"
/usr/bin/python3 -IB scripts/hand_sensor_ports.py
```

After six `OK` lines, check live streams in a new stationary session. Use **Enter**, wait 5–10 seconds, then **S**, wait for save and press **Q**. Check both hands for force and tactile data; this does not test contact response.

```bash
COLLECTOR_MODE=keyboard VR_CONTROL=0 WITH_FORCE=1 WITH_TACTILE=1 COLLECT_FPS=30 \
TASK_TEXT="Stationary wrist check" bash start_lerobot_official_collect.sh "NOT_TRAINING_wrists_$(date +%Y%m%d_%H%M%S)"
```

**Before rewiring again**, stop recording, teleoperation and other tasks. During maintenance, remove only the Collector supplement, then verify the factory camera paths and repeat the upgrade. The original factory rules remain.

```bash
cd "$HOME/CB_Autolife_Data_Collector"
sudo /usr/bin/python3 -IB scripts/hand_sensor_ports.py --remove
```

<a id="stationary"></a>
## 4. Stationary capture, save and resume

Use an idle robot in a maintenance window. If camera-session switching is configured, it may interrupt the factory view. Keep the robot stationary; use a new non-training directory on the verified disk. In the **same robot shell**:

```bash
unset VR_CONTROL SUBTASKS_JSON ACTION_MODE
CHECK_DIR="$(mktemp -d "$OUTPUT_BASE_DIR/NOT_TRAINING_install_XXXXXX")"
run_check() (
  test -n "$CHECK_DIR" && test -d "$CHECK_DIR" || exit 1
  export OUTPUT_BASE_DIR="$CHECK_DIR" COLLECTOR_MODE=keyboard ACTION_MODE=status_target
  export WITH_HEAD=0 WITH_UPPER_WAIST=0 WITH_WAIST=0 WITH_DEPTH=0
  export WITH_EEF_STATE=0 WITH_EEF_ACTION=0 WITH_FORCE=0 WITH_TACTILE=0
  export FALLBACK_ACTION_TO_STATE=0 CAMERA_ONLY=0 START_HAND_PRODUCER=0
  export COLLECT_FPS=30 MIN_CAMERAS=3 BACKGROUND_SAVE=0
  export ALLOW_JPEG_FRAME_FILL=0 SYNC_REFERENCE_CAMERA=hand_left MAX_SYNC_DELTA_SEC=0.03
  export TASK_TEXT='Stationary installation check - NOT TRAINING'
  bash start_lerobot_official_collect.sh rgb_check
)
run_check
```

Wait until all three RGB streams are listed (`rgbd_head_color`, `hand_left`, `hand_right`). Press **Enter** to start, wait 5–10 seconds, press **S** to save, wait for the saved receipt, then **Q** to exit. After the prompt returns, run the same function again and repeat Enter, S, Q:

```bash
run_check
```

Verify **two** episodes, indices `0` and `1`, contiguous frame numbers and as many decoded frames per camera as saved rows. Run this in the same shell; it applies only to the fresh 16-dimensional, three-RGB test above:

```bash
DS="$CHECK_DIR/rgb_check/dataset"
"$LEROBOT_PY" collector_control.py summary --dataset-root "$DS"
"$LEROBOT_PY" collector_control.py sync-report --sync-log "$DS/sync_log.jsonl"
PYTHONOPTIMIZE=0 "$LEROBOT_PY" - "$DS" <<'PY'
import json, sys
from collections import defaultdict
from pathlib import Path
import av
import pyarrow.parquet as pq

root = Path(sys.argv[1])
info = json.loads((root / "meta/info.json").read_text())
assert info["fps"] == 30 and info["total_episodes"] == 2, info["total_episodes"]
for key in ("observation.state", "action"):
    assert info["features"][key]["shape"] == [16], key
indices = defaultdict(list)
for file in sorted((root / "data").rglob("*.parquet")):
    for row in pq.read_table(file, columns=["episode_index", "frame_index"]).to_pylist():
        indices[row["episode_index"]].append(row["frame_index"])
assert set(indices) == {0, 1}, dict(indices)
for episode, frames in indices.items():
    assert frames and sorted(frames) == list(range(len(frames))), episode
total = sum(map(len, indices.values()))
assert total == info["total_frames"], (total, info["total_frames"])
expected = {(ep, i) for ep, rows in indices.items() for i in rows}
seen = set()
with (root / "sync_log.jsonl").open() as stream:
    for line in stream:
        event = json.loads(line)
        assert event.get("event") != "episode_invalidated", event.get("reason")
        if event.get("event") == "frame":
            key = (event["episode_index"], event["frame_index"])
            assert key not in seen and event["anchor_camera"] == "hand_left", key
            seen.add(key)
assert seen == expected, (len(seen), len(expected))
videos = list((root / "videos").rglob("*.mp4"))
for camera in ("rgbd_head_color", "hand_left", "hand_right"):
    key = "observation.images." + camera
    assert key in info["features"], key
    decoded = 0
    for file in (p for p in videos if key in p.relative_to(root).parts):
        with av.open(str(file)) as container:
            decoded += sum(1 for _ in container.decode(video=0))
    assert decoded == total, (camera, decoded, total)
    print(camera, decoded)
print("PASS", {ep: len(rows) for ep, rows in indices.items()})
PY
```

Inspect the head/left/right PNGs in `$DS/first_frame` for correct views and color, and confirm `robot_type` in `$DS/meta/info.json` matches the chassis. For depth, EEF, force or tactile, repeat in a **new directory** using the intended feature combination. For invalid episodes keep the session logs and `sync_log.jsonl`; check missing/stale streams before changing a timing threshold.

[Next: record a task](COLLECTOR_USAGE.md) · [Inspect or export a dataset](INSTRUCTION.md)
