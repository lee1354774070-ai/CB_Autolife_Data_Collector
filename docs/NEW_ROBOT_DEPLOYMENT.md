# Deploy the Collector from one terminal

[简体中文](NEW_ROBOT_DEPLOYMENT_zh.md) · [Operating the installed Collector](COLLECTOR_USAGE.md) · [Parameter reference](PARAMETER_REFERENCE.md)

Use **one terminal on the workstation**. No separate robot login, pre-existing public key or NAS is required. Only the workstation needs access to this repository. Traditional robots use host ROS 2 Jazzy, Git, Conda and the factory SDK. [Fresh factory-container robots](#factory-host) can bootstrap the missing host components. The wizard does not reimage robots or start robot services.

<a id="wizard"></a>
## 1. Prepare the workstation

Use Bash on Linux, macOS or WSL Ubuntu. On Ubuntu/WSL, install missing tools:

```bash
sudo apt-get update && sudo apt-get install -y bash python3 git openssh-client
```

On a new Windows installation, first run `wsl --install -d Ubuntu` in administrator PowerShell; complete setup, then run the above in Ubuntu. On macOS use `xcode-select --install` if Git is missing. Confirm Python 3.9+, Git and OpenSSH:

```bash
python3 -c 'import sys; assert sys.version_info >= (3, 9); print(sys.version)'
git --version
ssh -V
command -v ssh-keygen
```

**First time on this computer:** run the following once. The robot does **not** need GitHub credentials; the workstation sends a bundle.

```bash
git clone --branch main https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
```

**Already cloned?** Instead, open your existing standalone checkout in this terminal (e.g. `cd ~/Desktop/CB_Autolife_Data_Collector`) and run:

```bash
git remote -v
git status --short --branch
git pull --ff-only
```

If your workstation checkout has local changes or has diverged, preserve and review them; do not reset it. The wizard excludes uncommitted files. New installs use the workstation's committed HEAD; upgrades transfer the exact source ref and commit shown in the preview. Choose one route:

<a id="new-robot"></a>
## 2A. New robot: install

```bash
python3 scripts/deploy_collector.py --shell
```

**What to type, in order.** Most technical fields are not prompts on a provisioned robot.

<a id="factory-host"></a>
**Fresh factory-container image (367 layout):**

1. Run the command above on the workstation. Enter the current IP, verify the SSH fingerprint, and enter the SSH password only if prompted. The robot needs a normal SSH account, system Python 3.12, curl, local Docker read access, network/package sources and sudo for missing system packages. The factory arm and media containers must already be running with host network/IPC. The wizard never starts them.
2. If the host needs packages, the first preview names them and shows the Miniforge destination. Check the robot identity; Enter approves **only this host preparation step**. Type the robot account password at the native sudo prompt. Existing usable Conda is reused. No full OS upgrade, password change or driver installation is requested.
3. At the Collector preview choose the chassis model from its physical label if asked (`s3` for 367); Enter selects `~/collector_data`. The arm container supplies the ROS domain. For ALSHM, the media container supplies the matching CPython 3.12 SDK: verified original wheel if available, otherwise RECORD-verified installed files. Do not enter a container path as the host clone source. Confirm the displayed release, environment and storage.
4. Check three separate results: software/synthetic Parquet and MP4, live joint state/targets, and fresh decoded head/left/right RGB frames. A successful installation with an input marked `NOT VERIFIED` is **not** a live capture pass. No physical motion or episode is requested. After an interruption rerun the same command. Previously approved host packages remain; foreign or incomplete environments are not overwritten. Only a fresh site uses this bootstrap, never SSH-only access or branch upgrades.

| When you see… | What to type and why |
|---|---|
| `Enter your robot's IP address:` | Type just the robot's current IP, e.g. `192.168.48.177` (example only), then press Enter. The default SSH login is `ubuntu`, port `22`. For DNS or a different login or port, see the [workstation options](PARAMETER_REFERENCE.md). |
| OpenSSH authenticity / fingerprint (first contact) | Compare SHA256 with the trusted site record. If it matches, type `yes`. If unknown or changed, stop and verify with the administrator; do not bypass host-key checking. A new IP can trigger this again. |
| `…'s password:` | Enter the **robot account password here**, press Enter; nothing is echoed. If a key works this is skipped. A disconnect/255 is not necessarily a wrong password: read the SSH message and choose `retry` only after checking. |
| Chassis ID / model, **only if unknown** | Hostname `autolife-robot-367` supplies ID `367`, not its model. If asked, read the chassis label and type the number or `s2`/`s3`. The wizard writes `ROBOT_TYPE=autolife_s2` for S2 and `ROBOT_TYPE=autolife_s3` for S3. |
| Camera, ROS domain, recorder Python | Normally type **nothing**. Fresh sites default to camera `auto`; ALSHM/legacy markers are inspected, not a live sample. The saved/factory ROS domain wins; absent evidence the preview says **default 0**. The new recorder environment is named `collector`; codec backend is `auto`, independent of the name. Existing qualified environments are checked, not overwritten. |
| Conda / clone source / helper Python, **only if unresolved** | The wizard checks standard Conda locations and imports in candidate interpreters (including `robot_env_v3`). For ALSHM, a new environment needs a Python 3.12 Conda prefix with the actual vendor camera SDK; supply a known prefix/name or `q`, not a guessed path. For helper, enter a Python executable or `-` for keyboard/direct cameras only. A missing Conda prompt accepts the absolute **conda executable**, `shell` to inspect here, or `q` to stop. No vendor environment is written. |
| `Current recording directory` / `Recommended recording directory` | Read the configured path (or the previous launcher's default); `(not configured)` means neither was found. This is not proof that a saved mount is available. The recommendation is on the **robot**, normally `/home/ubuntu/collector_data`. |
| `Desired recording directory [/home/ubuntu/collector_data]:` (install **and** upgrade) | **Enter** accepts the recommended local directory, even if the old path is different. **`keep`** retains the displayed current path, e.g. to resume an existing dataset. Or type a robot absolute path such as `/mnt/data/recordings` on a mounted data disk. `list` shows writable mounts; enter a number only after verifying its purpose. `quit` cancels. Invalid selections return to this question; no shell or file editing is required. |
| Final plan | Verify host/ID, revision, model/domain, interpreter, camera source and actual storage. At `Is this the target robot? (yes/edit/exit) [yes]:`, **Enter or `yes` approves**. `edit` → `target` reconnects; `edit` → `settings` revises this plan. `exit` cancels the Collector installation, not any previously approved host preparation. Explicit `--robot-id`, `--user` and `--port` still apply after editing. |
| `Enter passphrase…` (missing or encrypted workstation key) | This is for the **local private key**, not the robot password. Follow workstation policy; new passphrases are entered twice. The wizard sends only the public half, avoids duplicates, then proves a fresh key-only login. No private key or robot password is uploaded/stored by the wizard. |
| `Package access` in the final plan | `SITE`: approve missing packages. A fresh public conda-forge environment [selects upstream or Tsinghua for Python](ENVIRONMENT_SETUP.md#conda-downloads); clones and custom channels are unchanged. Missing Torch wheels [use official or NJU](ENVIRONMENT_SETUP.md#torch-downloads). `OFFLINE`: no speed tests, downloads or online retry. No second prompt. |
| `COLLECTOR DEPLOYMENT SUCCESSFUL` | The installed commit was verified on the robot after the environment and synthetic LeRobot checks. A passive teleop check is reported separately; with `--shell` the wizard then opens the robot shell. Continue at [acceptance](#after-install). |
| `COLLECTOR DEPLOYMENT FAILED` | Read `Step:` and `Reason:` before retrying. A lost connection during installation leaves the remote outcome unconfirmed: inspect before retrying. `Cancelled` means you chose `exit` at confirmation. |

**Robot 367 example (local storage):** with login `ubuntu`, the preview should show `Data: /home/ubuntu/collector_data`, not `/home/ubuntu/autolife_config_v3`. On 367 the latter was shown as `/dev/nvme0n1p4`, `ext4`: writable does not mean it is for datasets. You need not create a `nas` directory. If the final plan points at that configuration directory, **type `exit`**, then on the workstation run:

```bash
git pull --ff-only
python3 scripts/deploy_collector.py --shell
```

After final approval, missing directories are created under the verified writable parent **before** checking/installing the environment; existing files are left in place. A later installation failure can leave the approved empty directories for the next attempt; it does not activate an unverified release. Inspect disk use periodically, since local recordings may share space with the OS.

<a id="clone-recovery"></a>
**Recovery after a failed first install (including 367).** Run the two commands above from the same workstation terminal. For a failed legacy clone the wizard reuses the original name if only its receipt remains. If a partial directory is still there, it preserves it in place and shows a free name such as `collector_retry` in the plan. Use the interpreter shown in the final receipt. New installs record when Conda actually completed: a later pip failure can resume without recloning. A Python executable on its own is not proof. If the channel is unreachable, restore access or ask the administrator to supply the exact cached packages, then rerun. No second terminal and no manual deletion are required. At an offline site, supply the matching Conda packages and Python wheels locally; an incomplete cache is reported once.

**367 stopped at `collector_retry/bin/python -m pip check`.** After updating the workstation checkout, rerun the same wizard and enter the robot's current address. With the matching install receipt the preview shows `Environment: resume .../envs/collector_retry/bin/python`. It fixes the inherited TorchAudio build and Streamlit's PyArrow exclusion **inside that clone only**; do not run pip in `robot_env_v3`. If the preview unexpectedly says `create` instead of `resume`, type `exit` and inspect the receipt.

<a id="existing-robot"></a>
## 2B. Existing robot: upgrade

First let the operator finish the recording, background save and controller session normally. From the **workstation checkout**:

```bash
python3 scripts/deploy_collector.py --mode upgrade --shell
```

1. Enter the robot IP. Without `--mode`, the existing-robot menu offers `connect/keep/main/other/exit`. Enter is SSH only; choosing a branch also selects upgrade, with no second branch question.
2. With explicit `--mode upgrade`, the prompt is `(keep/main/other/exit) [keep]`. Choose which **robot branch** to update:

| Input | Result |
|---|---|
| Enter or `keep` | Stay on the current branch and fast-forward it. If already detached, stay detached and use the workstation's committed HEAD as the source. |
| `main` | Switch to `main` and update it. After verification the **previous robot-local branch name is deleted**. |
| `other` | Choose a number or name from the displayed branch list. Entries show the robot and workstation locations. Workstation sources missing the Collector deployment files are listed separately as unavailable. A new destination can be created. Switching away from `main` removes its robot-local name too. |
| `exit` | Cancel without applying a release. |

3. The source is the same-named **workstation local branch**, or its cached `origin` branch if there is no local one. To refresh remote branches first, run `git fetch origin` **on the workstation**; this does not advance existing local branches. If a field-only branch has no matching source, the wizard asks for an explicit source name. Enter goes back; no substitution or force update happens. The robot does not need GitHub access.
4. Check `Workstation source`, `Robot branch`, and the **selected recording directory and its underlying filesystem** before answering `yes`. The plan shows `old -> new` if the recording location changes. For example, on 343 choose `main` to see `collector/s3-camera-640 -> main`; use `keep` in the branch menu to update the field branch instead. Only the destination must fast-forward. A divergent destination, a destination checked out in another worktree, local robot changes, an active recording, or a target changed after confirmation blocks activation.

On a switch, the preview names the local branch to be removed. After the new branch and commit are verified, only that old robot-local name is removed; other robot branches, workstation branches and GitHub branches are untouched. The old commit remains accessible via the printed `refs/collector/rollback/<old-sha>`, not as a branch. If the previous branch has moved or is now in use, cleanup stops without deleting it; inspect the reported checkout before retrying.

**Example: 352 previously used `/home/ubuntu/nas`.** If the robot no longer uses a NAS, press Enter at the directory prompt. Check that the plan shows `/home/ubuntu/nas -> /home/ubuntu/collector_data` and enough free space, then confirm. Only after approval can a missing directory be created; the site default is updated on activation. Nothing moves or deletes old recordings. To resume an old dataset on the NAS, restore the real mount and choose `keep` instead. A NAS-looking path backed by the system/home disk or a factory configuration path is rejected, not silently replaced. In an SSH shell, reload the saved defaults before recording: `source "$HOME/.config/autolife_collector/site.env"`.

<a id="gpu-repair"></a>
### Automatic GPU repair (SHM / ALSHM)

1. Normally there is nothing to fill in: the wizard detects the GPU/driver and tests a known JPEG in the recorder's actual Python. A working CUDA build is kept even if newer than the installer's pins. An explicit site CPU decoder is respected. To require nvJPEG, including on an old CPU-configured site, run:

   ```bash
   python3 scripts/deploy_collector.py --mode upgrade --backend nvjpeg --shell
   ```

2. Review the GPU, driver, original interpreter, new prefix, download policy and free disk space. A repair clones a verified Python 3.12 environment into `collector_nvjpeg` (or a numbered free name). Without a suitable clone it can create a fresh environment **only when the camera transport does not require the vendor SDK**. The supported wheels are torch 2.7.1 and torchvision 0.22.1 for CUDA 12.6; allow at least 16 GiB on the Conda disk. This approval covers missing package downloads on online sites; offline sites never download.
3. The wizard checks the new environment, real CUDA JPEG output, ROS imports, required SDK and a synthetic LeRobot write/read **before** activating it. GPU repair only changes `LEROBOT_PY` and `JPEG_DECODER`; the independent storage selection can update `OUTPUT_BASE_DIR`. Other site entries and existing environments are preserved. Explicit shell overrides still win: re-source `"$HOME/.config/autolife_collector/site.env"` in an already-open robot shell.
4. On failure read `Reason:`. A hidden GPU, insufficient driver, incomplete offline cache or failed validation is not a CPU success. No driver, CUDA Toolkit or hardware service is modified. Rerun the same command after resolving the cause. If the selected branch predates private GPU repair, choose `main` or another branch containing it. Only a matching installer-owned repair may resume. ROS image input is already decoded. A synthetic check does not verify live camera rate.

<a id="existing-access"></a>
## 2C. New workstation or new network: access only

Connect your workstation to a network that can reach the robot (Wi-Fi/VPN as appropriate). After step 1:

```bash
python3 scripts/deploy_collector.py --mode connect --shell
```

Enter the robot's **current** address, verify the fingerprint and identity, then press Enter or type `yes` at the target question. `edit` reopens address entry; `exit` cancels. This route can run during collection: it only verifies identity and SSH key access, not code, ROS, Conda, mounts or recording. The optional shell is yours; do not start another job. No need to pre-create or identify a public key. When an administrator requires pre-registration instead of password login, the following runs offline on the workstation; send only the public line/fingerprint, never the private key:

```bash
python3 scripts/deploy_collector.py --prepare-key
```

**Other options on the workstation:**

```bash
python3 scripts/deploy_collector.py --help
python3 scripts/deploy_collector.py --dry-run
python3 scripts/deploy_collector.py --advanced --shell
```

Use `--advanced` only for technical overrides (camera transport, model, ROS domain, environment name, backend or clone/helper). The directory question does not require it. `--identity` selects a different local private key. See the [complete option list](PARAMETER_REFERENCE.md). The wizard, installer and teleop report use English prompts.

<a id="after-install"></a>
## 3. Verify the deployment, then the live robot

The wizard validates code and environment **before activating the revision**. It does not start cameras or send commands. After activation it automatically observes the teleop topics for 5 seconds. The camera and recording checks below are separate and should be done on an idle robot. With `--shell` continue in the same terminal; otherwise run the access-only command above with `--shell`. Start by confirming which host and revision the shell belongs to:

```bash
hostname
git -C "$HOME/CB_Autolife_Data_Collector" branch --show-current
git -C "$HOME/CB_Autolife_Data_Collector" rev-parse HEAD
```

**Repeat just the teleop input check (workstation terminal; no reinstall):**

```bash
python3 scripts/deploy_collector.py --check-teleop --teleop-seconds 10
```

Enter the robot address and verify its ID. `state` covers the baseline arms and grippers; `targets` comes from the same status packet. Reported ranges exclude grippers because their action fields are measurements. `factory_buttons` is the factory input; `v4_buttons` is the optional unscoped V4 stream. `OBSERVED` means recent, repeated, parseable packets, not ownership or physical movement. Silence, malformed messages, single samples and stale streams are reported separately. `NOT VERIFIED` is not an installation failure. Repeat during normal operator use to compare target changes. No control messages, recording, or automatic switch to VR/DAgger.

<a id="live-input"></a>

### Robot: load site settings and check real inputs

In a fresh Bash shell load ROS, then site settings, so a hostname fallback cannot overwrite the chosen ID. Source a site-specific ROS overlay between these steps if it is outside the default location. DDS normally uses loopback on the robot. Only use a custom DDS configuration if required by the site; the probe and recorder must see the same domain/interface. SSH over a new network does not require exposing ROS to the internet.

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
: "${ROBOT_ID:?set ROBOT_ID}" "${ROS_DOMAIN_ID:?set ROS_DOMAIN_ID}" "${ROBOT_TYPE:?set ROBOT_TYPE}"
: "${LEROBOT_PY:?set LEROBOT_PY}" "${OUTPUT_BASE_DIR:?set OUTPUT_BASE_DIR}"
test -x "$LEROBOT_PY"
test -d "$OUTPUT_BASE_DIR" && test -w "$OUTPUT_BASE_DIR"
findmnt -T "$OUTPUT_BASE_DIR" -o TARGET,SOURCE,FSTYPE
df -h "$OUTPUT_BASE_DIR" /dev/shm
export CYCLONEDDS_URI="${COLLECT_CYCLONEDDS_URI:-$CYCLONEDDS_URI}"
topic="/topic_arm_whole_body_and_gripper_current_joints_status_${ROS_DOMAIN_ID}_${ROBOT_ID}"
ros2 topic info "$topic"
timeout 10s ros2 topic echo "$topic" --once
```

**Pass:** the mount source matches the site record, is writable and has headroom; ROS not only lists a topic but returns a real packet with both arms, grippers and expected targets before timeout. Use vendor-provided service names for read-only status checks; do not automatically restart services. Check which camera interface is installed:

```bash
if [ -e /dev/shm/alshm_camera_rgbd_head_rgbd ]; then
  printf '%s\n' 'SDK 3.x ALSHM detected'
  "$LEROBOT_PY" -c 'from autolife_robot_sdk.shm.catalog import open_camera_channel, robot_camera_channels'
else
  ls /dev/shm/camera_metadata_struct_{rgbd_head_color,hand_left_jpeg,hand_right_jpeg}
fi
```

For the three factory modes you can leave `IMAGE_SOURCE` unset: the launcher selects `alshm` when it detects the SDK 3.x head stream and otherwise selects `shm`. Check even on nominally identical models. Do not copy a legacy `IMAGE_SOURCE=shm` setting to an ALSHM robot. File existence is not frame delivery; decode, timestamps, and persistence are tested next. Force/tactile additionally need importable HangKai/Agile readers and fresh measurements on both sides. Leave uninstalled sensors disabled.

<a id="stationary"></a>

## 4. Accept: stationary capture, save, resume and full video decode

Use an idle, stationary robot in an approved test window; no parallel collection or control job. A site with `~/.config/autolife_collector/camera_session.json` may switch/restore factory vision settings on start/exit; coordinate this first. This test uses keyboard recording only, with no model or controller. Keep it in a new non-training directory on the verified volume.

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

Check the printed robot/domain, output path and all three cameras: `rgbd_head_color, hand_left, hand_right`. **Enter to start, stay still for 5–10 seconds, S to save; wait for durable success, then Q and wait for the shell to return.** Run `run_check` again in the same shell and repeat. The second episode must append. An invalid trial, missing camera or timeout is a failed check: keep logs and debug, do not lower `MIN_CAMERAS` or relax synchronization to pass.

**After the first Q returns, paste this in the same robot shell to start the second recording and repeat Enter, S, Q:**

```bash
run_check
```

**Robot shell, after the second Q has returned:** this check is for the fresh two-episode, 16D, three-RGB acceptance dataset only. It reads the actual Parquet rows and decodes every RGB video, not just file sizes or container frame-count headers. Each camera must match the total saved rows.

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

Visually inspect the PNGs under `first_frame/{head_frame,left_frame,right_frame}` and the short videos for correct view, color and handedness. Check the sync report for invalidation. Record hostname, commit, interpreter, camera source, FPS, both row counts and sync results. A short stationary test does not qualify dynamic teleop, sustained full-load recording or DAgger motion. Before using optional depth/EEF/force/tactile, record into a new directory with the intended combination and inspect its fields, offsets and videos; repeat at production duration/load.

**Additional acceptance by intended mode** (use separate non-training directories):

| Mode | Exercise and pass condition |
|---|---|
| Factory VR | With no joint motion, check headset input, countdown, start, save and discard. The saved count increases once for save and not for discard. |
| Subtask | Run a stationary two-stage plan and mark twice with short B; inspect the sidecar for one overall task and ordered segments. Also test an early save with an unmarked tail. |
| DAgger | Separately run `python3 -m dagger.host --check`; simulated recording does not validate physical handoff. [Runbook](DAGGER_GATEWAY.md). |

## 5. Troubleshooting, network changes and updates

| Symptom | Next check |
|---|---|
| SSH works but no joint packets | Verify physical ID, domain, local DDS and live factory arm publication. Changing the workstation IP does not imply a new ROS domain. |
| Missing camera, slow initialization, invalid trial | Read `$CHECK_DIR/rgb_check/logs/N.record_lerobot_official.log` and `dataset/sync_log.jsonl`; distinguish absent frames, decode errors and excessive skew. Qualify optional accelerators separately. |
| Disk full, writer failure, unknown receipt | Stop starting trials. Preserve logs, staging and journal. Check the actual mount/free space; do not remove locks, retry save blindly or restart services. |
| Headset or publisher unreachable | Check headset HTTPS and publisher SSH/TLS endpoints separately. |
| Updating an existing robot | Wait for Q/finalization, record the old SHA, check for writers and local changes. Run the workstation wizard in `--mode upgrade`. Stop on divergence; do not hard-reset, hot-swap or mirror-delete a data volume. |

Next: [Operation and all four modes](COLLECTOR_USAGE.md) · [Parameter reference](PARAMETER_REFERENCE.md).
