# AutoLife Data Collector

[简体中文](README_zh.md) · [Deployment](docs/NEW_ROBOT_DEPLOYMENT.md) · [Recording](docs/COLLECTOR_USAGE.md) · [Parameter reference](docs/PARAMETER_REFERENCE.md)

Record S2 or S3 demonstrations as LeRobot v3 datasets. Choose what to record, pick a control mode, then save or append episodes on the robot.

<a id="setup"></a>
## 1. Deploy from your computer

In a terminal on a computer that can reach the robot, run:

```bash
git clone https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
python3 scripts/deploy_collector.py --shell
```

Already have a checkout? Run `git pull --ff-only` in it before launching the wizard. Enter only the robot IP (default login `ubuntu`, port `22`). On first contact, verify the SSH fingerprint before accepting it.

| Wizard prompt | What to enter |
|---|---|
| `connect/keep/main/other/exit` | Existing robot: Enter or `connect` opens access only; `keep` upgrades the current branch, `main` switches to main, `other` lists branches, `exit` cancels. |
| `(keep/main/other/exit) [keep]` | With `--mode upgrade`, Enter upgrades the current branch. |
| `(backup/cancel) [cancel]` | Only for an overlapping unstaged edit: `backup` saves the local file on the robot and installs the release copy. Unrelated edits and backups stay in place. |
| `Desired recording directory [/home/ubuntu/collector_data]:` | Enter accepts the recommendation. Type `keep` for the current path, or an absolute robot directory. Changing it does not move old data. |
| `S3 wrist USB` | Install and upgrade detect both [S3 layouts](docs/NEW_ROBOT_DEPLOYMENT.md#wrist-ports). Matching ports need no input. If prompted, answer `yes` only after checking left/right wiring and serials with the robot idle. Enter skips the rule. |
| `(yes/edit/exit) [yes]` | Check the hostname, robot ID and storage. Enter confirms; `edit` revises the plan. |

`COLLECTOR DEPLOYMENT SUCCESSFUL` confirms software installation and synthetic data readback. For `COLLECTOR DEPLOYMENT FAILED`, read `Step` and `Reason` before retrying. [New robot, factory SDK in Docker, upgrades, SSH access and stationary recording checks](docs/NEW_ROBOT_DEPLOYMENT.md).

<a id="parameters"></a>
<a id="action-modes"></a>
## 2. Choose what to record

| Parameter | When to use it |
|---|---|
| `ROBOT_TYPE`, `IMAGE_SOURCE` | Explicit settings override the deployed site. Without either setting, the recording label is `autolife_s3` and the camera transport is detected. On an unconfigured S2, set `ROBOT_TYPE=autolife_s2`. |
| `WITH_DEPTH` | `0`: head and both hand RGB cameras. `1`: also record head depth. |
| `WITH_HEAD`, `WITH_UPPER_WAIST`, `WITH_WAIST` | The base vector has 14 arm joints and 2 grippers. Add head (3), upper waist (2) or full leg/waist (4). The two waist options are mutually exclusive. |
| `WITH_EEF_STATE`, `WITH_EEF_ACTION` | Set either to `1` to append measured or target poses for both hands. Set both for later joint/EEF exports. |
| `WITH_FORCE`, `WITH_TACTILE` | Enable force/torque or tactile observations on equipped robots. [Check S3 wrist ports after rewiring](docs/NEW_ROBOT_DEPLOYMENT.md#wrist-ports). `TACTILE_EVENT_THRESHOLD_N` labels contact; it does not limit gripper force. |
| `ACTION_MODE` | Factory modes: `status_target`. DAgger: `joint`. |
| `COLLECT_FPS`, `SYNC_REFERENCE_CAMERA`, `MAX_SYNC_DELTA_SEC` | Normally `30` FPS, `hand_left` and `0.03` s. Check the stream before increasing tolerance. |
| `ALLOW_JPEG_FRAME_FILL` | Default `0` (strict). Set `1` to fill isolated camera gaps from past genuine images, including the reference. At most 3 consecutive rows per camera and 100 ms; see [recording](docs/COLLECTOR_USAGE.md). |
| `TASK_TEXT`, `OUTPUT_BASE_DIR` | Overall task instruction and recording parent on the robot. Use the same dataset name, schema, chassis and FPS to append. |

On the **workstation**, start interactively or preset the required sensors. Review the preview and type `yes` to start; Enter cancels **this recording prompt**.

```bash
python3 scripts/start_collection.py --mode vr --set WITH_EEF_STATE=1 --set WITH_EEF_ACTION=1
```

<a id="modes"></a>
## 3. Choose the control mode

| Mode | Teleoperation | Recording controls |
|---|---|---|
| <a id="keyboard"></a>`keyboard` | Factory teleoperation; terminal keys | Enter starts, S saves, D discards, F seals and stays ready, Q finalizes and exits. |
| <a id="vr"></a>`vr` | Factory headset app | Hold both Grips: tap A to start, B to save. Discard: hold A on V3; tap Y on legacy JSON. |
| <a id="subtask"></a>`subtask` | Same factory app | Set `SUBTASKS_JSON`. With both Grips held, tap B to mark a stage; the final mark saves. Hold B and release to save early. |
| <a id="dagger"></a>`dagger` | [Resident V4 gateway](docs/DAGGER_GATEWAY.md), HTTPS `8447` | Starts recording when ready. Either Grip takes over; release both to hold. B saves success, short Y discards, long Y saves failure. |

On factory V3, hold both Grips and hold A for 2 s to discard the current episode. After a confirmed save/discard, release both Grips, center the sticks and hold B for 2 s to request a configured posture reset. Release the face button once; no second confirmation or pairing. See [headset controls and reset setup](docs/COLLECTOR_USAGE.md#factory-v3).

**Direct SSH also works.** In the **robot shell** run:

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
bash start_lerobot_official_collect.sh WITH_DEPTH --help
COLLECTOR_MODE=keyboard TASK_TEXT='Pick up the water bottle.' \
  bash start_lerobot_official_collect.sh hotel_water
```

<a id="data"></a>
<a id="recovery"></a>
<a id="first-frame-extraction"></a>
<a id="conversion"></a>
<a id="references"></a>
## 4. Save and inspect

Wait for save completion before exiting; `save_queued` is not a completed save. In this example data is in `$OUTPUT_BASE_DIR/hotel_water/dataset` and session logs are in the adjacent `logs/` directory.

[Four recording recipes and resuming](docs/COLLECTOR_USAGE.md) · [Inspect, extract first frames and export joint/EEF data](docs/INSTRUCTION.md) · [Python environment and download options](docs/ENVIRONMENT_SETUP.md)
