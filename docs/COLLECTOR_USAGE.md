# Operator guide: from starting a session to handing off data

[中文](COLLECTOR_USAGE_zh.md) · [Install and accept a new robot](NEW_ROBOT_DEPLOYMENT.md) · [All parameters and defaults](PARAMETER_REFERENCE.md)

Use an already deployed robot whose storage, joints and RGB streams have passed acceptance. Choose **one** of the following ways to launch it.

<a id="workstation"></a>
## From the workstation: one terminal and local speech

In the repository on your Linux/macOS workstation (Python 3, OpenSSH; no ROS or LeRobot required):

```bash
python3 scripts/start_collection.py --test-speech  # optional: listen for the local test phrase, no SSH
python3 scripts/start_collection.py
```

1. Enter the robot's current IP. Default login is `ubuntu`, port `22`. Verify the host fingerprint on first contact. A password prompt, if needed, comes from SSH. Nothing is installed or upgraded.
2. Check hostname, robot ID, S2/S3 type, ROS domain and recording parent. Choose `keyboard`, `vr`, `subtask` or `dagger`. Supply a dataset directory name and the instruction to record. In subtask mode enter the stages in order, one per line, then an empty line.
3. Check the final path, features and FPS. Type **yes** to start; Enter cancels. Factory modes wait for Enter or the VR start gesture. DAgger records automatically when ready and requires a separately running resident gateway. Use the usual controls below; data stays on the robot.

To preset a mode or change sensor options, for example:

```bash
python3 scripts/start_collection.py --mode subtask --set WITH_DEPTH=1 --set WITH_EEF_STATE=1 --set WITH_EEF_ACTION=1
```

`--mute` disables only workstation speech; `--set VR_SPEECH=0` disables only factory robot TTS. Linux uses a local Mandarin voice via Speech Dispatcher or espeak-ng; macOS uses an installed Chinese system voice. A broken audio channel does not stop recording. Only this launch is followed, not an existing or later session. A queued save is **not** a durable save. If SSH disconnects, inspect the original logs before restarting. Use `--help` for all workstation options.

## Direct SSH: before a robot-side session

With `--shell`, you are already on the robot: continue in the same terminal. For a later session, run `python3 scripts/deploy_collector.py --mode connect --shell` from the workstation checkout. Load the site settings in each fresh shell, verify the host and mount, then choose one mode.

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
: "${ROBOT_ID:?set ROBOT_ID}" "${ROS_DOMAIN_ID:?set ROS_DOMAIN_ID}" "${OUTPUT_BASE_DIR:?set OUTPUT_BASE_DIR}"
hostname
git rev-parse --short HEAD
findmnt -T "$OUTPUT_BASE_DIR" -o TARGET,SOURCE,FSTYPE
df -h "$OUTPUT_BASE_DIR"
unset VR_CONTROL SUBTASKS_JSON ACTION_MODE
bash start_lerobot_official_collect.sh WITH_DEPTH --help
```

**Syntax:** put `NAME=value` **before** `bash` for this invocation only; `export` affects later launches in this shell. Booleans are `0/1`. The first positional argument is the **dataset directory name**; `TASK_TEXT` is the **overall instruction stored with the episode**. Use a short directory name, not a slash-containing path, sentence or shell command.

## Choose what to record first

| Setting | Default / usual choice | Decision |
|---|---|---|
| `ROBOT_TYPE` | Site setting, otherwise `autolife_s3` | The label must match the chassis and any existing dataset. Set `ROBOT_TYPE=autolife_s2` on an unconfigured S2. The recording fallback does not select a DAgger control profile. |
| `WITH_HEAD`, `WITH_UPPER_WAIST`, `WITH_WAIST` | All 0 in factory modes | Base order: left arm 7, right arm 7, left/right gripper 1 each = 16. Then head 3, upper waist 2 **or** complete leg/waist 4; the waist choices are mutually exclusive. Head + upper waist = 21; head + full waist = 23. |
| `WITH_DEPTH` | 0 | Default: head, left-hand and right-hand RGB. 1 adds head depth as a fourth stream; independent of head joint recording. |
| `WITH_EEF_STATE`, `WITH_EEF_ACTION` | Both 0; independent | Append 14 dual-arm pose values to the respective joint vector (metres, XYZW quaternions). Requires fresh measured/target reports respectively. |
| `WITH_FORCE`, `WITH_TACTILE` | Both 0 | Record dual six-axis force and tactile observations on equipped SDK 3.x hardware, separate from joint action. `TACTILE_EVENT_THRESHOLD_N` marks events; it is not grip-force control. |
| `ACTION_MODE` | Factory `status_target`; DAgger `joint` | Factory uses targets reported in the joint state packet and measured gripper positions. DAgger records the controlled joint/gripper command stream and provenance. A state fallback is not an expert label. |
| `COLLECT_FPS`, `SYNC_REFERENCE_CAMERA`, `MAX_SYNC_DELTA_SEC` | 30 FPS, normally `hand_left`, 0.03 s | Dataset rate, not a driver setting. Peer cameras must match; joints are interpolated at the anchor timestamp. Do not mask a stalled stream by widening tolerance. |
| `IMAGE_SOURCE`, `JPEG_DECODER`, `VIDEO_ACCELERATOR` | Site camera interface, otherwise auto-detect; `auto`; `cpu` | Legacy SHM uses `shm`; SDK 3.x uses `alshm`. A configured interface is kept even during camera warmup. JPEG decoding and MP4 encoding are independent. |
| `ALLOW_JPEG_FRAME_FILL` | 0 (strict) | Set to 1 for corrupt JPEGs, skew or dropped images on any camera. Only borrow a genuine past image from that camera, without moving state/action time or crossing DAgger takeover. Select head RGB/depth together. Normal matching stays at 30 ms by default. |
| `OUTPUT_BASE_DIR`, `BACKGROUND_SAVE` | Local `$HOME/collector_data` unless explicitly configured; background save defaults to 1 | Check the actual path and free space. For old data explicitly reuse the original parent. `save_queued` is not a durable commit; wait for final save/exit. |
| `VR_SPEECH`, `VR_START_DELAY_SEC` | 1, 3 s | Factory robot TTS and start countdown; independent of speech on the workstation (CLI or management page). |

The robot launcher reads `ROBOT_TYPE` and `IMAGE_SOURCE` from `~/.config/autolife_collector/site.env` unless the shell or launch command already sets them. After an earlier override, run `unset ROBOT_TYPE IMAGE_SOURCE` to use the site values again. Check `dataset type` and `image source` in the startup output.

Choose sampling rate, joint/camera layout, action source, additional sensors and annotation schema before starting. Use a new directory for different fields, dimensions, FPS or action semantics. Commission with strict sync first.

For camera repair, prefix the usual command with `ALLOW_JPEG_FRAME_FILL=1`. There is no episode-wide quota. Each camera may hold for at most three consecutive rows; the span from the earliest to latest of all source images **and the target time** must fit both three frame periods and 100 ms. A missing reference slot stays on the recording clock. Repairs need comparable source timestamps, not just arrival times.

On an unrepairable camera gap, S saves the valid prefix and D discards it; DAgger holds and saves the prefix without a task outcome or automatic handback. An empty prefix cannot be saved. Inspect counts, longest runs, original timestamps and the stop reason in `dataset/annotations/jpeg_repairs/episode_*.json`. A null `source_frame_index` means a genuine FIFO exposure was not previously written as a row; use `source_stamp_ns` to identify it.

## Four modes: choose the entry point and controls

**Keyboard (`keyboard`).** The terminal controls the recorder; factory teleoperation supplies motion when collecting demonstrations. This example uses three RGB streams, arms and grippers. Wait for the camera list and interactive prompt. Enter starts, S saves, D discards, F seals and stays ready, Q finalizes and exits.

```bash
COLLECTOR_MODE=keyboard ACTION_MODE=status_target TASK_TEXT='Pick up the water bottle.' \
bash start_lerobot_official_collect.sh hotel_water
```

**Solo VR (`vr`).** Use the **factory headset app** and the robot's site-specific factory endpoint (often port 3000), not 8447. Verify both controllers are connected. Hold both Grips: tap right A to start, right B to save. On legacy JSON, Y discards; use the original factory reset control. For V3, see below. Q still exits from the terminal. This example also records head, upper waist and depth.

```bash
COLLECTOR_MODE=vr WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 WITH_DEPTH=1 \
TASK_TEXT='Place the towel in the basket.' \
bash start_lerobot_official_collect.sh hotel_towel_rgbd
```

<a id="factory-v3"></a>
**Factory V3 headset (CS3 v2), ordinary and subtask recording.** Leave `VR_INPUT_TOPIC` unset. Only right A and B reach the robot; there is no pairing. Start with both face buttons released.

| When | Gesture | Result on release of the face button |
|---|---|---|
| Recording, invalid or truncated episode | Keep both Grips held; hold right A for 2 s | Discard only the open episode; no second confirmation. Previously saved episodes are untouched. |
| After a confirmed save/discard, not while saving | Release both Grips first, center both sticks, then hold right B for 2 s in HOME or SYNC | Request the configured factory posture reset once, without starting a new episode. |
| Recording a subtask | Keep both Grips held; tap B or hold it for 1 s | Mark a stage or save early, respectively. This is not the reset gesture. |

Change the first two hold times together with `VR_V3_HOLD_SEC` (default 2, range 1–10 s). Keep the grip posture unchanged until the face button is released. A tracking gap, a mode or grip change, or both face buttons together cancel the gesture. Idle ASYNC suppresses buttons: its zeros do not count as a release. Long A may also show the headset's wrist preview. Keep sticks centered: factory B with left stick deflection can operate the lift.

**Optional pose reset:** Set `VR_V3_RESET_REFERENCE="$HOME/.config/autolife_collector/v3_reset_pose_0_367.json"` before the launcher, using the correct site file. Obtain it from the commissioning technician: a JSON object with `robot_suffix` (e.g. `"0_367"`), `robot_model_sha256` (the 64-digit lowercase hex hash), `joint_coordinate_space: "sdk_api"`, and `joints_pos`: measured arrays in degrees for `neck` (3), `leg_waist` (4), `left_arm` and `right_arm` (7 each) at the **independently verified factory ASYNC home posture**. Use the factory `/robot_state_topic_<domain>_<id>` field order; do not capture an arbitrary current pose or use a different robot's reference. Without the reviewed file, all recording gestures work but no reset request is published. If readback is lost after a request, inspect the robot before restarting; never assume it reached home.

To inspect input without recording or sending motor commands, run this **on the robot** (replace 367 and 0 with its ID and ROS domain):

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/check_teleop.py --robot-id 367 --domain 0 --seconds 30 --show-buttons
```

On V3, look for right `0x0008` (A) and `0x0010` (B) in the press mask, not touches. The observer simulates an ordinary recording session in memory and never sends its gestures.

**Subtask (`subtask`).** Same factory headset app. One episode still has one overall task. Supply ordered stages as a JSON array; GL+GR+A starts. At the end of each stage hold both grips and tap/release B; the final mark saves the episode. After acknowledgement, release B continuously for 2 s by default before marking again. Hold B for at least 1 s then release to save early; review the unlabeled tail offline. Terminal N marks, S saves early and D discards. Boundaries use accepted recorder frames, not hardware button timestamps.

```bash
COLLECTOR_MODE=subtask TASK_TEXT='Place the towel in the basket.' \
SUBTASKS_JSON='["Pick up the towel with the right hand","Pass it to the left hand","Place it in the basket"]' \
bash start_lerobot_official_collect.sh hotel_towel_stages
```

**DAgger (`dagger`).** In a separate robot shell follow the [gateway preflight and dry-run instructions](DAGGER_GATEWAY.md). Keep the V4 gateway running; the headset uses its HTTPS port (default 8447), not the factory app. Once the sensors are ready, the following command records **one episode** without waiting for a start button:

```bash
COLLECTOR_MODE=dagger ACTION_MODE=joint TASK_TEXT='Pick up the water bottle.' \
  bash start_lerobot_official_collect.sh hotel_water_dagger
```

Either Grip immediately takes over; release both to hold. B on release saves a success; tap Y to discard; hold Y for at least one second and release to save a task failure. At the terminal enter a letter and press Enter: `B` success, `K` failure, `S` or `Q` save without an outcome, `D` discard. These end the recording session, not the resident gateway.

## Save, resume and collect multiple tasks

- **Save is not reset.** `save_queued` means staged, not durably saved. F requires saving or discarding the current trial, drains the queue and seals while staying ready. Q finalizes; in factory modes it may save a valid pending episode, so do not use Q to discard. In DAgger, a saved task failure is valid data; use `D` to discard rather than `Q`. Do not shut down or remove files until the terminal returns.
- **Resume:** use the same `OUTPUT_BASE_DIR`, positional directory, schema and FPS after the prior process has fully exited. Change `TASK_TEXT` to append a different overall task in the same dataset; `task_index` identifies it. Per-episode video/Parquet segments are normal and indexed by metadata. Do not concatenate them or let two operators write simultaneously.
- **Find output:** `dataset/meta/` contains metadata, `data/` frame tables, `videos/` per-camera videos. Three first-frame PNGs live under `dataset/first_frame/{head_frame,left_frame,right_frame}/`, e.g. `head_episode_00000.png`. See `dataset/annotations/subtasks/`, `dagger/` or `jpeg_repairs/` as applicable. Sync diagnostics: `dataset/sync_log.jsonl`. Session logs: sibling `logs/N.*.log`, outside dataset.
- **When something fails:** stop teleop and discard the current invalid trial. A save timeout is an unknown outcome: inspect the original logs, do not resubmit. When the queue is full, wait for the writer. Preserve staging, locks, journal and known-good data. For skew inspect source and anchor timestamps; for storage errors check the mount. Do not lower the camera count just to start.

Run these examples **sequentially**, finishing each session first. The output root and directory are unchanged; the instruction changes:

```bash
COLLECTOR_MODE=keyboard TASK_TEXT='Pick up the water bottle.' \
bash start_lerobot_official_collect.sh hotel_water
# After saving, Q and complete exit:
COLLECTOR_MODE=keyboard TASK_TEXT='Put the water bottle in the box.' \
bash start_lerobot_official_collect.sh hotel_water
```

With the writer stopped, inspect the complete dataset. Before resuming, check that its recorded `robot_type` matches the chassis you will collect on.

```bash
DS="$OUTPUT_BASE_DIR/hotel_water/dataset"
python3 -c 'import json, sys; print(json.load(sys.stdin)["robot_type"])' < "$DS/meta/info.json"
"$LEROBOT_PY" collector_control.py summary --dataset-root "$DS"
"$LEROBOT_PY" collector_control.py sync-report --sync-log "$DS/sync_log.jsonl"
"$LEROBOT_PY" -m tools.data.extract_first_frames --help
"$LEROBOT_PY" -m tools.data.convert_dataset --help
```

[Dataset inspection, first-frame extraction and joint/EEF export commands](INSTRUCTION.md) · [Stationary acceptance after deployment](NEW_ROBOT_DEPLOYMENT.md#stationary)

[Workstation speech](PC_SPEECH.md) · [Four-stream camera sessions](CAMERA_SESSION.md) · [JPEG decoding](GPU_JPEG.md) · [RGB video encoding](GPU_ENCODING.md) · [Headset quick reference](VR_FEEDBACK.md)
