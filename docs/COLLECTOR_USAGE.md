# Operator guide: from starting a session to handing off data

[中文](COLLECTOR_USAGE_zh.md) · [Install and accept a new robot](NEW_ROBOT_DEPLOYMENT.md) · [All parameters and defaults](PARAMETER_REFERENCE.md)

Run these commands in **Bash on the target robot** after its revision, storage, joints and three RGB streams have passed acceptance. A new terminal does not inherit a previous shell's exports. Do not accidentally start a second recorder on your workstation.

## 1. Before every session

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

## 2. Choose what to record first

| Setting | Default / usual choice | Decision |
|---|---|---|
| `WITH_HEAD`, `WITH_UPPER_WAIST`, `WITH_WAIST` | All 0 in factory modes | Base order: left arm 7, right arm 7, left/right gripper 1 each = 16. Then head 3, upper waist 2 **or** complete leg/waist 4; the waist choices are mutually exclusive. Head + upper waist = 21; head + full waist = 23. |
| `WITH_DEPTH` | 0 | Default: head, left-hand and right-hand RGB. 1 adds head depth as a fourth stream; independent of head joint recording. |
| `WITH_EEF_STATE`, `WITH_EEF_ACTION` | Both 0; independent | Append 14 dual-arm pose values to the respective joint vector (metres, XYZW quaternions). Requires fresh measured/target reports respectively. |
| `WITH_FORCE`, `WITH_TACTILE` | Both 0 | Record dual six-axis force and tactile observations on equipped SDK 3.x hardware, separate from joint action. `TACTILE_EVENT_THRESHOLD_N` marks events; it is not grip-force control. |
| `ACTION_MODE` | Factory `status_target`; DAgger `joint` | Factory uses targets reported in the joint state packet and measured gripper positions. DAgger records the controlled joint/gripper command stream and provenance. A state fallback is not an expert label. |
| `COLLECT_FPS`, `SYNC_REFERENCE_CAMERA`, `MAX_SYNC_DELTA_SEC` | 30 FPS, normally `hand_left`, 0.03 s | Dataset rate, not a driver setting. Peer cameras must match; joints are interpolated at the anchor timestamp. Do not mask a stalled stream by widening tolerance. |
| `IMAGE_SOURCE`, `JPEG_DECODER`, `VIDEO_ACCELERATOR` | Factory camera auto-detection; `auto`; `cpu` | Legacy SHM uses `shm`; SDK 3.x uses `alshm`. Capture-time JPEG decode and save-time MP4 encoding are independent. Verify the selected backends. |
| `ALLOW_JPEG_FRAME_FILL` | 0 (strict) | 1 permits at most one isolated bad non-reference RGB JPEG to use a genuine preceding image from the same camera within 40 ms. Index and signed delta are audited. Not a generic dropped-frame repair; normal 30 ms matching guards remain. |
| `OUTPUT_BASE_DIR`, `BACKGROUND_SAVE` | Local `$HOME/collector_data` unless explicitly configured; background save defaults to 1 | Check the actual path and free space. For old data explicitly reuse the original parent. `save_queued` is not a durable commit; wait for final save/exit. |
| `VR_SPEECH`, `VR_START_DELAY_SEC` | 1, 3 s | Factory button helper uses robot TTS; the start countdown can be cancelled. Workstation speech is a management-page feature, not a headset display. |

Choose sampling rate, joint/camera layout, action source, additional sensors and annotation schema before starting. Use a new directory for different fields, dimensions, FPS or action semantics. Commission with strict sync first.

## 3. Four modes: choose the entry point and controls

**Keyboard (`keyboard`).** The terminal controls the recorder; factory teleoperation supplies motion when collecting demonstrations. This example uses three RGB streams, arms and grippers. Wait for the camera list and interactive prompt. Enter starts, S saves, D discards, F seals and stays ready, Q finalizes and exits.

```bash
COLLECTOR_MODE=keyboard ACTION_MODE=status_target TASK_TEXT='Pick up the water bottle.' \
bash start_lerobot_official_collect.sh hotel_water
```

**Solo VR (`vr`).** Use the **factory headset app** and the robot's site-specific factory endpoint (often port 3000), not 8447. Verify both controllers are connected. Hold GL+GR: A starts the countdown, B saves, Y discards. Factory X reset is not integrated; save/discard first and use the factory reset interface if necessary. Q still exits from the terminal. This example also records head, upper waist and depth.

```bash
COLLECTOR_MODE=vr WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 WITH_DEPTH=1 \
TASK_TEXT='Place the towel in the basket.' \
bash start_lerobot_official_collect.sh hotel_towel_rgbd
```

**Subtask (`subtask`).** Same factory headset app. One episode still has one overall task. Supply ordered stages as a JSON array; GL+GR+A starts. At the end of each stage hold both grips and tap/release B; the final mark saves the episode. After acknowledgement, release B continuously for 2 s by default before marking again. Hold B for at least 1 s then release to save early; review the unlabeled tail offline. Terminal N marks, S saves early and D discards. Boundaries use accepted recorder frames, not hardware button timestamps.

```bash
COLLECTOR_MODE=subtask TASK_TEXT='Place the towel in the basket.' \
SUBTASKS_JSON='["Pick up the towel with the right hand","Pass it to the left hand","Place it in the basket"]' \
bash start_lerobot_official_collect.sh hotel_towel_stages
```

**DAgger corrections (`dagger`).** Not the factory app: use the reviewed V4 incremental controller and a matching Thor baseline/frame service. The headset browser uses the robot's HTTPS port (8447 by default). Verify the robot profile, URDF, control authority, token, checkpoint and task pose. Without them use the factory modes only. Control uses 21 joints/grippers and three RGB views; additional recorded observations do not change model control dimensions.

Fill in reviewed site values on the robot. The reset plan must belong to this robot; free-text tasks require an explicit gripper phase and pose. Set `IMAGE_SOURCE=alshm` for the verified SDK path or `shm` for legacy. The final command below is a **read-only preflight**.

```bash
read -rp 'Reviewed profile (s2_v2_2/s3_v3_1): ' DAGGER_ROBOT_PROFILE
read -rp 'Thor service URL: ' DAGGER_SERVER_URL
read -rp 'Private token file on robot: ' DAGGER_TOKEN_FILE
read -rp 'Robot-specific reset plan path: ' DAGGER_RESET_PLAN
read -rp 'Reviewed pose name: ' DAGGER_RESET_POSE
read -rp 'Trained task instruction: ' TASK_TEXT
read -rp 'Task gripper phase (pick/place/continuous): ' DAGGER_GRIPPER_PHASE
read -rp 'Verified camera source (alshm/shm): ' IMAGE_SOURCE
export DAGGER_ROBOT_PROFILE DAGGER_SERVER_URL DAGGER_TOKEN_FILE DAGGER_RESET_PLAN
export DAGGER_RESET_POSE TASK_TEXT DAGGER_GRIPPER_PHASE IMAGE_SOURCE
export COLLECTOR_MODE=dagger DAGGER_BACKEND=owned ACTION_MODE=joint
export WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 WITH_DEPTH=0 DAGGER_PUBLISH=0
bash start_lerobot_official_collect.sh corrections --check
```

After preflight, `bash start_lerobot_official_collect.sh corrections` in the same shell starts a non-publishing session. Unlike read-only `--check`, startup checks ownership and may gracefully relinquish confirmed-idle competing modules; schedule an approved window. Only after separate on-site motion authorization, an available emergency stop and a safe workspace, exit the no-publish session and restart with `DAGGER_PUBLISH=1`. **Never run two command owners.** `DAGGER_BACKEND=attach` attaches only to a matching compatible host; Q detaches without shutting down that host. Attach cannot reconfigure the host's recorder.

| DAgger action | VR / terminal |
|---|---|
| Start; take over | A / terminal C; a fresh press of either Grip takes over immediately, with no automatic return. Face buttons need no dual Grip. |
| Confirm task success and save | B / terminal A; operator confirmation, not automatic success detection. |
| Valid recording of a failed task: save | Hold Y for 1 s / terminal K. |
| Discard, no save | Tap and release Y / terminal X or D. |
| Reset; exit | X / terminal R only when permitted (may move hardware); F seals, Q exits. Explicitly resolve pending trials first. |

For a factory mode after DAgger, open a fresh SSH shell and repeat step 1 to avoid leaking DAgger settings.

## 4. Save, resume and collect multiple tasks

- **Save is not reset.** `save_queued` means staged, not durably saved. F requires saving or discarding the current trial, drains the queue and seals while staying ready. Q finalizes; in factory modes it may save a valid pending episode, so do not use Q to discard. In DAgger explicitly choose success, failure-save or discard first; task failure is not an invalid recording. Do not shut down or remove files until the terminal returns.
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
"$LEROBOT_PY" extract_first_frames.py --help
"$LEROBOT_PY" convert_dataset.py --help
```

Use `extract_first_frames.py` to backfill missing first-frame images offline. With recorded EEF, `convert_dataset.py` lets you choose `joint`, `eef`, `eef+gripper` or `all` independently for state and action, targeting a **new, non-nested directory**. It cannot synthesize missing poses. Use the [deployment acceptance procedure](NEW_ROBOT_DEPLOYMENT.md) on first handoff or after hardware changes.
