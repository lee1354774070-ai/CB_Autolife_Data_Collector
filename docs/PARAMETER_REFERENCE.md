# Collector parameter reference

[中文](PARAMETER_REFERENCE_zh.md) · [Deployment](NEW_ROBOT_DEPLOYMENT.md) · [Operation](COLLECTOR_USAGE.md)

Scope: the official shell launcher, environment installer, DAgger entry point and low-level recorder. Tables cover every launcher-help item, additional site controls and Python-only flags. Third-party SDK/ROS settings and private inter-process markers are not Collector tuning parameters. Query the installed revision: site shortcuts and desktop-launcher presets are not universal defaults.

```bash
bash start_lerobot_official_collect.sh --help
bash start_lerobot_official_collect.sh MAX_SYNC_DELTA_SEC --help
python3 scripts/setup_collector_env.py --help
python3 record_lerobot_official.py --help
python3 record_lerobot_official.py --max-sync-delta-sec --help
```

**Reading the tables:** place environment assignments before `bash`; `task_name [task_text]` are positional. `unset` means leave unset, not the literal string. `*`/`auto*` marks a conditional default, not necessarily a value you can enter. Flags take 0/1. Defaults below are for the **unified launcher**. The last column is the matching direct-recorder CLI; `·` means none or handled outside the recorder. Do not append arbitrary recorder CLI flags to the shell task name.

## Entry point, task and robot

| Setting | Launcher default | Purpose and constraints | Recorder CLI |
|---|---|---|---|
| `COLLECTOR_MODE` | `keyboard*` | keyboard, vr, subtask or dagger. Legacy VR_CONTROL/SUBTASKS_JSON inference applies only when mode is omitted. | · |
| `TASK_NAME` | `mango_pick*` | Help label for the first positional argument (one directory name), not an exported variable. Required for DAgger. | `--task-name` |
| `TASK_TEXT` | `auto` | Instruction stored with the episode. Overrides the second positional argument, then falls back to the directory name. | `--task-name` |
| `OUTPUT_BASE_DIR` | `$HOME/collector_data` on the robot | No NAS needed. Site/env overrides the fallback. Output is `<parent>/<task_name>/dataset` with sibling `logs/`. Factory configuration is forbidden. | · |
| `SUBTASKS_JSON` | `[]` | Ordered JSON array of stage strings. Must be nonempty in explicit subtask mode and empty in other explicit modes. | `--subtasks-json` |
| `ROBOT_ID` | `auto` | Physical number. Factory launcher uses numeric hostname suffix or 283; DAgger resolution otherwise falls back to 300. Always set explicitly on a new robot. | · |
| `ROBOT_TYPE` | `autolife_s2*` | Only `autolife_s2` and `autolife_s3`. When appending episodes it must match `meta/info.json` exactly. Does not change state/action or the DAgger control profile. | `--robot-type` |
| `ROS_DOMAIN_ID` | `0` | Vendor DDS domain; also used in topic suffixes. Not the robot ID. | · |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | Local ROS middleware; must match the site. DAgger uses CycloneDDS. | · |
| `COLLECT_CYCLONEDDS_URI` | `auto` | Collector-specific CycloneDDS XML/URI. Overrides CYCLONEDDS_URI; default is robot-local loopback. | · |
| `CYCLONEDDS_URI` | `auto` | Inherited DDS configuration for ROS tools and the launcher when a collector-specific URI is not set. | · |
| `LEROBOT_PY` | `/home/ubuntu/miniconda3/envs/lerobot/bin/python` | Absolute recorder Python with ROS, LeRobot and dataset/video dependencies; ALSHM also needs the vendor SDK. | · |
| `ROBOT_PY` | `/home/ubuntu/miniconda3/envs/robot_env/bin/python` | Factory helper Python for VR input, bridge and optional camera producer; distinct from the recorder environment. | · |

## Joint, pose and hand observations

| Setting | Launcher default | Purpose and constraints | Recorder CLI |
|---|---|---|---|
| `WITH_HEAD` | `0 / DAgger 1` | Append neck roll, pitch and yaw; does not select a camera. | `--with-head` |
| `WITH_UPPER_WAIST` | `0 / DAgger 1` | Add only upper-waist pitch/yaw, not leg lift. Mutually exclusive with WITH_WAIST. | `--with-upper-waist` |
| `WITH_WAIST` | `0` | Add ankle, knee, waist pitch/yaw (four dimensions). Current DAgger requires 0. | `--with-waist` |
| `WITH_DEPTH` | `0` | Add head depth video to three RGB streams; needs a live depth channel and high-bit-depth encoding. | `--with-depth` |
| `WITH_EEF_STATE` | `0` | Append measured dual-arm poses to observation.state: 14 values, XYZ metres and XYZW quaternion per arm. | `--with-eef-state` |
| `WITH_EEF_ACTION` | `0` | Append 14 reported target pose values to action, never measured poses/FK; DAgger EEF expert mask stays zero. | `--with-eef-action` |
| `STATE_EEF_TOPIC` | `/topic_arm_current_robot_eef_pose_<domain>_<id>` | Measured pose report; any override must retain the same frame and units. | `--state-eef-topic` |
| `ACTION_EEF_TOPIC` | `/topic_arm_target_robot_eef_pose_<domain>_<id>` | Target pose report, not the VR controller trajectory. | `--action-eef-topic` |
| `ACTION_MODE` | `status_target / DAgger joint` | Factory uses status targets (measured grippers); DAgger uses explicit controller commands. Removed eef mode is not accepted. | `--action-mode` |
| `WITH_FORCE` | `0` | Record both HangKai six-axis sensors; requires SDK 3.x readers and live measurements. | `--with-force` |
| `WITH_TACTILE` | `0` | Record both Agile tactile arrays and statuses, matched to the reference image; not a gripper controller. | `--with-tactile` |
| `TACTILE_EVENT_THRESHOLD_N` | `unset` | Positive newtons, requires tactile recording. Annotates a hand's peak point crossing and timing; does not stop the gripper. | `--tactile-event-threshold-n` |
| `GRIPPER_TACTILE_LIMIT_N` | `unset` | Request a real gripper limit in positive newtons. An unverified cancel/hold controller refuses recording; not a paper-cup safety guarantee. | `--gripper-tactile-limit-n` |

## Cameras, timing and readiness

| Setting | Launcher default | Purpose and constraints | Recorder CLI |
|---|---|---|---|
| `COLLECT_FPS` | `30` | Dataset FPS and reference cadence check; does not reconfigure camera hardware. | `--fps` |
| `IMAGE_SOURCE` | `auto*` | Set shm, alshm or ros (not the literal auto). Factory autodetects the head ALSHM marker, else shm. Explicitly select alshm for SDK-based DAgger. | `--image-source` |
| `IMAGE_POLL_FPS` | `120 / DAgger 60` | Polling Hz for shared-memory publications, not saved FPS. New frames are buffered once. | `--image-poll-fps` |
| `JPEG_DECODER` | `auto` | auto probes nvJPEG then OpenCV on startup; nvjpeg/opencv force a backend; strict_cpu needs the built strict libjpeg reader. ROS input is already decoded. | `--jpeg-decoder` |
| `JPEG_DEVICE` | `cuda:0` | CUDA device for nvJPEG; independent of MP4 encoding. | `--jpeg-device` |
| `ALLOW_JPEG_FRAME_FILL` | `0` | 1 allows one isolated bad peer RGB JPEG per episode to hold a genuine preceding image (0–40 ms). Source row and signed delta are recorded; other sync rules stand. | `--allow-jpeg-frame-fill` |
| `SYNC_REFERENCE_CAMERA` | `hand_left*` | Anchor must be active. Prefer hand_left; otherwise the first active stream. Built-ins: hand_left, hand_right, rgbd_head_color, optionally rgbd_head_depth. | `--sync-reference-camera` |
| `MAX_SYNC_DELTA_SEC` | `0.03` | Maximum matching skew in seconds relative to the anchor; not a startup timeout. | `--max-sync-delta-sec` |
| `MAX_IMAGE_AGE_SEC` | `0.15` | Maximum image age in seconds; distinct from cross-camera skew. | `--max-image-age-sec` |
| `MAX_STATE_AGE_SEC` | `0.15` | Reject stale state/interpolation samples; seconds. | `--max-state-age-sec` |
| `MAX_STATE_INTERPOLATION_GAP_SEC` | `0.05` | Maximum interval between state samples bracketing interpolation, seconds. | `--max-state-interpolation-gap-sec` |
| `MAX_ACTION_HOLD_SEC` | `0.5` | Maximum holding time of the preceding command in seconds; never select future commands. | `--max-action-hold-sec` |
| `MAX_FRAME_INTERVAL_ERROR_RATIO` | `0.45` | Maximum relative error of reference interval vs 1/FPS, not the CPU processing budget. | `--max-frame-interval-error-ratio` |
| `SYNC_IMAGE_BUFFER_SIZE` | `16` | Per-camera FIFO capacity in frames, at least 2; recording overflow is not silently ignored. | `--sync-image-buffer-size` |
| `SYNC_SIGNAL_BUFFER_SIZE` | `64` | Signal buffer capacity in samples, at least 2; used for interpolation and causal selection. | `--sync-signal-buffer-size` |
| `MIN_CAMERAS` | `3 / RGB+D 4` | Defaults to all selected cameras; do not lower it to mask a missing stream. DAgger requires all. | `--min-cameras` |
| `START_HAND_PRODUCER` | `auto*` | Only set 0/1. Use 0 with factory streams. Legacy may start a fallback if devices appear free; ALSHM/DAgger forces 0. | · |
| `CAMERA_ONLY` | `0` | Head RGB link diagnostic with possible state fallback; joints still required. Not training data; rejected by DAgger. | · |
| `FALLBACK_ACTION_TO_STATE` | `0` | Diagnostic fallback to measured state for missing explicit commands. Not an expert training label; disallowed in DAgger. | `--fallback-action-to-state` |
| `STATE_READY_TIMEOUT_SEC` | `10 / ALSHM 25` | Seconds for startup and the first complete joint state, before camera warmup. | `--state-warmup-sec` |
| `CAMERA_WARMUP_SEC` | `10` | Seconds to wait for valid requested camera frames. Direct Python default is 3. | `--camera-warmup-sec` |
| `CAMERA_DETECTION_TIMEOUT_SEC` | `15 / 45` | Outer camera/dataset deadline. 45 s for non-CPU video or non-ROS input with a JPEG backend other than opencv, otherwise 15 s. | · |

## Storage, staging and video encoding

| Setting | Launcher default | Purpose and constraints | Recorder CLI |
|---|---|---|---|
| `BACKGROUND_SAVE` | `1` | 1 uses a durable queue with up to two pending jobs; 0 saves synchronously. Staging is not success; F/Q drain the queue. | `--background-save` / `--no-background-save` |
| `MIN_FREE_DISK_GB` | `2` | Free-space floor in GiB; allow additional headroom for encoding. | `--min-free-disk-gb` |
| `MAX_EPISODE_TEMP_GB` | `0` | Per-episode staging budget in GiB. Zero disables this cap only. | `--max-episode-temp-gb` |
| `MAX_EPISODE_SECONDS` | `600` | Maximum episode duration in seconds. Hitting it invalidates, not saves, the trial. | `--max-episode-seconds` |
| `IMAGE_WRITER_MAX_PENDING` | `64` | Pending raw-image write jobs across all cameras. | `--image-writer-max-pending` |
| `IMAGE_WRITER_MAX_MB` | `256` | Pending raw-image budget in MiB, not total process memory. | `--image-writer-max-mb` |
| `IMAGE_WRITER_THREADS` | `4 / DAgger 2` | Raw image writer threads; 0 is synchronous. Too many competes with capture and storage. | `--image-writer-threads` |
| `COLLECT_VCODEC` | `h264` | RGB output codec; hardware path requires h264. | `--vcodec` |
| `VIDEO_ACCELERATOR` | `cpu` | RGB save backend: cpu, nvenc, vaapi, auto. Auto probes; explicit hardware fails if unavailable. Does not accelerate depth or live JPEG. | `--video-accelerator` |
| `VIDEO_FFMPEG_BIN` | `ffmpeg` | FFmpeg executable or absolute path for hardware RGB encoding. | `--video-ffmpeg-bin` |
| `VIDEO_HW_DEVICE` | `/dev/dri/renderD128` | VAAPI render device with user access; ignored by NVENC. | `--video-hw-device` |
| `VIDEO_HW_QP` | `23` | Constant hardware H.264 QP (0–51, lower means higher quality); not CPU CRF. | `--video-hw-qp` |
| `VIDEO_ENCODING_TIMEOUT_SEC` | `600` | Hardware encode subprocess timeout in seconds per stream, not a capture deadline. | `--video-encoding-timeout-sec` |
| `VIDEO_CRF` | `unset` | Optional CPU RGB quality setting; do not combine with the hardware backend. | `--video-crf` |
| `VIDEO_PRESET` | `unset` | Optional RGB speed/compression preset; codec-specific, not used with the hardware path. | `--video-preset` |
| `VIDEO_GOP` | `unset` | RGB keyframe interval in frames; backend default if unset, 2 on the hardware path. | `--video-gop` |
| `ENCODER_THREADS` | `2 / DAgger 1` | Bound CPU encoding or hardware-path input decoding threads; independent of capture. | `--encoder-threads` |
| `ENCODER_QUEUE_MAXSIZE` | `30` | LeRobot encoder queue capacity in batches; not the camera FIFO. | `--encoder-queue-maxsize` |
| `DEPTH_VCODEC` | `hevc` | Depth video codec; must support the 12-bit depth path. | `--depth-vcodec` |
| `DEPTH_MIN` | `0.05` | Quantization minimum in metres, not a hardware near plane. | `--depth-min` |
| `DEPTH_MAX` | `10.0` | Quantization maximum in metres, greater than DEPTH_MIN. | `--depth-max` |
| `DEPTH_SHIFT` | `3.5` | Shift in logarithmic depth quantization, not a camera pose offset. | `--depth-shift` |
| `DEPTH_USE_LOG` | `1` | 1 selects logarithmic depth quantization; 0 disables logarithmic mode. | `--depth-use-log` / `--no-depth-use-log` |
| `DEPTH_ENCODER_THREADS` | `2` | Depth x265 threads, 1–64; does not change quantization. | `--depth-encoder-threads` |
| `BATCH_ENCODING_SIZE` | `1` | Transactional saving requires 1; cannot merge episodes by increasing it. | `--batch-encoding-size` |
| `STREAMING_ENCODING` | `0` | Must be 0 for transactional storage; 1 is rejected. | `--streaming-encoding` |
| `VIDEO_FILES_SIZE_IN_MB` | `unset` | LeRobot video segment size setting in MB; does not merge committed episodes. | `--video-files-size-in-mb` |
| `DATA_FILES_SIZE_IN_MB` | `unset` | LeRobot Parquet segment size in MB; does not append to already committed files. | `--data-files-size-in-mb` |

## Factory VR, subtasks and thread limits

| Setting | Launcher default | Purpose and constraints | Recorder CLI |
|---|---|---|---|
| `VR_CONTROL` | `0*` | Legacy factory-button switch; prefer explicit COLLECTOR_MODE, do not mix contradictory settings. | · |
| `VR_START_DELAY_SEC` | `3` | Start countdown after A, 0–30 seconds. B/Y or loss of input cancels it. | · |
| `VR_A_LONG_PRESS_SEC` | `1` | Legacy name for subtask button B's hold threshold, 0.2–10 s. Release to save early. | · |
| `VR_SUBTASK_B_REARM_SEC` | `2` | Continuous release interval after a mark ACK; repeated presses restart it. Terminal N unaffected. | · |
| `VR_SPEECH` | `1` | Use existing robot TTS; 0 mutes the helper without changing system volume. | · |
| `VR_DEBUG_INPUT` | `0` | 1 logs raw Grip/face button diagnostics; disable for normal sessions. | · |
| `VR_INPUT_TOPIC` | `/control_topic_<domain>_<id>` | Factory VR input topic; not the headset URL and not a controller selector. | · |
| `VR_RESET_PREFIX` | `/openarmx_teleop_vr_306_v4` | Guarded reset service prefix for compatible V4 only; changing it does not implement factory X reset. | · |
| `CONTROL_ACK_TIMEOUT_SEC` | `300` | Seconds for a control receipt. A timeout means unknown, not permission to retry or kill encoding. | · |
| `OMP_NUM_THREADS` | `1*` | OpenMP worker cap if unset; isolated DAgger recorder forces 1. | · |
| `MKL_NUM_THREADS` | `1*` | MKL thread cap if unset; isolated DAgger recorder forces 1. | · |
| `OPENBLAS_NUM_THREADS` | `1*` | OpenBLAS worker cap if unset; isolated DAgger recorder forces 1. | · |

## DAgger and site integration

| Setting | Launcher default | Purpose and constraints | Recorder CLI |
|---|---|---|---|
| `DAGGER_BACKEND` | `owned` | owned manages a reviewed exclusive host; attach connects to an existing compatible host without reconfiguring it. Q detaches only. | · |
| `DAGGER_PUBLISH` | `0` | 0 prevents hardware publishing; 1 permits button-triggered motion/reset, not automatic start. Requires site authorization. | · |
| `DAGGER_SERVER_URL` | `required (owned)` | Thor executable baseline/frame URL. Preview services are rejected; use the actual endpoint, not historical addresses. | · |
| `DAGGER_TOKEN_FILE` | `/home/ubuntu/.config/autolife_hg_dagger/groot_server.token` | Robot-local auth token file. Use the site path, restrict access and never commit it. | · |
| `GROOT_REMOTE_TOKEN` | `unset` | Compatibility auth token. If nonempty overrides the token file. Prefer a file to avoid exposure or stale overrides. | · |
| `DAGGER_ROBOT_PROFILE` | `auto*` | Only s2_v2_2 and s3_v3_1. An explicit S3 label can select S3; legacy 300 has an S2 fallback. Set explicitly and verify against Thor. | · |
| `DAGGER_ROBOT_DESCRIPTION_ROOT` | [S3 vendor SDK directory](../dagger/robot_profile.py) | Directory containing the reviewed `urdfs/robot_v3_1.urdf` and `srdfs/robot_v3_1.srdf`. S2 uses bundled files. Override nonstandard S3 installation paths here. | · |
| `DAGGER_DEPENDENCY_ROOT` | `teleop_snapshot/` | Reviewed V4 dependency parent; validates hashes and uses a private runtime copy. | · |
| `DAGGER_TOOLS_ROOT` | `auto*` | Legacy Tools root; standalone fallback /home/ubuntu/Autolife_VLA_Tools. The health probe does not require installing the full Tools tree. | · |
| `HG_DAGGER_RECORDER_CPUS` | `auto` | Recorder CPU affinity. 12-19 is site-specific, not a universal setting. Otherwise chosen from available CPUs; leave capacity for control. | · |
| `DAGGER_ROS_SETUP` | `auto` | Workspace install/setup.bash if present, else system Jazzy; an explicit path must exist. | · |
| `DAGGER_WEB_PORT` | `8447` | V4 HTTPS port, 1–65535; not the factory app port. | · |
| `DAGGER_ROS_PY` | `/usr/bin/python3` | Python for the ROS supervisor, bridge and attach client. | · |
| `DAGGER_VR_PY` | `/home/ubuntu/ros2_ws/venvs/openarmx_v4_placo/bin/python` | Reviewed incremental teleop/Placo interpreter; override at a different site. | · |
| `DAGGER_WEB_PY` | `/home/ubuntu/ros2_ws/venvs/hg_dagger_web/bin/python` | HTTPS/WebXR service interpreter. | · |

## Additional settings (not all exposed by launcher help)

| Setting | Launcher default | Purpose and constraints | Recorder CLI |
|---|---|---|---|
| `MOTION_LOCK_FILE` | `/tmp/lerobot_robot_<domain>_<id>.motion.lock` | Advisory lock shared with guarded reset; all components must agree. Never change it to bypass ownership. | `--motion-lock-file` |
| `DAGGER_GRIPPER_PHASE` | `auto` | Built-in tasks can auto-match; set pick, place or continuous explicitly for custom instructions. Validated with Thor. | · |
| `DAGGER_EXPECTED_CHECKPOINT` | `unset` | Expected checkpoint on Thor; a mismatch rejects start. | · |
| `DAGGER_RESET_PLAN` | `/home/ubuntu/MZJ_laundry_launcher/laundry_cycle_plan.json` | Calibrated robot-specific plan referencing a pose library; legacy plans without robot_id are for 300 only. | · |
| `DAGGER_RESET_POSE` | `auto*` | Named pose from the plan. Built-in tasks may use the mapping; choose explicitly for a custom task. No free-text pose guessing. | · |
| `HG_DAGGER_ROBOT_ID` | `unset` | Legacy override in source_ros_env.sh only. Use ROBOT_ID and load site settings after sourcing ROS. | · |
| `COLLECTOR_WEB_MODE` | `dagger` | V4 web bridge display mode (dagger, vr, subtask), not the collection workflow. Does not load V4 pages in the factory app. | · |

## Direct recorder only, or supplied by the launcher

These are options for debugging and controlled integration, not environment variables. Options already in the tables are not repeated. The direct recorder has different defaults (e.g. `--min-cameras` = 1, `--camera-warmup-sec` = 3) and does not automatically reproduce the launcher's locking, FIFO, camera selection or shutdown handling.

| CLI | Direct default | Meaning |
|---|---|---|
| `-h` / `--help` | `print/exit` | Show help; an option followed by --help shows just that option. |
| `--output-dir` | `required` | Actual dataset root containing meta; assembled by launcher. |
| `--repo-id` | `auto` | Dataset identifier; launcher uses local/directory-name. |
| `--duration` | `unset` | Optional timed recording in seconds; leave unset for interactive/FIFO control. |
| `--camera` | `3 RGB` | Select an RGB camera; repeatable; ROS accepts name=/topic. |
| `--depth-camera` | `unset` | Select a depth camera; repeatable; implies depth capture. |
| `--standard-camera-resolution` | `off` | Letterbox to 640×480; enabled by the factory-mode launcher. |
| `--state-topic` | `/topic_arm_whole_body_and_gripper_current_joints_status_<domain>_<id>` | Full vendor joint/gripper state report. |
| `--action-arm-topic` | `/topic_arm_whole_body_target_joints_position_<domain>_<id>` | Explicit joint commands; DAgger substitutes its reviewed proxy. |
| `--action-gripper-topic` | `/topic_arm_gripper_target_joints_position_<domain>_<id>` | Explicit gripper commands; DAgger substitutes its reviewed proxy. |
| `--state-ready-file` | `unset` | Atomic marker when the first complete state packet arrives. |
| `--control-fifo` | `unset` | Local FIFO for start, mark, save, discard, seal and quit requests. |
| `--status-file` | `unset` | JSON receipt for recorder commands. |
| `--episode-event-file` | `unset` | Notification file for saved, discarded or invalid episodes. |
| `--dagger` | `off` | Record correction provenance/masks with matching proxies; does not launch a controller. |
| `--dagger-start-timeout-sec` | `30` | Seconds to wait for the initial DAgger action/label barrier. |

## Environment installer, DAgger CLI and other tools

The **workstation wizard** (`python3 scripts/deploy_collector.py --help`) uses its own options; none are recorder or launcher parameters.

| Wizard option | Default or prompt | Meaning |
|---|---|---|
| `--check-teleop` | off | Standalone read-only input check; no installation, key enrollment, recording or motion. Does not require physical operation. |
| `--teleop-seconds` | `5` | Observation window of 1–30 seconds after install/upgrade or with `--check-teleop`. SSH-only `connect` does not check ROS. |
| `--mode` | detect | New robot: install. Existing: `connect/keep/main/other/exit`; Enter is SSH only. Explicit `upgrade` shows `keep/main/other/exit`; `other` lists numbered branches. Only fast-forward; remove the former robot-local branch name after verification. |
| `--backend` | site setting or `auto` | Workstation wizard: test the real GPU decoder and prepare an isolated repair if needed. `nvjpeg` requires GPU success; `cpu` uses the CPU path. Does not select the video encoder. |
| `--host` | ask for address | Reachable IP/DNS, optionally `[user@]host[:port]`; bracket IPv6 when specifying a port. |
| `--robot-id` | hostname suffix; ask if absent | Optional physical ID to cross-check against the target. |
| `--user`, `--port` | `ubuntu`, `22` | Optional non-root login and SSH port. Only OpenSSH prompts for the login password. |
| `--identity` | `~/.ssh/id_ed25519` | Local private key path; create if missing after approval; only the public half is enrolled. |
| `--conda` | detect | Override the robot's Conda **executable** path. |
| `--advanced` | off | Review or override technical settings and storage; also available via `edit` then `settings` at final confirmation. |
| `--shell` | off | After verification, enter the robot shell in the same terminal; `exit` returns. |
| `--dry-run` | off | Show offline workflow; no SSH, writes or remote validation. |
| `--prepare-key` | off | Create a missing workstation key or display the existing public half and fingerprint, entirely offline. May use `--identity`, not `--dry-run`. |
| `-h`, `--help` | off | Show workstation wizard usage and exit. |

The **robot-side environment installer** (`python3 scripts/setup_collector_env.py`) has different options:

| Installer option | Default | Purpose |
|---|---|---|
| `--name` | `collector` | Conda environment name/location only; do not install into a vendor environment. |
| `--backend` | `auto` | `auto / cpu / nvjpeg` dependency and probe flavor, independent of the runtime JPEG and video settings. |
| `--package-access` | ask | `site`: if permitted, missing Torch wheels use the robot's faster eligible official/NJU route. `offline`: no probes or downloads. The wizard supplies the confirmed policy. |
| `--clone` | unset | Clone a compatible environment name or absolute prefix without changing it. One clone attempt uses the effective package access policy. |
| `--conda` | autodetect | Absolute path to the Conda executable. |
| `--ros-setup` | `/opt/ros/jazzy/setup.bash` | ROS setup sourced by the installer probe; does not switch the production launcher's supported ROS distribution. |
| `--dry-run` | off | Print the plan, without creating or downloading. |
| `--check` | off | Check an existing environment and synthetic dataset round trip without hardware. |
| `--resume` | off | Retry an installer-owned environment with identical options. Skip creation only for a verified completed creation; mutually exclusive with dry-run and check. The workstation wizard selects recovery automatically on a failed initial install. |
| `-h` / `--help` | off | Show supported public options for this checkout. |

DAgger: `COLLECTOR_MODE=dagger bash start_lerobot_official_collect.sh task_name [task_text] [options]`. `--check` is read-only preflight; `--serve` keeps an owned host alive without the interactive terminal; `--reset-only` is a guarded standalone reset that **may move the robot and is not an installation test**. A normal launch is not read-only preflight; attach does not accept `--serve`. Historical convenience scripts such as `start_dagger.sh` or the desktop launcher have site-specific presets; use the unified entry point on a new robot.

Other utilities have their own option namespaces. Inspect them separately, do not pass their options to the collection shell. `validate_passive_capture.py` is a passive probe for a specific S3 layout, not a universal new-robot acceptance command; use the deployment guide instead.

```bash
python3 scripts/setup_collector_env.py --help
python3 dagger/run.py --help
python3 collector_control.py --help
python3 collector_control.py command --help
python3 scripts/validate_passive_capture.py --help
"$LEROBOT_PY" convert_dataset.py --help
"$LEROBOT_PY" extract_first_frames.py --help
```
