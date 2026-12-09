# Inspect and export a recorded dataset

[简体中文](INSTRUCTION_zh.md) · [Recording guide](COLLECTOR_USAGE.md) · [Parameter reference](PARAMETER_REFERENCE.md)

Run the following in the **robot shell**, after saving and cleanly exiting the recorder. The examples use the dataset name `hotel_water`; replace it with the directory name you supplied at startup, not the task text.

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
SESSION="$OUTPUT_BASE_DIR/hotel_water"
DS="$SESSION/dataset"
test -f "$DS/meta/info.json"
```

## 1. Check what was saved

```bash
"$LEROBOT_PY" collector_control.py summary --dataset-root "$DS"
"$LEROBOT_PY" collector_control.py sync-report --sync-log "$DS/sync_log.jsonl"
ls -lh "$SESSION/logs"
```

| Look in | Use |
|---|---|
| `dataset/meta/info.json` | Robot type, FPS, saved episode/frame counts and feature names and shapes. |
| `dataset/data/` and `dataset/videos/` | Per-frame Parquet and camera video files. Read them via the dataset metadata; do not infer episodes from filenames or concatenate MP4s. |
| `dataset/first_frame/` | Head, left-hand and right-hand PNG previews for each episode. |
| `dataset/annotations/` | Optional subtask, DAgger or JPEG-repair annotations, when recorded. |
| `dataset/sync_log.jsonl` and session `logs/` | Synchronization, invalidation and save diagnostics. Look at the log number printed at startup. |

```bash
"$LEROBOT_PY" - "$DS" <<'PY'
import json, sys
from pathlib import Path
info = json.loads((Path(sys.argv[1]) / "meta/info.json").read_text())
for key in ("robot_type", "fps", "total_episodes", "total_frames"):
    print(key, info[key])
for key, value in info["features"].items():
    print(key, value["shape"])
PY
```

To append: start the same directory again with the same chassis, feature selection and FPS. `TASK_TEXT` may change between sessions; `task_index` distinguishes tasks. For a different schema, start a new directory. For an invalid episode, discard it before starting again. If saving times out or free space runs out, inspect the summary, original logs and `df -h "$DS"` before retrying; do not delete staging or locks.

## 2. Extract first RGB frames

Run **one** of the following. Without `--episodes`, scan all saved episodes; with it, pass zero-based indices separated by spaces. Existing PNGs are kept.

```bash
"$LEROBOT_PY" -m tools.data.extract_first_frames "$DS"
```

```bash
"$LEROBOT_PY" -m tools.data.extract_first_frames "$DS" --episodes 0 1
```

For episode 0 look under `first_frame/head_frame/head_episode_00000.png`, `first_frame/left_frame/left_episode_00000.png` and `first_frame/right_frame/right_episode_00000.png`. Check the viewpoint, left/right orientation and color.

## 3. Export joint and EEF combinations

Use a saved LeRobot v3 source with `meta/collector_schema.json`. Pass the **source dataset root** and a **new destination** outside it. Choose `--state` and `--action` independently. An unrecorded pose cannot be reconstructed; collect with `WITH_EEF_STATE=1` or `WITH_EEF_ACTION=1` for the side you need.

| Selection | Output for that vector |
|---|---|
| `all` (default) | Keep all recorded dimensions. |
| `joint` | Retain recorded joints, including the grippers and any head/waist joints. |
| `eef` | Keep both end-effector poses only: 14 values, no grippers. |
| `eef+gripper` | Both end-effector poses followed by the left and right grippers. |

```bash
"$LEROBOT_PY" -m tools.data.convert_dataset "$DS" "$OUTPUT_BASE_DIR/hotel_water_joint" --state joint --action joint
"$LEROBOT_PY" -m tools.data.convert_dataset "$DS" "$OUTPUT_BASE_DIR/hotel_water_eef" --state eef --action eef
"$LEROBOT_PY" -m tools.data.convert_dataset "$DS" "$OUTPUT_BASE_DIR/hotel_water_mixed" --state joint --action eef+gripper
```

These commands create three independent exports. Check the new `meta/info.json` and episode counts before training. Keep the original as the source of future exports.
