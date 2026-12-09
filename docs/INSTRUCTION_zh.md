# 检查与导出已采集的数据

[English](INSTRUCTION.md) · [采集教程](COLLECTOR_USAGE_zh.md) · [全部参数](PARAMETER_REFERENCE_zh.md)

先保存并正常退出录制器，再在**机器人终端**执行。示例数据集名为 `hotel_water`，请换成启动采集时用的目录名，不是任务描述。

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
SESSION="$OUTPUT_BASE_DIR/hotel_water"
DS="$SESSION/dataset"
test -f "$DS/meta/info.json"
```

## 1. 核对保存结果

```bash
"$LEROBOT_PY" collector_control.py summary --dataset-root "$DS"
"$LEROBOT_PY" collector_control.py sync-report --sync-log "$DS/sync_log.jsonl"
ls -lh "$SESSION/logs"
```

| 位置 | 用途 |
|---|---|
| `dataset/meta/info.json` | 查看机型、帧率、已保存条数/帧数及字段名与维度。 |
| `dataset/data/`、`dataset/videos/` | 逐帧 Parquet 与相机视频。按元数据读取，不要靠文件名推算 episode 编号，也不用手动拼接 MP4。 |
| `dataset/first_frame/` | 各条 episode 的头、左手、右手首帧 PNG。 |
| `dataset/annotations/` | 录制相应功能时生成的子任务、DAgger 或 JPEG 补帧标注。 |
| `dataset/sync_log.jsonl` 与会话 `logs/` | 同步、作废及保存诊断。找启动时终端显示的那一轮日志序号。 |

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

续录时沿用同目录、机型、字段选择和 FPS；不同会话的 `TASK_TEXT` 可不同，数据中的 `task_index` 区分任务。字段变更时新建目录。episode 被判 invalid 时，先丢弃再重新开始。保存超时或空间不足时先核对汇总、原始日志和 `df -h "$DS"`，不要盲目重复保存或删除暂存和锁。

## 2. 补提三路 RGB 首帧

以下任选一条。不指定 `--episodes` 会处理所有已保存 episode；指定时传从 0 开始的编号，以空格分隔。已有 PNG 不覆盖。

```bash
"$LEROBOT_PY" -m tools.data.extract_first_frames "$DS"
```

```bash
"$LEROBOT_PY" -m tools.data.extract_first_frames "$DS" --episodes 0 1
```

第 0 条可查看 `first_frame/head_frame/head_episode_00000.png`、`first_frame/left_frame/left_episode_00000.png` 和 `first_frame/right_frame/right_episode_00000.png`，核对视角、左右手和颜色。

## 3. 导出 joint 和 EEF 的不同组合

源数据须为已保存的 LeRobot v3，含 `meta/collector_schema.json`。传入**源 dataset 根目录**和位于其外的**全新目标目录**。`--state` 与 `--action` 分别选择；未录的位姿不能事后补出，需要哪侧就提前启用 `WITH_EEF_STATE=1` 或 `WITH_EEF_ACTION=1`。

| 值 | 该向量保留的数据 |
|---|---|
| `all`（默认） | 保留原有全部维度。 |
| `joint` | 已录关节，包括夹爪以及已启用的头、腰。 |
| `eef` | 仅保留双手末端位姿，共 14 维，不含夹爪。 |
| `eef+gripper` | 双手末端位姿，再加左、右夹爪。 |

```bash
"$LEROBOT_PY" -m tools.data.convert_dataset "$DS" "$OUTPUT_BASE_DIR/hotel_water_joint" --state joint --action joint
"$LEROBOT_PY" -m tools.data.convert_dataset "$DS" "$OUTPUT_BASE_DIR/hotel_water_eef" --state eef --action eef
"$LEROBOT_PY" -m tools.data.convert_dataset "$DS" "$OUTPUT_BASE_DIR/hotel_water_mixed" --state joint --action eef+gripper
```

三条命令各自生成一套独立数据。训练前查看导出的 `meta/info.json` 核对字段维度和条数，保留原数据供以后重新导出。
