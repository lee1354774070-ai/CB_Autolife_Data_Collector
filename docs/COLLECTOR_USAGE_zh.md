# Collector 使用教程：从开录到交付数据

[English](COLLECTOR_USAGE.md) · [新机部署与验收](NEW_ROBOT_DEPLOYMENT_zh.md) · [全部参数与默认值](PARAMETER_REFERENCE_zh.md)

以下命令在**目标机器人的 Bash 终端**运行。前提是该版本、数据盘、关节和三路 RGB 已通过部署教程验收。新终端不会继承上次的 `export`；不要在电脑本地误启动第二个 Collector。

## 1. 每场开始前

若部署时加了 `--shell`，当前终端已经在机器人上，直接执行下面的命令。以后从电脑的独立仓库运行 `python3 scripts/deploy_collector.py --mode connect --shell` 也可在同一终端连接。每次进入新 Shell 时重新加载下面的站点配置，核对主机、磁盘后只选一种模式。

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

**写法：** `NAME=value` 放在 `bash` **前面**，只影响本次运行；`export` 对当前终端后续运行都有效。布尔值用 `0/1`。脚本后的第一个位置参数是**数据目录名**，`TASK_TEXT` 是写入每条数据的**总任务指令**。不要把空格、斜杠或整段 Shell 命令当作目录名。

## 2. 先决定数据内容

| 配置 | 默认 / 常用选择 | 如何决定 |
|---|---|---|
| `WITH_HEAD`、`WITH_UPPER_WAIST`、`WITH_WAIST` | 普通常规均 0 | 基础为左臂7、右臂7、左右夹爪各1，共16维。其后依次追加头3、上腰2或整腰腿4，两种腰部互斥；头+上腰=21维，头+整腰腿=23维。 |
| `WITH_DEPTH` | 0 | 默认头、左手、右手三路 RGB；1 加头部深度，变为四路；与是否录头部关节无关。 |
| `WITH_EEF_STATE`、`WITH_EEF_ACTION` | 均 0，可分别启用 | 各在对应 joint 向量尾部加双臂位姿共14维，单位米、XYZW四元数；需新鲜的实测/目标报告。 |
| `WITH_FORCE`、`WITH_TACTILE` | 均 0 | 在配备对应 SDK 3.x 传感器的机器记录双手六维力、触觉，作为独立 observation，不是 joint action。`TACTILE_EVENT_THRESHOLD_N` 只标注事件，不提供抓握限力。 |
| `ACTION_MODE` | 常规 `status_target`；DAgger `joint` | 前者手臂等取状态包的控制目标、夹爪取实测位置；后者记录受控链路实际发布的关节/夹爪目标及纠错来源。不要把实测 state 回退当专家标签。 |
| `COLLECT_FPS`、`SYNC_REFERENCE_CAMERA`、`MAX_SYNC_DELTA_SEC` | 30 FPS，通常 `hand_left`，0.03 秒 | 前者是数据率，不是相机驱动帧率。其他相机仍需匹配，关节按参考帧时刻插值。不要通过调大误差来掩盖停流。 |
| `IMAGE_SOURCE`、`JPEG_DECODER`、`VIDEO_ACCELERATOR` | 普通相机自动探测；`auto`；`cpu` | 老接口用 `shm`，SDK 3.x 用 `alshm`；采集中 JPEG 解码和保存 MP4 的视频编码是两件事。按实际后端验证，不因装了 GPU 环境就认定都在 GPU。 |
| `ALLOW_JPEG_FRAME_FILL` | 0（严格） | 1 只允许一条 episode 中一次非参考 RGB 坏 JPEG 按规则取同路真实前帧，时间差不超过40 ms，位置和带符号时间差写入标注。不是任意缺帧修复；不改变其他路的 30 ms 同步窗。 |
| `OUTPUT_BASE_DIR`、`BACKGROUND_SAVE` | 默认本机 `$HOME/collector_data`；后台保存默认 1 | 核对实际路径与可用空间；续采旧数据显式沿用原路径。`save_queued` 仅表示入队，交班或关机前等保存完成。 |
| `VR_SPEECH`、`VR_START_DELAY_SEC` | 1、3 秒 | 原厂 VR 辅助走机器人 TTS，开始倒计时可取消。电脑语音是管理网页功能，不是头显显示。 |

开录前决定采样率、关节、相机、action 来源、额外传感器和标注。改变字段、维度、FPS 或来源时换新目录；不要向旧数据里混写不同结构。先用默认严格同步做验收。

## 3. 四种模式：选择入口及操作

**键盘 `keyboard`。** 用终端控制录制；有动作示范时由原厂系统遥操作。下例用三路 RGB、手臂和夹爪。等相机列表和交互提示出现，再按 Enter 开始；S 保存，D 丢弃，F 封口后停留，Q 完成收尾并退出。

```bash
COLLECTOR_MODE=keyboard ACTION_MODE=status_target TASK_TEXT='Pick up the water bottle.' \
bash start_lerobot_official_collect.sh hotel_water
```

**单人遥操作 `vr`。** 头显使用**原厂 App** 连接本站的机器人地址和原厂端口（常见 3000，以站点为准），不打开 8447。确认两手柄已连接。保持 GL+GR，按 A 倒计时开始，B 保存，Y 丢弃。原厂 X 复位未接入；需要复位时先保存/丢弃，在原厂界面操作。终端仍可 Q 退出。下例另外记录头、上腰和深度。

```bash
COLLECTOR_MODE=vr WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 WITH_DEPTH=1 \
TASK_TEXT='Place the towel in the basket.' \
bash start_lerobot_official_collect.sh hotel_towel_rgbd
```

**子任务 `subtask`。** 同一套原厂 App；一个 episode 仍有一个总任务。以有序 JSON 数组写下阶段，先 GL+GR+A 开始。每个动作完成时保持双 Grip，短按并松 B 标记，最后一个标记自动保存。默认确认后 B 要连续松开 2 秒才可再标；长按 B 至少 1 秒再松开能提前保存，未标记尾段留给人工清洗。终端 N 等同标记，S 提前保存，D 丢弃。阶段边界按录制器接受的帧，不等于按键硬件时间。

```bash
COLLECTOR_MODE=subtask TASK_TEXT='Place the towel in the basket.' \
SUBTASKS_JSON='["Pick up the towel with the right hand","Pass it to the left hand","Place it in the basket"]' \
bash start_lerobot_official_collect.sh hotel_towel_stages
```

**DAgger 纠错 `dagger`。** 不是原厂 App：使用审核过的 V4 增量控制和匹配的 Thor baseline/frame 服务，头显浏览器连接本站机器人 HTTPS 端口（默认 8447）。先核对机型、URDF、控制权、token、模型、任务姿态；没有这些条件，停留在前面三种模式。固定控制输入为21维关节和三路 RGB。额外录制的数据不改变模型控制维度。

机器人终端填写本站已审核值。`DAGGER_RESET_PLAN` 必须属于本机；自由文本还需显式选择对应的夹爪阶段和姿态。新 SDK 相机明确指定 `IMAGE_SOURCE=alshm`，旧接口指定 `shm`。以下最后一条仅做**只读预检**。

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

检查通过后，同一终端执行 `bash start_lerobot_official_collect.sh corrections` 进入不发布硬件指令的会话。它与只读 `--check` 不同：实际启动有资源和控制冲突检查，可能正常退出已核实空闲的竞争模块，须在获准窗口进行。真实控制只在现场确认安全、急停可用并单独授权后，退出无发布会话，再用 `DAGGER_PUBLISH=1` 启动。**不要让两个控制器同时运行。** `DAGGER_BACKEND=attach` 只连已匹配的兼容宿主，Q 只断开客户端，不能通过 attach 更改宿主的录制配置。

| DAgger 操作 | VR / 终端 |
|---|---|
| 开始；人工接管 | A / 终端 C；任一 Grip 新按下立即接管，不自动交还。面键不需要双 Grip。 |
| 确认任务成功并保存 | B / 终端 A；这是人工结果确认，不代表自动验收。 |
| 任务失败但数据有效，保存 | Y 长按满 1 秒 / 终端 K。 |
| 丢弃，不保存 | 短按松 Y / 终端 X 或 D。 |
| 复位；退出 | X / 终端 R 仅在条件允许时（可能运动）；终端 F 封口、Q 退出。先明确处理未决条目。 |

换回原厂模式请新开 SSH 终端并从第 1 步开始，避免继承 DAgger 的参数。

## 4. 保存、续录和多任务

- **保存并不是复位。** `save_queued`/“已暂存”仅表示交给写入器；只有已提交的保存才计数。F 要求先保存或丢弃当前条，然后等后台队列、封口并保持就绪；Q 正常收尾。普通模式的 Q 可能保存当前有效的待处理条目，不要用 Q 代替丢弃。DAgger 必须先明确成功保存、失败保存或丢弃；任务失败标签不等于数据 invalid。终端返回前不关机、不删文件。
- **继续同一数据集：** 同一 `OUTPUT_BASE_DIR`、同一位置参数、同一 schema/FPS，前一进程完全退出后再启动；换 `TASK_TEXT` 可在同一目录顺序加入不同总任务，用 `task_index` 区分。文件可以一条 episode 一个分段，依赖元数据索引，不需要拼接 MP4/Parquet。不同操作者不能同时写这个目录。
- **检查输出：** `dataset/meta/` 是元数据，`data/` 是帧表，`videos/` 是各相机视频。三路首帧在 `dataset/first_frame/{head_frame,left_frame,right_frame}/`；例 `head_episode_00000.png`。按模式查看 `dataset/annotations/subtasks/`、`dagger/` 或 `jpeg_repairs/`。同步日志在 `dataset/sync_log.jsonl`；终端启动日志在与 dataset 同级的 `logs/N.*.log`。
- **遇到异常：** `EPISODE INVALID` 时停下遥操作并丢弃当前条；保存回执超时是结果未知，先核对原日志，不能直接再次保存。队列满等写入完成。保留暂存、锁、journal 和已提交数据；相机超窗先查源时间戳和参照路，磁盘报错先核对挂载。不要降低相机数来假装通过。

以下示例只能在**依次**完成每场后运行；启动根目录不变，任务文本改变：

```bash
COLLECTOR_MODE=keyboard TASK_TEXT='Pick up the water bottle.' \
bash start_lerobot_official_collect.sh hotel_water
# After saving, Q and complete exit:
COLLECTOR_MODE=keyboard TASK_TEXT='Put the water bottle in the box.' \
bash start_lerobot_official_collect.sh hotel_water
```

录制与后台写入全部结束后，检查完整数据集。下次续录前，确认其中保存的 `robot_type` 与本次采集的机型一致。

```bash
DS="$OUTPUT_BASE_DIR/hotel_water/dataset"
python3 -c 'import json, sys; print(json.load(sys.stdin)["robot_type"])' < "$DS/meta/info.json"
"$LEROBOT_PY" collector_control.py summary --dataset-root "$DS"
"$LEROBOT_PY" collector_control.py sync-report --sync-log "$DS/sync_log.jsonl"
"$LEROBOT_PY" extract_first_frames.py --help
"$LEROBOT_PY" convert_dataset.py --help
```

历史视频可用 `extract_first_frames.py` 补提缺失首帧。已录 EEF 的数据可用 `convert_dataset.py` 对 state/action 各自选择 `joint`、`eef`、`eef+gripper` 或 `all`；输出必须是全新的非嵌套目录。不会凭空生成未录的位姿。首次交付或设备变更后，按[部署验收](NEW_ROBOT_DEPLOYMENT_zh.md)对实际文件复核。
