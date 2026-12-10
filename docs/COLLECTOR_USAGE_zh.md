# Collector 使用教程：从开录到交付数据

[English](COLLECTOR_USAGE.md) · [新机部署与验收](NEW_ROBOT_DEPLOYMENT_zh.md) · [全部参数与默认值](PARAMETER_REFERENCE_zh.md)

先完成机器人部署，确认存储、关节和 RGB 验收通过。下面两种启动方式**任选一种**，不要重复启动。

<a id="workstation"></a>
## 方式一：从电脑启动，声音在电脑播放

在 Linux/macOS **电脑本地**打开终端，进入独立仓库。电脑需要 Python 3 和 OpenSSH，不需要 ROS 或 LeRobot：

```bash
python3 scripts/start_collection.py --test-speech  # 可选，仅本机试听，不连机器人
python3 scripts/start_collection.py
```

1. 填机器人当前 IP。默认帐号 `ubuntu`、端口 `22`；首次连接请核对 SSH 主机指纹。若需要密码，直接在 SSH 提示处输入。本命令不安装、不升级。
2. 核对主机名、机身编号、S2/S3、ROS 域和数据父目录。选 `keyboard`、`vr`、`subtask` 或 `dagger`，填数据集目录名和要写入 episode 的任务文本。子任务模式按顺序每行填一个阶段，最后空行回车。
3. 核对完整路径、传感器和帧率。输入 **yes** 才启动，直接回车取消。前三种模式启动后等 Enter 或手柄开始键；DAgger 需先有常驻网关，就绪后自动开录。后续按键跟直接 SSH 时相同，数据仍写在机器人上。

例如要采集带深度、EEF state 和 action 的子任务数据，可直接运行：

```bash
python3 scripts/start_collection.py --mode subtask --set WITH_DEPTH=1 --set WITH_EEF_STATE=1 --set WITH_EEF_ACTION=1
```

`--mute` 只关闭电脑播报；`--set VR_SPEECH=0` 只关闭原厂机器人端语音。Linux 使用有中文语音的 Speech Dispatcher 或 espeak-ng，macOS 使用已安装的系统中文语音。声音不可用不会中断录制。电脑只跟随本次启动的会话，不会切到别人的任务；“后台保存中”不等于“已保存”。SSH 断开请先核对原日志，不要直接重开。其余选项见 `--help`。

## 方式二：直接 SSH 到机器人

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

## 先决定数据内容

| 配置 | 默认 / 常用选择 | 如何决定 |
|---|---|---|
| `ROBOT_TYPE` | 站点值，否则 `autolife_s3` | 录制标签必须与机身及要续录的数据集一致。未配置的 S2 请设 `ROBOT_TYPE=autolife_s2`。录制默认值不用于选择 DAgger 控制机型。 |
| `WITH_HEAD`、`WITH_UPPER_WAIST`、`WITH_WAIST` | 普通常规均 0 | 基础为左臂7、右臂7、左右夹爪各1，共16维。其后依次追加头3、上腰2或整腰腿4，两种腰部互斥；头+上腰=21维，头+整腰腿=23维。 |
| `WITH_DEPTH` | 0 | 默认头、左手、右手三路 RGB；1 加头部深度，变为四路；与是否录头部关节无关。 |
| `WITH_EEF_STATE`、`WITH_EEF_ACTION` | 均 0，可分别启用 | 各在对应 joint 向量尾部加双臂位姿共14维，单位米、XYZW四元数；需新鲜的实测/目标报告。 |
| `WITH_FORCE`、`WITH_TACTILE` | 均 0 | 在配备对应 SDK 3.x 传感器的机器记录双手六维力、触觉，作为独立 observation，不是 joint action。`TACTILE_EVENT_THRESHOLD_N` 只标注事件，不提供抓握限力。 |
| `ACTION_MODE` | 常规 `status_target`；DAgger `joint` | 前者手臂等取状态包的控制目标、夹爪取实测位置；后者记录受控链路实际发布的关节/夹爪目标及纠错来源。不要把实测 state 回退当专家标签。 |
| `COLLECT_FPS`、`SYNC_REFERENCE_CAMERA`、`MAX_SYNC_DELTA_SEC` | 30 FPS，通常 `hand_left`，0.03 秒 | 前者是数据率，不是相机驱动帧率。其他相机仍需匹配，关节按参考帧时刻插值。不要通过调大误差来掩盖停流。 |
| `IMAGE_SOURCE`、`JPEG_DECODER`、`VIDEO_ACCELERATOR` | 相机接口优先站点值，否则自动探测；`auto`；`cpu` | 老接口用 `shm`，SDK 3.x 用 `alshm`。配置过接口时，即使相机正在预热也不换接口。采集中 JPEG 解码和保存 MP4 的视频编码相互独立。 |
| `ALLOW_JPEG_FRAME_FILL` | 0（严格） | 设为 1，对任一路相机的坏 JPEG、错位或缺帧，仅借同路过去的真帧。头部 RGB 和深度使用同一次采集；不移动关节、动作时刻，不跨 DAgger 接管边界。正常匹配仍默认 30 ms。 |
| `OUTPUT_BASE_DIR`、`BACKGROUND_SAVE` | 默认本机 `$HOME/collector_data`；后台保存默认 1 | 核对实际路径与可用空间；续采旧数据显式沿用原路径。`save_queued` 仅表示入队，交班或关机前等保存完成。 |
| `VR_SPEECH`、`VR_START_DELAY_SEC` | 1、3 秒 | 原厂机器人 TTS 和开始倒计时；独立于电脑端向导或管理网页的语音。 |

机器人启动器会直接从 `~/.config/autolife_collector/site.env` 读取 `ROBOT_TYPE` 和 `IMAGE_SOURCE`；当前终端已导出的值或本次命令显式设置优先。若之前覆盖过，运行 `unset ROBOT_TYPE IMAGE_SOURCE` 即可恢复使用站点值。开录前看启动输出中的 `dataset type` 与 `image source`。

开录前决定采样率、关节、相机、action 来源、额外传感器和标注。改变字段、维度、FPS 或来源时换新目录；不要向旧数据里混写不同结构。先用默认严格同步做验收。

要启用补帧，在原启动命令前加 `ALLOW_JPEG_FRAME_FILL=1`。整条没有总次数上限；每路最多连续补 3 行。**所有实际图像与目标时刻**的最早到最晚之差不能超过 3 个帧周期，也不能超过 100 ms。参考路缺帧时仍以本应采样的时刻记录。补帧必须有可比的原始时间戳，不能仅靠接收时刻。

相机断流无法再补时，按 S 保存有效前段或 D 丢弃；DAgger 会保持并保存前段，不标任务结果，不自动交还控制权。没有有效行时不能保存。在 `dataset/annotations/jpeg_repairs/episode_*.json` 查看每路补帧数、最长连续数、原始时间和截断原因。`source_frame_index` 为空表示用到了缓存中此前未写为数据行的真帧，可用 `source_stamp_ns` 识别来源。

## 四种模式：选择入口及操作

**键盘 `keyboard`。** 用终端控制录制；有动作示范时由原厂系统遥操作。下例用三路 RGB、手臂和夹爪。等相机列表和交互提示出现，再按 Enter 开始；S 保存，D 丢弃，F 封口后停留，Q 完成收尾并退出。

```bash
COLLECTOR_MODE=keyboard ACTION_MODE=status_target TASK_TEXT='Pick up the water bottle.' \
bash start_lerobot_official_collect.sh hotel_water
```

**单人遥操作 `vr`。** 头显使用**原厂 App** 连接本站的机器人地址和原厂端口（常见 3000，以站点为准），不打开 8447。确认两手柄已连接。保持双 Grip，短按右 A 倒计时开始，右 B 保存。旧版 JSON 用 Y 丢弃、用原厂界面复位；V3 见下表。终端仍可 Q 退出。下例另外记录头、上腰和深度。

```bash
COLLECTOR_MODE=vr WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 WITH_DEPTH=1 \
TASK_TEXT='Place the towel in the basket.' \
bash start_lerobot_official_collect.sh hotel_towel_rgbd
```

<a id="factory-v3"></a>
**原厂 V3 头显（CS3 v2），单人和子任务模式通用。** 通常不填 `VR_INPUT_TOPIC`。原厂只透传右手 A/B，无需配对；开始前先松开面键。

| 什么时候 | 怎么按 | 松开面键时的结果 |
|---|---|---|
| 录制中、当前条无效或因断流暂停 | 保持双 Grip 握紧，长按右 A 满 2 秒 | 只丢弃当前未保存的 episode，不需再确认，不动已保存数据。 |
| 本条保存或丢弃已确认，且没有后台保存 | 先松开双 Grip、双摇杆回中，在 HOME 或 SYNC 模式长按右 B 满 2 秒 | 请求一次已配置的原厂姿态复位，不开始新一条。 |
| 子任务录制中 | 保持双 Grip，短按 B 或长按 B 满 1 秒 | 分别是标记、提前保存，不是复位。 |

前两行的长按时间用 `VR_V3_HOLD_SEC` 一起调整（默认 2 秒，范围 1–10）。保持 Grip 姿态直到面键松开；中途换握姿、两个面键一起按、跟踪中断或切换模式，手势作废。空闲 ASYNC 会把键值清零，不算松键。长按 A 可能同时显示原厂腕部相机预览；按 B 时保持摇杆回中，避免原厂 B + 左摇杆误触升降。

**可选姿态复位：** 在启动命令前设置 `VR_V3_RESET_REFERENCE="$HOME/.config/autolife_collector/v3_reset_pose_0_367.json"`，替换为本站文件。请现场调试人员提供经核准的 JSON：`robot_suffix`（例如 `"0_367"`）、`robot_model_sha256`（64 位小写十六进制）、`joint_coordinate_space: "sdk_api"`，以及机器人**已独立确认在原厂 ASYNC 复位姿态**时实测的 `joints_pos`。按原厂 `/robot_state_topic_<域>_<机身号>` 的顺序和角度单位，包含 `neck` 3 维、`leg_waist` 4 维、`left_arm` 和 `right_arm` 各 7 维。不能拿任意当前姿态或另一台机器人的数据当基准。不填该参数不影响录制，但不会发送复位运动。发送后若反馈失联，先检查机器人，不要直接重试。

在**机器人终端**可只读预览，以下用 367、域 0 举例：

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/check_teleop.py --robot-id 367 --domain 0 --seconds 30 --show-buttons
```

看右手按压位——A 是 `0x0008`，B 是 `0x0010`；有位姿或触摸不等于按下。这个预览只在内存模拟普通录制，不发送手势命令。

**子任务 `subtask`。** 同一套原厂 App；一个 episode 仍有一个总任务。以有序 JSON 数组写下阶段，先 GL+GR+A 开始。每个动作完成时保持双 Grip，短按并松 B 标记，最后一个标记自动保存。默认确认后 B 要连续松开 2 秒才可再标；长按 B 至少 1 秒再松开能提前保存，未标记尾段留给人工清洗。终端 N 等同标记，S 提前保存，D 丢弃。阶段边界按录制器接受的帧，不等于按键硬件时间。

```bash
COLLECTOR_MODE=subtask TASK_TEXT='Place the towel in the basket.' \
SUBTASKS_JSON='["Pick up the towel with the right hand","Pass it to the left hand","Place it in the basket"]' \
bash start_lerobot_official_collect.sh hotel_towel_stages
```

**DAgger 纠错（`dagger`）。** 先在另一个机器人终端按[网关指南](DAGGER_GATEWAY_zh.md)完成预检并启动模拟网关，保持该终端运行。头显访问 V4 的 HTTPS 端口（默认 8447），不是原厂 App。随后执行以下命令；传感器就绪后自动录制**一条**，无需按开始键：

```bash
COLLECTOR_MODE=dagger ACTION_MODE=joint TASK_TEXT='Pick up the water bottle.' \
  bash start_lerobot_official_collect.sh hotel_water_dagger
```

任一 Grip 可立即接管，双手松开后保持。松开 B 保存成功样本；短按再松开 Y 丢弃，长按 Y 至少一秒再松开保存失败样本。也可在终端输入字母再按回车：`B` 成功、`K` 失败、`S` 或 `Q` 不标记结果并保存、`D` 丢弃。结束的是本条录制，不是常驻网关。

## 保存、续录和多任务

- **保存并不是复位。** `save_queued`/“已暂存”仅表示交给写入器；只有已提交的保存才计数。F 要求先保存或丢弃当前条，然后等后台队列、封口并保持就绪；Q 正常收尾。普通模式的 Q 可能保存当前有效的待处理条目，不要用 Q 代替丢弃。DAgger 的任务失败样本可以有效保存；要丢弃用 `D` 而非 `Q`。终端返回前不关机、不删文件。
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
"$LEROBOT_PY" -m tools.data.extract_first_frames --help
"$LEROBOT_PY" -m tools.data.convert_dataset --help
```

[查看数据、补提首帧及组合导出 joint/EEF 的完整命令](INSTRUCTION_zh.md) · [部署后静止实录验收](NEW_ROBOT_DEPLOYMENT_zh.md#stationary)

[电脑语音](PC_SPEECH_zh.md) · [四路相机会话](CAMERA_SESSION_zh.md) · [JPEG 解码](GPU_JPEG_zh.md) · [RGB 视频编码](GPU_ENCODING_zh.md) · [手柄速查](VR_FEEDBACK.md)
