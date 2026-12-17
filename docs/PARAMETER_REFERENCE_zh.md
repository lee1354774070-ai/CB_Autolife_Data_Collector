# Collector 全参数手册

[English](PARAMETER_REFERENCE.md) · [部署教程](NEW_ROBOT_DEPLOYMENT_zh.md) · [使用教程](COLLECTOR_USAGE_zh.md)

**部署和电脑端启动：** 在电脑的仓库根目录查询选项。

```bash
python3 scripts/deploy_collector.py --help
python3 scripts/start_collection.py --help
```

**录制参数：** 在已部署机器人的仓库根目录执行。第一条帮助列出全部启动参数；在参数名后加 `--help` 只看该项。例如：

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
bash start_lerobot_official_collect.sh --help
bash start_lerobot_official_collect.sh MAX_SYNC_DELTA_SEC --help
python3 scripts/setup_collector_env.py --help
"$LEROBOT_PY" record_lerobot_official.py --max-sync-delta-sec --help
```

**读表：** 环境变量放在 `bash` 前；`task_name [task_text]` 是位置参数。`unset` 表示不设置而非输入这个词，`*`/`auto*` 表示条件默认，不一定能填字面值。开关只写 0/1。下列默认以**统一启动器**为准。最后一列是直接运行 Python 时对应的 CLI；`·` 表示没有或由外层管理，不能把这些 CLI 随意拼在 shell 任务名后。

## 入口、任务和机器人

| 参数 | 启动默认 | 用途与边界 | 录制器 CLI |
|---|---|---|---|
| `COLLECTOR_MODE` | `keyboard*` | keyboard / vr / subtask / dagger。未指定时才按旧 VR_CONTROL/SUBTASKS_JSON 推断。 | · |
| `TASK_NAME` | `mango_pick*` | 帮助中的名字表示第一个位置参数（单一目录名），不是能用 export 设置的变量。DAgger 必填。 | `--task-name` |
| `TASK_TEXT` | `auto` | 写入每条的自然语言指令。优先于第二位置参数，再回退目录名；同目录可按 episode 换总任务。 | `--task-name` |
| `OUTPUT_BASE_DIR` | 机器人上的 `$HOME/collector_data` | 在新装/升级的目录提示中设置：回车用推荐位置，`keep` 沿用当前目录，或填机器人上的绝对路径。不搬动数据，不要求 NAS。显式环境/站点路径优先；输出为 `<父目录>/<任务目录>/dataset`，`logs/` 与 `dataset/` 同级。禁止使用原厂配置目录。 | · |
| `SUBTASKS_JSON` | `[]` | 有序 JSON 字符串数组；显式 subtask 必须非空，其他显式模式不可携带非空计划。 | `--subtasks-json` |
| `ROBOT_ID` | `auto` | 实际机身编号；普通启动器读主机名的数字后缀，无后缀回退 283，DAgger 自身回退 300；新机务必显式填写。 | · |
| `ROBOT_TYPE` | 站点值，否则 `autolife_s3` | 显式环境变量优先于站点配置。S2 使用 `autolife_s2`。续录时必须与 `meta/info.json` 完全一致；录制默认值不用于选择 DAgger 控制机型。 | `--robot-type` |
| `ROS_DOMAIN_ID` | `0` | 与原厂发布端一致的 DDS 域，也用于话题后缀；不是机器人编号。 | · |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | 本机 ROS 中间件，需与原厂兼容；DAgger 固定使用 CycloneDDS。 | · |
| `COLLECT_CYCLONEDDS_URI` | `auto` | 采集器专用 CycloneDDS XML/路径，优先于 CYCLONEDDS_URI；都未设时采集器使用本机回环。 | · |
| `CYCLONEDDS_URI` | `auto` | 继承的 CycloneDDS 配置；供 ROS 工具及未设置专用 URI 的录制器使用。 | · |
| `LEROBOT_PY` | `/home/ubuntu/miniconda3/envs/lerobot/bin/python` | 采集解释器绝对路径；需 ROS Python、LeRobot、数据/视频依赖；ALSHM 另需原厂 SDK。 | · |
| `ROBOT_PY` | `/home/ubuntu/miniconda3/envs/robot_env/bin/python` | 原厂 VR 辅助、桥和可选相机生产者解释器。与采集环境是两种角色。 | · |

## 关节、位姿和手部传感器

| 参数 | 启动默认 | 用途与边界 | 录制器 CLI |
|---|---|---|---|
| `WITH_HEAD` | `0 / DAgger 1` | 追加颈部 Roll/Pitch/Yaw 三维；不是相机开关。 | `--with-head` |
| `WITH_UPPER_WAIST` | `0 / DAgger 1` | 只加上腰俯仰/旋转两维，不加腿；与 WITH_WAIST 互斥。 | `--with-upper-waist` |
| `WITH_WAIST` | `0` | 追加腿踝、腿膝、腰俯仰/旋转共四维。当前 DAgger 要求 0。 | `--with-waist` |
| `WITH_DEPTH` | `0` | 在三路 RGB 外保存头部深度视频；需要深度流和高位深编码。 | `--with-depth` |
| `WITH_EEF_STATE` | `0` | 给 observation.state 追加实测双臂位姿14维：每手 XYZ 米、XYZW 四元数。 | `--with-eef-state` |
| `WITH_EEF_ACTION` | `0` | 给 action 追加目标双臂位姿14维；不用 state/FK 代替；DAgger 的 EEF 部分训练 mask 为 0。 | `--with-eef-action` |
| `STATE_EEF_TOPIC` | `/topic_arm_current_robot_eef_pose_<domain>_<id>` | 实测位姿报告话题；覆盖时须保持相同坐标系和单位。 | `--state-eef-topic` |
| `ACTION_EEF_TOPIC` | `/topic_arm_target_robot_eef_pose_<domain>_<id>` | 目标位姿报告，不是 VR 手柄轨迹。 | `--action-eef-topic` |
| `ACTION_MODE` | 常规 `status_target`；DAgger `joint` | 原厂模式取状态包上报的关节目标及夹爪实测值，DAgger 取显式控制指令。末端位姿字段另用 `WITH_EEF_STATE`、`WITH_EEF_ACTION` 开启。 | `--action-mode` |
| `WITH_FORCE` | `0` | 录双侧 HangKai 六维力，需 SDK 3.x 对应读接口和实时测量。 | `--with-force` |
| `WITH_TACTILE` | `0` | 录双侧 Agile 触觉点及状态，同步到参考图像；不控制夹爪。 | `--with-tactile` |
| `TACTILE_EVENT_THRESHOLD_N` | `unset` | 正数 N；须 WITH_TACTILE=1，单手最大触点法向力达阈值时记事件和时间差，不停爪。 | `--tactile-event-threshold-n` |
| `GRIPPER_TACTILE_LIMIT_N` | `unset` | 请求真实夹爪限力（正数 N）。未核验单手取消/保持的控制器拒绝开录；不能作为纸杯安全保证。 | `--gripper-tactile-limit-n` |

## 相机、同步与启动等待

| 参数 | 启动默认 | 用途与边界 | 录制器 CLI |
|---|---|---|---|
| `COLLECT_FPS` | `30` | 数据集帧率（Hz），同时校验参考帧间隔；不修改硬件相机帧率。 | `--fps` |
| `IMAGE_SOURCE` | 站点值，否则 `auto*` | 可设置 `shm`、`alshm` 或 `ros`（不是字面值 `auto`）。显式设置优先于站点配置；两处都未设时才探测头部 ALSHM 标记，找不到则使用旧 SHM。 | `--image-source` |
| `IMAGE_POLL_FPS` | `120 / DAgger 60` | 读取共享内存的轮询 Hz；只缓存新发布的帧，不等于录制 FPS。 | `--image-poll-fps` |
| `JPEG_DECODER` | `auto` | auto 启动探针优先 nvjpeg、失败可退 opencv；显式 nvjpeg/opencv 固定后端；strict_cpu 需构建严格 libjpeg 检查器。ROS 已解码。 | `--jpeg-decoder` |
| `JPEG_DEVICE` | `cuda:0` | nvJPEG 的 CUDA 设备；与 MP4 编码器无关。 | `--jpeg-device` |
| `ALLOW_JPEG_FRAME_FILL` | `0` | 1 对所有相机（含参考路及配对 RGB-D）的坏 JPEG、错位、跳帧用过去真帧补。整条不限次数，每路连续最多 3 行；整行时间跨度 ≤ min(3/FPS, 0.1 秒)。记录帧号和有符号时间差，不改变 state/action 时刻。 | `--allow-jpeg-frame-fill` |
| `SYNC_REFERENCE_CAMERA` | `hand_left*` | 参考路必须活跃；不指定优先左手、否则首个活跃相机。常用 hand_left、hand_right、rgbd_head_color，启用深度可选 rgbd_head_depth。 | `--sync-reference-camera` |
| `MAX_SYNC_DELTA_SEC` | `0.03` | 参考时间与其他流配对的最大时间差（秒）；不是启动超时。 | `--max-sync-delta-sec` |
| `MAX_IMAGE_AGE_SEC` | `0.15` | 图像最大新鲜度（秒）；不同于通道间匹配误差。 | `--max-image-age-sec` |
| `MAX_STATE_AGE_SEC` | `0.15` | 状态/插值样本过旧时拒绝，用秒表示。 | `--max-state-age-sec` |
| `MAX_STATE_INTERPOLATION_GAP_SEC` | `0.05` | 用于插值的相邻状态的最大跨度（秒）。 | `--max-state-interpolation-gap-sec` |
| `MAX_ACTION_HOLD_SEC` | `0.5` | 因果目标的最大保持时间（秒）；不使用未来命令。 | `--max-action-hold-sec` |
| `MAX_FRAME_INTERVAL_ERROR_RATIO` | `0.45` | 参考帧间隔相对 1/FPS 的最大误差比例；不是计算一帧的超时。 | `--max-frame-interval-error-ratio` |
| `SYNC_IMAGE_BUFFER_SIZE` | `16` | 每路图像 FIFO 的帧数，至少 2；溢出不静默覆盖正在录制的条目。 | `--sync-image-buffer-size` |
| `SYNC_SIGNAL_BUFFER_SIZE` | `64` | 状态和动作缓存的样本数，至少 2，用于插值和因果匹配。 | `--sync-signal-buffer-size` |
| `MIN_CAMERAS` | `3 / RGB+D 4` | 默认全部选中相机；不要为绕过缺流而降低，DAgger 不允许放宽。 | `--min-cameras` |
| `START_HAND_PRODUCER` | `auto*` | 只能填 0/1。原厂在发布时设 0；旧接口未检出设备占用时可能启动备用生产者，ALSHM/DAgger 强制 0。 | · |
| `CAMERA_ONLY` | `0` | 1 仅头部 RGB 的链路诊断，允许 state 回退，仍需关节；不是训练模式，DAgger 拒绝。 | · |
| `FALLBACK_ACTION_TO_STATE` | `0` | 链路调试缺显式目标时允许使用 state，正式专家数据不要开；DAgger 禁用。 | `--fallback-action-to-state` |
| `STATE_READY_TIMEOUT_SEC` | `10 / ALSHM 25` | 等待完整关节状态/进程导入的秒数；在相机准备之前。 | `--state-warmup-sec` |
| `CAMERA_WARMUP_SEC` | `10` | 等待请求相机提供有效帧的秒数；底层 Python 直接运行默认 3。 | `--camera-warmup-sec` |
| `CAMERA_DETECTION_TIMEOUT_SEC` | `15 / 45` | 外层等相机及数据集初始化。非 CPU 视频后端，或非 ROS 且 JPEG 后端不是 opencv 时默认 45 秒，否则 15。 | · |

## 保存、暂存与视频编码

| 参数 | 启动默认 | 用途与边界 | 录制器 CLI |
|---|---|---|---|
| `BACKGROUND_SAVE` | `1` | 1 持久化后台队列，最多两条待提交；0 同步保存。暂存不是成功；F/Q 等待完成。 | `--background-save` / `--no-background-save` |
| `MIN_FREE_DISK_GB` | `2` | 剩余磁盘下限（GiB）；还需预留编码空间。 | `--min-free-disk-gb` |
| `MAX_EPISODE_TEMP_GB` | `0` | 单条临时数据预算（GiB），0 只关闭此项上限，其他保护仍生效。 | `--max-episode-temp-gb` |
| `MAX_EPISODE_SECONDS` | `600` | 单条最长时长（秒），到限使其无效，不是自动成功保存。 | `--max-episode-seconds` |
| `IMAGE_WRITER_MAX_PENDING` | `64` | 所有相机合计待处理写图任务上限。 | `--image-writer-max-pending` |
| `IMAGE_WRITER_MAX_MB` | `256` | 待处理原始图像预算（MiB），不是进程总内存。 | `--image-writer-max-mb` |
| `IMAGE_WRITER_THREADS` | `4 / DAgger 2` | 写原始图像的线程数；0 同步，过高会争抢 CPU/磁盘。 | `--image-writer-threads` |
| `COLLECT_VCODEC` | `h264` | RGB 输出编码器；硬件后端要求 h264。 | `--vcodec` |
| `VIDEO_ACCELERATOR` | `cpu` | RGB 保存后端：cpu、nvenc、vaapi、auto；auto 启动时探测，显式硬件不可用则失败。不加速深度或实时 JPEG。 | `--video-accelerator` |
| `VIDEO_FFMPEG_BIN` | `ffmpeg` | 硬件 RGB 编码使用的 FFmpeg 程序或绝对路径。 | `--video-ffmpeg-bin` |
| `VIDEO_HW_DEVICE` | `/dev/dri/renderD128` | VAAPI 渲染设备，需要权限；NVENC 不使用。 | `--video-hw-device` |
| `VIDEO_HW_QP` | `23` | 硬件 H.264 固定 QP（0 为高质量，范围 0–51）；不是 CPU CRF。 | `--video-hw-qp` |
| `VIDEO_ENCODING_TIMEOUT_SEC` | `600` | 硬件编码子进程的上限（秒/相机）；不限制实时采集每帧时间。 | `--video-encoding-timeout-sec` |
| `VIDEO_CRF` | `unset` | 可选 CPU RGB 质量值；不要与硬件后端混用。 | `--video-crf` |
| `VIDEO_PRESET` | `unset` | 可选 RGB 编码速度/压缩档位；档名取决于编码器，不用于硬件路径。 | `--video-preset` |
| `VIDEO_GOP` | `unset` | RGB 关键帧间隔（帧）；不设置时后端决定，硬件路径默认 2。 | `--video-gop` |
| `ENCODER_THREADS` | `2 / DAgger 1` | 限 CPU 编码/GPU 路径的输入解码线程；与采集线程分开。 | `--encoder-threads` |
| `ENCODER_QUEUE_MAXSIZE` | `30` | LeRobot 编码待处理批次，不是图像 FIFO。 | `--encoder-queue-maxsize` |
| `DEPTH_VCODEC` | `hevc` | 深度视频编码器，须支持本项目的 12 位深度路径。 | `--depth-vcodec` |
| `DEPTH_MIN` | `0.05` | 深度量化下界（米），不是相机近裁剪设置。 | `--depth-min` |
| `DEPTH_MAX` | `10.0` | 量化上界（米），应大于 DEPTH_MIN。 | `--depth-max` |
| `DEPTH_SHIFT` | `3.5` | 对数量化平移系数，影响距离精度分布，不是位姿偏移。 | `--depth-shift` |
| `DEPTH_USE_LOG` | `1` | 1 对数量化；0 关闭对数模式。 | `--depth-use-log` / `--no-depth-use-log` |
| `DEPTH_ENCODER_THREADS` | `2` | x265 深度编码并发，1–64；不改变量化语义。 | `--depth-encoder-threads` |
| `BATCH_ENCODING_SIZE` | `1` | 事务提交只允许 1，不可设大来合并多个 episode。 | `--batch-encoding-size` |
| `STREAMING_ENCODING` | `0` | 事务写入必须为 0；1 会被拒绝。 | `--streaming-encoding` |
| `VIDEO_FILES_SIZE_IN_MB` | `unset` | LeRobot 视频分段大小参数（MB），不合并已提交的 episode。 | `--video-files-size-in-mb` |
| `DATA_FILES_SIZE_IN_MB` | `unset` | LeRobot Parquet 分段大小参数（MB），不向历史已提交文件追加。 | `--data-files-size-in-mb` |

## 单人、子任务与线程

| 参数 | 启动默认 | 用途与边界 | 录制器 CLI |
|---|---|---|---|
| `VR_CONTROL` | `0*` | 旧版手柄开关；优先显式选择 COLLECTOR_MODE，不叠加矛盾设置。 | · |
| `VR_START_DELAY_SEC` | `3` | 按 A 后倒计时（0–30 秒），B/Y 或丢失输入取消。 | · |
| `VR_V3_HOLD_SEC` | `2` | 仅 CS3，范围 1–10 秒。握住双 Grip 长按 A 丢弃当前条；已保存/丢弃后松开双 Grip 长按 B 请求复位。松开面键时只执行一次。 | · |
| `VR_V3_RESET_REFERENCE` | 不设置 | 本机经核准的 SDK 复位姿态 JSON；不设置不影响录制，但不会复位运动。见[文件字段](COLLECTOR_USAGE_zh.md#factory-v3)。 | · |
| `VR_A_LONG_PRESS_SEC` | `1` | 历史变量名：实际是子任务 B 的长按阈值（0.2–10 秒），松开后提前保存。 | · |
| `VR_SUBTASK_B_REARM_SEC` | `2` | 标记确认后 B 需连续松开多少秒；重复按重计时，不影响终端 N。 | · |
| `VR_SPEECH` | `1` | 用当前机器人 TTS 服务播报；0 静音，不改系统音量。 | · |
| `VR_DEBUG_INPUT` | `0` | 1 打印原始 Grip/面键诊断，排障后关闭。 | · |
| `VR_INPUT_TOPIC` | `auto` | `vr` 和 `subtask` 每次只使用一路原厂输入：旧版 JSON（`/control_topic_<domain>_<id>`）或 CS3 v2（`/control_v3_snapshot_<domain>_<id>`）。指定话题可锁定该路；这里不是头显网址。 | · |
| `VR_RESET_PREFIX` | `/openarmx_teleop_vr_306_v4` | 只给具备受保护复位服务的兼容 V4；原厂模式 X 不能靠改前缀实现复位。 | · |
| `CONTROL_ACK_TIMEOUT_SEC` | `300` | 等控制回执的秒数；超时代表结果未知，勿重发或强杀编码程序。 | · |
| `OMP_NUM_THREADS` | `1*` | 未设时限制 OpenMP 线程，DAgger 隔离录制固定 1。 | · |
| `MKL_NUM_THREADS` | `1*` | 未设时限制 MKL 数学库线程，DAgger 隔离录制固定 1。 | · |
| `OPENBLAS_NUM_THREADS` | `1*` | 未设时限制 OpenBLAS 线程，DAgger 隔离录制固定 1。 | · |

## DAgger 与站点集成

| 参数 | 启动默认 | 用途与边界 | 录制器 CLI |
|---|---|---|---|
| `DAGGER_ROBOT_PROFILE` | 从 ROBOT_TYPE 解析 | 审核过的 s2_v2_2 或 s3_v3_1，与机身编号无关。 | · |
| `DAGGER_ROBOT_DESCRIPTION_ROOT` | 站点 S3 原厂 SDK 描述目录 | 目录内须有经审核的 `urdfs/robot_v3_1.urdf` 和 `srdfs/robot_v3_1.srdf`；S2 使用随附模型。仅在 S3 的安装路径不同时覆盖。 | · |
| `DAGGER_DEPENDENCY_ROOT` | `vendor/` | 网关使用的 V4 依赖根目录；仅在站点另行提供配套安装时覆盖。 | · |
| `HG_DAGGER_RECORDER_CPUS` | `auto` | DAgger 录制线程 CPU 亲和性，例 12-19 仅用于已核实布局；其余按可用核选择，不应挤占控制进程。 | · |
| `DAGGER_GATEWAY_BIND`, `DAGGER_GATEWAY_PORT` | 127.0.0.1:8756 | 外部动作入口。默认使用回环或 SSH 转发。 | · |
| `DAGGER_GATEWAY_TOKEN_FILE` | ~/.config/autolife_collector/publisher.token | 发布者密钥。仅账户可读写。 | · |
| `DAGGER_GATEWAY_CERT`, `DAGGER_GATEWAY_KEY` | 未设置 | 非回环监听必须配置 TLS 证书和私钥。 | · |
| `DAGGER_WEB_PORT` | `8447` | V4 HTTPS 端口，范围 1–65535；不是原厂 App 端口。 | · |
| `DAGGER_ROS_PY` | `/usr/bin/python3` | ROS 监督器/桥接和 attach 的解释器。 | · |
| `DAGGER_VR_PY` | `/home/ubuntu/ros2_ws/venvs/openarmx_v4_placo/bin/python` | 审核过的增量遥操作/Placo 环境，位置随现场部署。 | · |
| `DAGGER_WEB_PY` | `/home/ubuntu/ros2_ws/venvs/hg_dagger_web/bin/python` | HTTPS/WebXR 服务解释器。 | · |

## 其他可配置入口（未必收录于启动器帮助）

| 参数 | 启动默认 | 用途与边界 | 录制器 CLI |
|---|---|---|---|
| `MOTION_LOCK_FILE` | `/tmp/lerobot_robot_<domain>_<id>.motion.lock` | 录制和受保护复位共用的 advisory lock；同机组件须一致，不要改路径绕过锁。 | `--motion-lock-file` |
| `HG_DAGGER_ROBOT_ID` | `unset` | 仅 source_ros_env.sh 的历史编号覆盖；新机使用 ROBOT_ID，并在 source ROS 后加载站点配置。 | · |

## 仅限 Python 录制器或由启动器生成的参数

这些选项用于调试和受控集成，不是环境变量。上表已列的选项不再重复。直接 Python 入口默认值与 shell 可能不同，例如 `--min-cameras` 为 1、`--camera-warmup-sec` 为 3，不会自动补上 shell 的锁、FIFO、相机探测和退出管理。

| CLI | 底层默认 | 说明 |
|---|---|---|
| `-h` / `--help` | `print/exit` | 显示全部帮助；某选项后接 --help 仅显示该项。 |
| `--output-dir` | `required` | 含 meta 的 dataset 根目录；统一入口自动组装。 |
| `--repo-id` | `auto` | 新数据集标识；启动器用 local/目录名。 |
| `--duration` | `unset` | 自动录制秒数；手动/FIFO 交互保持未设置。 |
| `--camera` | `3 RGB` | 选择 RGB 相机，可重复；ROS 支持 name=/topic。 |
| `--depth-camera` | `unset` | 选择深度相机，可重复；指定即启用深度。 |
| `--standard-camera-resolution` | `off` | 等比缩放填充到 640×480；普通 shell 自动使用。 |
| `--state-topic` | `/topic_arm_whole_body_and_gripper_current_joints_status_<domain>_<id>` | 完整的原厂状态报文话题。 |
| `--action-arm-topic` | `/topic_arm_whole_body_target_joints_position_<domain>_<id>` | 显式关节目标命令；DAgger 用已审核代理。 |
| `--action-gripper-topic` | `/topic_arm_gripper_target_joints_position_<domain>_<id>` | 显式夹爪目标命令；DAgger 用已审核代理。 |
| `--state-ready-file` | `unset` | 首个完整状态包后写入就绪标记，供启动器等待。 |
| `--control-fifo` | `unset` | 接收开始、标记、保存、丢弃、封口和退出的本机 FIFO。 |
| `--status-file` | `unset` | 命令回执 JSON 文件。 |
| `--episode-event-file` | `unset` | 保存、丢弃、失效等异步事件通知文件。 |
| `--dagger` | `off` | 写纠错来源和掩码，需要配套代理；不等于启动控制系统。 |
| `--dagger-start-timeout-sec` | `30` | DAgger 启动后等首条动作/标签屏障的秒数。 |

## 环境安装器、DAgger 命令行与其他工具

**电脑端采集向导**（`python3 scripts/start_collection.py --help`）只启动已部署的 Collector，不负责安装。`--host`、`--user`、`--port`、`--identity` 指定 SSH 目标；`--mode`、`--dataset`、`--task`、`--subtasks-json` 预填模式、数据目录名和任务。可重复使用 `--set NAME=VALUE` 设置帮助中列出的传感器开关、帧率、后台保存或机器人 TTS。`--mute` 只关闭本地语音，`--test-speech` 只在电脑试听，不连机器人。[逐步用法](COLLECTOR_USAGE_zh.md#workstation)。

**电脑端部署向导**（`python3 scripts/deploy_collector.py --help`）有自己的参数；请勿将这些选项传给录制启动器。

S3 安装和升级时自动[检查腕部 USB 接线](NEW_ROBOT_DEPLOYMENT_zh.md#wrist-ports)，无需另传拓扑参数。`(yes/skip) [skip]` 回车仅跳过补充规则。`connect` 和 `--check-teleop` 不配置串口。

| 向导选项 | 默认或提示 | 功能 |
|---|---|---|
| `--check-teleop` | 关闭 | 已安装机器人单独只读检查遥操信号，不必真实操作，不安装、不登记密钥、不录制、不发送动作。 |
| `--teleop-seconds` | `5` | 安装、升级后或单独自检的观察秒数，取 1–30；仅 SSH 的 `connect` 不检查 ROS。 |
| `--mode` | 自动 | 新机安装；老机 `connect/keep/main/other/exit`，回车仅 SSH。显式 `upgrade` 时选 `keep/main/other/exit`；`other` 按编号列出分支。只做快进，切换验证后才删原机器人本地分支名。 |
| `--backend` | 站点配置或 `auto` | 电脑端向导：实测 GPU 解码，必要时自动准备独立环境。`nvjpeg` 必须通过 GPU 验证，`cpu` 则使用 CPU。与视频编码器无关。 |
| `--host` | 询问地址 | 机器人的 IP/DNS，可合写 `[user@]host[:port]`，IPv6 指定端口须加方括号。 |
| `--robot-id` | 从主机名后缀核对，缺失才问 | 可显式指定机身编号用来交叉核实。 |
| `--user`、`--port` | `ubuntu`、`22` | 可选非 root 帐号和 SSH 端口；密码仅由 OpenSSH 提示。 |
| `--identity` | `~/.ssh/id_ed25519` | 本地私钥路径；确认后缺失则生成，只上传公钥。 |
| `--conda` | 探测 | 非标准安装时填机器人上 Conda **可执行文件**路径。 |
| `--advanced` | 关 | 逐项复核技术参数；最终确认时也可输入 `edit`，再选 `settings`。新装和升级都会询问录制目录，无需此选项。 |
| `--shell` | 关 | 验证后在同一终端进入机器人；`exit` 返回。 |
| `--dry-run` | 关 | 离线预览流程，不连接、不写文件，不代表真机验证。 |
| `--prepare-key` | 关 | 只在电脑生成（如缺失）并显示 SSH 公钥、指纹，不连接机器人。可搭配 `--identity`，不与 `--dry-run` 同用。 |
| `-h`、`--help` | 关 | 查看部署向导用法后退出。 |

**机器人端环境安装器**（`python3 scripts/setup_collector_env.py`）的参数如下：

| 安装器选项 | 默认 | 功能 |
|---|---|---|
| `--name` | `collector` | Conda 环境名，只选位置；不要向原厂环境安装。 |
| `--backend` | `auto` | `auto / cpu / nvjpeg` 选择依赖及验证后端，与运行时两个编解码开关独立。 |
| `--package-access` | 询问 | `site` 按站点策略允许下载；全新公开 conda-forge 环境可选官方/清华，缺失的 Torch wheel 可选官方/南大。`offline` 只用本地缓存和 wheel。 |
| `--clone` | 不设置 | 按名称或绝对路径克隆兼容环境，不修改源。按站点包策略只克隆一次。 |
| `--conda` | 自动查找 | 指定 Conda 可执行文件绝对路径。 |
| `--ros-setup` | `/opt/ros/jazzy/setup.bash` | 安装器检查所 source 的系统 ROS 脚本；不等于更改正式启动器支持的 ROS 版本。 |
| `--dry-run` | 关 | 输出安装计划，不创建或下载。 |
| `--check` | 关 | 只检查已有环境及小型合成数据往返，不连接硬件。 |
| `--resume` | 关 | 仅重试本安装器留下且参数相同的环境，有完整创建回执才跳过克隆；与预览、检查互斥。首次部署失败时，电脑端向导会自动选择恢复方式。 |
| `-h` / `--help` | 关 | 查看该版本实际支持的公开选项。 |

DAgger 的常驻进程和录制会话是两个入口。参见[外部发布者和权限说明](DAGGER_GATEWAY_zh.md)。

其他工具有各自的参数命名空间；查询方法如下，不要把这些选项传给采集启动器。`validate_passive_capture.py` 是特定 S3 配置的被动试录工具，不是任意新机器的通用验收命令；通用流程见部署教程。

```bash
python3 scripts/setup_collector_env.py --help
python3 -m dagger.host --help
python3 -m dagger.session --help
python3 collector_control.py --help
python3 collector_control.py command --help
python3 scripts/validate_passive_capture.py --help
"$LEROBOT_PY" -m tools.data.convert_dataset --help
"$LEROBOT_PY" -m tools.data.extract_first_frames --help
```
