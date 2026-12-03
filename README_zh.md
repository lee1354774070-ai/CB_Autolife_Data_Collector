# 云蝶 AutoLife 数据采集器

[English README](README.md)

| 从哪里开始 / Start here | 中文 | English |
|---|---|---|
| 新电脑、新网络或新机器人：安装、SSH、首次静止录制与验收 | [部署教程](docs/NEW_ROBOT_DEPLOYMENT_zh.md) | [Deployment and acceptance](docs/NEW_ROBOT_DEPLOYMENT.md) |
| 已部署：常用配置、四种模式、按键、保存和续录 | [使用教程](docs/COLLECTOR_USAGE_zh.md) | [Operator guide](docs/COLLECTOR_USAGE.md) |
| 查某个开关、默认值或底层 CLI | [完整参数手册](docs/PARAMETER_REFERENCE_zh.md) | [Parameter reference](docs/PARAMETER_REFERENCE.md) |

**首次部署只用电脑的一个终端。** 连上可达机器人的网络，在电脑执行：

```bash
git clone https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
python3 scripts/deploy_collector.py --shell
```

已有电脑仓库先 `git pull --ff-only`。看到 `Enter your robot's IP address:` 只填 IP（默认帐号 `ubuntu`、端口 `22`）。首次连接核对 SSH 指纹。新机器人直接进入安装预览；已有机器人只选一次 `connect/keep/main/other/exit`：回车仅连接，`keep` 更新当前分支，`main` 切主分支，`other` 列出分支。

**GPU JPEG 不用另开终端安装。** 对有 NVIDIA 显卡的机器人，向导实测 nvJPEG 像素，能用就复用；需要修复时在最终确认后准备独立 GPU 环境。不改原厂环境、不装驱动，也不用 CPU 回退来冒充 GPU 成功。即使未检测到显卡也要强制要求 GPU，可用 `python3 scripts/deploy_collector.py --mode upgrade --backend nvjpeg --shell`。[GPU 修复与失败处理](docs/NEW_ROBOT_DEPLOYMENT_zh.md#gpu-repair)。

缺少 Torch 包时，原命令会[在机器人上自动比较官方源和南京大学镜像的实际下载速度](docs/ENVIRONMENT_SETUP_zh.md#torch-downloads)，不用输入国家或镜像。离线部署不测速。

显式指定 `--mode upgrade` 时提示 `(keep/main/other/exit) [keep]`。切换验证通过后，只删**机器人本地的原分支名**，原提交仍可找回。见[老机升级与分支选择](docs/NEW_ROBOT_DEPLOYMENT_zh.md#existing-robot)。

部署成功后会自动只读检查遥操输入，不用戴头显或移动机器人。已安装的机器人也可在电脑端运行 `python3 scripts/deploy_collector.py --check-teleop` 单独重测。`NOT VERIFIED` 不等于安装失败；普通数采仍是终端按 Enter 开始。

**首次部署中断了？** 在电脑端执行 `git pull --ff-only`，再运行原命令 `python3 scripts/deploy_collector.py --shell`。若 Conda 已完成克隆，向导会接着修复采集副本，包括 367 遇到的 TorchAudio 和 Streamlit/PyArrow 冲突，不用删除环境或数据。`Package access: SITE` 表示确认后复用缓存、缺包才下载；`OFFLINE` 表示绝不联网补包，不会先故意做一次失败的离线克隆。见[部署失败怎么恢复](docs/NEW_ROBOT_DEPLOYMENT_zh.md#clone-recovery)。

看到 `Is this the target robot? (yes/edit/exit) [yes]:` 时，核对上面显示的主机名、机身编号和 SSH 地址。**回车或 `yes` 表示确认**；`edit` 可更换目标或修改部署设置；`exit` 取消。这与首次 SSH 连接时核对指纹是两个不同的步骤。

**新机不需要 NAS。** 默认复用机器人上的 `$HOME/collector_data`，不存在则在确认后创建；预览中可查看实际分区和可用空间。不会自动选用原厂配置目录或用途不明的挂载。老机升级保留原数据位置。

**部署结果：** `COLLECTOR DEPLOYMENT SUCCESSFUL` 表示指定提交已启用，LeRobot 合成数据读写已通过；失败时显示 `COLLECTOR DEPLOYMENT FAILED`、失败步骤 `Step:` 和原因 `Reason:`。仅 SSH 连通或 pip 安装成功都不等于部署成功。

[每一步怎么填](docs/NEW_ROBOT_DEPLOYMENT_zh.md#wizard) · [新机器人](docs/NEW_ROBOT_DEPLOYMENT_zh.md#new-robot) · [老机升级](docs/NEW_ROBOT_DEPLOYMENT_zh.md#existing-robot) · [换电脑或网络，仅恢复 SSH](docs/NEW_ROBOT_DEPLOYMENT_zh.md#existing-access) · [部署后验收](docs/NEW_ROBOT_DEPLOYMENT_zh.md#after-install)。

> **S2 / S3 共用 `main` 和同一套采集实现**。S2 默认使用 `autolife_s2`，S3 设置 `ROBOT_TYPE=autolife_s3`。首次录制使用新目录，下次用同一机型、数据配置和帧率启动同一目录即可续采。
> 无需S3专用推理预览或模型转换工具；EEF采集与转换继续保留。DAgger需另行核对机器人型号、控制接口并完成现场验收。

统一入口：`start_lerobot_official_collect.sh`。支持键盘、单人 VR、子任务标注和 DAgger，
输出官方 `LeRobotDataset`。本文先解释参数，再给出各模式的完整用法。

300现场操作请先看 [DAgger使用说明：启动器、按键、结果标签与退出](DAGGER_GUIDE_zh.md)。

DAgger启动器支持按任务选择复位姿态：复用多任务推理计划，服务内X和服务外“全身复位”使用本轮锁定的同一目标。自定义任务需明确选姿态；不会根据指令猜测或回退全局复位。配置、已知限位问题及验收步骤见 [300测试说明](ROBOT300_TESTING_zh.md)。

- [1. 参数设置与默认值](#parameters)
- [2. 环境准备](#setup)
- [3. 模式与遥操作版本对照](#modes)
- [4. 键盘数采](#keyboard)
- [5. 单人 VR 数采](#vr)
- [6. 子任务数采](#subtask)
- [7. DAgger 纠错数采](#dagger)
- [8. 续录、输出和故障处理](#data)
- [Joint / EEF 数据转换](#conversion)
- [9. 更多说明](#references)

<a id="parameters"></a>
## 1. 参数设置与默认值

参数通过**环境变量**传入，不是在脚本名后追加 `WITH_DEPTH=1`。
下表默认值针对统一入口；DAgger 的差异单独注明。示例中显式设置的值不代表默认值。

```bash
# 只作用于这一次启动；task_name 是保存目录名，TASK_TEXT 是训练任务文本。
WITH_DEPTH=1 COLLECT_FPS=30 TASK_TEXT="Pick up the water bottle." \
bash start_lerobot_official_collect.sh pick_water

# 当前终端后续启动都使用此设置；结束后可以 unset。
export WITH_DEPTH=1
# unset WITH_DEPTH
```

**切换模式时先 `unset VR_CONTROL SUBTASKS_JSON ACTION_MODE`，再填写新模式的参数。**
`export` 的值会一直保留在当前终端；关节、深度开关建议在每次启动命令中显式写出，
避免上一场采集的设置被带入下一场。开关使用 `0` / `1`，不要写 `true` / `false`。

### 1.1 录制内容：深度、头部、腰部、末端位姿

默认录制 **14维手臂 + 2维夹爪 + 三路 RGB**。头部、腰部和深度均为可选扩展。

| 参数 | 通用默认值 | 功能及限制 |
|---|---:|---|
| `WITH_DEPTH` | `0` | `1` 增加 `rgbd_head_depth`，不增加关节维度。保存原生深度视频，不是将深度伪彩色当 RGB。需要相应 SHM 流及支持深度编码的 LeRobot。 |
| `WITH_HEAD` | `0` | `1` 追加 `neck_roll, neck_pitch, neck_yaw`，共3维。 |
| `WITH_UPPER_WAIST` | `0` | `1` 仅追加 `waist_pitch, waist_yaw`，即腰部俯仰、旋转；**不包含腿部升降相关关节**。 |
| `WITH_WAIST` | `0` | `1` 追加 `leg_ankle, leg_knee, waist_pitch, waist_yaw`，共4维，包含腿部关节。 |
| `WITH_EEF_STATE` | `0` | `1` 在 `observation.state` 的完整 joint 向量后追加双臂实测末端位姿，共14维。不会删除原来的关节/夹爪数据。 |
| `WITH_EEF_ACTION` | `0` | `1` 在 `action` 的完整 joint 向量后追加双臂目标末端位姿，共14维。与 `WITH_EEF_STATE` 独立；不会把实测位姿当成目标。 |
| `STATE_EEF_TOPIC` | `/topic_arm_current_robot_eef_pose_<domain>_<robot>` | 实测位姿报告。覆盖时必须保持相同的机器人坐标系、米、XYZW四元数语义，不能传入控制指令话题。 |
| `ACTION_EEF_TOPIC` | `/topic_arm_target_robot_eef_pose_<domain>_<robot>` | 目标位姿报告。该报告不等于 VR 手柄位姿，也不是本工具根据 joint action 做 FK 算出的位姿。 |
| `ACTION_MODE` | 常规 `status_target`；DAgger `joint` | **键盘、单人VR、子任务数采使用 `status_target`**；**DAgger 使用 `joint`**，由启动器设置并校验。仅保留这两个取值，具体来源见下文。 |

`WITH_UPPER_WAIST=1` 与 `WITH_WAIST=1` **不能同时出现**。
开关控制的是保存哪些维度，不是禁止机器人其余关节运动。

<a id="action-modes"></a>
**Action 来源约定：**

- **常规数采 `keyboard / vr / subtask`：`ACTION_MODE=status_target`。** 默认无需填写。手臂/头/腰取状态包中的控制目标；由于状态包没有独立夹爪目标，两维夹爪取实测位置。
- **DAgger：`ACTION_MODE=joint`。** 启动器自动设置，显式设置为 `status_target` 会报错。使用修改后的V4控制器实际发布的目标位置，经 `/hg_dagger/collector/arm_action` 和 `/hg_dagger/collector/gripper_action` 写入，并保留控制来源、时间戳和训练mask；不回退为实测state。

原厂App能让机器人运动、夹爪支持位置控制，都不等于它会发布独立的身体/夹爪目标位置命令。
非DAgger的底层 `joint` 接口仅保留给已核实命令话题的集成或链路调试，不作为常规数采配置。
不同机器人需核实实际发布话题；原厂遥操作能运动不代表joint命令话题有消息。

关节模式的 state/action 顺序固定为：左臂7维 → 右臂7维 → 左夹爪 → 右夹爪 →
可选头部3维 → 可选上腰2维或完整腰腿4维。具体名称见 [robot_schema.py](robot_schema.py)。

| 录制组合 | `WITH_HEAD` | `WITH_UPPER_WAIST` | `WITH_WAIST` | state/action维度 |
|---|---:|---:|---:|---:|
| 手臂+夹爪 | 0 | 0 | 0 | 16 |
| 手臂+夹爪+头 | 1 | 0 | 0 | 19 |
| 手臂+夹爪+上腰 | 0 | 1 | 0 | 18 |
| 手臂+夹爪+完整腰腿 | 0 | 0 | 1 | 20 |
| 手臂+夹爪+头+上腰 | 1 | 1 | 0 | 21 |
| 全量关节，含腿部 | 1 | 0 | 1 | 23 |

每个组合都可另加 `WITH_DEPTH=0/1`。**当前 DAgger 的关节控制只接受21维组合**，不是23维。
EEF 是录制扩展，不改变 DAgger 模型输入、控制命令或接管逻辑。
新建数据集后，改变关节、EEF开关、相机、深度、action格式或标注字段时，应换新目录，不能直接追加到旧 schema。

#### EEF 使用前提

两个开关独立为state/action追加14维：左臂XYZ+XYZW、右臂XYZ+XYZW。
位置为机器人坐标系下的米，姿态为单位四元数；14维不含夹爪，夹爪仍在joint前缀。
16/21/23维joint分别变为30/35/37维；未开启的一侧向量不变。

需要持续更新的实测/目标位姿报告；缺失时拒绝初始化，过旧或无法同步时整条作废。
不会用零、FK或实测state替代缺少的目标。旧15维 `ACTION_MODE=eef` 已移除；
使用追加开关录制后，再通过[离线转换](#conversion)导出纯EEF或混合表示。
新数据集的 `meta/collector_schema.json` 记录来源和索引，不能按向量宽度猜测旧数据含义。

**DAgger追加的14维EEF action训练mask固定为0**：joint命令来源不能证明独立EEF报告的专家身份。
EEF纠错训练需单独核实和标注来源。混合state/action、四元数也不能直接套用逐维相减的relative action。

### 1.2 模式、任务和保存位置

| 参数 | 默认值 | 功能及用法 |
|---|---|---|
| `COLLECTOR_MODE` | 无旧参数时为 `keyboard` | 显式选择 `keyboard / vr / subtask / dagger`。推荐每次写出，不依赖旧开关自动推断。 |
| `task_name` | 普通模式 `mango_pick`；DAgger必填 | 脚本后的第一个位置参数，决定任务目录名和 `local/<task_name>` repo-id。建议只用字母、数字、下划线，不放斜杠。 |
| `TASK_TEXT` | 第二个位置参数，否则为 `task_name` | 写入数据的自然语言总任务。设置该环境变量时优先使用它，含空格的文本加引号。不是保存目录名。 |
| `OUTPUT_BASE_DIR` | `$HOME/collector_data` | 机器人本地数据父目录；显式站点配置优先。数据在 `<OUTPUT_BASE_DIR>/<task_name>/dataset`，日志在同级 `logs/`。不要选原厂配置分区。 |
| `SUBTASKS_JSON` | `[]` | 有序子任务文本数组，例如 `'["右手拿起毛巾","双手交接","左手放下"]'`。显式 `subtask` 模式必填非空数组，其他显式模式不能携带非空计划。 |
| `VR_CONTROL` | 旧入口默认0 | 旧版兼容开关。指定 `COLLECTOR_MODE` 后不必再设置；冲突时启动器会拒绝运行。 |

### 1.3 帧率、相机与同步

| 参数 | 默认值 | 功能及调整影响 |
|---|---|---|
| `COLLECT_FPS` | `30` | 数据集目标帧率，单位帧/秒；还用于检查参考帧间隔。**不会修改硬件相机帧率**，也不能靠改数值解决源流卡顿。 |
| `IMAGE_SOURCE` | `shm` | `shm` 直接读共享内存；`ros` 启动 SHM→ROS 图像桥后订阅。检测到新版 SDK 3.x 相机时自动选 `alshm`，直接读取 RGB-D 和手部 JPEG，要求 LeRobot 环境可导入原厂 SDK。 |
| `JPEG_DECODER` | `auto` | SHM录制默认优先使用NVIDIA nvJPEG；启动探针失败才回退OpenCV。`nvjpeg`强制GPU，不可用即拒绝启动；`opencv`强制CPU。ROS图像已在上游解码，`auto/opencv`不初始化CUDA，显式`nvjpeg`被拒绝。详见[使用与实测](docs/GPU_JPEG_zh.md)。 |
| `JPEG_DEVICE` | `cuda:0` | JPEG解码使用的CUDA可见设备，不控制保存时的视频编码器。 |
| `IMAGE_POLL_FPS` | 普通 `120`；DAgger `60` | SHM metadata轮询频率，不是录制帧率。新源时间戳才读入图像 FIFO；提高轮询率不能提高相机实际 FPS，反而会增加CPU开销。 |
| `SYNC_REFERENCE_CAMERA` | 活跃的 `hand_left`，否则首个活跃相机 | 时间基准。可填 `hand_left`、`hand_right`、`rgbd_head_color`，开深度后也可选活跃的 `rgbd_head_depth`。换基准仍须匹配其他相机，不是忽略它们。 |
| `MAX_SYNC_DELTA_SEC` | `0.03` 秒 | 非参考相机与参考帧允许的最大时间差，即默认30ms；也参与等待/动作新鲜度判断。关节插值跨度及action保持另有下列独立限制。 |
| `ALLOW_JPEG_FRAME_FILL` | `0` | 四种模式共用；`1` 允许每条 episode 隔离一个非参考 RGB 相机坏 JPEG。可核实同次原始 JPEG 时优先使用原帧；否则只允许上一行同相机真实图像，早于参考 0–40 ms。参考帧、深度、连续坏帧、无法定位的解码故障仍作废。 |
| `MAX_IMAGE_AGE_SEC` | `0.15` 秒 | 图像接收后的最大允许年龄，用于判定旧帧和相机停流；不是跨相机同步误差。 |
| `MAX_STATE_AGE_SEC` | `0.15` 秒 | joint 和可选 EEF state 接收后的新鲜度限制；限制插值端点过旧及状态流停滞。 |
| `WITH_FORCE` | 0 | 设为 1 录制双侧 HangKai 六维力。需要对应 SDK 3.x 共享内存实时出帧。 |
| `WITH_TACTILE` | 0 | 设为 1 录制双侧 Agile 触觉。当前兼容每手两个传感器、每个 4 点的布局。 |
| `TACTILE_EVENT_THRESHOLD_N` | 不设置 | 只读标注：每手最大单触点法向力达到此阈值时，关联参考相机帧。单位 N，要求 `WITH_TACTILE=1`，不控制夹爪。 |
| `GRIPPER_TACTILE_LIMIT_N` | 不设置 | 要求闭合时限制**每手最大单触点法向力**（N），必须是有限正数。**当前原厂控制器尚无已验证的单手取消闭合并保持接口；指定此参数会拒绝开录，不会退回无限力录制。** 不设置则维持原来的数采行为。 |
| `MAX_STATE_INTERPOLATION_GAP_SEC` | `0.05` 秒 | joint/EEF state 插值的前、后两个样本之间最大跨度。扩大后可跨更长缺口插值，但时间准确性下降。 |
| `MAX_ACTION_HOLD_SEC` | `0.5` 秒 | 参考时刻前最近一条有效目标最多保持多久；不使用未来命令作为当前帧标签，也不是允许无新指令无限续录。 |
| `MAX_FRAME_INTERVAL_ERROR_RATIO` | `0.45` | 参考帧间隔相对 `1/COLLECT_FPS` 的最大误差比例，取值大于0、小于1。30FPS下允许约18.3～48.3ms；不是每帧代码运行超时。 |
| `SYNC_IMAGE_BUFFER_SIZE` | `16` | **每路相机**的图像 FIFO 上限，单位帧，至少2；录制时溢出使当前episode无效。增大占用更多内存，不能修复源流缺帧或长期处理落后。 |
| `SYNC_SIGNAL_BUFFER_SIZE` | `64` | 各状态/action时间缓存容量，单位样本，至少2；用于插值及因果目标匹配，不是图像队列。 |
| `MIN_CAMERAS` | 所选相机全部：RGB为3，带depth为4 | 启动时至少有多少路有效相机。不要为了绕过缺流而调低；可能改变实际录制 schema。DAgger不允许低于所选路数。 |
| `START_HAND_PRODUCER` | 默认1；检测到手相机设备占用时自动0 | `0` 复用已运行视觉服务的手相机SHM；`1` 尝试启动本工具的手相机生产者。已有生产服务时建议显式0，避免争抢设备。不会自动启动原厂视觉服务。 |

双手相机采用 **JPEG SHM→解码为RGB**：GPU直接输出RGB，OpenCV路径将BGR转为RGB；不回退到旧的直接BGR SHM路径。
S3 的 `alshm` 按顺序读 JPEG。只有发现编号缺口，才尝试从**同一 SDK 相机**的解码环取回原曝光：曝光与采集编号、图像大小和发布时序都必须对应，且缺口必须补全。缺编号、辅助数据损坏或找不到原帧时不补，不复制上一帧，也不放宽同步窗口。头部 RGB-D 匹配会在当前帧已有其他合格选择时，为已到达的下一参考帧保留图像。
四种模式共用默认`JPEG_DECODER=auto`，原启动命令不变。日志输出`JPEG decoder: nvjpeg on cuda:0`才表示已选择GPU；
`JPEG decoder: opencv (CPU startup fallback)`表示本次使用CPU。录制途中不切换后端，GPU解码失败使当前episode无效并停止录制器。
要求固定旧解码行为时显式设置`JPEG_DECODER=opencv`；要求GPU必须可用时设置`JPEG_DECODER=nvjpeg`。
SHM/ALSHM 录制默认严格：发现 JPEG 不完整或解码失败时，整条 episode 作废，不影响已保存数据。原始 JPEG 在后台尽力留证到与 dataset 同级的 `jpeg_failures/`，最多 8 次、每次最多 8 MiB；诊断盘慢时跳过留证，不等待。常规解码器不保证发现所有可恢复的码流损坏。需要把 libjpeg 警告也当作错误时，在目标机安装编译器及 libjpeg 开发头文件、运行 `python3 scripts/build_strict_jpeg.py`，再用 `JPEG_DECODER=strict_cpu` 启动。

需要容忍单个坏 JPEG 时，在原启动命令前加 `ALLOW_JPEG_FRAME_FILL=1`，例如
`ALLOW_JPEG_FRAME_FILL=1 COLLECTOR_MODE=vr bash start_lerobot_official_collect.sh pick_bottle`。
DAgger 在**启动宿主**时同样设置，attach 不能改正在运行的宿主。补帧只影响写入数据的那一路 RGB，不改变控制、动作或接管标签。
只有原坏包在正常同步窗内、来源和参考都具有可信 epoch 时间时才可补；不跨 episode、不使用未来图像。无需修改 `MAX_SYNC_DELTA_SEC`。
已保存且确实补过帧的条目有 `dataset/annotations/jpeg_repairs/episode_000000.json`：
`frame_index` 和 `source_frame_index` 都从 0 开始，`source_minus_anchor_ms` 为真实替代图像时间减参考时间（如 `-33.3`）。
相同信息写入 `sync_log.jsonl` 的对应 frame 行。原始时钟是 SHM 的 epoch（S3 为发布时间），不是硬件曝光证明。LeRobot 不会自动屏蔽这些帧；清洗时按需排除覆盖该行的训练窗口。
源流、匹配或存储失败时不会静默跳帧继续生成“有效”数据，而是作废当前episode。

例如，任务允许40ms容差时可显式设置以下参数；这不是所有机器都必须采用的配置：

```bash
export COLLECT_FPS=30
export IMAGE_POLL_FPS=120
export SYNC_REFERENCE_CAMERA=hand_left
export MAX_SYNC_DELTA_SEC=0.04
export SYNC_IMAGE_BUFFER_SIZE=16
```

`0.04` 只表示接受更大的时间差，并不表示硬件同步变好。
实际使用须结合 `sync_log.jsonl` 判断，不应反复放宽阈值来掩盖故障。
若改为15FPS，仍需验证源参考帧间隔是否匹配，不能假设启动器会自动将30FPS相机降为15FPS。

### 1.4 启动与操作等待时间

| 参数 | 默认值 | 对应阶段 |
|---|---:|---|
| `STATE_READY_TIMEOUT_SEC` | 10秒（SDK 3.x ALSHM 为 25 秒） | 等待录制器启动并收到首个完整关节状态包；没有完整包，不初始化GPU JPEG解码器、不启动SHM轮询和可选相机生产者。ROS图像订阅可提前接收，尚不录制。 |
| `CAMERA_WARMUP_SEC` | 10秒 | 关节就绪且JPEG后端选定后，开始计算相机准备等待时间。直接运行Python的默认值不同，以该入口帮助为准。 |
| `CAMERA_DETECTION_TIMEOUT_SEC` | 默认SHM auto为45秒 | SHM选用`auto/nvjpeg`或启用视频加速时为45秒，其他情况15秒。外层等待包含GPU初始化、相机warmup及数据集创建；显式设置优先，不改变录制中的同步阈值。 |
| `CONTROL_ACK_TIMEOUT_SEC` | 300秒 | 等待开始、标记、保存、丢弃等命令的真实回执；不是图像同步阈值。结果未知时先查日志，不盲目重复提交。正常退出会等待编码完成，不按此值强杀录制器。 |

启动慢可增加准备等待时间；录制中 `unsynchronized_camera`、`stale_camera` 等错误
不会因为增加 `CAMERA_WARMUP_SEC` 而得到修复。保存较慢也不等于应放宽同步误差。

### 1.5 暂存、内存与写入上限

以下保护四种模式共用。容量单位分别为 **GiB（1024³字节）/ MiB（1024²字节）**。

| 参数 | 默认值 | 作用 |
|---|---:|---|
| `MIN_FREE_DISK_GB` | 2 | 磁盘剩余空间底线；还会额外预留一份当前条目估算大小供编码使用。 |
| `MAX_EPISODE_TEMP_GB` | 0 | 单条episode原始图像字节及开销的累计预算，`0` 关闭此预算；正数启用上限。磁盘预留、写入队列和时长保护仍生效。 |
| `MAX_EPISODE_SECONDS` | 600 | 单条开始后的最长持续时间，包含等待；**到限作废，不是到时自动保存**。可能先达到容量限制。 |
| `IMAGE_WRITER_MAX_PENDING` | 64 | 所有相机共享的未完成写图任务数上限，不是每路图像FIFO容量。 |
| `IMAGE_WRITER_MAX_MB` | 256 | 未完成写图任务所持原始图像的内存预算，不是进程总内存上限。 |
| `IMAGE_WRITER_THREADS` | 普通4；DAgger2 | 后台写图线程数。0为同步写入，可能阻塞采集；更多线程也可能增加CPU和磁盘争用。 |
| `HG_DAGGER_RECORDER_CPUS` | 按可用CPU选择 | 仅DAgger：300保留`12-19`；其他布局选择可用CPU尾部最多4核并保留至少一半给控制。可显式指定，经`taskset`校验；仍需每台机器做负载验收。 |

表中前五项限额除 `MAX_EPISODE_TEMP_GB` 可为0外，其余必须大于0。超限、写图或保存失败会将当前条目标为 `EPISODE INVALID`，
停止接收新帧，不覆盖已经保存的数据。处理方法见[故障与恢复](#recovery)。

### 1.6 RGB/深度编码与文件参数

| 参数 | 默认值 | 功能及注意事项 |
|---|---|---|
| `COLLECT_VCODEC` | `h264` | RGB视频编码器。可用值取决于安装的LeRobot/编解码库；改编码器前先做短条测试。 |
| `VIDEO_ACCELERATOR` | `cpu` | `cpu`保留原路径；`vaapi`使用Intel/兼容GPU；`nvenc`使用NVIDIA；`auto`依次探测NVENC、VAAPI，均失败才在启动时回退CPU。只加速保存RGB视频，不加速实时JPEG解码或深度。 |
| `VIDEO_FFMPEG_BIN` | `ffmpeg` | GPU路径所用FFmpeg可执行文件，可指定绝对路径；CPU路径不需要这个命令。 |
| `VIDEO_HW_DEVICE` | `/dev/dri/renderD128` | VAAPI渲染设备，当前用户需有访问权限；NVENC不使用此项。 |
| `VIDEO_HW_QP` | `23` | GPU H.264量化参数，0～51，越小通常质量越高、文件越大；不等价于同数值CRF。 |
| `VIDEO_ENCODING_TIMEOUT_SEC` | `600` 秒/路 | GPU编码子进程的最长运行时间，超时终止编码并作废当前episode；不影响之前保存的数据。不是采集同步阈值，也不是整个保存流程的总时限。 |
| `VIDEO_CRF` | 未设置 | RGB质量参数，交由编码器默认配置处理；常见CRF编码器中数值越低质量越高、文件越大，范围取决于编码器。 |
| `VIDEO_PRESET` | 未设置 | RGB编码速度/压缩率档位；支持的名称随编码器变化。 |
| `VIDEO_GOP` | 未设置 | RGB关键帧间隔，单位帧；影响随机读取和压缩率。 |
| `DEPTH_VCODEC` | `hevc` | 深度视频编码器；需支持LeRobot使用的高位深格式，不能随意换成普通8位RGB编码配置。 |
| `DEPTH_MIN` | `0.05` 米 | 深度量化的物理距离下限，不是相机硬件近裁剪设置。 |
| `DEPTH_MAX` | `10.0` 米 | 深度量化的物理距离上限，必须大于下限；应覆盖采集对象的实际距离。 |
| `DEPTH_SHIFT` | `3.5` | 对数量化的shift参数，影响距离精度分布；不是将相机或深度值平移3.5米。 |
| `DEPTH_USE_LOG` | `1` | 1使用对数深度量化，0关闭；仅在录制depth时有意义。 |
| `DEPTH_ENCODER_THREADS` | `2` | 限制深度x265编码线程，范围1～64；不改变原有12位量化、深度单位和无损编码设置。 |
| `BACKGROUND_SAVE` | `1` | 四种模式共用的持久化后台保存队列，最多两条待提交；暂存完成可开始下一条，只有提交完成才计为已保存。0改为同步保存；有未完成后台任务时禁止切换。F/Q会等待队列完成。 |
| `BATCH_ENCODING_SIZE` | `1` | 事务保存要求保持1，不能通过增大它把多条episode批量积累后再保存。 |
| `STREAMING_ENCODING` | `0` | 事务保存要求关闭，设1会被拒绝。 |
| `ENCODER_QUEUE_MAXSIZE` | `30` | 传给LeRobot的编码队列容量；与图像FIFO、写图队列不是同一个队列，不能替代存储限额。 |
| `ENCODER_THREADS` | 普通2；DAgger1 | 限制CPU视频编码及GPU路径的PNG解码线程；同步、后台保存均遵守。GPU路径的像素转换线程固定1。不控制相机轮询线程数。 |
| `VIDEO_FILES_SIZE_IN_MB` | 未设置 | LeRobot视频分段大小选项，单位按库的MB接口处理。事务模式每条使用新文件，不能用它合并episode。 |
| `DATA_FILES_SIZE_IN_MB` | 未设置 | LeRobot Parquet分段大小选项；同样不会把新episode追加写入已提交文件。 |

GPU路径要求 `COLLECT_VCODEC=h264`，不同时设置 `VIDEO_CRF/VIDEO_PRESET`。
默认GOP=2、B帧=0；保存前真实探测，保存后逐帧解码校验，再提交数据。
四种模式均可使用，例如在原有启动参数前增加 `VIDEO_ACCELERATOR=vaapi`。
**显式GPU不可用则启动失败；录制后的编码失败不会自动重试或切换CPU。**
环境准备、完整命令和性能验证见[GPU视频编码](docs/GPU_ENCODING_zh.md)。

### 1.7 单人和子任务控制参数

这些参数主要作用于 `vr / subtask` 的手柄辅助程序，**不会替换原厂遥操作**。

| 参数 | 默认值 | 功能及注意事项 |
|---|---|---|
| `VR_START_DELAY_SEC` | `3` 秒 | A开始后的倒计时，范围0～30。B/Y可取消；DAgger不使用此倒计时。 |
| `VR_SPEECH` | `1` | 1经机器人现有TTS服务播报，0静音；不修改系统音量，也不保证头显扬声器播放。 |
| `VR_A_LONG_PRESS_SEC` | `1.0` 秒 | 历史参数名，实际是**子任务模式B键**的长按阈值，范围0.2～10秒；在松开时判定。普通VR不使用长按标注。 |
| `VR_SUBTASK_B_REARM_SEC` | `2` | 子任务B防连按间隔（秒，有限正数）。标记确认后，B须连续松开该时长；期间重按会重新计时。仅影响子任务手柄B，不影响终端N、普通VR或DAgger。 |
| `VR_INPUT_TOPIC` | `/control_topic_<domain>_<robot>` | 默认读取原厂手柄消息；300/domain0为 `/control_topic_0_300`。不能仅改为V4话题就认为整套控制兼容。 |
| `VR_RESET_PREFIX` | `/openarmx_teleop_vr_306_v4` | 仅显式接入受保护V4复位服务时使用。**原厂模式X复位尚未接入**，设置这个变量不能自动补齐。 |
| `MOTION_LOCK_FILE` | `/tmp/lerobot_robot_<domain>_<robot>.motion.lock` | 录制与受保护复位共用锁；同机器人各组件必须一致，不要为绕过冲突而换锁路径。 |

子任务短B确认后播报“下一步”；保存成功播报“已保存”，提前保存可能播报“已保存，标注未完成”。
**原厂独立App当前没有Collector子任务进度面板，也不会加载8447的提示扩展。**

### 1.8 DAgger 专用参数

除注明外，仅对 `COLLECTOR_MODE=dagger` 生效。按`ROBOT_ID`与`DAGGER_ROBOT_PROFILE`分别选择编号和型号，
保持21维头部+上腰、三路RGB和兼容Thor GR00T baseline/frame协议。
编号可配置不等于该机器已完成控制器部署或真机验收；新机器仍需增量遥操、匹配URDF和独立控制权接口。

| 参数 | 默认值 | 功能及注意事项 |
|---|---|---|
| `DAGGER_ROBOT_PROFILE` | 300默认`s2_v2_2` | 支持`s2_v2_2`、`s3_v3_1`；其他编号须明确型号，`ROBOT_TYPE=autolife_s3`也可选择S3。型号不是由编号猜测。 |
| `DAGGER_ROBOT_DESCRIPTION_ROOT` | S3 原厂 SDK 模型描述目录 | S3 使用已审查的 `urdfs/robot_v3_1.urdf` 和 `srdfs/robot_v3_1.srdf`；模型描述哈希不符时拒绝启动，需复核校准。 |
| `DAGGER_BACKEND` | `owned` | `owned` 启动并管理一套独占宿主；`attach` 仅连接已有**兼容**宿主，不创建/替换控制器。详见模式示例。 |
| `DAGGER_PUBLISH` | `0` | 0不发布硬件动作；1允许用户按键触发推理控制/复位。设1本身不会自动开始，但A/C、X/R可能产生真实运动。 |
| `DAGGER_SERVER_URL` | 统一入口无默认，必填 | Thor服务URL，例如 `http://192.168.8.224:8777`。IP/端口是部署示例，以当前服务为准；不支持旧SOMA/Outcome协议。 |
| `DAGGER_TOKEN_FILE` | `/home/ubuntu/.config/autolife_hg_dagger/groot_server.token` | Thor认证token文件，须与服务匹配；不要把token写进URL或提交到Git。 |
| `GROOT_REMOTE_TOKEN` | 未设置 | 兼容的环境变量认证入口，非空时预检和模型桥接均优先使用它而不是token文件。建议统一使用文件，避免Shell历史泄漏或旧环境变量覆盖凭据。 |
| `DAGGER_DEPENDENCY_ROOT` | 本仓库 `teleop_snapshot/` | 默认使用已审核打包快照；不重复应用DAgger权限补丁，仅在 `.runtime/` 私有副本中接入任务保存姿态。显式指定旧依赖目录仍需原有哈希校验，不改遥操源码。 |
| `DAGGER_TOOLS_ROOT` | 集合仓库自动取根目录；独立库为 `/home/ubuntu/Autolife_VLA_Tools` | 保留旧Tools目录兼容入口；DAgger预检现在复用仓库内HTTP客户端，不再为读health要求安装整套Tools。 |
| `DAGGER_WEB_PORT` | `8447` | V4扩展网页的HTTPS端口，1～65535。改变端口不能解决两套控制器争用关节的问题。 |
| `DAGGER_GRIPPER_PHASE` | `auto` | 六个内置任务按精确文本匹配抓取/放置；自定义文本必须显式选 `pick`、`place` 或 `continuous`。需要更新后的Thor服务。 |
| `DAGGER_EXPECTED_CHECKPOINT` | 空 | 非空时核对Thor实际模型，失配拒绝开始；桌面刷新/应用模型后自动填写。 |
| `DAGGER_ROS_SETUP` | 有工作区时加载工作区，否则系统ROS | 显式指定的脚本必须存在；支持新机器没有`ros2_ws`的安装布局。 |
| `DAGGER_ROS_PY` | `/usr/bin/python3` | ROS监督器、桥接和attach使用的Python。 |
| `DAGGER_VR_PY` | `/home/ubuntu/ros2_ws/venvs/openarmx_v4_placo/bin/python` | 增量遥操作控制器Python，需安装Placo等依赖。 |
| `DAGGER_WEB_PY` | `/home/ubuntu/ros2_ws/venvs/hg_dagger_web/bin/python` | HTTPS/WebXR进程Python。 |

DAgger在未显式设置时使用 `WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 WITH_DEPTH=0`；
强制使用 `ACTION_MODE=joint`、`START_HAND_PRODUCER=0`，要求所选相机全部可用。
`WITH_DEPTH=1` 只增加录制深度，当前模型仍只接收RGB。

**便捷脚本与统一入口默认值不同：** `start_dagger.sh` 预设Thor地址、
`OUTPUT_BASE_DIR="$HOME/collector_data"`、`WITH_DEPTH=1` 和 `TASK_TEXT='Pick the laundry bag.'`；
同时固定21维组合。默认仍不允许硬件发布。可覆盖的环境变量以该脚本为准，
不要把它的预设误认为其他三种模式的默认值。

### 1.9 环境及排障专用参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `ROBOT_ID` | 主机名末尾数字，否则283 | 生成机器人话题后缀；在 `autolife-robot-300` 上为300。不要混淆IP和机器人编号。DAgger另需匹配`DAGGER_ROBOT_PROFILE`。 |
| `ROBOT_TYPE` | `autolife_s2` | 只接受 `autolife_s2` 或 `autolife_s3`。续录时必须与 `meta/info.json` 中的机型一致。不改变关节顺序、单位或控制方式。 |
| `ROS_DOMAIN_ID` | `0` | ROS通信域，必须与机器人服务一致；不是机器人编号。DAgger接受0～232，并据此生成话题后缀。 |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | ROS中间件；本工具当前使用CycloneDDS本机通信配置。 |
| `ROBOT_PY` | `/home/ubuntu/miniconda3/envs/robot_env/bin/python` | 相机生产/桥接、普通VR辅助程序解释器。 |
| `LEROBOT_PY` | `/home/ubuntu/miniconda3/envs/lerobot/bin/python` | LeRobot录制器解释器。仅改解释器路径不等于完成ROS/native library环境迁移。 |
| `CAMERA_ONLY` | `0` | 1为头部RGB链路测试，关闭手相机生产并请求state作为action回退；仍需关节数据。若要测试实际回退路径，应配合 `ACTION_MODE=joint`，并清除 `WITH_DEPTH` 等额外开关。不是专家数据采集配置。 |
| `FALLBACK_ACTION_TO_STATE` | `0` | 缺少joint目标时允许用实测state替代action，仅用于链路调试，不应当作专家目标；DAgger必须保持0。 |
| `OMP_NUM_THREADS` / `MKL_NUM_THREADS` / `OPENBLAS_NUM_THREADS` | 通用入口未设置时为1 | 限制底层数学库线程，避免小计算创建过多线程；DAgger录制隔离脚本会强制这些库为1线程。 |

默认本机回环DDS。覆盖优先级：`COLLECT_CYCLONEDDS_URI` → `CYCLONEDDS_URI` → 内置配置；
录制器和辅助进程使用同一有效配置，自定义时须确保与机器人服务互通。

帮助只依赖系统Python标准库，不加载ROS/LeRobot，也不会启动采集：

```bash
bash start_lerobot_official_collect.sh --help
bash start_lerobot_official_collect.sh WITH_DEPTH --help
bash start_lerobot_official_collect.sh MAX_SYNC_DELTA_SEC --help
bash start_lerobot_official_collect.sh DAGGER_BACKEND --help

# 录制器的底层参数使用 --kebab-case；不等同于启动脚本的环境变量。
python3 record_lerobot_official.py --help
python3 record_lerobot_official.py --max-sync-delta-sec --help
```

`--camera`、`--depth-camera`、`--duration` 等是录制器直接入口参数，
统一Shell启动器不会自动转发任意Python参数，不要直接拼在任务名后。
`--check` / `--serve` 是DAgger入口选项，不是普通三种模式的通用选项。


<a id="setup"></a>
## 2. 环境准备

依赖ROS 2 Jazzy、已运行的关节反馈和相机SHM服务。`LEROBOT_PY` 需要LeRobot 0.6+的
DatasetWriter/resume接口、ROS、OpenCV、PyArrow和编码依赖；深度需要高位深HEVC。
VR辅助、相机桥和备用生产者使用 `ROBOT_PY`；纯SHM键盘录制不启动这些辅助时，不要求额外robot_env。
工具不自动安装或重启硬件服务。

键盘、单人和子任务模式统一存储 640×480 的 RGB 与深度。原生尺寸一致时直接保存。
新版 S3 的 960×540 头部 RGB-D 等比缩到 640×360，上下各填充 60 像素。
深度使用最近邻取样，填充为无效深度 0。历史数据集按原尺寸保留；尺寸不符时请新建目录。

新 S3 的键盘、单人、子任务和 DAgger 可独立开启六维力与触觉。在上述启动命令前加 `WITH_FORCE=1 WITH_TACTILE=1`。
终端直接启动时两项仍默认关闭；团队管理网页默认请求两项，允许逐项取消。开启任意项后，请用新数据集目录或沿用相同开关与字段布局。DAgger owned 把选项送入同一记录器；attach 要求宿主已经使用相同的开关与事件阈值。它们仅增加 observation，不进入控制器、策略动作或纠错掩码。

在配有 SDK 3.x、HangKai 双腕力和 Agile 双手触觉的 S3（如 343、344、364）上，从仓库目录启动：

```bash
COLLECTOR_MODE=keyboard ROBOT_TYPE=autolife_s3 IMAGE_SOURCE=alshm \
WITH_FORCE=1 WITH_TACTILE=1 COLLECT_FPS=30 \
TASK_TEXT="Pick up the towel" bash start_lerobot_official_collect.sh towel_hand_sensors
```

机器人编号默认取本机 hostname 的数字后缀。如果提示某侧 `no fresh sample`，检查原厂传感器是否持续发布；共享内存文件存在不代表有新测量。相同时间戳不会刷新有效期，不用零或另一只手的数据替代。

- `observation.force.left/right` 每手 6 维，依次是 Fx、Fy、Fz、Mx、My、Mz。记录驱动的数值与轴序，当前 SDK 对这两组值未提供单位。
- `observation.tactile.left/right` 每手 8 点、每点 6 项，按逻辑传感器 ID 和触点编号排序。每点保存 XYZ 接触力、法向力、切向力和切向方向，前五项单位为 N，方向单位为度。`_status` 字段保留厂商触点状态码。
- 每条流的 `_sync_delta_ms` 字段记录相对参考图像的时间差（触觉逐点）。使用驱动提供的主机接收时间匹配，遵循 `MAX_SYNC_DELTA_SEC` 与 `MAX_STATE_AGE_SEC`。开关启用时，缺数据或旧数据会明确报错。

例如 `WITH_TACTILE=1 TACTILE_EVENT_THRESHOLD_N=1.5 bash start_lerobot_official_collect.sh cup`。
默认 30 FPS；开启标注后，触觉线程以至少 100 Hz 轮询最新发布，实际采样率仍由传感器决定。两手独立判断，每次连续超阈值只记一次。这里的 1.5 N 只是用法示例，不是纸杯的安全抓力。

在 `dataset/sync_log.jsonl` 查 `tactile_threshold_observed`：`source_stamp_sec` 是最大力触点的主机接收时间，`detected_stamp_sec` 是软件观察时间。只匹配不早于观察时间的第一张**成功写入**的参考帧。帧与这两个时刻的差值都不能超过 `MAX_SYNC_DELTA_SEC`（默认 30 ms）；两个偏差以毫秒列出，方向均为“相机减触觉时间”。`episode_index` 和从 0 开始的 `frame_index` 定位帧，`episode_start_sec` 区分丢弃后重复使用相同序号的不同录制。超窗、停止或丢弃前没有后续帧时，保留原因且 `frame_index=null`；队列满时另记 `tactile_event_overflow` 和数量。标注不改变 Parquet 列，也不表示夹爪已停止。
- 新增字段独立保存，原来的 state/action 关节列按原配置生成。

**触觉读数不是夹爪限力。** `WITH_TACTILE=1` 只保存测量值；腕部六维力、夹爪电流和电机目标力矩都不是指腹的法向力。已在 S3-344 的原厂 ARM 2.2.5+build0 / SDK 3.0.7+build0 上只读检查：位置和力矩话题可见，但没有核实能逐手撤销已发闭合目标并确认停止的接口。独立同步会话的 hold 会切换整套控制权，不能代用。

旧启动器可能忽略它不认识的环境变量，不能在旧版本上用此变量判断限力已开启。在安装此版代码的目录下，下面的命令**只读触觉，不会移动或保护夹爪**。输出包含每手不同时间戳的数据包数、观察到的最大法向力，以及假设持续闭合时第一次会触发的时间、手别、触点和原因。示例的 1 N 不是纸杯推荐值。

```bash
/home/ubuntu/miniconda3/envs/lerobot/bin/python -B scripts/observe_tactile_limit.py --limit-n 1 --seconds 3
```

也可在单条开始请求中要求阈值：`python3 collector_control.py command --base-dir "$SESSION_DIR" --wait --gripper-tactile-limit-n 1 start`。其中 `SESSION_DIR` 为本次任务的目录（含控制 FIFO，不是其 `dataset/` 子目录）。请求只针对这一条；在不支持的控制器上会明确失败，不会改动已保存数据。需要整场都有限力时，在启动器上设置 `GRIPPER_TACTILE_LIMIT_N`，不要在失败后按普通开始键代替。

真正接入时，限力判断必须在唯一的电机指令发送处独立于录制帧率执行。任一触点超限、故障或过期只阻止本手继续闭合，张开仍放行；低于阈值本身不解除锁定。触发值不是物理峰值保证，启用易变形物体实抓前还需测量制动时延和超调。

新机器人不要在机器人上另外 clone 仓库，也不要套用别台机器的编号、NAS 路径或相机接口。按[单终端部署指南](docs/NEW_ROBOT_DEPLOYMENT_zh.md)操作：电脑传入已提交版本、检查/安装独立环境，保留已有站点配置；仅需了解底层环境安装器时看[环境说明](docs/ENVIRONMENT_SETUP_zh.md)。

向导显示 `VERIFIED` 后，若启动时使用了 `--shell`，**当前终端已经在机器人上**。从这里执行：

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
hostname
git rev-parse --short HEAD
findmnt -T "$OUTPUT_BASE_DIR" -o TARGET,SOURCE,FSTYPE
df -h "$OUTPUT_BASE_DIR"
unset VR_CONTROL SUBTASKS_JSON ACTION_MODE
```

检查主机名和挂载来源符合预期，再做[三相机静止录制验收](docs/NEW_ROBOT_DEPLOYMENT_zh.md#stationary)。后续再开终端时，用电脑仓库里的 `python3 scripts/deploy_collector.py --mode connect --shell` 返回机器人。每个 Shell 重新加载上述配置；同一数据目录只运行一个写入者。

<a id="modes"></a>
## 3. 模式与遥操作版本

| 模式 | 机器人遥操作 | 头显入口 | 录制控制 |
|---|---|---|---|
| `keyboard` | Autolife原厂 | 原厂独立App，机器人地址:3000 | 终端Enter/S/D/Q |
| `vr` | Autolife原厂，不替换控制器 | 同上，不使用8447 | GL+GR加面键 |
| `subtask` | Autolife原厂，不替换控制器 | 同上，不使用8447 | GL+GR加面键，B标注 |
| `dagger` | 适配后的V4增量运行副本 | 浏览器 `https://机器人IP:8447` | 面键与Grip接管 |

前三种保持原厂遥操作运行。**3000是原厂App服务，不是DAgger网页。**
DAgger owned要求独占控制；attach仅连接已适配兼容宿主，不兼容任意原厂/同事旧程序。
控制冲突时核实具体任务，不通过重启ARM、清错、换端口或跳过校验绕过保护。

<a id="keyboard"></a>
## 4. 键盘数采

完成环境准备后：

```bash
COLLECTOR_MODE=keyboard ACTION_MODE=status_target \
WITH_HEAD=0 WITH_UPPER_WAIST=0 WITH_WAIST=0 WITH_DEPTH=0 \
WITH_EEF_STATE=0 WITH_EEF_ACTION=0 \
TASK_TEXT="Pick up the water bottle." \
bash start_lerobot_official_collect.sh pick_water
```

等待有效相机和操作提示，再按Enter开始遥操作。

| 终端键 | 作用 |
|---|---|
| Enter | 开始新episode，不自动开启下一条 |
| S | 保存并暂停，等待 `[SAVED]` 和各任务累计条数 |
| D | 丢弃当前条，不影响以前保存的数据 |
| N | 仅有子任务计划时标记当前片段 |
| Q | 收尾退出；有效待处理数据尝试保存，invalid不保存 |

普通、单人和子任务模式下，对已 invalid 的 episode 按保存，回执是**未保存，已丢弃**。丢弃完成不代表保存成功；此前已保存的 episode 不受影响。
| Ctrl+C | 请求正常收尾，不等于已经保存成功 |

推荐：**S确认保存 → Q → 等待正常退出 → 下一批 → 重新启用控制 → Enter**。
编码可能需要较长时间，退出会等待完成，不再因固定30秒期限终止录制器。
录制/编码时不要删除目录、关机或强杀。

四种组合替换上述开关，不同schema使用不同目录：

| 组合 | WITH_HEAD | WITH_UPPER_WAIST | WITH_WAIST | WITH_DEPTH | joint维度 |
|---|---:|---:|---:|---:|---:|
| 手臂+夹爪、RGB | 0 | 0 | 0 | 0 | 16 |
| 手臂+夹爪、RGB-D | 0 | 0 | 0 | 1 | 16 |
| 全关节、RGB | 1 | 0 | 1 | 0 | 23 |
| 全关节、RGB-D | 1 | 0 | 1 | 1 | 23 |

<a id="vr"></a>
## 5. 单人VR数采

连接**原厂App**并确认遥操作正常；Collector只增加录制控制：

```bash
unset VR_CONTROL SUBTASKS_JSON ACTION_MODE
COLLECTOR_MODE=vr WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 \
WITH_DEPTH=0 WITH_EEF_STATE=0 WITH_EEF_ACTION=0 \
VR_START_DELAY_SEC=3 VR_SPEECH=1 \
TASK_TEXT="Put the towel in the basket." \
bash start_lerobot_official_collect.sh towel_vr
```

全程按住 **GL+GR**，点按并松开一个面键：
- A：倒计时后开始，B/Y可取消倒计时。
- B：保存并暂停，收到成功提示后才开始下一条。
- Y：只丢弃，不复位。
- X：原厂复位尚未接入，只提示不可用；先保存/丢弃，再使用原厂复位。

终端键盘仍可用，Q退出；未确认的命令不重复排队。
语音使用机器人TTS。**原厂App暂不支持本工具的振动或子任务进度叠加**；
发布反馈事件不等于头显实际收到反馈。

<a id="subtask"></a>
## 6. 子任务数采

仍使用原厂App，提前定义子任务顺序：

```bash
unset VR_CONTROL ACTION_MODE
COLLECTOR_MODE=subtask WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 \
WITH_DEPTH=0 WITH_EEF_STATE=0 WITH_EEF_ACTION=0 \
TASK_TEXT="Put the towel in the basket." \
SUBTASKS_JSON='["右手拿起毛巾","双手交接毛巾","左手放下毛巾"]' \
VR_A_LONG_PRESS_SEC=1.0 \
bash start_lerobot_official_collect.sh towel_subtask
```

GL+GR+A开始；每完成一个子任务，GL+GR+**短按B并松开**。
中间标记不暂停、不编码，继续下一动作；最后一次标记自动保存整条。
**防连按：标记发出后，等待录制器确认，再保持B连续松开 `VR_SUBTASK_B_REARM_SEC` 秒（默认2秒），才可再次短按标记或长按提前保存。** 期间重复点击/长按会被丢弃并重新计时，不排队补执行；GL/GR无需松开，遥操和录制继续。信号中断不计入松键时间。第一次标记立即提交；A开始、Y丢弃、终端F/Q及普通VR保存不受这层保护影响。终端N仍直接标记，请勿混用或连按；此保护不能辨认相隔超过所设间隔的新按键是否是误操作；间隔越短，越容易放过卡顿时的重复按键，标记仍须在动作完成后执行。

例如在原启动命令中加 `VR_SUBTASK_B_REARM_SEC=1.5`，改为连续松开B 1.5秒后允许下一次操作；下次启动生效。可运行 `bash start_lerobot_official_collect.sh VR_SUBTASK_B_REARM_SEC --help` 查看参数说明。
GL+GR+**长按B达到阈值后松开**可提前保存；终端N标记、S提前保存。

总任务为 `TASK_TEXT`。`subtask_index` 是本条计划局部序号，边界以录制器已接受帧为准，
不是手柄硬件时间。未标记尾段为-1，`annotations/subtasks/episode_XXXXXX.json` 标记需人工复核。
漏按/晚按需人工清洗，完成标记不证明任务成功；启用/关闭标注必须换目录。
声音为短提示，无头显进度列表。Y丢弃、X限制及退出方式同普通VR。

<a id="dagger"></a>
## 7. DAgger纠错采集

使用**经审核的V4增量副本和匹配Thor服务**，不是原厂App。
固定21维joint+3RGB；depth/EEF可额外录制，不改变模型输入。
S3普通采集通过不等于S3 DAgger验收通过，仍需核对URDF、控制权接口和模型。

以下为已配置 **S2-300** 示例，不能原样用于345：

```bash
unset VR_CONTROL SUBTASKS_JSON ACTION_MODE
export COLLECTOR_MODE=dagger DAGGER_BACKEND=owned
export ROBOT_ID=300 ROS_DOMAIN_ID=0 DAGGER_ROBOT_PROFILE=s2_v2_2
export WITH_HEAD=1 WITH_UPPER_WAIST=1 WITH_WAIST=0 WITH_DEPTH=0
export WITH_EEF_STATE=0 WITH_EEF_ACTION=0
export DAGGER_SERVER_URL=http://192.168.8.224:8777
export DAGGER_TOKEN_FILE=/home/ubuntu/.config/autolife_hg_dagger/groot_server.token
export DAGGER_DEPENDENCY_ROOT=/home/ubuntu/CB_Autolife_Data_Collector/teleop_snapshot
export DAGGER_WEB_PORT=8447
export TASK_TEXT='Pick the laundry bag.'

DAGGER_PUBLISH=0 bash start_lerobot_official_collect.sh dagger_check --check
DAGGER_PUBLISH=0 bash start_lerobot_official_collect.sh dagger_dryrun
```

`--check` 只读检查依赖/ROS冲突/Thor协议；第二条启动无硬件发布的待命会话。
启动器“启动服务”和实际启动命令每次自动自检修复：只正常退出已确认锁定空闲的控制中心关节模块，以及无任务/循环/录制的Void-Cog后台。保留控制中心界面、导航和Void-Cog前端，不清错、不复位、不停止或重启ARM。未知控制器、正在运动、存在任务/待处理数据、认证失败或正常退出超时均中止并显示原因，不强杀。暂停的模块不自动恢复；需要使用时在DAgger正常退出后从控制中心或原服务管理器重新启动。
Q退出后，仅在现场安全、急停可用且获运动授权时启动真实控制：

```bash
DAGGER_PUBLISH=1 bash start_lerobot_official_collect.sh dagger_live
```

浏览器连接 `https://机器人当前IP:8447`，等待就绪后主动按A。

| VR键 | 作用 |
|---|---|
| A | 等待录制回执及硬件就绪后放行模型 |
| 任一Grip新按下 | 立即切人工权限，增量控制，不等待HTTP；之后不自动交还模型 |
| B | 确认任务成功并保存、停用本轮，不复位 |
| Y短按后松开 | 丢弃本轮，不复位；按下时不立即丢弃 |
| Y按住满1秒 | 确认任务失败并保存，不复位；松开不再丢弃，持续按住不重复 |
| X | 全身复位并张开夹爪；有待处理数据/忙碌时拒绝，先B/Y并释放Grip |

面键无需双Grip；终端为 **C开始、A成功保存、K失败保存、F封口、X/D丢弃、R复位、Q退出**。

DAgger 的 X 使用控制中心当前保存的复位姿态（机器人编号必须匹配），沿已审核控制器的碰撞检查轨迹执行；双臂、头部、腰腿和夹爪都要确认到位。不会按任务文字猜姿态，也不会退回原厂 HOME 规划。缺少支持保存姿态的已审核控制器时，明确拒绝复位。

桌面启动器未启动采集服务时，也可以直接点击“全身复位”或按 Shift+X。它临时启动同一受保护控制器，完成后退出；不依赖 Thor/token，不启动推理、录制或 VR 网页。录制开关不影响全身复位范围。复位日志位于 `~/.local/state/collector-compatible-dagger/`，不会创建数据集。运行中的采集仍须先保存/丢弃；其他控制器忙碌时拒绝复位。
DAgger退出丢弃未确认条目，要保留须先成功/失败保存并等待回执。接管振动依赖WebXR支持。
控制回执不证明到位。B、启动器“确认任务成功并保存”和终端A表示**由操作员确认任务成功**，不做自动成功判定。
成功且未接管标为模型自主成功；只要本条曾接管，即使有效纠错帧为0，也标为人工纠正成功。
任务失败但录制有效时，手柄按住Y满1秒，或点击启动器“任务失败并保存”（窗口快捷键Shift+K）、采集终端按K。手柄Y短按松开仍为丢弃；启动器/浏览器Shift+Y仍直接丢弃，不作长按判断。右摇杆不再用于失败保存。
无需额外握持键。头显与启动器显示“正在保存：任务失败”，收到成功回执后显示“本条已保存：任务失败”；保存异常显示错误，不能把已受理当成已保存。断线/失去追踪、忙碌或切换条目后须松开再按，不能继承旧的长按。仅接管振动。

成功标注随episode事务保存在 `dataset/annotations/dagger/episode_000000.json`，以`episode_index`关联数据：
```json
{"episode_index": 0, "outcome": "autonomous_success", "task_success": true, "success_source": "autonomous",
 "human_takeover": false, "annotation_source": "operator_confirmation"}
```
接管成功对应`success_source="human_intervention"`、`human_takeover=true`。文件还记录任务、trial_id、帧数、有效纠错帧数及保存请求ID。
`outcome`取`autonomous_success`（自主成功）、`human_corrected_success`（人工纠正成功）或`failure`（任务失败）。
任务失败时`task_success=false`、`success_source=null`，仍记录是否曾接管。三类保存在同一数据集，只加条目标签，不分文件夹、不复制或重新编码视频。
磁盘保存失败、未确认和丢弃不会发布结果标注；录制失效条目也不能作为“任务失败”强行保存。
回执的`success`仍只表示文件保存结果，`task_outcome.task_success`才是人工确认的任务结果。保存结果未知时复核原请求，不重发或因后来按另一个按钮改变标签。

`dagger.train_mask`和`dagger.action_train_mask`保持原义，模型段仍为0。联合训练时，自主成功条目可进入经人工筛选的自模仿数据池，
接管成功条目继续按原纠错掩码选择有效动作；不要为了混合训练将模型段伪装成专家纠错。混合比例由训练端决定。
升级需先正常结束旧宿主，再重启新版整套DAgger；仅更新attach终端或启动器不能给旧宿主添加此标记。
历史条目或旧客户端的普通save没有成功侧文件时，按“未标注”处理，不自动补成成功。此次新增侧文件不改变Parquet schema；
旧成功侧文件若没有`outcome`，后续清洗可由`task_success`和`human_takeover`推导，采集器不回写历史文件。
只有原有schema一致时才能续录，新旧纠错掩码字段不同仍需新目录。

接入已有兼容宿主，另开终端并匹配机器人、目录、任务、发布权限：

```bash
COLLECTOR_MODE=dagger DAGGER_BACKEND=attach \
DAGGER_PUBLISH=1 WITH_DEPTH=0 \
TASK_TEXT='Pick the laundry bag.' \
bash start_lerobot_official_collect.sh dagger_live --check
```

去掉 `--check` 进入交互；**attach的Q仅断开本终端，宿主继续运行**。
`--serve` 只用于owned后台宿主；旧程序需一次性迁移，不能热替换。
便捷 `start_dagger.sh` 默认开启depth，桌面入口 `scripts/open_dagger_launcher.sh` 同属DAgger；
其预设不等于统一入口默认值，使用前明确设置。

DAgger桌面启动器自动生成 `hotel_scene_dataset_YYMMDD_备注_dagger`，备注留空时使用时间。
备注已带 `_dagger` 时不重复添加；同名目录另加时间再以 `_dagger` 结尾，不改名或覆盖已有数据。终端指定的完整任务名保持原样。

Thor须支持 `controller_submission_receipts=true`。桌面“选择 checkpoint…”支持读取Thor实际模型、刷新可用模型及空闲时切换；任务下拉框可以直接编辑，自定义文本必须明确选夹爪阶段。
切换checkpoint需要重载权重；更换任务不重载权重，但应先结束/保存本条并停止采集服务，再配置下一轮。
详见 [模型与任务切换](INFERENCE_LAUNCHERS_zh.md)。任务文本必须符合该checkpoint的训练任务，能填写任意文本不代表模型学过该任务。

<a id="data"></a>
## 8. 续录、输出和故障处理

同一输出父目录、目录名和schema，在S保存、Q正常退出后再次启动即续录。
目录名不必等于任务文本；交替修改 `TASK_TEXT` 可将多任务按episode顺序存入同一目录：

```bash
TASK_TEXT="Pick up the water bottle." COLLECTOR_MODE=keyboard \
bash start_lerobot_official_collect.sh hotel_water
# 第一场S保存、Q正常退出后：
TASK_TEXT="Put the water bottle in the box." COLLECTOR_MODE=keyboard \
bash start_lerobot_official_collect.sh hotel_water
```

`task_index` 区分总任务。每条Parquet/视频可独立成文件，官方meta负责索引，**不需手动拼接**。
改变FPS、关节/EEF、相机、depth、Action来源、子任务或DAgger字段时换新目录。

```text
task_name/
  dataset/
    meta/                   信息、任务、episode索引、统计、collector_schema.json
    data/                   Parquet
    videos/                 RGB / 可选depth
    first_frame/            每条已保存episode的原始RGB首帧PNG
      head_frame/head_episode_00000.png
      left_frame/left_episode_00000.png
      right_frame/right_episode_00000.png
    annotations/subtasks/   可选子任务侧文件
    annotations/dagger/     操作员确认的任务成功及自主/接管来源
    sync_log.jsonl          软件同步诊断
    .collector-work/        当前私有暂存，运行时禁止删除
    .collector-commit.json  仅提交/恢复期间存在
  logs/                     每次启动独立数字序号，不覆盖旧日志
  .official_*               进程、FIFO、回执及锁
```

四种模式保存episode时都会自动另存首帧，不需要增加参数。
`head / left / right`分别对应`rgbd_head_color / hand_left / hand_right`。
文件名采用五位补零的`episode_index`，从0开始，例如第二条是`head_episode_00001.png`；
续录沿用整个数据集的序号，不会每次重启从0重新覆盖。序号超过五位时正常扩展。
保存的是本条**第一条同步数据对应的原始RGB PNG**，不是保存时的实时画面，也不从有损MP4重新截取。
仅导出已启用的上述RGB相机，不导出depth；单相机模式只生成对应位置的文件。
首帧随数据一起提交：丢弃或保存失败不会发布本条首帧，已保存图片不变。
旧数据续录后仅新增新episode的首帧，不自动补齐历史数据；Joint/EEF转换会保留已有首帧。

<a id="first-frame-extraction"></a>
### 为已采集的数据补提首帧

先正常保存并退出采集器，在本机或机器人上进入Collector目录，用LeRobot环境运行：

```bash
conda activate lerobot
# 指向含meta/、data/、videos/的dataset目录，不是其上一级任务目录。
python extract_first_frames.py /path/to/task_name/dataset

# 可选：只处理指定episode；索引从0开始，不重新编号。
python extract_first_frames.py /path/to/task_name/dataset --episodes 0 3 12
python extract_first_frames.py --help
```

- 支持当前Collector生成的 **LeRobot v3.0视频数据集**，四种模式均可，不要求EEF字段。
- 根据episode metadata中的视频文件路径和起始时间定位，兼容一段视频包含多条episode的情况。
- 输出仍是上述`first_frame/head_frame`、`left_frame`、`right_frame`下的PNG；只提取已录RGB，不提取depth。
- 默认保留已有有效PNG，只补缺失文件。可重复运行，不覆盖录制时保存的原始首帧。
- 已有PNG损坏、视频无法解码或时间索引异常时会报错停止，不覆盖坏文件；修复原因后重跑。
- 单条提取失败会清理本次为该条新增的图片，已完成条目和原数据不变。强杀/掉电后可能只完成部分图片，重跑补齐。
- 不修改Parquet、视频、meta或任务标注；不需要ROS、模型、GPU或在线机器人。
- 运行中的采集/转换/提取、未完成的采集事务会阻止执行。先解决未完成事务，不要删除锁或journal绕过检查。

终端逐条显示`Episode 00000: saved=3, existing=0`，最后汇总新增和已有图片数。
**离线图片来自已保存视频解码，保留视频本身的压缩损失，不能还原压缩前的原始RGB。**
工具依赖`av`、`pyarrow`、`Pillow`，已有LeRobot环境可使用；不支持旧v2布局或只有嵌入式图像的非视频数据。

<a id="recovery"></a>
### 故障处理

| 现象 | 处理 |
|---|---|
| 初始化前退出 | 看 `logs/N.record_lerobot_official.log` 最后异常；外层提示只是结果 |
| 相机不足/右手缺流 | 核实原厂JPEG SHM持续更新，不靠降低MIN_CAMERAS绕过 |
| `EPISODE INVALID` | 停止本条操作，D/Y丢弃；查sync_log中的reason，解决源流/同步/存储问题 |
| 保存回执超时 | 结果未知，查原请求回执和日志，不重发save、删暂存或复位 |
| 同步日志写入失败 | 本条无效且禁止再开始；解决空间/权限后正常退出、重启采集 |
| 写入/编码失败 | 仅当前暂存无效，已保存文件不变；能否续采以回执为准 |
| 提交结果不确定/遗留journal | 停止会话，重启按journal恢复；不能删标记假装成功 |
| `.collector-interrupted-*` | 未提交暂存，需人工检查；占空间但不计入已保存数据 |
| 重复启动被拒绝 | 原终端正常退出，等待保存子进程结束，不删锁文件绕过 |

30FPS要求参考源流接近30FPS，软件不能补回相机未产生的帧。
`waiting ticks` 只表示等待匹配，不等于跳帧；软件时间差不证明硬件曝光同步。
结束并确认无写入者后才可删除整组目录；只删logs不删除正式数据。

<a id="conversion"></a>
### Joint / EEF离线转换

结束源数据采集，用LeRobot环境运行；目标必须是不存在、非嵌套的新目录：

```bash
PY=/home/ubuntu/miniconda3/envs/lerobot/bin/python
DATA_PARENT="${OUTPUT_BASE_DIR:-$HOME/collector_data}"
SRC="$DATA_PARENT/towel_joint_eef/dataset"
"$PY" convert_dataset.py "$SRC" "$DATA_PARENT/export_joint" --state joint --action joint
"$PY" convert_dataset.py "$SRC" "$DATA_PARENT/export_eef" --state eef --action eef
"$PY" convert_dataset.py "$SRC" "$DATA_PARENT/export_mixed" --state joint --action eef+gripper
```

state/action分别选择 `joint | eef | eef+gripper | all`：
joint保留已录关节/夹爪，eef仅14维，eef+gripper为16维，all不裁剪。
未录制EEF不能生成EEF；需要collector_schema，不猜历史索引。

转换同步更新数据、统计、Arrow/HF维度及逐维action mask；任务/子任务、帧顺序、视频偏移不变，
视频独立复制、不重编码。不做IK/FK、失败示范筛除、重新标注或重采样，不自动适配推理工具。

<a id="references"></a>
## 9. 更多说明

- [新机器人部署与SSH密钥登录](docs/NEW_ROBOT_DEPLOYMENT_zh.md)
- [中文实现](INSTRUCTION_zh.md) / [English design](INSTRUCTION.md)
- [测试与现场验收](ROBOT300_TESTING_zh.md)
- [当前验证范围](docs/VALIDATION.md)
- [遥操作快照来源](teleop_snapshot/README.md)

历史验证只适用于其版本、机器和配置，不代替当前机器的现场验收。

## F封口与Q退出（所有采集模式）

键盘、单人VR、子任务和DAgger终端统一：**F仅封口，Q退出**。
先保存或丢弃当前条，按F收到 `[SEALED]` 或头显/启动器“本批已封口”后，
继续在同一程序中开始下一条；无需重启。F不会切换相机或退出控制器。
文件每条保存已落盘，F额外写入 `meta/collection_seal.json` 记录本批封口累计条数。
未处理的录制、保存异常或发布结果未确认时拒绝封口，保留数据。
DAgger失败保存终端改为K、启动器Shift+K，手柄长按Y不变；启动器F封口、Q退出（输入框内不触发）。
整场结束按Q；普通录制保留原有保存待处理条目语义，DAgger退出前须明确成功/失败保存或丢弃，不能由退出推断结果。
只读attach入口的Q仍仅断开当前客户端，不关闭他人拥有的后台服务。


### 后台保存（四种模式共用）

默认 `BACKGROUND_SAVE=1`。B/S/最后一个子任务标记先把本条的图像、数值、标签完整暂存，再返回“后台保存中”；此时可开始下一条。只有后台事务落盘后才播报“已保存”并增加成功计数。普通、VR、子任务与DAgger使用同一保存队列。

- 最多两条等待保存，满时拒绝新录制，不丢帧、不覆盖。当前条的丢弃只影响当前条，不取消已确认保存的队列。
- RGB保存遵守`VIDEO_ACCELERATOR`，默认CPU；只有`auto`在启动预检失败时可回退CPU，显式`nvenc/vaapi`失败则拒绝启动。后台任务保存实际编码配置，恢复时不随当前环境变量变化。深度保留12位量化和无损HEVC，线程受限，单位不变。
- 编码子进程低优先级；四路编码并行共享同一组最多四个CPU，避免超低功耗核。CPU仍承担图像搬运、统计、深度与写盘；不承诺对遥操零影响，需现场验证。
- F等待后台全部落盘后封口，保持服务；Q等待后台完成再退出。保存失败明确报错并保留 `.collector-queue`，重新运行同一数据集会按序恢复，已提交的条目不会重复保存。不要手工删除暂存目录或强杀编码进程。
- 回滚：`BACKGROUND_SAVE=0` 使用原同步保存。存在待处理后台条目时拒绝回滚，先恢复并清空队列。
- 后台保存回归：`python -B -m unittest discover -s tests -p 'test_background_saves.py'`，使用合成RGBD数据验证真实编码、队列恢复和历史文件保护。JPEG/视频性能测试分别见[GPU JPEG](docs/GPU_JPEG_zh.md)与[GPU视频编码](docs/GPU_ENCODING_zh.md)，不以单独编码耗时替代整套采集性能。

340离线回放实测（1307帧、43.6秒、三路RGB+深度）：同步保存等待41.9秒，后台暂存确认2.7秒，最终落盘41.7秒；下一条模拟30Hz采集最大间隔38.7ms。深度1307帧逐像素一致，动作、状态、子任务标签一致。测试输出视频约127MB→190MB；这是吞吐与文件体积的折中，不代表已完成真机遥操验收。


## 电脑端采集语音

电脑播报接入现有 **VLA训练配置管理网页**，不再由 Collector 启动独立网页或随机HTTP端口。Collector 仅提供 `collector_pc_speech.py` 只读事件流，供管理后台通过已授权SSH连接读取；声音由用户打开管理网页的电脑发出。普通/单人/子任务/DAgger按实际采集确认播报，不使用OCR，后台排队与保存成功分别提示。`VR_SPEECH=0`仅关闭机器人喇叭，不关闭电脑侧事件。接口和验证方法见[电脑端播报说明](docs/PC_SPEECH_zh.md)。

手柄原始输入、按键接受和ACK耗时默认不再刷屏，保留采集确认和异常。排查时可临时设置`VR_DEBUG_INPUT=1`。变更下次启动生效，不自动重启当前采集。

340集成改动、上游保留范围和本轮软件验证见[340集成验证](docs/ROBOT340_INTEGRATION_zh.md)。
