# 云蝶 AutoLife 数据采集器

[English](README.md) · [逐步部署](docs/NEW_ROBOT_DEPLOYMENT_zh.md) · [日常使用](docs/COLLECTOR_USAGE_zh.md) · [全参数](docs/PARAMETER_REFERENCE_zh.md) · [技术说明](docs/INSTRUCTION_zh.md)

在 AutoLife S2/S3 上把 RGB、关节、动作和可选传感器同步写入 LeRobot v3。四种模式共用同一个录制器和落盘事务。

<a id="setup"></a>
## 在电脑上部署

**新刷机、原厂 SDK 在 Docker 里（如 367）？** 仍用下面同一条命令。支持的 Ubuntu 24.04 x86_64 原厂布局会在**宿主机**补装 ROS 和 Conda，将本机原厂 SDK 导入独立采集环境，分别检查三路 RGB 和合成数据读写。不改容器、不改密码。[逐步填写示例](docs/NEW_ROBOT_DEPLOYMENT_zh.md#factory-host)

```bash
git clone https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
python3 scripts/deploy_collector.py --shell
```

输入机器人 IP，首次连接核对 SSH 指纹。已有机器显示 `connect/keep/main/other/exit`，默认只连接；显式升级显示 `(keep/main/other/exit) [keep]`。`keep` 更新当前分支，`main` 切到主分支，`other` 列出其他分支。新电脑或新网络只需恢复 SSH 访问时，用 `--mode connect --shell`，不会询问或更改存储。

新建标准 conda-forge 环境时，机器人会在下载 Python 前[实测上游与清华镜像](docs/ENVIRONMENT_SETUP_zh.md#conda-downloads)。Torch 的官方与南大镜像另行测速。无需填写国家或镜像地址，离线部署不测速。

**选择录制目录（新装和升级都会问）：** 向导先显示当前目录和推荐目录。看到 `Desired recording directory [/home/ubuntu/collector_data]:` 时，**回车用推荐目录**，输入 **`keep` 沿用当前目录**，或填机器人上的其他绝对路径。不需要 NAS，也不用手改配置。核对磁盘来源与可用空间后再确认；换目录只影响后续录制，不搬迁已有数据。

最终提示 `(yes/edit/exit) [yes]`：回车确认，`edit` 修订，`exit` 取消。`COLLECTOR DEPLOYMENT SUCCESSFUL` 表示合成数据读写通过；`COLLECTOR DEPLOYMENT FAILED` 会列出失败步骤和原因。部署通过不代表真实相机、VR 或硬件接管已验证。

## 先选录制参数

| 参数 | 用途 |
|---|---|
| `ROBOT_TYPE` | S2 为 `autolife_s2`，S3 为 `autolife_s3`。按实机建新数据集，再用相同机型和结构续录。 |
| `WITH_DEPTH` | 0 为头部、左手、右手 RGB；1 额外录头部深度。 |
| `WITH_HEAD`、`WITH_UPPER_WAIST`、`WITH_WAIST` | 在 14 维手臂、2 维夹爪后追加头部 3 维、上腰 2 维或完整腿腰 4 维。两个腰部选项互斥。 |
| `WITH_EEF_STATE`、`WITH_EEF_ACTION` | 独立追加双臂实测或目标末端位姿。 |
| `WITH_FORCE`、`WITH_TACTILE` | 录制已配备的六维力、触觉观测。触觉事件阈值不是夹爪硬件限力。 |
| `COLLECT_FPS`、`MAX_SYNC_DELTA_SEC` | 通常为 30 FPS、0.03 秒；默认以 `hand_left` 为参考。不同步时先检查来源，不跳过质量检查。 |
| `TASK_TEXT`、`OUTPUT_BASE_DIR` | 任务指令、数据父目录。脚本最后的位置参数是数据集目录名，不是任务文本。 |

## 在操作员电脑上启动采集

在**电脑本地**的仓库目录运行，不要先 SSH 登录：

```bash
python3 scripts/start_collection.py
```

输入机器人 IP，选模式、填数据集目录名和任务，核对机身编号、机型、数据路径后输入 `yes`。同一终端可操作录制，中文提示由**电脑扬声器**播放，不用开网页或第二个终端。首次可运行 `python3 scripts/start_collection.py --test-speech` 只测试本机声音。[逐步用法](docs/COLLECTOR_USAGE_zh.md#workstation)。原来的 SSH 登录后直接执行 Bash 命令仍然可用。

<a id="modes"></a>
## 在机器人上录制

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
bash start_lerobot_official_collect.sh WITH_DEPTH --help
COLLECTOR_MODE=keyboard TASK_TEXT='Pick up the water bottle.' \
  bash start_lerobot_official_collect.sh hotel_water
```

| 模式 | 遥操作与按键 |
|---|---|
| `keyboard` | 原厂遥操作；终端 Enter 开录，S 保存，D 丢弃，F 封口，Q 退出。 |
| `vr` | 原厂头显 App；按住双 Grip，A 开始，B 保存，Y 丢弃。 |
| `subtask` | 同一原厂 App；用 `SUBTASKS_JSON` 定义顺序，短 B 标定，最后一段自动保存，长 B 后松开提前保存。 |
| `dagger` | [常驻 V4 网关](docs/DAGGER_GATEWAY_zh.md)，非原厂 App。启动即开录，任一 Grip 接管，松开只保持。正常结束才交还；无需本地或远程 Thor 服务。 |

前三种通常使用 `ACTION_MODE=status_target`；DAgger 固定为 `joint`，训练时请使用逐维有效性和专家掩码。完整示例与保存回执见[使用教程](docs/COLLECTOR_USAGE_zh.md)。

<a id="first-frame-extraction"></a>
<a id="conversion"></a>
## 数据与代码位置

数据集内有 `meta/`、`data/`、`videos/` 和三路 `first_frame/`，会话日志在同级 `logs/`。排队不是保存完成；等落盘后退出。续采沿用原目录、机型、结构及 FPS，不手动拼接视频。离线工具请在没有写入任务时使用。

```bash
"$LEROBOT_PY" -m tools.data.extract_first_frames --help
"$LEROBOT_PY" -m tools.data.convert_dataset --help
```

**代码审阅入口**

| 想看什么 | 从这里开始 |
|---|---|
| 一帧如何进入数据集 | [录制器](record_lerobot_official.py) → [传感器与时间对齐](collector/sensors/) → [字段与维度](collector/schema/) → [落盘与编码](collector/storage/) |
| 原厂 VR 如何控制数采 | [手柄输入](vr_collector_control.py)、[反馈与复位](collector/teleoperation/)、[子任务标注](subtask_annotations.py) |
| DAgger 如何接管和交还 | [录制会话](dagger/session.py)、[权限仲裁与外部指令接口](dagger/gateway/)、[本机 V4 适配](dagger/v4/)、[经核验的厂商源码](vendor/) |
| 如何部署、处理和验证数据 | [部署向导](scripts/deploy_collector.py)、[离线数据工具](tools/data/)、[诊断](tools/diagnostics/)、[按子系统分组的测试](tests/) |
