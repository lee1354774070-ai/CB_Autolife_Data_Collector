# 云蝶 AutoLife 数据采集器

[English](README.md) · [366 后台上传](upload366/README.md) · [部署教程](docs/NEW_ROBOT_DEPLOYMENT_zh.md) · [采集教程](docs/COLLECTOR_USAGE_zh.md) · [全部参数](docs/PARAMETER_REFERENCE_zh.md)

在 S2 或 S3 上采集 LeRobot v3 数据。先选要记录的关节、位姿和传感器，再选用键盘、原厂手柄或 DAgger 录制。

<a id="setup"></a>
## 1. 在电脑上部署

在与机器人网络互通的电脑上打开终端。首次使用：

```bash
git clone https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
python3 scripts/deploy_collector.py --shell
```

已有仓库就进入原目录，先运行 `git pull --ff-only`，再运行部署命令。地址只需填机器人 IP，默认帐号 `ubuntu`、端口 `22`。首次连接先和管理员提供的 SSH 指纹核对。

| 终端提示 | 怎么填 |
|---|---|
| `connect/keep/main/other/exit` | 已部署的机器人：回车或 `connect` 只连接；`keep` 升级当前分支；`main` 切到主分支；`other` 列出分支；`exit` 退出。 |
| `(keep/main/other/exit) [keep]` | 显式指定 `--mode upgrade` 时，回车升级当前分支。 |
| `(backup/cancel) [cancel]` | 仅当新版也要改同一个普通文件时出现：`backup` 在机器人上保留现场副本并使用新版，回车取消。无关修改和备份原样保留。 |
| `Desired recording directory [/home/ubuntu/collector_data]:` | 回车选推荐路径；输入 `keep` 沿用现有位置，或输入机器人上的绝对路径。旧数据不会搬迁。 |
| `S3 wrist USB` | 安装和升级自动识别[新旧两种 S3 接线](docs/NEW_ROBOT_DEPLOYMENT_zh.md#wrist-ports)。映射正常无需操作。若询问是否补规则，确认机器人空闲、左右接线和序列号无误才填 `yes`；回车跳过。 |
| `(yes/edit/exit) [yes]` | 核对主机名、机身编号与数据盘；回车确认，`edit` 修改，`exit` 退出。 |

`COLLECTOR DEPLOYMENT SUCCESSFUL` 表示软件部署与合成数据读写通过；出现 `COLLECTOR DEPLOYMENT FAILED` 时先看 `Step` 和 `Reason`。首次投入使用前请按教程静止实录。[新机、原厂 Docker 镜像、升级、换电脑及部署后验收](docs/NEW_ROBOT_DEPLOYMENT_zh.md)。

<a id="parameters"></a>
<a id="action-modes"></a>
## 2. 先选录制参数

| 参数 | 用途与常用值 |
|---|---|
| `ROBOT_TYPE`、`IMAGE_SOURCE` | 启动器优先用本次显式设置，其次用部署时保存的站点值。都未指定时，录制标签用 `autolife_s3`，相机接口自动探测。未配置的 S2 请设 `ROBOT_TYPE=autolife_s2`。 |
| `WITH_DEPTH` | `0` 录头部及双手三路 RGB；`1` 再录头部深度。 |
| `WITH_HEAD`、`WITH_UPPER_WAIST`、`WITH_WAIST` | 基础为 14 维手臂和 2 维夹爪；可加头部 3 维、上腰 2 维或完整腿腰 4 维。两个腰部开关互斥。 |
| `WITH_EEF_STATE`、`WITH_EEF_ACTION` | 分别追加双手实测位姿和目标位姿；后续要自由组合导出，采集时两项都设 `1`。 |
| `WITH_FORCE`、`WITH_TACTILE` | 有相应硬件时分别开启六维力和触觉数据。[S3 更改接线后检查腕部串口](docs/NEW_ROBOT_DEPLOYMENT_zh.md#wrist-ports)。`TACTILE_EVENT_THRESHOLD_N` 标记接触事件，不限制夹爪力度。 |
| `ACTION_MODE` | 原厂遥操作通常用 `status_target`；DAgger 用 `joint`。 |
| `COLLECT_FPS`、`SYNC_REFERENCE_CAMERA`、`MAX_SYNC_DELTA_SEC` | 常用 `30` 帧/秒、`hand_left` 和 `0.03` 秒。若经常超差，先检查相机数据流。 |
| `ALLOW_JPEG_FRAME_FILL` | 默认 `0`（严格）。设为 `1` 可用过去真帧补相机缺口，参考路也可补；每路最多连续 3 帧，且不超过 100 ms。[使用说明](docs/COLLECTOR_USAGE_zh.md)。 |
| `TASK_TEXT`、`OUTPUT_BASE_DIR` | 整条 episode 的任务指令，以及机器人上的数据父目录。续录需沿用数据集名、机型、帧率和字段配置。 |

在**电脑终端**启动采集向导，可交互选择，也可预填传感器。采集预览处输入 `yes` 才会启动；这里直接回车是取消。

```bash
python3 scripts/start_collection.py --mode vr --set WITH_EEF_STATE=1 --set WITH_EEF_ACTION=1
```

<a id="modes"></a>
## 3. 选择采集模式

| 模式 | 遥操作入口 | 主要按键 |
|---|---|---|
| <a id="keyboard"></a>`keyboard` | 原厂遥操作，终端控制录制 | 回车开始，S 保存，D 丢弃，F 封口并继续待命，Q 收尾退出。 |
| <a id="vr"></a>`vr` | 原厂头显 App | 握住双 Grip，短按 A 开始、B 保存。V3 长按 A 丢弃；旧版 JSON 短按 Y 丢弃。 |
| <a id="subtask"></a>`subtask` | 同一原厂 App | `SUBTASKS_JSON` 定义阶段顺序。握住双 Grip，短按 B 标记，最后一次标记会保存；长按 B 后松开可提前保存。 |
| <a id="dagger"></a>`dagger` | [常驻 V4 网关](docs/DAGGER_GATEWAY_zh.md)，HTTPS `8447` | 就绪即录，任一 Grip 接管，双手松开保持；B 保存成功，短按 Y 丢弃，长按 Y 后松开保存失败样本。 |

原厂 V3：双 Grip 握住，长按 A 2 秒丢弃当前条；保存或丢弃已确认后，双 Grip 松开、摇杆回中，长按 B 2 秒请求已配置的姿态复位。均在松开面键时执行一次，不需配对或二次确认。见[手柄操作与复位配置](docs/COLLECTOR_USAGE_zh.md#factory-v3)。

**也可直接 SSH 录制**。在**机器人终端**执行：

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
bash start_lerobot_official_collect.sh WITH_DEPTH --help
COLLECTOR_MODE=keyboard TASK_TEXT='Pick up the water bottle.' \
  bash start_lerobot_official_collect.sh hotel_water
```

<a id="data"></a>
<a id="recovery"></a>
<a id="first-frame-extraction"></a>
<a id="conversion"></a>
<a id="references"></a>
## 4. 保存与检查

等保存完成再退出；`save_queued` 不是已落盘。本例数据在 `$OUTPUT_BASE_DIR/hotel_water/dataset`，同级 `logs/` 为本次运行日志。

[四种模式示例和续录](docs/COLLECTOR_USAGE_zh.md) · [检查数据、提取首帧及导出 joint/EEF](docs/INSTRUCTION_zh.md) · [采集环境和下载选项](docs/ENVIRONMENT_SETUP_zh.md)
