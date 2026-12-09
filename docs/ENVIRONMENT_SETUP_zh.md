# 配置采集环境

[English](ENVIRONMENT_SETUP.md) · [部署机器人](NEW_ROBOT_DEPLOYMENT_zh.md) · [全部参数](PARAMETER_REFERENCE_zh.md)

新装或升级机器人时，**首选电脑端部署向导**。只有需要单独准备、检查采集环境时，才在机器人上运行本页后半部分的命令。

```bash
python3 scripts/deploy_collector.py --shell
```

## 选择后端

| 选项 | 适用情况 |
|---|---|
| `--backend auto` | 默认；可用时选择兼容的 NVIDIA 环境，否则用 CPU。 |
| `--backend nvjpeg` | 要求 NVIDIA JPEG 解码。GPU 检查失败时，先排查驱动与采集环境。 |
| `--backend cpu` | 使用 CPU 解码，也适用于没有受支持 NVIDIA 设备的机器人。 |

环境**名字**不是后端开关。录制时通过 `JPEG_DECODER` 选图像解码器，`VIDEO_ACCELERATOR` 单独选择 RGB 视频编码器。已有站点升级且必须使用 GPU 解码时，在电脑上执行：

```bash
python3 scripts/deploy_collector.py --mode upgrade --backend nvjpeg --shell
```

<a id="conda-downloads"></a>
## 下载 Python 和 Conda 包

**联网、从头创建且使用公开 conda-forge** 时沿用默认值即可。查看终端 `Conda download route:`，可知机器人使用官方源还是清华镜像；不用选国家或修改 `.condarc`。克隆环境、自定义或受限频道、离线站点沿用各自的来源。已开始的下载不会中途换源。

<a id="torch-downloads"></a>
## 下载 Torch

缺少可自动下载的 Torch wheel 时，查看 `Torch download route:`（官方源或南京大学镜像）。该选择独立于 Conda 源。离线站点须备齐对应 Conda 包与 Python wheel，`--package-access offline` 禁止下载。部署中断后先确认原安装进程已退出，再[重跑电脑端部署向导](NEW_ROBOT_DEPLOYMENT_zh.md#clone-recovery)。

## 在机器人上单独建环境

适用于已具备 Conda、ROS 2 Jazzy 的 Linux x86_64 宿主机。先检查 Conda 所在磁盘，CPU 至少预留 6 GiB，GPU 至少 16 GiB；克隆较大环境时还需更多空间。使用**新的**环境名，不要填原厂环境。下面的创建命令按需选一条。

```bash
cd "$HOME/CB_Autolife_Data_Collector"
python3 scripts/setup_collector_env.py --help
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg --dry-run
```

```bash
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg
```

```bash
python3 scripts/setup_collector_env.py --name collector_cpu --backend cpu
```

`--clone 环境名或绝对前缀` 使用已有兼容环境作来源。非标准路径用 `--conda /实际路径/bin/conda`、`--ros-setup /实际路径/setup.bash` 指定。手动安装时 `--package-access site` 按站点策略允许下载；`--resume` 用原参数继续本工具未完成的安装。

要**检查**已创建的 GPU 环境，并查看其解释器，不需重装：

```bash
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg --check
conda run -n collector_gpu python -c 'import sys; print(sys.executable)'
```

正式部署的机器人直接加载站点配置，以其中的解释器为准；投入采集前执行[静止录制与续录检查](NEW_ROBOT_DEPLOYMENT_zh.md#stationary)。

```bash
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
printf '%s\n' "$LEROBOT_PY"
"$LEROBOT_PY" --version
```
