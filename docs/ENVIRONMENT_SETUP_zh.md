# 一键部署 Collector 环境

[English](ENVIRONMENT_SETUP.md)。从电脑部署新机器人、升级老机器人，或只是换了电脑、网络，请先看[单终端部署指南](NEW_ROBOT_DEPLOYMENT_zh.md)。部署向导会处理 SSH 和采集目录；下面的工具只配置 Python 环境，不需要提前单独运行。

已有部署的 GPU 解码不可用时，在电脑上用[部署向导自动修复 nvJPEG](NEW_ROBOT_DEPLOYMENT_zh.md#gpu-repair) 即可。下面的手动工具不会原地修改其他环境，`--check` 始终只读。

在**机器人终端的Collector目录**执行。支持Linux x86_64、ROS 2 Jazzy/Python 3.12，需要已安装Conda和系统ROS；不适用于Thor/Jetson ARM。

```bash
# 自动检测NVIDIA GPU，新建名为collector的独立环境
python3 scripts/setup_collector_env.py
```

有可用NVIDIA GPU时安装CUDA版PyTorch；没有时安装CPU版。已经检测到GPU但安装/实际GPU探针失败时会报错，不会把失败伪装为GPU已启用。
脚本不安装Conda、ROS、SDK、驱动、原厂遥操作或DAgger依赖，不停止任务、不重启服务、不读取相机、不发送控制指令。

## 常用命令

```bash
# 强制GPU；没有可用GPU/驱动时在安装前退出
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg

# 强制CPU，适用于只有Intel核显的机器人
python3 scripts/setup_collector_env.py --name collector_cpu --backend cpu

# 克隆已有环境，在副本中安装；不修改原lerobot环境
python3 scripts/setup_collector_env.py --name collector_gpu --clone lerobot --backend nvjpeg

# 先查看安装命令，不创建环境、不下载
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg --dry-run

# 检查已有环境，不安装包、不修改环境配置
python3 scripts/setup_collector_env.py --name collector_gpu --backend nvjpeg --check

python3 scripts/setup_collector_env.py --help
```

默认安装环境位于Conda根目录的`envs/<name>`。可用`--conda /path/bin/conda`指定Conda，
用`--ros-setup /opt/ros/jazzy/setup.bash`指定ROS入口。`--clone`接受已有环境名或绝对路径。

**已有同名环境不会被覆盖。** 同名环境不能同时运行两个安装程序。`base`、`lerobot`、`robot_env`、`robot_env_v3`、`cuda_env` 只允许 `--check`，不允许作为安装目标。

部署预览先显示 `Package access`。站点允许联网时，确认后只做一次普通 Conda 克隆，复用缓存、缺包才下载；不再先做会报错的离线试克隆。单独运行本工具时，联网前选择 `download` 或 `offline`，回车取消；非交互可明确传 `--package-access site` 或 `--package-access offline`。站点强制离线时不能覆盖：Conda 只用本地缓存，pip 只用已安装的软件包或 `PIP_FIND_LINKS` 指定的本地绝对目录中的固定版本 wheel，不查网络索引、不构建源码或下载间接依赖。离线站点须预备间接依赖，仍由 `pip check` 全量检查。缓存缺包只提示一次；磁盘、权限、包源和校验的真实错误仍会显示。

部署失败优先按[电脑端向导的恢复流程](NEW_ROBOT_DEPLOYMENT_zh.md#clone-recovery)重试。单独使用本工具时，仅对本工具创建、参数完全相同的失败环境，在原命令后加 `--resume`。有完整创建回执才跳过克隆；若创建失败且目标不存在就重新创建。无法证明完整的旧目录不会修改。本次尝试新产生的非空残留保存在终端显示的 `.collector-incomplete-*/prefix`，不是已启用环境，但会占用磁盘空间。

<a id="conda-downloads"></a>
## Conda 下载 Python

确认联网后，**新建**环境且仅配置标准公共 conda-forge 时，机器人会实测上游与[清华镜像](https://mirrors.tuna.tsinghua.edu.cn/help/anaconda/)。两边读取同一份公开的 base 环境 Python 包；不能确定其来源时改读 Linux 软件包索引。每边最多读取 256 KiB，传输限时 5 秒。终端的 **Conda download route:** 会显示两边速度。清华快超过 25%，或只有清华可用时选清华；速度接近或都测不出时保留原渠道。

选择只用于本次建环境，不改 Conda 配置，也不会给正在下载的任务中途换源。克隆、离线、自检、预览、自定义源和受限站点策略都不做这项测速。选源后若出现缺包或校验错误，会保留 Conda 的真实报错，不用第二次安装掩盖它。

<a id="torch-downloads"></a>
## Torch 自动选源

仍用原部署命令。确认允许联网后，**机器人本机**检查缺少哪些 CPU 或 CUDA 包，再从官方源和[南京大学镜像](https://help.mirrors.nju.edu.cn/pytorch/)各读同一个实际 wheel 的一小段（每边最多 512 KiB）。南大比官方快超过 25%，或只有南大可用时选南大；速度接近选官方，两边都测不出时先试官方。终端的 `Torch download route:` 会显示选择结果和两边实测速度。不询问国家，不看电脑的位置，也不靠 ping 或公网 IP 判断。

- 只补缺少的 Torch、torchvision、按需启用的 torchaudio，以及锁定的 CUDA 库和 Triton。南大 PyTorch 索引中的 Triton 链接仍在海外，国内路径会改用[南大 PyPI 镜像](https://help.mirror.nju.edu.cn/pypi/?mirror=NJU)上内容相同的文件。
- 文件暂存在 Conda 所在磁盘。全部通过[官方 SHA-256 和大小校验](../scripts/torch_wheels.json)后才交给 pip 安装。超时、缺包或下载截断时可换源重试该文件；哈希不符则停止。不改系统 pip 配置或 Conda 源。
- `--check`、`--dry-run`、离线或 pip 禁用索引、Torch 依赖已齐全时都不测速。其他 Collector 软件包仍使用站点原配置。已经在运行的旧安装不会中途切换，不要同时启动另一个安装进程。

## 安装与验证内容

固定采集基线：LeRobot 0.6.0、torch 2.7.1、torchvision 0.22.1、datasets 4.8.5、
PyArrow 25.0.0、PyAV 15.1.0、NumPy 2.2.6、OpenCV headless 4.13.0.92。
GPU版使用cu126，CPU版使用cpu；其余间接依赖仍由pip解析，不是完整离线锁文件。
torch/torchvision版本组合来自[PyTorch官方安装说明](https://pytorch.org/get-started/previous-versions/#v2-7-1)。

**仅针对克隆副本：** 已有 TorchAudio 才将其对齐到 torch 的版本和后端（`2.7.1+cu126` 或 `2.7.1+cpu`），并验证原生库能导入。已有 Streamlit 则保留其版本，优先用 PyArrow `25.0.0`；仅当它明确排除此版本且接受 `25.0.1` 时才选补丁版（例如 Streamlit `1.66.1`）。两者都不满足就停止，不卸载 Streamlit，也不跳过 `pip check`。没有这两个可选包的环境不补装它们。解析结果在 pip 执行前写入安装记录，供中断后续装；原厂克隆源只读。

不安装LeRobot全部模型训练extra，也不安装本工具不需要的torchcodec，以避免无关框架升级。
克隆模式会复制源环境；新建模式需要联网获取Conda与pip包。安装前要求GPU至少16 GiB、CPU至少6 GiB空闲空间。
这是最低预检，不是磁盘配额；大型克隆源可能需要更多空间。

安装后自动检查：

- `pip check`依赖一致性。
- ROS消息类型、录制器和LeRobot真实导入。
- GPU模式实际解码一张合成JPEG，CPU模式明确使用OpenCV。
- 在临时目录生成一条三帧合成LeRobot数据，保存后核对Parquet行数及MP4实际解码帧数，随后清理临时数据。

检查过程不创建ROS节点、不连接硬件。通过不代表真实相机同步、手柄、DAgger、深度视频或硬件视频编码已经验收。
录制JPEG解码和保存时NVENC/VAAPI是两个独立功能，详见[GPU JPEG](GPU_JPEG_zh.md)及[视频编码](GPU_ENCODING_zh.md)。

## 用新环境采集

安装成功会为**新环境本身**配置`LEROBOT_PY`。重新激活环境后生效，不修改`.bashrc`或启动器默认路径：

```bash
conda activate collector_gpu
# 保留原来的任务、模式、关节和相机参数
JPEG_DECODER=nvjpeg TASK_TEXT="Pick up the water bottle." \
bash start_lerobot_official_collect.sh pick_water
```

也可以不激活，明确传入解释器，路径按本机Conda位置修改：

```bash
LEROBOT_PY=/home/ubuntu/miniconda3/envs/collector_gpu/bin/python \
JPEG_DECODER=nvjpeg TASK_TEXT="Pick up the water bottle." \
bash start_lerobot_official_collect.sh pick_water
```

`JPEG_DECODER=nvjpeg`要求GPU成功；默认`auto`允许启动时回退CPU。`ROBOT_PY`仍指向原厂`robot_env`，
用于VR/相机辅助，不要一起改成新环境。首次采集前仍须检查机器人、相机及关节服务状态。

安装器的`--check`不会为外部创建的环境设置`LEROBOT_PY`；这种情况使用上面的显式路径命令。

## 验证范围

当前合并版验证及限制见[VALIDATION](VALIDATION.md)。安装器使用合成输入检查环境，不能代替真实遥操作或DAgger运动验收。
