# 一个终端完成 Collector 部署

[English](NEW_ROBOT_DEPLOYMENT.md) · [部署后的使用教程](COLLECTOR_USAGE_zh.md) · [全部参数](PARAMETER_REFERENCE_zh.md)

全程只用**电脑的一个终端**，不需要再开窗口登录机器人，也不需要 NAS 或事先准备公钥。只有电脑需要访问这个代码仓库。传统镜像复用宿主机的 ROS 2 Jazzy、Git、Conda 和原厂 SDK；[新刷的容器化原厂镜像](#factory-host)可以自动补装宿主机依赖。向导不会刷机或启动硬件服务。

<a id="wizard"></a>
## 1. 准备电脑

Linux、macOS 或 Windows 的 WSL Ubuntu 均可使用 Bash。Ubuntu/WSL 缺少工具时复制执行：

```bash
sudo apt-get update && sudo apt-get install -y bash python3 git openssh-client
```

新 Windows 电脑可先在管理员 PowerShell 执行 `wsl --install -d Ubuntu`，按提示重启并完成 Ubuntu 用户设置后，在 Ubuntu 终端执行上面的命令。macOS 缺 Git 时使用 `xcode-select --install`。检查 Python 3.9+、Git 和 OpenSSH：

```bash
python3 -c 'import sys; assert sys.version_info >= (3, 9); print(sys.version)'
git --version
ssh -V
command -v ssh-keygen
```

**这台电脑第一次用**，复制下面两行。机器人自己不需要 GitHub 帐号，代码由电脑传入：

```bash
git clone --branch main https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
```

**电脑上已经有独立仓库**，不用重新 clone。进入原目录（例如 `cd ~/Desktop/CB_Autolife_Data_Collector`），再执行：

```bash
git remote -v
git status --short --branch
git pull --ff-only
```

若电脑仓库有本地改动或提交分叉，保留并核对，不要 reset。向导不上传未提交文件。新装使用电脑当前已提交的 HEAD；升级只传预览列出的来源分支及其提交。以下三种情况选一种。

<a id="new-robot"></a>
## 2A. 新机器人：从头安装

```bash
python3 scripts/deploy_collector.py --shell
```

**每一步怎么填：** 不会显示下表所有问题。能从机器确认的项目不需要填，只有需要操作人员判断时才问。

<a id="factory-host"></a>
**新刷的原厂容器化镜像（367 这类布局）：**

1. 在电脑运行上面的命令，填机器人当前 IP，核对 SSH 指纹；需要时在本终端输入登录密码。宿主机需要普通 SSH 帐号、系统 Python 3.12、curl、本机 Docker 读取权限和软件包网络；补系统包时需要 sudo。原厂手臂和视觉容器须已运行并共享宿主机网络与 IPC，向导不会代为启动。
2. 缺系统依赖时，第一份预览显示要装哪些包和 Miniforge 的路径。核对机器人后回车，只批准**宿主机准备**。遇到 sudo 提示就输入机器人帐号密码。已有可用 Conda 会复用；不整机升级、不装驱动、不改密码。
3. 第二份预览才是正式部署。提示机型时按机身标签填（367 填 `s3`）；存储目录回车接受 `~/collector_data`。ROS 域从手臂容器读取。ALSHM 使用视觉容器内匹配的 CPython 3.12 SDK：优先核验原始 wheel，否则逐文件核验已安装包的 RECORD。**不需要填写容器里的克隆路径。** 核对代码、环境和数据路径后确认。
4. 分别看软件与合成 Parquet/MP4 验证、真实关节状态/目标、头部和双手 RGB 连续帧解码。某路 `NOT VERIFIED` 不能算实机采集通过，即使软件安装成功。全程不启动录制、不移动机器人。中断后重跑同一条命令；此前已确认安装的系统包会保留，不覆盖来源不明的环境。仅首次安装走此流程，SSH 连接和分支升级不会装系统包。

| 看到的提示 | 填什么、怎么判断 |
|---|---|
| `Enter your robot's IP address:` | 只填机器人的当前 IP，例如 `192.168.48.177`（仅示例），然后回车。默认 SSH 帐号为 `ubuntu`、端口为 `22`。使用 DNS 或非默认帐号、端口时，见[部署参数说明](PARAMETER_REFERENCE_zh.md)。 |
| SSH 首次连接，询问 fingerprint | 将屏幕上的 SHA256 与管理员通过可信渠道给的主机指纹对照。相同才输入 `yes` 回车；未知、不一致或提示密钥变化时先核实，不跳过检查。更换 IP 后可能再次出现。 |
| `…'s password:` | 输入**机器人登录密码**后回车；屏幕不显示字符是正常的。已有可用密钥则跳过。若出现 `Connection closed` 或 255，不代表一定是密码错了；检查屏幕上的 SSH 原因与网络后，可在本终端选 `retry`。 |
| 机身编号 / 型号（通常不问） | `autolife-robot-367` 的后缀能确认编号是 `367`，**不能据此断定是 S3**。识别不出来时按机身标签填编号或 `s2`/`s3`。向导为 S2 写 `ROBOT_TYPE=autolife_s2`，为 S3 写 `ROBOT_TYPE=autolife_s3`。 |
| 相机接口、ROS 域、采集环境 | 正常情况下**无需输入**。新机相机默认 `auto`，检查 ALSHM/旧 SHM 标记；有标记不等于正在出有效帧。ROS 域取站点/原厂值，都没有则明确显示**默认 0**。新采集环境默认叫 `collector`；编解码后端独立为 `auto`。现有合格环境只校验，不覆盖。 |
| Conda、克隆源、原厂辅助 Python（探测失败才问） | 向导会查找常用 Conda 安装并在候选解释器（含 `robot_env_v3`）里试导入。新环境需要 ALSHM 时，克隆源须为含真实相机 SDK 的 Python 3.12 Conda 环境名或绝对前缀；不知道就选 `q`，别猜。辅助 Python 填**可执行文件**，仅键盘直读相机可填 `-`。找不到 Conda 时可填机器人端 **conda 程序**绝对路径、输入 `shell` 当场检查，或 `q` 停止。不修改原厂环境。 |
| `Current recording directory` / `Recommended recording directory` | 前者是当前站点配置的路径（或旧启动器能读出的默认路径），不代表该盘已挂载；`(not configured)` 表示未配置。后者是**机器人上**的推荐位置，通常为 `/home/ubuntu/collector_data`。 |
| `Desired recording directory [/home/ubuntu/collector_data]:`（新装和升级都会问） | **直接回车**选推荐目录，即使当前目录不同；**输入 `keep`** 沿用当前目录，适合继续录入原数据集。也可直接填机器人上的绝对路径，例如已挂载数据盘上的 `/mnt/data/recordings`。不清楚有哪些盘可输入 `list`，确认用途后填编号；`quit` 取消。不合适的路径会回到本题，不需要开 Shell 或编辑文件。 |
| 最终部署预览 | 核对主机/编号、版本、型号/ROS 域、解释器、相机和磁盘**实际来源**。看到 `Is this the target robot? (yes/edit/exit) [yes]:` 时，**回车或 `yes` 确认**。`edit` → `target` 重新核验地址；`edit` → `settings` 修改当前机器的设置。`exit` 取消 Collector 安装，不会回滚此前已单独确认的宿主机软件。已显式传入的 `--robot-id`、`--user` 和 `--port` 仍然生效。 |
| `Enter passphrase…`（电脑没有密钥，或私钥加了密） | 这是**本电脑的私钥口令**，不是机器人密码。按站点规定设置；新口令需输入两次。向导只登记公钥，不重复添加，然后另建一次只允许公钥的连接验证免密登录。不会上传私钥或保存机器人密码。 |
| 预览中的 `Package access` | `SITE`：确认后允许下载缺包。新建标准 conda-forge 环境时[为 Python 选择上游或清华](ENVIRONMENT_SETUP_zh.md#conda-downloads)，克隆和自定义源不变；Torch 缺包时[另选官方或南大镜像](ENVIRONMENT_SETUP_zh.md#torch-downloads)。`OFFLINE`：只用本地包，不测速、不联网重试。无需再次确认补包。 |
| `COLLECTOR DEPLOYMENT SUCCESSFUL` | 环境和 LeRobot 合成数据读写通过，并已确认机器人启用的提交。只读遥操检查单独报告；带 `--shell` 时随后进入机器人终端，接着做[部署后验收](#after-install)。 |
| `COLLECTOR DEPLOYMENT FAILED` | 先看失败步骤 `Step:` 和原因 `Reason:`，再决定是否重试。若安装中途断连，远端结果尚未确认，先核实。主动在确认处选 `exit` 只显示 `Cancelled`。 |

**以 367 为例（不用 NAS）：** 帐号 `ubuntu` 的预览应为 `Data: /home/ubuntu/collector_data`。`/home/ubuntu/autolife_config_v3` 在截图中对应 `/dev/nvme0n1p4`，格式 `ext4`；“可写”只代表有写权限，不代表可以拿来存数据。不用手动建 `nas`。若最终预览选的是原厂配置目录，**输入 `exit` 取消**，再在电脑仓库内运行：

```bash
git pull --ff-only
python3 scripts/deploy_collector.py --shell
```

最终确认后，向导在核实过的可写父目录下**先创建缺少的目录，再安装或检查环境**；已有目录和文件不清空。若后续环境安装失败，已经确认创建的空目录会保留供重试，不会启用未验证的代码。本地盘可能与系统共用空间，录制前注意剩余容量。

<a id="clone-recovery"></a>
**首次部署克隆失败后怎么恢复（包括 367）：** 在电脑的同一终端执行上面的两条命令。若旧版只留下失败记录、没有环境目录，向导会沿用原名；若已有无法证明完整的旧目录，向导会原地保留它，预览可能显示 `collector_retry` 等空闲名称。使用最终回执中的解释器即可。新版会记录 Conda 是否完整创建了环境：之后若只是 pip 安装失败，重试不必重新克隆。不能只凭已有 `bin/python` 判定成功。若补包时包源不可达，先恢复网络，或请管理员备齐相同版本的缓存包，再重跑；不用再开终端或手动删环境。离线站点请在本地准备匹配的 Conda 包和 Python wheel；缓存不全只提示一次。

**367 停在了 `collector_retry/bin/python -m pip check`：** 更新电脑端仓库后重跑原向导，填机器人当前地址。安装记录匹配时，预览会显示 `Environment: resume .../envs/collector_retry/bin/python`。只在这个副本中更换不匹配的 TorchAudio，以及 Streamlit 不接受的 PyArrow；**不要在 `robot_env_v3` 里执行 pip**。如果预期续装但显示 `create`，先输入 `exit` 取消，核对安装记录。

<a id="existing-robot"></a>
## 2B. 老机器人：保留数据升级

先让操作人员正常结束采集、后台保存和控制器会话。在**电脑独立仓库**执行：

```bash
python3 scripts/deploy_collector.py --mode upgrade --shell
```

1. 输入机器人 IP。没指定 `--mode` 时，已有机器人显示 `connect/keep/main/other/exit`：回车仅连接，选分支就直接进入升级，不会再问一遍。
2. 显式指定 `--mode upgrade` 时提示 `(keep/main/other/exit) [keep]`，选择要更新的**机器人分支**：

| 输入 | 效果 |
|---|---|
| 回车或 `keep` | 保持当前分支，仅做快进更新。如果原本处于 detached HEAD，则保持该状态，以电脑当前已提交的 HEAD 为来源。 |
| `main` | 切到并更新 `main`。验证成功后**删除机器人本地的原分支名**。 |
| `other` | 输入编号或名称选择。列表标明机器人和电脑各有什么分支；缺少部署入口的电脑来源单独列为不可用。机器人上没有目标分支时会创建。从 `main` 切走也会删除机器人本地的 `main` 分支名。 |
| `exit` | 取消，不应用升级。 |

3. 来源优先用**电脑上的同名本地分支**，不存在才用电脑已缓存的同名 `origin` 分支。要刷新远程分支列表，先在**电脑上**执行 `git fetch origin`；这不会自动推进已有的本地分支。若现场分支只存在于机器人，向导会让你明确填写来源分支；不确定就回车返回菜单，不会悄悄改用 `main` 或强制覆盖。机器人不需要连 GitHub。
4. 核对预览的 `Workstation source`（电脑来源）、`Robot branch`（机器人分支变化）、**选定的录制目录及实际磁盘来源**，再输入 `yes`。更换录制位置时预览会显示“旧目录 → 新目录”。例如 343 选 `main` 应显示 `collector/s3-camera-640 -> main`；要原地更新现场分支则在分支菜单选 `keep`。只要求**目标分支**能快进；目标已分叉、被另一工作树占用、机器人有未提交改动、正在采集，或确认后目标发生变化，都不会强行升级。

切换时，预览会明确写出将删除哪个分支。新分支和提交验证成功后，只删除机器人本地的原分支名；机器人其他分支、电脑和 GitHub 的分支不动。原提交仍可通过终端打印的 `refs/collector/rollback/<old-sha>` 找回，不出现在分支列表。如果原分支在切换期间被更新或被其他工作树占用，脚本会保留它并报告清理失败；先检查当前检出状态再重试。

**例：352 原来配的是 `/home/ubuntu/nas`。** 不再使用 NAS 时，在目录提示处回车；核对预览显示 `/home/ubuntu/nas -> /home/ubuntu/collector_data` 及剩余空间，再确认。只有确认后才会按需建目录，部署启用时才保存新的站点默认值；历史数据不搬迁、不删除。如果要续录 NAS 上的旧数据集，则恢复真实挂载后在目录提示输入 `keep`。看似 NAS 实际落在系统盘或用户盘的路径、原厂配置目录都会被拒绝，不会自动换盘。通过 SSH 直接启动采集时，先在该终端运行 `source "$HOME/.config/autolife_collector/site.env"` 加载已保存的配置。

<a id="gpu-repair"></a>
### 自动修复 GPU 环境（SHM / ALSHM）

1. 通常不用填显卡、CUDA 或环境名。向导检测显卡和驱动，在录制所用的 Python 中实际解码已知图像。已能解码就复用，即使版本比安装器新也不降级。站点明确指定 CPU 时尊重原设置。**要求必须使用 nvJPEG**（包括原来配置为 CPU 的站点）就在电脑运行：

   ```bash
   python3 scripts/deploy_collector.py --mode upgrade --backend nvjpeg --shell
   ```

2. 核对预览里的显卡、驱动、原环境、目标环境、下载策略和剩余空间。修复时从已验证的 Python 3.12 环境克隆出 `collector_nvjpeg`，重名就选空闲编号。没有合适的克隆源时，**只有相机接口不依赖原厂 SDK 才会从零创建环境**。安装的是 CUDA 12.6 版 torch 2.7.1 和 torchvision 0.22.1，Conda 所在磁盘至少留 16 GiB。一次确认即覆盖联网策略允许的缺包下载，离线站点绝不下载。
3. **先验证再启用**：新环境须通过真实 GPU JPEG 像素检查、ROS 导入、所需 SDK 和 LeRobot 合成读写。GPU 修复只更新 `LEROBOT_PY`、`JPEG_DECODER`；独立的存储选择可更新 `OUTPUT_BASE_DIR`。其余配置、已有环境和数据保留。已打开的机器人终端如果导出过旧值，重新执行 `source "$HOME/.config/autolife_collector/site.env"`。
4. 失败看 `Reason:`：GPU 不可见、驱动太旧、离线包不全、验证失败都不会降级到 CPU 报成功。不装系统驱动或 CUDA Toolkit，不重启硬件服务。处理原因后重新运行原命令；如果所选旧分支不包含独立环境修复功能，选择 `main` 或已更新的分支。只会续装归属、来源匹配的环境。ROS 图像已经解码，不用 nvJPEG；合成验证不代表真机相机帧率通过验收。

<a id="existing-access"></a>
## 2C. 已部署机器人：只换电脑或换网络

让电脑接入能访问机器人的网络（同一 Wi-Fi 或已批准的可路由网络/VPN）。完成第 1 步后执行：

```bash
python3 scripts/deploy_collector.py --mode connect --shell
```

输入机器人**当前**的 IP，核实指纹与主机，再在目标确认处按回车或输入 `yes`；`edit` 重新输入地址，`exit` 取消。这条路径只处理 SSH 身份与密钥，不检查或更新 Collector、ROS、环境或数据，机器人正在录制时也可用。进入 Shell 后勿额外启动任务。不必事先知道自己的公钥。如果站点只允许预登记公钥、禁用密码登录，在电脑执行下面的离线命令，仅把输出的公钥和指纹交给管理员，不发私钥：

```bash
python3 scripts/deploy_collector.py --prepare-key
```

**电脑端可选命令：**

```bash
python3 scripts/deploy_collector.py --help
python3 scripts/deploy_collector.py --dry-run
python3 scripts/deploy_collector.py --advanced --shell
```

只有需要手动覆盖型号、ROS 域、相机接口、环境名、后端、克隆源或辅助 Python 时才用 `--advanced`；选择存储位置不需要它。`--identity` 可指定电脑上其他私钥。见[完整参数手册](PARAMETER_REFERENCE_zh.md)。向导、环境安装器和遥操自检的终端提示均为英文。

<a id="after-install"></a>
## 3. 先验部署，再验真实输入

向导在**激活版本之前**验证代码和环境，不会启动相机或发运动指令。版本激活后自动监听遥操话题 5 秒。下面的相机与实际录制验收另做，需要空闲机器人。用 `--shell` 时仍在当前终端，无须额外 SSH；未加则可用上面的 `--mode connect --shell`。先确认终端所属主机和提交：

```bash
hostname
git -C "$HOME/CB_Autolife_Data_Collector" branch --show-current
git -C "$HOME/CB_Autolife_Data_Collector" rev-parse HEAD
```

**只复测遥操输入（电脑终端，不重装）：**

```bash
python3 scripts/deploy_collector.py --check-teleop --teleop-seconds 10
```

按提示填机器人地址并核对主机编号。`state` 是双臂和夹爪实测值；`targets` 是同一状态包中的控制目标，数值变化范围只统计双臂，不把夹爪实测值当成专家指令。`factory_buttons` 是原厂输入，`v4_buttons` 是可选的 V4 公共输入。`OBSERVED` 表示窗口内持续收到了近期、格式可解析的消息，不是控制权或真实运动的证明。没有手柄、数据格式不对、只有单包或信号已过期会分开显示；`NOT VERIFIED` 不影响安装。要核对示教对应的动作目标，可在下一次正常遥操时重测。不发送控制指令、不启动录制，也不自动切到 VR 或 DAgger。

<a id="live-input"></a>

### 机器人：加载站点配置和验证输入

在新 Bash 终端按下列顺序加载：先加载 ROS，再加载站点配置，避免脚本里的旧编号覆盖本站值。自定义 ROS overlay（不在默认位置）在 ROS 脚本之后、站点配置之前 source。本机 DDS 默认使用回环；只有设备方要求时设置自己的 DDS 配置并保证检查命令和录制器看到相同的域/接口。不要为了跨网 SSH 将 ROS 开放到公网。

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
: "${ROBOT_ID:?set ROBOT_ID}" "${ROS_DOMAIN_ID:?set ROS_DOMAIN_ID}" "${ROBOT_TYPE:?set ROBOT_TYPE}"
: "${LEROBOT_PY:?set LEROBOT_PY}" "${OUTPUT_BASE_DIR:?set OUTPUT_BASE_DIR}"
test -x "$LEROBOT_PY"
test -d "$OUTPUT_BASE_DIR" && test -w "$OUTPUT_BASE_DIR"
findmnt -T "$OUTPUT_BASE_DIR" -o TARGET,SOURCE,FSTYPE
df -h "$OUTPUT_BASE_DIR" /dev/shm
export CYCLONEDDS_URI="${COLLECT_CYCLONEDDS_URI:-$CYCLONEDDS_URI}"
topic="/topic_arm_whole_body_and_gripper_current_joints_status_${ROS_DOMAIN_ID}_${ROBOT_ID}"
ros2 topic info "$topic"
timeout 10s ros2 topic echo "$topic" --once
```

**通过条件：**挂载源与站点记录相同，目录可写且空间足够；ROS 不仅列出话题，还在限时内收到包含左右臂/夹爪状态和预期目标的真实包。不同服务名按设备方提供的名称只读查状态，不因异常自动重启。对于相机分两条路径：

```bash
if [ -e /dev/shm/alshm_camera_rgbd_head_rgbd ]; then
  printf '%s\n' 'SDK 3.x ALSHM detected'
  "$LEROBOT_PY" -c 'from autolife_robot_sdk.shm.catalog import open_camera_channel, robot_camera_channels'
else
  ls /dev/shm/camera_metadata_struct_{rgbd_head_color,hand_left_jpeg,hand_right_jpeg}
fi
```

普通三种模式可不设 `IMAGE_SOURCE`，启动器探测到 SDK 3.x 头流时选 `alshm`，否则选 `shm`。同型号也要据实选择；不要复制旧机器的 `IMAGE_SOURCE=shm` 到 ALSHM 机。文件存在不代表持续出帧；实际解码、时间同步和数据落盘在下一步验收。带力/触觉的机器还需采集解释器能导入 HangKai/Agile 对应 SDK 读接口，并有双侧实时测量；未安装的功能保持关闭。

<a id="stationary"></a>

## 4. 验收：静止录制、保存、续录、逐帧解码

仅在无人运行另一采集/控制任务、机器人已静止、且现场允许时进行。若本站配置了 `~/.config/autolife_collector/camera_session.json`，启动/退出采集可能切换并恢复原厂视觉配置；先向管理员确认窗口。下面只用键盘录制，不启动模型或控制器。用新建的非训练目录，不混入正式数据。

```bash
unset VR_CONTROL SUBTASKS_JSON ACTION_MODE
CHECK_DIR="$(mktemp -d "$OUTPUT_BASE_DIR/NOT_TRAINING_install_XXXXXX")"
run_check() (
  test -n "$CHECK_DIR" && test -d "$CHECK_DIR" || exit 1
  export OUTPUT_BASE_DIR="$CHECK_DIR" COLLECTOR_MODE=keyboard ACTION_MODE=status_target
  export WITH_HEAD=0 WITH_UPPER_WAIST=0 WITH_WAIST=0 WITH_DEPTH=0
  export WITH_EEF_STATE=0 WITH_EEF_ACTION=0 WITH_FORCE=0 WITH_TACTILE=0
  export FALLBACK_ACTION_TO_STATE=0 CAMERA_ONLY=0 START_HAND_PRODUCER=0
  export COLLECT_FPS=30 MIN_CAMERAS=3 BACKGROUND_SAVE=0
  export ALLOW_JPEG_FRAME_FILL=0 SYNC_REFERENCE_CAMERA=hand_left MAX_SYNC_DELTA_SEC=0.03
  export TASK_TEXT='Stationary installation check - NOT TRAINING'
  bash start_lerobot_official_collect.sh rgb_check
)
run_check
```

确认启动摘要的机器人/域、输出目录和三路相机 `rgbd_head_color, hand_left, hand_right` 正确。**Enter 开始，静止 5–10 秒，S 保存；等真正的保存成功，再 Q 退出并等到 shell 返回。** 在同一终端再运行一次 `run_check`，重复操作。第二条应追加而非覆盖。任何一次 invalid、相机缺失或等待超时都不算通过：保留日志，查明原因，不调低 `MIN_CAMERAS`，不靠放宽同步阈值过关。

**首次 Q 返回后，在同一机器人终端复制此命令启动第二次录制，重复 Enter、S、Q：**

```bash
run_check
```

**机器人终端，第二次 Q 返回后：** 下面的检查专用于刚建的两条、16 维、三路 RGB 验收集。它读取真实 Parquet 行并解码所有 RGB 视频，而非只看 MP4 大小或容器标称帧数；每路合计须等于已保存总行数。

```bash
DS="$CHECK_DIR/rgb_check/dataset"
"$LEROBOT_PY" collector_control.py summary --dataset-root "$DS"
"$LEROBOT_PY" collector_control.py sync-report --sync-log "$DS/sync_log.jsonl"
PYTHONOPTIMIZE=0 "$LEROBOT_PY" - "$DS" <<'PY'
import json, sys
from collections import defaultdict
from pathlib import Path
import av
import pyarrow.parquet as pq

root = Path(sys.argv[1])
info = json.loads((root / "meta/info.json").read_text())
assert info["fps"] == 30 and info["total_episodes"] == 2, info["total_episodes"]
for key in ("observation.state", "action"):
    assert info["features"][key]["shape"] == [16], key
indices = defaultdict(list)
for file in sorted((root / "data").rglob("*.parquet")):
    for row in pq.read_table(file, columns=["episode_index", "frame_index"]).to_pylist():
        indices[row["episode_index"]].append(row["frame_index"])
assert set(indices) == {0, 1}, dict(indices)
for episode, frames in indices.items():
    assert frames and sorted(frames) == list(range(len(frames))), episode
total = sum(map(len, indices.values()))
assert total == info["total_frames"], (total, info["total_frames"])
expected = {(ep, i) for ep, rows in indices.items() for i in rows}
seen = set()
with (root / "sync_log.jsonl").open() as stream:
    for line in stream:
        event = json.loads(line)
        assert event.get("event") != "episode_invalidated", event.get("reason")
        if event.get("event") == "frame":
            key = (event["episode_index"], event["frame_index"])
            assert key not in seen and event["anchor_camera"] == "hand_left", key
            seen.add(key)
assert seen == expected, (len(seen), len(expected))
videos = list((root / "videos").rglob("*.mp4"))
for camera in ("rgbd_head_color", "hand_left", "hand_right"):
    key = "observation.images." + camera
    assert key in info["features"], key
    decoded = 0
    for file in (p for p in videos if key in p.relative_to(root).parts):
        with av.open(str(file)) as container:
            decoded += sum(1 for _ in container.decode(video=0))
    assert decoded == total, (camera, decoded, total)
    print(camera, decoded)
print("PASS", {ep: len(rows) for ep, rows in indices.items()})
PY
```

人工再看 `first_frame/{head_frame,left_frame,right_frame}` 的 PNG 和短视频：视角、颜色、左右手对应关系是否正确；核对同步报告没有失效原因。记录 hostname、提交号、解释器、相机源、30 FPS、两条的行数和同步结果。短静止测试只验收这条数据链，不能证明动态遥操作、长时间满负载或 DAgger 真机动作已经通过。要使用深度/EEF/力/触觉，另建目录按实际组合再录，检查对应字段、时间差和视频；正式采集前用预期时长/负载复测。

**按实际使用模式追加验收**（各用独立的非训练目录）：

| 模式 | 操作与通过条件 |
|---|---|
| 原厂 VR | 在不驱动关节的条件下核对手柄输入、倒计时、开始、保存和丢弃；保存计数只增加一次，丢弃不增加。 |
| 子任务 | 用两阶段计划做静止测试，短 B 标两次；核对同一总任务和两个有序片段的侧文件。再测提前保存的未标记尾段。 |
| DAgger | 单独执行 `python3 -m dagger.host --check`；隔离模拟不代表现场接管通过。[运行指南](DAGGER_GATEWAY_zh.md)。 |

## 5. 异常、换网和后续更新

| 现象 | 接下来检查 |
|---|---|
| SSH 成功但无关节 | 核对机身 ID、域和本机 DDS，确认原厂手臂服务实际发布；不是换 PC IP 就要改 ROS 域。 |
| 相机少、初始化慢、`invalid` | 看 `$CHECK_DIR/rgb_check/logs/N.record_lerobot_official.log` 和 `dataset/sync_log.jsonl`；区分没出帧、不能解码和帧间超窗。GPU/编码加速另行验收。 |
| 磁盘满、后台写失败、回执未知 | 停止新录制，保留日志、暂存和 journal。检查真实挂载及可用空间；不要删锁、重发保存、重启服务来“修复”。 |
| 新网下头显或发布者不通 | 分别核对头显 HTTPS 地址和发布端 SSH 隧道/TLS 地址。 |
| 已有机器需要更新 | 正常 Q 退出，等待保存完成，在电脑上用向导的 `--mode upgrade`。不强推、不覆盖数据。 |

下一步：[日常录制与四种模式](COLLECTOR_USAGE_zh.md)，[参数手册](PARAMETER_REFERENCE_zh.md)。
