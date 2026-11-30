# Collector 部署：新机器人安装、老机升级、换电脑或网络

[English](NEW_ROBOT_DEPLOYMENT.md) · [部署后的使用教程](COLLECTOR_USAGE_zh.md) · [全部参数](PARAMETER_REFERENCE_zh.md)

目标：从一台新电脑，通过一个可达的网络，把指定版本的 Collector 装到一台新机器人上；最后在**不发送运动指令**的情况下，验证真实相机、关节、保存和续录。所有采集进程运行在机器人上；工作电脑只需终端。本文不假设固定 IP、用户名、网段、机器人编号或 NAS 路径。

## 1. 先填站点信息，再执行命令

| 向谁确认 | 要记录的值 | 为什么 |
|---|---|---|
| 网络/设备管理员 | 机器人当前 IP 或 DNS 名、SSH 端口、Linux 用户、本机 SSH 主机密钥指纹 | IP 不等于机器人编号；首次连接须核验设备身份。 |
| 机器人管理员 | 机身编号、S2/S3 和控制器版本、ROS 域、相机接口（旧 SHM/SHM2 或 SDK 3.x ALSHM）、可用传感器 | 同一型号也可能有不同 SDK；普通采集依赖原厂 ROS 报文和相机通道，不是任意机械臂的通用驱动。 |
| 存储管理员 | 已挂载的目标文件系统、可写的数据父目录、可用空间 | SSH 登录目录、源码目录和数据盘是三个不同位置。不要在 NAS 未挂载时悄悄写进系统盘。 |
| 做 VR/DAgger 时 | 头显到机器人的地址和端口；DAgger 另需机器人到 Thor 的 URL、凭据文件、经审核机型和专属任务姿态 | PC→机器人 SSH 通了，不能证明上述另外两条链路可用。 |

机器端支持边界：一键脚本面向 **Linux x86_64、ROS 2 Jazzy、Python 3.12、已有 Conda**（常见组合为 Ubuntu 24.04）。没有原厂手臂/视觉服务、SDK 或 DDS 配置时，先由设备方安装对应发行版；脚本不安装、更换或重启这些服务。ARM/Jetson、其他机械结构或不兼容的报文需要单独适配，别直接套用 x86 安装包。

<a id="wizard"></a>

## 电脑准备（新装、升级或更换电脑/网络）

**按顺序复制一个代码块，等它结束再复制下一个。** 命令标有“电脑”或“机器人”；选择一条路线：[A 新机安装](#new-robot)、[B 老机升级](#existing-robot) 或 [C 已部署，只换电脑或网络](#existing-access)。仅 A/B 需要继续做 [D 部署验收](#after-install)。以下是 Bash 命令；向导不会停止采集、重启服务、复位或发运动指令。

**第 1 步 · 电脑：准备命令行。** Ubuntu / Debian / WSL Ubuntu 缺少工具时执行：

```bash
sudo apt-get update && sudo apt-get install -y bash git openssh-client python3
```

Windows 没有 WSL 时，在管理员 PowerShell 中执行下面一条；按系统提示重启、完成 Ubuntu 用户初始化，然后在 Ubuntu 终端回到上一条安装工具。已有 WSL 可直接运行 `wsl -d Ubuntu`。

```powershell
wsl --install -d Ubuntu
```

macOS 跳过以上两块，先在终端检查命令行开发工具；若弹出安装窗口，等安装完再继续。若只有旧版 Python，请先安装 Python 3.9 或更新版本。

```bash
xcode-select -p >/dev/null 2>&1 || xcode-select --install
```

在电脑启动 Bash（若本来就在 Bash 可跳过第一块），再检查工具。应依次得到 Python 版本、Git 版本、OpenSSH 版本和 `ssh-keygen` 路径：

```bash
bash
```

```bash
python3 -c 'import sys; assert sys.version_info >= (3, 9), sys.version; print(sys.version.split()[0])'
git --version
ssh -V
command -v ssh-keygen
```

**第 2 步 · 电脑：取得独立 Collector。** 以下整块可以复制。全新电脑按回车，会把 GitHub `main` 克隆到默认目录；已经有仓库就输入其**实际绝对路径**（例如桌面上的独立仓库）。确认 `origin` 是 `lee1354774070-ai/CB_Autolife_Data_Collector`，并核对要交付的完整 SHA。私有仓库需有读取权限；若网络不通，让维护者交付核对过 SHA 的仓库。未发布的向导不会出现在 GitHub 的旧版本里。后续电脑步骤在**同一 Bash 终端**运行。

```bash
use_collector_repo() {
  local dir
  read -erp "Workstation checkout [$HOME/CB_Autolife_Data_Collector]: " dir
  dir=${dir:-"$HOME/CB_Autolife_Data_Collector"}
  if [[ ! -e "$dir" && ! -L "$dir" ]]; then
    git clone --branch main https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git "$dir" || return 1
  fi
  cd -- "$dir" || return 1
  [[ "$(git rev-parse --show-toplevel)" == "$(pwd -P)" ]] || { echo "Not a standalone Git checkout"; return 1; }
  git remote -v && git status --short --branch && git rev-parse HEAD
}
use_collector_repo
```

<a id="new-robot"></a>

## A. 新机器人：从头安装

**A1 · 确认现场信息。** 向设备管理员取得机身编号、实际 IP/DNS、帐号、SSH 端口、主机指纹、机型、ROS 域和数据挂载源。管理员可在**机器人本机控制台**复制下列只读命令。已取得这些信息的操作者无需先登机器人。机器人应已具备表中所述原厂服务、ROS 2 Jazzy 和 Conda；若缺失，先完成设备方的基础配置，不要套用另一台机器的驱动。

```bash
hostname
hostname -I
id -un
uname -m
for k in /etc/ssh/ssh_host_*_key.pub; do test ! -f "$k" || ssh-keygen -lf "$k"; done
test -r /opt/ros/jazzy/setup.bash && printf 'ROS 2 Jazzy: present\n'
findmnt -o TARGET,SOURCE,FSTYPE
df -h
```

**A2 · 电脑：处理首次 SSH 登录（通常可直接跳到 A3）。** 新电脑**不用先手工 SSH，也不用先知道公钥**。有机器人帐号密码且允许密码登录时，A3 的 OpenSSH 会先提示核对主机指纹，再在终端不回显地收取登录密码；确认目标后，缺失的电脑密钥由向导创建。已授权这把密钥则通常不用输机器人密码。若主机指纹不匹配，请停止核查，不要跳过验证。

**只有需要提前登记公钥时**（例如机器人禁用密码登录），在电脑复制下面这条。无密钥时会创建一对并询问**本地私钥口令**；已有密钥时不覆盖。把 `Workstation public key` 下以 `ssh-` 等开头的**整行公钥**和 `SHA256:` 指纹交给管理员，请其通过已授权的控制台登记到目标帐号。不要发送不带 `.pub` 后缀的私钥。密码登录不可用、也无任何已授权密钥时，必须先由管理员授权。

```bash
python3 scripts/deploy_collector.py --prepare-key
```

**A3 · 电脑：运行新机安装向导。**

```bash
python3 scripts/deploy_collector.py --mode install
```

| 终端询问 | 应怎么填 |
|---|---|
| Robot ID / host / user / port | 填机身数字编号、可达 IP/DNS、非 root Linux 帐号、SSH 端口。不是 GitHub 帐号。 |
| Camera / env / clone / backend | 不确定相机接口先向现场确认；`auto` 由启动器区分 ALSHM 与旧 SHM。新环境通常用 `collector`；按提示可选克隆源，`-` 表示全新创建。后端 `auto/cpu/nvjpeg` 与环境名称独立。 |
| Model / ROS domain / data parent / helper | 选现场的 S2/S3、原厂 ROS 域、**已挂载且可写的数据父目录**、原厂辅助 Python 路径。SDK 3.x 还需采集 Python 能导入原厂绑定。 |
| 最终确认 | 核对主机、提交、环境和 **实际挂载源**。预期是 NAS 却显示系统盘时直接回车取消；正确才输入屏幕生成的 `主机名/机身编号`。 |

机器人不需连 GitHub：传输的是电脑**已提交的 HEAD**；未提交文件不含在内。新建环境仍需软件包来源，已有环境只检查。出现 `VERIFIED` 和目标 SHA 后，跳到 **D**，不执行 B。若安装环境中断，已授权公钥可能保留；不要删环境凑一次重试，见[环境恢复](ENVIRONMENT_SETUP_zh.md)。

<a id="existing-robot"></a>

## B. 老机器人：保留数据升级

**B1 · 已登录的机器人终端（可选只读复核）：** 等操作员 `Q` 正常退出且后台保存结束，约定维护窗口。以下查看旧提交、现场改动和进程；若出现采集、编码保存或 DAgger 进程就等待，不要 `kill`。没有现成终端可直接进行 B2，向导会在升级前重复检查。

```bash
git -C "$HOME/CB_Autolife_Data_Collector" status --short --branch
git -C "$HOME/CB_Autolife_Data_Collector" rev-parse HEAD
pgrep -af '([r]ecord_lerobot_official|[b]ackground_saves|[d]agger/run|[v]r_collector_control)\.py' || true
```

**B2 · 电脑：选择要升级到的提交。** 若使用第 2 步已审定的本地提交，直接运行 `git rev-parse HEAD` 核对。若要升级到**已发布的 GitHub main**，在已确认 `origin` 的独立仓库复制下列整块；遇到本地改动、领先或分叉会停下，不重置代码。不要在机器人上执行这块。

```bash
(
  set -e
  test "$(git branch --show-current)" = main || { echo "Not on main; stop for review"; exit 1; }
  test -z "$(git status --porcelain)" || { echo "Workstation checkout is dirty; stop for review"; exit 1; }
  git fetch origin main
  git merge-base --is-ancestor HEAD FETCH_HEAD || { echo "Local main is ahead or diverged; stop for review"; exit 1; }
  git merge --ff-only FETCH_HEAD
  git rev-parse HEAD
)
```

**B3 · 电脑：运行升级。**

```bash
python3 scripts/deploy_collector.py --mode upgrade
```

输入实际机器人信息；原站点配置会作为默认值。确认屏幕显示的**旧 SHA → 新 SHA**、环境、数据盘正确。向导先在临时目录检查候选代码和**原有**环境，不向该环境安装或升级包；通过后只快进干净的 `main` 或固定提交。保留数据、日志、已有 `site.env` 和旧提交引用 `refs/collector/rollback/<旧 SHA>`。同一提交会重新检查。遇到在采集、未提交/未跟踪文件、版本分叉、配置冲突或依赖不满足时停止；不要强推、重置或删除数据。成功后继续 **D**。

<a id="existing-access"></a>

## C. 已部署的机器人：只换电脑或网络

**不要选 `install` 或 `upgrade`。** `connect` 只做 SSH 身份核验和登录授权，不读取或修改采集代码、Conda 环境、站点配置和数据，不需要停止正在运行的 Collector。它不按旧 IP 查找机器人，也不改 ROS 域、头显或 Thor 地址。

| 现场变化 | 怎么做 |
|---|---|
| 换了电脑，机器人没换网 | 在新电脑完成前面的“电脑准备”，使用**新电脑自己的**密钥。允许密码登录时可直接做 C2；不用从旧电脑复制私钥，旧电脑的公钥不会被删除。 |
| 还是原电脑，只换了 Wi-Fi、网段或 IP | 复用原密钥，从机器人控制台或管理员取得新 IP/DNS 和端口。在新地址再次对照**同一机器人的主机指纹**。 |
| 电脑和网络都换了 | 两个条件都要满足：新电脑能连通新地址，且新电脑的公钥获准登录。缺少密码和已授权密钥时，先做 A2，在旧电脑的受信任会话或本机控制台请管理员登记新公钥。 |

**C1 · 查新地址、验证路线。** 管理员可在**机器人控制台**运行以下只读命令，将正确网卡的地址和主机公钥指纹通过可信渠道告知操作者：

```bash
hostname
hostname -I
for k in /etc/ssh/ssh_host_*_key.pub; do test ! -f "$k" || ssh-keygen -lf "$k"; done
```

在**新电脑**粘贴下块检查指定 SSH 端口是否可达。超时/无路由先查 Wi-Fi、VPN、VLAN 或防火墙；端口能连通不等于身份已验证。

```bash
python3 -c 'import socket; h=input("Robot IP/DNS: ").strip(); p=int(input("SSH port [22]: ").strip() or "22"); c=socket.create_connection((h,p),timeout=5); c.close(); print("TCP reachable; still verify the SSH host fingerprint.")'
```

**C2 · 电脑：只恢复 SSH，不升级。** 在含向导的独立 Collector 源码目录运行下块，输入原机身编号、新地址及目标 Linux 帐号。若沿用非默认密钥，用 `--identity` 指定它。

```bash
python3 scripts/deploy_collector.py --mode connect
```

**C3 · 电脑：确认成功。** 应看到 `SSH VERIFIED` 及 `Next login:`。复制其后的整条 `ssh` 命令登录；在**机器人终端**执行下面两条核对主机和帐号即可结束，不必运行静止录制验收。若提示 `REMOTE HOST IDENTIFICATION HAS CHANGED`，先让管理员排查地址复用或系统重装；不要关闭校验、清空 `known_hosts` 或把不明密钥当成同一台机器人。

```bash
hostname
id -un
```

<a id="after-install"></a>

## D. 仅新装或升级：部署验收

**D1 · 电脑：登录刚验证过的机器人。** 直接复制向导最后打印的 **`Next login:` 后面的整条 `ssh` 命令**。若终端记录已丢失，以下整块会重新询问地址和密钥，用已核验的主机指纹和公钥登录。此处不允许退回密码登录。

```bash
login_collector() {
  local host user port key
  read -rp "Robot IP/DNS: " host
  read -rp "SSH user [ubuntu]: " user
  read -rp "SSH port [22]: " port
  read -erp "Workstation key [$HOME/.ssh/id_ed25519]: " key
  ssh -F /dev/null -o IdentitiesOnly=yes -o StrictHostKeyChecking=yes -o PreferredAuthentications=publickey \
    -i "${key:-$HOME/.ssh/id_ed25519}" -p "${port:-22}" -l "${user:-ubuntu}" -- "$host"
}
login_collector
```

**D2 · 机器人：核对安装版本和入口。** 登录成功后在机器人终端执行：

```bash
cd "$HOME/CB_Autolife_Data_Collector" && git rev-parse HEAD && test -r "$HOME/.config/autolife_collector/site.env" && bash start_lerobot_official_collect.sh --help
```

应看到与电脑一致的 SHA 和启动器帮助；`VERIFIED` 只代表独立公钥登录、环境和合成三帧 LeRobot 写入/读回通过，**不代表实机已经录制成功**。向导已经创建或保留了站点文件：直接跳到[加载配置、检查真实相机/关节](#live-input)，再到[静止首录、续录、视频解码](#stationary)。不需要再手动安装一次。

电脑需要先看选项或只做离线预览（仅询问目标，不连机器人、不生成密钥、不写入）时，用以下**其中一条**：

```bash
python3 scripts/deploy_collector.py --help
```

```bash
python3 scripts/deploy_collector.py --mode upgrade --dry-run
```

### 手动部署备用路线

仅在向导不能覆盖的场合使用下面第 2–5 节的手动安装，如只能经跳板登录、机器人无 GitHub 出口且需手工交付或既有非标准路径。直连向导不读取 `~/.ssh/config` 别名/跳板配置。已完成向导的用户请跳过手动安装。

## 2. 新电脑：建立 SSH 通路

电脑端只需 Bash、Git、OpenSSH，不装 ROS、Conda、GPU 或 LeRobot。Linux 可用本地终端；macOS 打开终端运行 `bash`，若缺 Git 可安装命令行开发工具（`xcode-select --install`）；Windows 可由管理员启用 WSL Ubuntu，在 WSL 中连续执行所有电脑端命令。Ubuntu/WSL 缺工具时在**电脑**执行 `sudo apt update`、`sudo apt install git openssh-client`。用 `git --version`、`ssh -V` 核实。

Wi-Fi、网线、VPN 均可，条件是有到目标 SSH 端口的授权路由；访客 Wi-Fi 隔离、不同 VLAN、VPN 路由或防火墙阻断时请联系网络管理员。不要为采集开放公网 SSH、ROS 或整个网段。

**在工作电脑 Bash 复制下列整块**，按提示输入实际值。有堡垒机才填写管理员给的跳板；此方式只在当前 Bash 会话定义 `ssh_robot`，不会修改 `~/.ssh/config`。

```bash
configure_manual_ssh() {
  local host user port jump key
  read -rp "Robot IP/DNS: " host
  read -rp "Robot SSH user [ubuntu]: " user
  read -rp "Robot SSH port [22]: " port
  read -rp "Approved jump host (Enter for direct): " jump
  read -erp "Workstation key [$HOME/.ssh/id_ed25519]: " key
  KEY=${key:-"$HOME/.ssh/id_ed25519"}; ROBOT_HOST=$host; ROBOT_USER=${user:-ubuntu}; ROBOT_PORT=${port:-22}
  SSH_OPTIONS=(-o IdentitiesOnly=yes -o StrictHostKeyChecking=ask -o "IdentityFile=$KEY")
  [[ -z "$jump" ]] || SSH_OPTIONS+=(-o "ProxyJump=$jump")
  ssh_robot() { ssh "${SSH_OPTIONS[@]}" -p "$ROBOT_PORT" -l "$ROBOT_USER" -- "$ROBOT_HOST" "$@"; }
}
configure_manual_ssh
```

若已获密钥授权，只执行 `ssh_robot hostname` 核验；否则，在允许密码登录且电脑有 `ssh-copy-id` 时，在同一电脑终端复制下块。先核对展示的主机指纹，不要关闭校验。没有 `ssh-copy-id` 或站点禁用密码登录时，走 A2 管理员授权，不能用另一个账号的私钥替代。

```bash
manual_enroll() (
  set -e
  python3 scripts/deploy_collector.py --prepare-key --identity "$KEY"
  pub=$(ssh-keygen -y -f "$KEY")
  if [[ ! -e "$KEY.pub" && ! -L "$KEY.pub" ]]; then
    (umask 077; set -C; printf '%s\n' "$pub" > "$KEY.pub")
  fi
  want=$(printf '%s\n' "$pub" | ssh-keygen -lf - | awk '{print $2}')
  have=$(ssh-keygen -lf "$KEY.pub" | awk '{print $2}')
  [[ -n "$want" && "$want" == "$have" ]] || { echo "Public key mismatch. Stop."; exit 1; }
  ssh_robot hostname
  ssh-copy-id -i "$KEY.pub" -p "$ROBOT_PORT" "${SSH_OPTIONS[@]}" -o "User=$ROBOT_USER" "$ROBOT_HOST"
  ssh "${SSH_OPTIONS[@]}" -o PreferredAuthentications=publickey -p "$ROBOT_PORT" -l "$ROBOT_USER" -- "$ROBOT_HOST" 'hostname; id -un; uname -m'
)
manual_enroll
```

## 3. 交付同一版本的源码

先由团队选择并记录**完整提交号**，不要把“刚 clone 的 main”当成某台已验收机器的版本。以下两条路径二选一；统一安装在目标用户的 `$HOME/CB_Autolife_Data_Collector`。如该目录已存在，先检查 `git status --short --branch`、`git rev-parse HEAD` 和是否正在采集，不覆盖，不用 `reset --hard`。

**A. 机器人能访问 GitHub：** 在刚才的电脑终端运行 `ssh_robot` 登录，在**机器人终端**运行。私有仓库需设备方批准的只读权限，否则选 B。若目标提交不在远端 main，不要凑合使用不同版本。

```bash
(
  set -e
  read -rp 'Expected full commit SHA: ' REV
  cd "$HOME"
  test ! -e CB_Autolife_Data_Collector
  git clone --branch main --single-branch https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git CB_Autolife_Data_Collector
  cd CB_Autolife_Data_Collector
  test "$(git rev-parse --verify "$REV^{commit}")" = "$REV"
  if [ "$(git rev-parse HEAD)" != "$REV" ]; then git switch --detach "$REV"; fi
  git rev-parse HEAD
)
```

若所选提交早于 main，命令会固定检出该提交（detached HEAD）；正常录制没有区别，日后更新时须重新选择已审核的 SHA，而不是直接合并。若提交不存在，停在这里，选择 B；保留首次尝试目录，检查后换新的空目标，不覆盖。

**B. 机器人不能访问 GitHub，或需要已验证但未推送的提交：** 在**电脑**进入已提交、已审查的独立 Collector 源码目录。全新电脑可从团队获准来源 clone，或从发布方取得已验证的 bundle 和完整 SHA。bundle 不包含未提交文件、密钥或运行环境。

```bash
send_bundle() (
  set -e
  local tmp
  tmp=$(mktemp -d); trap 'rm -f -- "$tmp/release.bundle"; rmdir -- "$tmp"' EXIT
  git status --short --branch
  git bundle create "$tmp/release.bundle" HEAD
  git bundle list-heads "$tmp/release.bundle" HEAD
  ssh_robot 'umask 077; set -C; dest="$HOME/collector-install.bundle"; test ! -e "$dest" && test ! -L "$dest" && cat > "$dest"' < "$tmp/release.bundle"
)
send_bundle
```

**机器人终端**：先在电脑运行 `ssh_robot` 登录，再输入上一块打印的完整 SHA。从固定文件 `~/collector-install.bundle` 读取 `HEAD`，不会依赖发送端的分支名称。若电脑和机器人均无法获取源码或安装包，请由管理员提供已核验的离线介质；只有 bundle 并不能离线安装依赖。

```bash
(
  set -e
  BUNDLE=collector-install.bundle
  read -rp 'Expected full commit SHA from git bundle list-heads: ' REV
  DEST="$HOME/CB_Autolife_Data_Collector"
  test ! -e "$DEST"
  git init -q -b main "$DEST"
  git -C "$DEST" fetch "$HOME/$BUNDLE" HEAD
  test "$(git -C "$DEST" rev-parse FETCH_HEAD)" = "$REV"
  git -C "$DEST" checkout -q -B main FETCH_HEAD
  git -C "$DEST" remote add origin https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
)
```

## 4. 机器人：安装并检查独立采集环境

以下步骤均在机器人上。先核对架构、系统、ROS 路径及源码提交；不要改原厂 Python 或系统库。机器没有 `conda`、Jazzy 或 SDK 时，先让设备方按本机架构提供，不能以 `sudo pip` 代替。

```bash
cd "$HOME/CB_Autolife_Data_Collector"
uname -m
cat /etc/os-release
test -r /opt/ros/jazzy/setup.bash
conda --version
git rev-parse HEAD
bash start_lerobot_official_collect.sh --help
```

在线新环境先看安装计划，再安装。默认 `auto` 依硬件选 CPU 或 NVIDIA；`--name` 是环境名，不是硬件开关。无安装权限/离线时，使用团队预配并匹配本机 ABI 的环境，跳过创建，只运行 `--check`。已有同名环境也走检查，或换未占用的名称，不覆盖它。

```bash
check_or_create_env() {
  local name base backend
  read -rp "Conda env name [collector]: " name; ENV_NAME=${name:-collector}
  read -rp "Backend [auto] (auto/cpu/nvjpeg): " backend; backend=${backend:-auto}
  base=$(conda info --base) || return 1
  if [[ ! -e "$base/envs/$ENV_NAME" ]]; then
    python3 scripts/setup_collector_env.py --name "$ENV_NAME" --backend "$backend" --dry-run &&
      python3 scripts/setup_collector_env.py --name "$ENV_NAME" --backend "$backend" || return 1
  fi
  python3 scripts/setup_collector_env.py --name "$ENV_NAME" --backend "$backend" --check || return 1
  conda run -n "$ENV_NAME" python -c 'import sys; print(sys.executable)'
}
check_or_create_env
```

检查会做合成 JPEG、3 帧数据写入、Parquet 和视频解码，不接硬件，不等于 30 FPS 真机通过。安装细节、失败续装、镜像和 GPU 选择见[环境教程](ENVIRONMENT_SETUP_zh.md)。SDK 3.x 的 Python 绑定还必须能由**采集解释器**导入；仅原厂辅助环境有绑定不够。获取与固件、Python 匹配的厂商包或已配置的环境，不要从另一台机器人复制整个环境目录。

## 5. 机器人：保存本站配置，检查真实输入

**仅手动安装时：** 在机器人复制整块，按提示输入站点值；已有 `site.env` 不改写。生成的是需要操作员主动加载的本机配置，不保存密码或令牌，不进入 Git。向导用户跳过本块。

```bash
python3 - <<'PY'
import os, re, shlex
from pathlib import Path

def ask(prompt):
    with open("/dev/tty") as tty:
        print(prompt, end=": ", flush=True)
        return tty.readline().strip()

dest = Path.home() / ".config/autolife_collector/site.env"
if dest.exists() or dest.is_symlink():
    print("Preserving existing file:", dest)
    raise SystemExit(0)
robot = ask("Physical robot ID")
domain = ask("ROS domain [0]") or "0"
model = ask("Model (s2/s3)").lower()
data = Path(ask("Mounted writable robot data directory (absolute path)"))
py = Path(ask("Recorder Python (absolute path printed in step 4)"))
helper = ask("Factory helper Python (absolute path, Enter for none)")
camera = ask("Camera source [auto] (auto/shm/alshm/ros)") or "auto"
if not (re.fullmatch(r"[1-9][0-9]*", robot) and domain.isascii() and domain.isdecimal()
        and 0 <= int(domain) <= 232 and model in ("s2", "s3") and camera in ("auto", "shm", "alshm", "ros")
        and data.is_absolute() and data.is_dir() and os.access(data, os.W_OK | os.X_OK)
        and all(p.is_absolute() and p.is_file() and os.access(p, os.X_OK)
                for p in [py] + ([Path(helper)] if helper else []))):
    raise SystemExit("Invalid value; nothing written.")
values = dict(ROBOT_ID=robot, ROS_DOMAIN_ID=domain, ROBOT_TYPE={"s2":"autolife_s1","s3":"autolife_s3"}[model],
              LEROBOT_PY=str(py), OUTPUT_BASE_DIR=str(data), START_HAND_PRODUCER="0")
if helper: values["ROBOT_PY"] = helper
if camera != "auto": values["IMAGE_SOURCE"] = camera
os.umask(0o077)
dest.parent.mkdir(parents=True, exist_ok=True)
with dest.open("x") as out:
    for k,v in values.items(): print(f"export {k}={shlex.quote(v)}", file=out)
print("Created:", dest)
PY
```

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

## 6. 验收：静止录制、保存、续录、逐帧解码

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
| DAgger | 先做只读 `--check`；获准在空闲窗口后才用 `DAGGER_PUBLISH=0` 打开不发布指令的会话。宿主、Thor、相机和记录的检查须通过；实际接管和运动另外做现场验收。 |

## 7. 异常、换网和后续更新

| 现象 | 接下来检查 |
|---|---|
| SSH 成功但无关节 | 核对机身 ID、域和本机 DDS，确认原厂手臂服务实际发布；不是换 PC IP 就要改 ROS 域。 |
| 相机少、初始化慢、`invalid` | 看 `$CHECK_DIR/rgb_check/logs/N.record_lerobot_official.log` 和 `dataset/sync_log.jsonl`；区分没出帧、不能解码和帧间超窗。GPU/编码加速另行验收。 |
| 磁盘满、后台写失败、回执未知 | 停止新录制，保留日志、暂存和 journal。检查真实挂载及可用空间；不要删锁、重发保存、重启服务来“修复”。 |
| 新网下 VR 或 Thor 不通 | 头显使用它能到达的机器人地址；Thor 从机器人所在网络验证。只在受信任网络开批准的端口；不要借用旧机器 IP、token 或机型控制配置。 |
| 已有机器需要更新 | 待原会话 Q 正常完成，记录旧 SHA、确认无写入者及未提交改动，先 `git fetch origin` 审查差异，再决定是否 `git merge --ff-only origin/main`。遇分叉停止；不要硬重置、热替换或同步删除数据盘。 |

下一步：[日常录制与四种模式](COLLECTOR_USAGE_zh.md)，[参数手册](PARAMETER_REFERENCE_zh.md)。
