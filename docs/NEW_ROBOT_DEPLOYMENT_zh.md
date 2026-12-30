# 一个终端完成 Collector 部署

[English](NEW_ROBOT_DEPLOYMENT.md) · [采集教程](COLLECTOR_USAGE_zh.md) · [全部参数](PARAMETER_REFERENCE_zh.md)

从**电脑终端**操作，不用先进入机器人或原厂容器。先准备机器人当前 IP、可登录帐号和管理员提供的 SSH 主机指纹。电脑要能访问仓库并连通机器人，无需 NAS 或已有 SSH 密钥。

<a id="wizard"></a>
## 1. 准备电脑

Linux、macOS 或 WSL Ubuntu 使用 Bash；需要 Python 3.9 或更高版本、Git 和 OpenSSH。Ubuntu 或 WSL 缺少工具时执行：

```bash
sudo apt-get update && sudo apt-get install -y bash python3 git openssh-client
```

Windows 尚无 WSL 时，在管理员 PowerShell 执行 `wsl --install -d Ubuntu`，再打开 Ubuntu 终端。macOS 没有 Git 时执行 `xcode-select --install`。随后在要用于部署的终端执行：

```bash
python3 -c 'import sys; assert sys.version_info >= (3, 9); print(sys.version)'
git --version
ssh -V
```

这台电脑第一次使用：

```bash
git clone --branch main https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git
cd CB_Autolife_Data_Collector
```

已有仓库就进入原目录，运行 `git status --short --branch`、`git pull --ff-only`。若有分歧先处理；机器人接收预览中显示的**已提交版本**，不是电脑上的未提交文件。

<a id="new-robot"></a>
## 2A. 新机器人首次安装

```bash
python3 scripts/deploy_collector.py --shell
```

| 提示 | 怎么填 |
|---|---|
| `Enter your robot's IP address:` | 只填当前 IP；默认帐号 `ubuntu`、端口 `22`。不同帐号或端口可在命令中指定 `--user` 或 `--port`。 |
| SSH 指纹和密码 | 首次连接比对可信 SHA256 指纹，一致才填 `yes`。提示密码时输入机器人帐号密码，终端不回显。主机密钥意外变化时先核实。 |
| 机身编号、型号 | 只有提示时才输入机身编号；型号看实物标签。`s2` 写入 `autolife_s2`，`s3` 写入 `autolife_s3`，不能根据编号猜型号。 |
| 相机、ROS 和 Python | 通常沿用探测结果。如果必须填 Conda，输入机器人上 conda 程序的绝对路径。辅助 Python 填可用的原厂解释器，或用 `-` 略过可选助手。特殊环境可用 `--advanced`。 |
| `Desired recording directory [/home/ubuntu/collector_data]:` | 回车选机器人本地推荐目录，`keep` 保留当前目录。也可输入已确认挂载的数据盘绝对路径。`list` 列出可选挂载点，`quit` 取消。核对磁盘和余量；确认后才创建缺失目录，不迁移旧数据。 |
| `Package access` | 联网部署确认允许下载；离线站点需事先备齐本地包。新建联网 conda-forge 环境时自动选下载源。 |
| `S3 wrist USB` | 核对[腕部接线](#wrist-ports)。需要补规则时，`yes` 表示同意，回车跳过。下一步仍需确认目标机器人。 |
| `Is this the target robot? (yes/edit/exit) [yes]:` | 核对主机名、编号、型号、版本、数据路径和解释器。回车或 `yes` 确认，`edit` 修改地址或设置，`exit` 取消。 |
| 电脑端密钥口令 | 按现场策略填写；不是机器人登录密码。私钥只保留在电脑上。 |

<a id="factory-host"></a>
### 刷机后原厂 SDK 位于 Docker

对于受支持的 **Ubuntu 24.04 x86_64** 原厂镜像，仍运行同一条命令。宿主机需有系统 Python 3.12、curl、sudo 权限及本机 Docker 访问权限。请先确认原厂手臂和视觉容器运行正常、共享宿主机网络及 IPC，且软件源可达。

若提示准备宿主机，先核对机器人身份、ROS 软件包和 Conda 安装位置，再确认并按需输入机器人 sudo 密码。第二次预览是 Collector、机型和数据路径，需单独确认。完成后进入的是宿主机终端。

<a id="clone-recovery"></a>
### 中断后继续安装

先确认之前的安装进程已退出。回到**电脑上的同一仓库**更新后重跑。核对预览中的机器人和专用环境即可，不必删除残留目录或到原厂环境中手动装包。

```bash
git pull --ff-only
python3 scripts/deploy_collector.py --shell
```

<a id="existing-robot"></a>
## 2B. 已有机器人升级

让现场人员先保存并退出采集。在电脑上进入预期版本的仓库：

```bash
git pull --ff-only
git fetch origin
python3 scripts/deploy_collector.py --mode upgrade --shell
```

不指定 `--mode` 时，已有机器人会显示 `connect/keep/main/other/exit`，回车只连接。显式升级会显示 `(keep/main/other/exit) [keep]`：

- `keep` 更新当前分支，`main` 切主分支，`other` 列出分支，按编号或名称选择；`exit` 取消。
- 确认前核对源分支、提交和目标。目标须可快进；电脑上无同名分支时，明确选择来源。成功切换后会删除原来的**机器人本地分支名**，不是 GitHub 分支。旧提交可通过 `refs/collector/rollback/<old-sha>` 查看。
- 要在原目录续录，需在**另一个存储位置问题**填 `keep`。先正常结束录制，再升级。
- `keep`、`main`、`other` 都保留无关改动和未跟踪文件（包括 `.bak`）。若新版也要改现场编辑过的普通文件，核对列出的路径：输入 `backup`，原文件保存在机器人终端打印的 `~/.collector-upgrade-backups/` 子目录，正式目录使用新版；回车或输入 `cancel` 保持原样。备份不会自动加回新版。
- 若同路径有已暂存改动、删除、符号链接，或者未跟踪文件（含被忽略文件）会被覆盖，先手动保留并处理。目标分支历史分歧、正在录制也不会强制升级。直接运行启动脚本时会读取站点配置中的 `ROBOT_PY`，终端显式指定的值优先。

<a id="gpu-repair"></a>
### 要求使用 GPU 解码 JPEG

```bash
python3 scripts/deploy_collector.py --mode upgrade --backend nvjpeg --shell
```

必须用 GPU 且机器人具备兼容 NVIDIA 硬件时用此命令。确认专用环境和解码检查结果；`--backend cpu` 选择 CPU 环境。视频编码另由 `VIDEO_ACCELERATOR` 控制。见[环境与下载设置](ENVIRONMENT_SETUP_zh.md)。

<a id="existing-access"></a>
## 2C. 换电脑或换网络：只连接，不升级

```bash
python3 scripts/deploy_collector.py --mode connect --shell
```

输入机器人**当前 IP**。每台电脑复用自己的密钥，没有时可生成，加入机器人的是公钥。旧电脑仍能登录。只换了网络、原密钥已授权时，可直接 SSH 新 IP，核对主机指纹即可。需管理员预登记时用 `--prepare-key` 显示公钥；另选本地密钥用 `--identity`。

<a id="after-install"></a>
## 3. 确认部署结果

`COLLECTOR DEPLOYMENT SUCCESSFUL` 表示软件和合成 LeRobot 数据读写通过。出现 `COLLECTOR DEPLOYMENT FAILED` 时按 `Step` 和 `Reason` 排查。`--shell` 成功后会进入机器人终端，输入 `exit` 返回电脑。真实输入请单独看；`NOT VERIFIED` 表示未确认相应输入。

<a id="live-input"></a>
### 只读检查真实输入

在**电脑终端**单独重复只读自检。启动检查不需要移动机器人；如需验证手柄输入，请让操作员接上原厂头显，无消息不能视为按键通过。

```bash
python3 scripts/deploy_collector.py --check-teleop --teleop-seconds 10
```

在**机器人终端**加载站点，核对实际数据盘、余量，并确认确实收到一包关节数据：

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
hostname
findmnt -T "$OUTPUT_BASE_DIR" -o TARGET,SOURCE,FSTYPE
df -h "$OUTPUT_BASE_DIR" /dev/shm
test -x "$LEROBOT_PY" && test -w "$OUTPUT_BASE_DIR"
export CYCLONEDDS_URI="${COLLECT_CYCLONEDDS_URI:-${CYCLONEDDS_URI:-}}"
topic="/topic_arm_whole_body_and_gripper_current_joints_status_${ROS_DOMAIN_ID}_${ROBOT_ID}"
timeout 10s ros2 topic echo "$topic" --once
```

<a id="wrist-ports"></a>
### S3 新旧腕部 USB 接线

在**电脑终端**照常运行 `python3 scripts/deploy_collector.py --shell`。已部署的机器人选择 `keep`、`main` 或 `other` 升级。无需填写拓扑参数。S2、仅连接 `connect`、`--dry-run` 和 `--check-teleop` 不配置腕部串口。

| 预览结果 | 手腕相机（左 / 右） | 触觉（左 / 右） | 六维力（左 / 右） |
|---|---|---|---|
| `original` 原版 | 6.3.1 / 6.4.1 | 6.3.2+6.3.3 / 6.4.2+6.4.3 | 6.3.4 / 6.4.4 |
| `rewired` 新版 | 8.1 / 7.1 | 8.2+8.3 / 7.2+7.3 | 8.4 / 7.4 |

- **All six sensor ports match**：六个串口映射正确，无需操作。
- **Proposed: install / refresh**：先停止采集、遥操和控制任务，核对左右相机画面、触觉接线顺序，并用实物标签或可信记录核对左右六维力序列号。确认无误才在 `(yes/skip) [skip]` 输入 `yes`，再确认目标机器人。软件验证后，若有提示，输入机器人 sudo 密码。腕部提示直接回车只跳过规则，不取消部署。
- **NOT VERIFIED**：先不要依赖手部数据。检查接线、原厂 `~/autolife_config_v3/media/sdk-source.json` 中的相机路径和已有别名。不要按 tty 编号猜左右。原厂映射不完整或有冲突时不会覆盖。若提示工具版本不匹配，请用同一版本的电脑端和机器人端代码。排除问题后重新升级。

补充规则重启后仍有效。向导不会重启 ARM。若 ARM 仍报告发布端关闭，请联系现场人员安排维护，在有人监护时再重启。软件部署通过、串口名称正确，都不能代替实时数据验收。

**可选：在机器人终端只读复查**

```bash
cd "$HOME/CB_Autolife_Data_Collector"
/usr/bin/python3 -IB scripts/hand_sensor_ports.py
```

六行均为 `OK` 后，在新目录静止实录。按 **Enter** 开始，等待 5–10 秒，按 **S** 保存，收到保存回执后按 **Q**。核对左右六维力与触觉四路均有数据；静止测试不代表已验证实际接触响应。

```bash
COLLECTOR_MODE=keyboard VR_CONTROL=0 WITH_FORCE=1 WITH_TACTILE=1 COLLECT_FPS=30 \
TASK_TEXT="Stationary wrist check" bash start_lerobot_official_collect.sh "NOT_TRAINING_wrists_$(date +%Y%m%d_%H%M%S)"
```

**再次换线前**，停止采集、遥操及其他任务，在维护窗口只撤回 Collector 补充规则。原厂规则会保留。换线后核对原厂相机路径，重新运行升级。

```bash
cd "$HOME/CB_Autolife_Data_Collector"
sudo /usr/bin/python3 -IB scripts/hand_sensor_ports.py --remove
```

<a id="stationary"></a>
### 新机器配置后台上传

部署本仓库后，在机器人原生采集账号下执行一次。首次按提示输入团队安装码，已安装的机器复用原有身份。

```bash
bash ~/CB_Autolife_Data_Collector/upload366/configure.sh
```

使用当天的新正式批次名或 `test_本机编号_名称` 试采。确认「已接单」，保存后 F 封口，再按 Q，等到「可以关闭采集电脑」才断开。下方 rgb_check 等普通验收目录不会自动上传。详见[状态检查与回退](../upload366/README.md)。

## 4. 静止实录、退出和续录验收

确认机器人空闲且无人遥操；启用了相机会话切换的站点可能短暂中断画面。保持关节不动，在已确认的数据盘上使用全新的非训练目录。在**同一机器人终端**执行：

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

等到列出三路 RGB（`rgbd_head_color`、`hand_left`、`hand_right`）。按**回车**开始，静止 5～10 秒，按 **S** 保存；确认已落盘后再按 **Q** 退出。回到命令行后再次执行并重复回车、S、Q：

```bash
run_check
```

在同一终端验证恰有**两条**、编号为 `0` 和 `1`、帧号连续，且每路视频解码帧数等于数据行数。以下命令只适用于刚才全新、16 维、三路 RGB 的测试目录：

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

打开 `$DS/first_frame` 下三路首帧核对视角、左右手与颜色，并确认 `$DS/meta/info.json` 的 `robot_type` 与机身一致。需要深度、EEF、力或触觉时，在**另一个新目录**按实际参数再验一次。有 invalid 时保留会话日志和 `sync_log.jsonl`，先查缺流或停帧，再决定是否调整时间阈值。

[下一步：录制实际任务](COLLECTOR_USAGE_zh.md) · [检查或导出数据](INSTRUCTION_zh.md)
