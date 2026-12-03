# DAgger 常驻指令网关

[English](DAGGER_GATEWAY.md) · [使用教程](COLLECTOR_USAGE_zh.md)

网关只接收关节目标，不认识模型、检查点或推理设备。常驻的是仲裁器和唯一受保护的硬件写入器，录制会话可以独立开始和退出。**直接向机器人电机话题写入的旧程序无法被网关屏蔽**，必须先把它改接网关。键盘、单人、子任务三种原厂模式无需启动此组件。

## 机器人：启动常驻入口

需要经审核的 V4、与本机匹配的 URDF、Placo/WebXR 环境。在每个机器人终端都加载站点设置。机型从站点配置确定，不根据机身编号猜测。独占检查不通过时先查清冲突，不会自动停止别人的控制器。
```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
python3 -m dagger.host --check
```

```bash
python3 -m dagger.host
```

第二条命令常驻，默认只运行模拟控制，不自动使能。头显访问 `https://机器人IP:8447`，连接不等于开录。正式硬件调试需要现场授权、急停可用，以 `python3 -m dagger.host --publish` 代替模拟启动，再由现场操作员显式使能本地受保护的 V4 控制器。网络发布者无权使能、复位或结束录制；不要同时启动两个网关。

## 机器人：单独开一条录制

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
COLLECTOR_MODE=dagger ACTION_MODE=joint TASK_TEXT='Pick up the water bottle.' \
  bash start_lerobot_official_collect.sh corrections
```

传感器与来源标签就绪后自动录制，外部没有指令也能录观察值。任一 Grip 在本机抢占，双手松开只保持，再握继续人工控制。B 松开确认成功并保存；Y 短按松开丢弃，按满一秒后松开按任务失败保存。终端输入后按回车：S/Q 保存但不宣称任务成功，B 成功，K 失败，D 丢弃。正常退出会等落盘或确认丢弃，并等待录制器退出；仍在线的原连接才有权按新实测姿态重新规划。异常断开或未知保存结果锁在 HOLD，不自动交回。核对数据回执、松开握持键后可在本机执行 `python3 -m dagger.host --recover`，只解除故障锁，不恢复旧命令，发布者须重新申请权限。

## 外部设备：本机、SSH 或 TLS

以下在授权的推理电脑执行，先核对 SSH 主机指纹，再将发布密钥复制到当前用户的私有文件，并保持隧道打开。多机并行时分别使用不同的本地密钥文件名、端口。不要把密钥写入命令行、网址或 Git。
```bash
read -rp 'Robot IP: ' ROBOT_IP
umask 077
mkdir -p "$HOME/.config/autolife_collector"
scp "ubuntu@${ROBOT_IP}:.config/autolife_collector/publisher.token" \
  "$HOME/.config/autolife_collector/publisher.token"
ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:8756:127.0.0.1:8756 "ubuntu@$ROBOT_IP"
```

在推理电脑的另一个终端进入仓库，按实机替换 `0_300`（ROS 域号_机身编号）。本机发布则不需要隧道。这个例子只读取状态：
```python
from dagger.gateway.client import Publisher

pub = Publisher.connect("127.0.0.1", 8756, robot="0_300", source="workstation",
                        token_path="~/.config/autolife_collector/publisher.token")
try:
    print(pub.status())  # Read-only; no movement.
finally:
    pub.close()
```

任意语言都可用：每行一个 UTF-8 JSON 对象，单行不超过 8192 字节。首包 `{"version":1,"robot":"0_300","token":"…"}`，然后 `{"op":"claim","source":"spark"}`，返回 `ok` 或 `error`。同一连接按序发请求，至少每秒一次 status 保活，人工接管期间也一样。自带的 Python 客户端自动保活；保活不续期运动指令。局域网直连须配置 `DAGGER_GATEWAY_BIND/CERT/KEY` 对应的三个变量，并在发布端验证 TLS 证书；无 TLS 只允许回环监听。

每次发送前获取 `plan = pub.plan()`（票据、权限代号、实测关节），再调用 `pub.submit(plan, seq, body, grippers)`。使用实测字典的关节组名，绝对角度单位为度；两臂各 7 维、两夹爪各 1 维必填（夹爪目标 10–360 度）；颈部 3 维、腿腰 4 维可选。票据有效 350 ms，seq 在同一连接中递增。接管、交还后按新的实测姿态起步；旧 epoch、旧轨迹和过期票据不能重放。推理在外部运行，返回 queued 不等于电机已执行。头显与本机 ROS 图应位于可信控制网；软件仲裁不代替硬件急停。

## 训练数据怎样读

每个通过同步检查的相机锚点都有观察值；关节动作来自控制器的实际发布回执，而非实测关节冒充动作。无有效动作时数值占位为 0，对应 `dagger.action_valid_mask=0`。来源 `dagger.control_source` 为 0 外部、1 人工、2 保持；`dagger.is_intervention` 从首次握持锁存到会话结束，`intervention_id` 区分握持段。按维度用 `dagger.action_train_mask` 选择本轮有来源证明的专家动作；保持、外部旧命令和独立 EEF 维度不当作专家动作。整帧 `dagger.train_mask` 需身体与夹爪均满足条件。使用新数据集目录首次录制，以后在同一目录续录。存储事务和相机质量阈值不变。
