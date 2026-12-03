# VR controls and feedback / 手柄与反馈

| Mode | Headset | Start | B | Y | Grip |
|---|---|---|---|---|---|
| VR 单人 | 原厂 App | 双 Grip + A | 双 Grip + B 保存 | 双 Grip + Y 丢弃 | 原厂遥操作 |
| Subtask 子任务 | 原厂 App | 双 Grip + A | 短按标记，末段保存；长按松开提前保存 | 双 Grip + Y 丢弃 | 原厂遥操作 |
| DAgger 纠错 | V4 网页，默认 HTTPS 8447 | 启动录制命令，传感器就绪即开录 | 松开确认成功并保存 | 短按松开丢弃，长按一秒后松开保存为失败 | 任一握持键接管，双手松开保持 |

原厂 X 请用原厂复位界面；网关没有任务复位或远程使能按键。V4 网页接收本机 `/collector/feedback`，通过限长 SSE 队列向活动 WebXR 客户端发提示。接管事件发送 300 ms、70 ms 两个脉冲，中间间隔 90 ms。真实振动需要头显测试。保存成功以 recorder 落盘回执为准。

Factory modes do not use the V4 page. Starting or reconnecting the headset never arms hardware. See the [gateway guide](DAGGER_GATEWAY.md), [中文](DAGGER_GATEWAY_zh.md) and [operator guide](COLLECTOR_USAGE.md).
