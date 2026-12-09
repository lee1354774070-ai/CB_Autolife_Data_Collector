# 使用四路相机会话

[English](CAMERA_SESSION.md) · [采集教程](COLLECTOR_USAGE_zh.md)

通常可直接使用原厂相机流。**仅当**站点使用用户级 `vision-service.service`，且已核实它实际加载的配置文件时，才考虑启用相机会话切换。切换会短暂中断 VR 或导航画面；不要在他人使用时启用，也不要照搬另一机型的视觉配置。

## 机器人端配置

请先核实左手、右手、头部 RGB-D 三个模块（`mod_camera_hand_left`、`mod_camera_hand_right`、`mod_camera_rgbd_head`）。在 `~/.config/autolife_collector/camera_session.json` 中填写**本机真实使用的绝对路径**；下面只是模板：

```json
{
  "vision_config": "/absolute/path/to/active-vision-config.json",
  "service": "vision-service.service",
  "retain_between_batches": false
}
```

四路为头部 RGB、深度和两手相机，只有 `WITH_DEPTH=1` 才把深度录入数据。机器人空闲时，先做一条短的键盘测试：

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
python3 camera_session.py status
COLLECTOR_MODE=keyboard WITH_DEPTH=1 TASK_TEXT='Stationary camera check.' \
  bash start_lerobot_official_collect.sh camera_check
```

确认四路均在持续出帧，录 10～20 秒，保存后核对四路画面。原厂模式中批次之间可用 `F` 封口并保持就绪；按 `Q` 后等待正常退出。`retain_between_batches: false` 时退出会恢复原厂画面。其他按键按[具体模式](COLLECTOR_USAGE_zh.md)操作。

## 检查与恢复

`status` 为只读命令。`recover` 可能短暂中断原厂画面，仅在所有采集进程已退出且机器人空闲后使用。若设置 `retain_between_batches: true`，请在**最后一批**结束后主动恢复。

```bash
python3 camera_session.py status
python3 camera_session.py recover
python3 camera_session.py status
```

恢复完成后核对 `recovery_pending=false`。要停用切换，之后再将 `camera_session.json` 改名为 `camera_session.json.disabled`。若报告现场配置已被修改，请和负责人核实，不要覆盖。
