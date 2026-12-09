# 在电脑上听采集语音

[English](PC_SPEECH.md) · [采集教程](COLLECTOR_USAGE_zh.md)

可选**电脑本地终端向导**或管理网页。普通 SSH 登录不会自动用电脑扬声器播报。同一数据目录只开一场录制。

## 本地终端

```bash
python3 scripts/start_collection.py --test-speech
```

先在不连接机器人的情况下试听。Linux 需 Speech Dispatcher 或 espeak-ng 有可用的中文语音，macOS 需已安装中文系统语音。然后在电脑的同一仓库执行：

```bash
python3 scripts/start_collection.py --mode subtask
```

依次输入机器人 IP、数据集名、总任务和阶段顺序。预览核对无误后输入 `yes`，保持终端打开。语音跟随本次采集；若 SSH 断开，先核对机器人上已保存的条数、日志，再决定是否重开。

| 选项 | 作用 |
|---|---|
| `--test-speech` | 只试听电脑语音后退出。 |
| `--mute` | 仅关闭电脑语音。 |
| `--set VR_SPEECH=0` | 关闭原厂机器人 TTS，保留电脑语音。 |
| `--set VR_SPEECH=1` | 打开原厂机器人 TTS；如只想听机器人，同时加 `--mute`。 |

## 管理网页或只读诊断

管理网页中选择正确的机器人与正在进行的会话，再点击开启电脑播报。没声音时检查浏览器音频权限和输出设备。`save_queued` 仅表示等待写盘；请认准最终保存成功，不能把播报连接结束当作已保存。

如需检查正在运行的会话，在**机器人**执行下面的只读命令。传包含 `logs/` 的任务目录，**不是** `dataset/` 子目录。下例只观察五秒：

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source "$HOME/.config/autolife_collector/site.env"
python3 -u collector_pc_speech.py --base-dir "$OUTPUT_BASE_DIR/hotel_water" --duration 5
```
