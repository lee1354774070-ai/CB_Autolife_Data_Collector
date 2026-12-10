# Headset controls / 手柄按键

| Mode / 模式 | Headset / 入口 | Start / 开始 | Finish / 保存或丢弃 |
|---|---|---|---|
| `vr` | Factory app / 原厂 App | Both Grips + tap A / 双 Grip + 短按 A | With both Grips held: B saves; discard with long A on CS3, Y on legacy JSON / 保持双 Grip，B 保存；CS3 长按 A、旧版 JSON 用 Y 丢弃。 |
| `subtask` | Factory app / 原厂 App | Both Grips + tap A / 双 Grip + 短按 A | With both Grips held, tap B to mark; final mark saves. Hold B then release to save early. Discard as in vr / 保持双 Grip，短按 B 标记，最后一个标记自动保存；长按再松 B 提前保存，丢弃同单人模式。 |
| `dagger` | V4, HTTPS `8447` | Recording starts when ready / 就绪即录 | Release B to save success. Tap Y to discard, or hold Y for at least 1 s and release to save failure / B 松开保存成功，Y 短按松开丢弃，长按至少 1 秒松开保存失败。 |

**Factory modes:** after a confirmed save/discard, use the factory reset UI, or the [commissioned V3 open-Grips long-B reset](COLLECTOR_USAGE.md#factory-v3). In subtask mode the default early-save hold is one second; after a mark, release B continuously for two seconds before the next mark. `VR_SPEECH` affects robot speech; `--mute` on the [workstation launcher](PC_SPEECH.md) affects only computer audio.

**原厂模式：** 保存或丢弃确认后使用原厂复位界面，或使用[已配置的 V3 松双 Grip 长按 B 复位](COLLECTOR_USAGE_zh.md#factory-v3)。子任务默认长按 B 一秒再松开可提前保存；标记确认后 B 要连续松开两秒才能再标记。`VR_SPEECH` 控制机器人语音；[电脑启动向导](PC_SPEECH_zh.md)的 `--mute` 只关闭电脑语音。

**DAgger:** either Grip takes over immediately; releasing both holds. On supported headsets, use vibration as feedback and the terminal for the definitive saved result. [Gateway and terminal controls](DAGGER_GATEWAY.md).

**DAgger：** 任一 Grip 接管，双手松开后保持。支持振动的手柄可用于感知提示；保存是否成功以终端的落盘结果为准。[网关与终端操作](DAGGER_GATEWAY_zh.md)。
