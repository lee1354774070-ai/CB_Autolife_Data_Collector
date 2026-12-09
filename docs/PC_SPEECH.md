# Hear recording cues on the workstation

[简体中文](PC_SPEECH_zh.md) · [Recording guide](COLLECTOR_USAGE.md)

Choose the **local terminal launcher** or the collection management webpage. An ordinary interactive SSH session does not automatically use your computer's speaker. Keep only one recording session for the same output directory.

## Local terminal

```bash
python3 scripts/start_collection.py --test-speech
```

First listen for the test phrase, without connecting to a robot. Linux needs a working Mandarin voice via Speech Dispatcher or espeak-ng; macOS needs an installed Chinese system voice. Then, from the same workstation checkout:

```bash
python3 scripts/start_collection.py --mode subtask
```

Enter robot IP, dataset name, overall task, and stages in order. Confirm the preview with `yes`. Keep that terminal open. Audio follows this session. If SSH drops, check the robot's saved counts and logs before restarting.

| Option | Effect |
|---|---|
| `--test-speech` | Test the workstation speaker and exit. |
| `--mute` | Mute only workstation speech. |
| `--set VR_SPEECH=0` | Mute factory robot TTS, keep workstation speech. |
| `--set VR_SPEECH=1` | Enable factory robot TTS; use `--mute` for robot audio only. |

## Management webpage or read-only diagnostics

On the management webpage choose the exact robot and active session, then enable local speech. Check browser audio permissions and the selected output device. `save_queued` means waiting for disk; only the final saved confirmation counts. Ending the speech connection is not a save confirmation.

To see events without controlling an already-running session, run the following **on the robot**. Supply the task directory containing `logs/`, **not** the `dataset/` subdirectory. The example observes for five seconds:

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source "$HOME/.config/autolife_collector/site.env"
python3 -u collector_pc_speech.py --base-dir "$OUTPUT_BASE_DIR/hotel_water" --duration 5
```
