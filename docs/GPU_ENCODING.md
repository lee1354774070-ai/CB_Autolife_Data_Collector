# Choose an RGB video encoder

[简体中文](GPU_ENCODING_zh.md) · [Recording guide](COLLECTOR_USAGE.md) · [Parameter reference](PARAMETER_REFERENCE.md)

Set `VIDEO_ACCELERATOR` on the **recording robot**. It applies to saved RGB video, not depth or capture-time JPEG decoding. See [JPEG decoder settings](GPU_JPEG.md).

| Setting | When to use it |
|---|---|
| `VIDEO_ACCELERATOR=cpu` | Default. Use the CPU encoder. |
| `VIDEO_ACCELERATOR=nvenc` / `vaapi` | Require the selected hardware encoder. Startup fails if it cannot encode/verify the configured RGB formats. |
| `VIDEO_ACCELERATOR=auto` | Try NVENC, then VAAPI, then CPU. Check the selected backend before recording. |
| `VIDEO_FFMPEG_BIN` | Absolute path to FFmpeg if the desired binary is not in `PATH`. |
| `VIDEO_HW_QP` | Hardware H.264 quality parameter, 0–51 (default 23); lower means higher quality. Do not combine with `VIDEO_CRF` or `VIDEO_PRESET`. |
| `VIDEO_HW_DEVICE` | VAAPI render device, such as `/dev/dri/renderD128`. |
| `VIDEO_ENCODING_TIMEOUT_SEC` | Per RGB stream encoding/verification budget; default 600 seconds. |

```bash
bash start_lerobot_official_collect.sh VIDEO_ACCELERATOR --help
VIDEO_ACCELERATOR=nvenc VIDEO_HW_QP=23 TASK_TEXT='Pick up the bottle.' \
  bash start_lerobot_official_collect.sh bottle_nvenc
```

If FFmpeg is installed only in your recording environment, set `VIDEO_FFMPEG_BIN` to that binary. Test in a new directory. To append with hardware encoding, the existing RGB videos must be compatible with H.264/yuv420p. Wait for the saved receipt and view the output before using it for training.

On an idle machine, compare a synthetic encode with the CPU baseline. Replace the FFmpeg path if necessary; use a new output directory:

```bash
read -r -p 'Absolute path to FFmpeg: ' FFMPEG
OUT="$(mktemp -d)/nvenc"
"$LEROBOT_PY" tools/diagnostics/benchmark_video_encoding.py \
  --backend nvenc --compare-cpu --ffmpeg "$FFMPEG" --cameras 3 --frames 90 \
  --width 640 --height 480 --threads 1 --output "$OUT"
```

Read `report.json` in the output directory; compare time, CPU seconds, file size and decoded frame counts. For camera timing, use an actual stationary recording as well.
