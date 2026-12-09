# 选择 RGB 视频编码器

[English](GPU_ENCODING.md) · [采集教程](COLLECTOR_USAGE_zh.md) · [全部参数](PARAMETER_REFERENCE_zh.md)

在**采集机器人**上设置 `VIDEO_ACCELERATOR`，控制保存 RGB 视频时的编码器，不控制深度和采集时的 JPEG 解码。另见 [JPEG 解码器设置](GPU_JPEG_zh.md)。

| 设置 | 用法 |
|---|---|
| `VIDEO_ACCELERATOR=cpu` | 默认值，使用 CPU 编码。 |
| `VIDEO_ACCELERATOR=nvenc` / `vaapi` | 要求指定硬件后端；无法按当前 RGB 格式编码并验证时启动失败。 |
| `VIDEO_ACCELERATOR=auto` | 依次尝试 NVENC、VAAPI、CPU；开录前看实际选中的后端。 |
| `VIDEO_FFMPEG_BIN` | 目标 FFmpeg 不在 `PATH` 时填其可执行文件绝对路径。 |
| `VIDEO_HW_QP` | 硬件 H.264 质量参数，范围 0～51，默认 23；越小画质越高。不要与 `VIDEO_CRF`、`VIDEO_PRESET` 混用。 |
| `VIDEO_HW_DEVICE` | VAAPI render 设备，例如 `/dev/dri/renderD128`。 |
| `VIDEO_ENCODING_TIMEOUT_SEC` | 每路 RGB 编码和校验的时间预算，默认 600 秒。 |

```bash
bash start_lerobot_official_collect.sh VIDEO_ACCELERATOR --help
VIDEO_ACCELERATOR=nvenc VIDEO_HW_QP=23 TASK_TEXT='Pick up the bottle.' \
  bash start_lerobot_official_collect.sh bottle_nvenc
```

若 FFmpeg 仅安装在采集环境内，还需用 `VIDEO_FFMPEG_BIN` 指向那个程序。首次试用建议新目录；用硬件编码续录时原 RGB 格式须兼容 H.264/yuv420p。保存完成后检查画面再用于训练。

在空闲机器上可以用合成数据与 CPU 比较。需要时替换 FFmpeg 路径，并使用新的输出目录：

```bash
read -r -p 'Absolute path to FFmpeg: ' FFMPEG
OUT="$(mktemp -d)/nvenc"
"$LEROBOT_PY" tools/diagnostics/benchmark_video_encoding.py \
  --backend nvenc --compare-cpu --ffmpeg "$FFMPEG" --cameras 3 --frames 90 \
  --width 640 --height 480 --threads 1 --output "$OUT"
```

查看输出目录的 `report.json`，比较耗时、CPU 时间、大小与解码帧数。判断相机同步是否合格，仍要做静止实录。
