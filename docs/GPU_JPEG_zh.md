# 选择相机 JPEG 解码器

[English](GPU_JPEG.md) · [采集教程](COLLECTOR_USAGE_zh.md) · [全部参数](PARAMETER_REFERENCE_zh.md)

在已加载站点配置的机器人终端，使用以下设置处理 `shm` 或 `alshm` 中的 JPEG 图像。ROS 图像话题已经解码。要加速保存 RGB 视频，另见[视频编码指南](GPU_ENCODING_zh.md)。

| 录制参数 | 用法 |
|---|---|
| `JPEG_DECODER=auto` | 优先 NVIDIA nvJPEG，启动时可回退到 CPU OpenCV。以本次启动输出的实际后端为准。 |
| `JPEG_DECODER=nvjpeg` | 要求 nvJPEG，需兼容的 CUDA 采集环境与 NVIDIA 驱动。 |
| `JPEG_DECODER=opencv` | 指定 CPU OpenCV；需保持与已有 OpenCV 解码数据一致时选择。 |
| `JPEG_DECODER=strict_cpu` | 使用已安装的严格 CPU 解码器。需要本站已构建的 libjpeg 适配器。 |
| `JPEG_DEVICE=cuda:0` | 选择 nvJPEG 的 CUDA 设备，默认 `cuda:0`。 |

```bash
bash start_lerobot_official_collect.sh JPEG_DECODER --help
JPEG_DECODER=nvjpeg JPEG_DEVICE=cuda:0 TASK_TEXT='Pick up the bottle.' \
  bash start_lerobot_official_collect.sh bottle_gpu
```

查看启动时的 `JPEG decoder:`。`opencv (CPU startup fallback)` 表示本次实际使用 CPU。必须用 GPU 时显式设置 `nvjpeg`。混用不同解码后端的数据之前，用代表性实拍图像核对颜色。

离线对比时请使用两张相机**原始** JPEG，在终端输入文件实际路径：

```bash
read -r -p 'Left camera JPEG: ' LEFT_JPEG
read -r -p 'Right camera JPEG: ' RIGHT_JPEG
"$LEROBOT_PY" tools/diagnostics/benchmark_jpeg_decoding.py \
  --jpeg "$LEFT_JPEG" "$RIGHT_JPEG" --hz 30 --iterations 300 --runs 1
```

按目标录制帧率比较端到端耗时、P95/P99、超期次数及像素差异。[相机补帧](COLLECTOR_USAGE_zh.md)（`ALLOW_JPEG_FRAME_FILL=1`）独立于解码器，不能用来掩盖解码器故障。
