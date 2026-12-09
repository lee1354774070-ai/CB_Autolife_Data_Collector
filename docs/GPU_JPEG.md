# Choose a decoder for camera JPEGs

[简体中文](GPU_JPEG_zh.md) · [Recording guide](COLLECTOR_USAGE.md) · [Parameter reference](PARAMETER_REFERENCE.md)

Use these settings in a configured robot shell for camera JPEGs from `shm` or `alshm`. ROS image topics are already decoded. To choose how saved RGB video is encoded, use the [video encoding guide](GPU_ENCODING.md).

| Recording parameter | Use |
|---|---|
| `JPEG_DECODER=auto` | Prefer NVIDIA nvJPEG when available; OpenCV CPU fallback is allowed at startup. Check the selected backend at startup. |
| `JPEG_DECODER=nvjpeg` | Require nvJPEG. Use a compatible CUDA-enabled recorder environment and NVIDIA driver. |
| `JPEG_DECODER=opencv` | Use OpenCV on CPU. Choose this when matching existing OpenCV-decoded datasets matters. |
| `JPEG_DECODER=strict_cpu` | Use the strict CPU decoder when installed. Requires the site's built libjpeg adapter. |
| `JPEG_DEVICE=cuda:0` | Select the CUDA device for nvJPEG; the default is `cuda:0`. |

```bash
bash start_lerobot_official_collect.sh JPEG_DECODER --help
JPEG_DECODER=nvjpeg JPEG_DEVICE=cuda:0 TASK_TEXT='Pick up the bottle.' \
  bash start_lerobot_official_collect.sh bottle_gpu
```

Check the `JPEG decoder:` startup line. `opencv (CPU startup fallback)` means the trial is running on CPU. If GPU is required, use `nvjpeg` explicitly. Before combining data across decoders, check representative frames for color differences.

To compare decoders offline with two **original** camera JPEGs, enter their real paths:

```bash
read -r -p 'Left camera JPEG: ' LEFT_JPEG
read -r -p 'Right camera JPEG: ' RIGHT_JPEG
"$LEROBOT_PY" tools/diagnostics/benchmark_jpeg_decoding.py \
  --jpeg "$LEFT_JPEG" "$RIGHT_JPEG" --hz 30 --iterations 300 --runs 1
```

Check end-to-end latency, P95/P99, deadline misses and pixel differences at the intended capture rate. [Camera repair](COLLECTOR_USAGE.md) (`ALLOW_JPEG_FRAME_FILL=1`) is independent of the JPEG decoder; do not use it to hide a backend failure.
