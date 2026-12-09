# Use a four-stream camera session

[简体中文](CAMERA_SESSION_zh.md) · [Recording guide](COLLECTOR_USAGE.md)

Most sites can use the factory streams directly. Enable camera-session switching **only** if the robot has the user service `vision-service.service` and the site has confirmed the exact configuration it loads. Switching may briefly interrupt video for VR and navigation. Never enable it during someone else's session or copy another chassis's vision configuration.

## Configure on the robot

Have the site confirm the left-hand, right-hand and head RGB-D modules (`mod_camera_hand_left`, `mod_camera_hand_right`, `mod_camera_rgbd_head`). In `~/.config/autolife_collector/camera_session.json` enter the robot's **actual absolute** vision config path; the following is a template, not a literal path:

```json
{
  "vision_config": "/absolute/path/to/active-vision-config.json",
  "service": "vision-service.service",
  "retain_between_batches": false
}
```

The camera session supplies head RGB/depth and two wrist streams; only `WITH_DEPTH=1` records depth. With the robot idle, run a short keyboard trial:

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
python3 camera_session.py status
COLLECTOR_MODE=keyboard WITH_DEPTH=1 TASK_TEXT='Stationary camera check.' \
  bash start_lerobot_official_collect.sh camera_check
```

Check that four required streams are fresh, record 10–20 seconds, save and check all four views. In factory modes use `F` between batches to seal a saved batch and stay ready. On `Q` wait for shutdown; with `retain_between_batches: false` the factory views are restored on exit. Use the [mode-specific controls](COLLECTOR_USAGE.md).

## Inspect or restore

`status` is read-only. `recover` can interrupt the factory view: use it only when all collection processes have exited and the robot is idle. With `retain_between_batches: true`, run it at the end of the **last** batch to restore the original view.

```bash
python3 camera_session.py status
python3 camera_session.py recover
python3 camera_session.py status
```

After restoration check `recovery_pending=false`. To disable switching, only then rename `camera_session.json` to `camera_session.json.disabled`. If restoration reports conflicting external changes, consult the site owner rather than overwriting the current configuration.
