# DAgger command gateway

[中文](DAGGER_GATEWAY_zh.md) · [Operator guide](COLLECTOR_USAGE.md)

The robot owns the only hardware writer. The resident gateway arbitrates named joint targets, not inference requests. The recorder attaches for one continuous episode. Nothing launches a checkpoint, logs into a model server or restores an old trajectory. Existing publishers that bypass the gateway **cannot be masked**: reroute them before commissioning. Factory VR, subtask and keyboard collection do not start this stack.

## Robot: start the gateway

Use a reviewed V4 controller/URDF and the on-site Placo and WebXR environments. Load the deployed site in **each** robot shell. Robot number and chassis are independent. Stop on an ownership or calibration conflict; the gateway does not terminate competing services.
```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
python3 -m dagger.host --check
```

```bash
python3 -m dagger.host
```

The second command is the long-running **dry-run** default. It does not auto-enable motors. The V4 headset uses `https://ROBOT_IP:8447`; connecting does not start an episode. Hardware commissioning is separate: only an authorized on-site operator with an emergency stop may start `python3 -m dagger.host --publish` instead, and explicitly enable the guarded local V4 controller. The network publisher cannot arm, reset or end an episode. Do not run two gateway hosts.

## Robot: start one episode

```bash
cd "$HOME/CB_Autolife_Data_Collector"
source scripts/source_ros_env.sh
source "$HOME/.config/autolife_collector/site.env"
COLLECTOR_MODE=dagger ACTION_MODE=joint TASK_TEXT='Pick up the water bottle.' \
  bash start_lerobot_official_collect.sh corrections
```

Recording starts when the recorder confirms sensor and provenance readiness, without waiting for a model. Either Grip takes over locally; releasing both holds, re-gripping resumes human control. B on release saves success; short Y discards; Y held for at least one second and released saves a failed task. Terminal + Enter: S/Q save without claiming success, B success, K failure, D discard. Normal exit waits for durable publication or confirmed discard and recorder shutdown. Only the same live publisher may resume with a new measured-pose plan. An interrupted or uncertain session latches HOLD; inspect the disk receipts and release the Grips before `python3 -m dagger.host --recover`. This clears ownership; it does not move the robot.

## External publisher: local, SSH or TLS

On any authorized Linux workstation with this checkout, use one forwarded connection. Verify SSH host identity; protect the per-robot secret, never commit or put it in a URL. Use a different local token filename and tunnel port for each robot when operating several.

```bash
read -rp 'Robot IP: ' ROBOT_IP
umask 077
mkdir -p "$HOME/.config/autolife_collector"
scp "ubuntu@${ROBOT_IP}:.config/autolife_collector/publisher.token" \
  "$HOME/.config/autolife_collector/publisher.token"
ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:8756:127.0.0.1:8756 "ubuntu@$ROBOT_IP"
```

In a second terminal on that computer, from its repository root, replace `0_300` with the actual domain and robot number. The same Python API works locally on the robot without a tunnel.
```python
from dagger.gateway.client import Publisher

pub = Publisher.connect("127.0.0.1", 8756, robot="0_300", source="workstation",
                        token_path="~/.config/autolife_collector/publisher.token")
try:
    print(pub.status())  # Read-only; no movement.
finally:
    pub.close()
```

For another language, send one UTF-8 JSON object per line, at most 8192 bytes. First send `{"version":1,"robot":"0_300","token":"…"}`, then `{"op":"claim","source":"spark"}`. Replies wrap an `ok` or `error` field. Keep the **same connection** alive with status at least once per second, including while masked. Serialize requests on the socket. The supplied Python client does this and renews the connection automatically; a heartbeat never renews a movement command. For direct trusted LAN use set `DAGGER_GATEWAY_BIND`, `DAGGER_GATEWAY_CERT`, `DAGGER_GATEWAY_KEY` and use TLS with certificate verification on the client; plain TCP is loopback-only.

For each outgoing target obtain `plan = pub.plan()` (ticket, epoch, measured joint groups) then `pub.submit(plan, seq, body, grippers)`. Targets are absolute degrees; both 7-value arms and both single-value grippers are required, neck (3) and leg/waist (4) optional. Use the measured dictionary keys; gripper command range is 10–360 degrees. Tickets expire in 350 ms; seq increases on this connection. The first command after a boundary must rebase on current feedback, not a previous inference chunk. Compute outside the gateway, drop stale plans on rejection, never replay. A queued reply is **not** a motor receipt. Keep the V4 headset and local ROS graph on a trusted control network. This is command arbitration, not a safety-rated emergency stop. SSH, TLS, motion watchdogs and recorder finalization serve different purposes.

## Data contract

Every accepted camera anchor has observations and joint actions from controller output receipts. Without a valid output the numerical joint placeholder is zero with `dagger.action_valid_mask=0`, not a zero command demonstration. `dagger.control_source`: 0 external, 1 human, 2 hold. `dagger.is_intervention` latches on first Grip until session ends; `intervention_id` counts gripping segments. Only verified human dimensions in the current epoch enter `dagger.action_train_mask`; EEF command origin is not inferred. The scalar `dagger.train_mask` requires both body and gripper expert provenance. Use a **new** root for this schema, then resume in that root. Storage, subtask and JPEG quality checks are not relaxed.
