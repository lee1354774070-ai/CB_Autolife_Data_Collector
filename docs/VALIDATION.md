# Local validation and evidence boundaries

Run from the repository root on a workstation with ROS 2 Jazzy, LeRobot and the codec dependencies. Use a dedicated **loopback-only** domain with no motor controllers. These commands do not contact a robot or model server.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=211 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>'
export PYTHONPATH="$PWD:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PY="${LEROBOT_PY:-$HOME/miniconda3/envs/lerobot/bin/python}"
export LD_LIBRARY_PATH="$(dirname "$(dirname "$PY")")/lib:${LD_LIBRARY_PATH:-}"
"$PY" -B -m unittest discover -s tests -t . -p 'test_*.py'
node --test tests/teleoperation/test_feedback.js
bash -n start_lerobot_official_collect.sh
```

- `tests/control/`: two authenticated clients, robot/session identity, stale tickets, local Grip, handback after durable save, abnormal exit and actual ROS packet contracts using synthetic robot 999. No motion.
- `tests/recorder/`, `tests/teleoperation/`: four-mode dispatch, controls, lifecycle, telemetry and timing.
- `tests/sensors/`, `tests/storage/`: schema and time alignment, image corruption, masks, EEF, actual LeRobot and Parquet writes, video readback, save faults and recovery.
- `tests/deployment/`: disposable hosts/environments and repositories. An optional native/GPU test skipped on an unconfigured workstation is not a hardware pass.

To include cached Conda installation, CUDA JPEG and the synthetic teleop ROS discovery fixtures in the first command, export `COLLECTOR_TEST_CONDA=/absolute/path/to/conda`, `COLLECTOR_TEST_NVJPEG=1` and `COLLECTOR_TEST_TELEOP_ROS=1` before running it. Use a workstation with those prerequisites.

The reviewed V4 snapshot also has an independent offline suite. From the same loopback-only shell:
```bash
PYTHONPATH="$PWD/vendor/openarmx_teleop_vr_306_v4:$PYTHONPATH" \
  "$PY" -B -m pytest -p no:cacheprovider -q -rs vendor/openarmx_teleop_vr_306_v4/test
```
Tests that import the native controller or solver require Pinocchio and Placo in that interpreter. Read the skip reasons; an IK skip is not evidence for the physical controller. Snapshot tests are not copied into the resident runtime.

Separate onsite acceptance: [deployment and stationary tests](NEW_ROBOT_DEPLOYMENT.md#stationary) and [gateway commissioning](DAGGER_GATEWAY.md). Physical handoff latency, VR haptics, calibration, motor response and sustained site load require on-site measurement.

中文：以上是回环网络、模拟关节/手柄和临时数据集验证，不会启动电机或访问机器人。V4 快照的独立测试用上面的 pytest 命令；缺少 Pinocchio 或 Placo 时，对应项会跳过，不算通过。真实运动、头显反馈和持续负载须在现场另行验收。
