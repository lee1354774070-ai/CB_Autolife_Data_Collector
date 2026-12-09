# Run offline checks / 运行离线检查

Run from the repository root on a **workstation**, with ROS 2 Jazzy, a LeRobot recording environment, and Node.js. Use an isolated loopback-only ROS domain with no robot controllers. Set `LEROBOT_PY` to your recording interpreter if the example default is unsuitable.

在**电脑**上的仓库根目录执行。需要 ROS 2 Jazzy、LeRobot 采集环境和 Node.js。使用没有机器人控制器的本机回环 ROS 域；示例默认路径不适用时，先把 `LEROBOT_PY` 设为实际的采集解释器。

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

**Optional checks / 可选检查**

| Set before the commands / 执行前设置 | Requirement / 条件 |
|---|---|
| `COLLECTOR_TEST_CONDA=/absolute/path/to/conda` | A usable Conda installation and its local package cache / 可用的 Conda 和本地包缓存。 |
| `COLLECTOR_TEST_NVJPEG=1` | A compatible NVIDIA device and CUDA-enabled recording environment / 兼容的 NVIDIA 设备及 CUDA 采集环境。 |
| `COLLECTOR_TEST_TELEOP_ROS=1` | Working ROS discovery in the isolated local domain / 本机隔离域可正常发现 ROS 节点。 |

To also check the V4 teleoperation package, run in the same isolated shell. Native controller and IK checks need Pinocchio and Placo.

如需同时检查 V4 遥操作包，在同一隔离终端执行；原生控制器及 IK 项需要 Pinocchio 和 Placo。

```bash
PYTHONPATH="$PWD/vendor/openarmx_teleop_vr_306_v4:$PYTHONPATH" \
  "$PY" -B -m pytest -p no:cacheprovider -q -rs vendor/openarmx_teleop_vr_306_v4/test
```

Read any skip reasons separately. For **on-robot** acceptance, use the [stationary recording guide](NEW_ROBOT_DEPLOYMENT.md#stationary) and [DAgger gateway guide](DAGGER_GATEWAY.md).

跳过的测试不计为通过。**真机**验收请按[静止实录](NEW_ROBOT_DEPLOYMENT_zh.md#stationary)和 [DAgger 网关](DAGGER_GATEWAY_zh.md)的步骤进行。
