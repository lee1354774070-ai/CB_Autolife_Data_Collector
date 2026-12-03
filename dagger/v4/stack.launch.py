"""One resident authority and one guarded motor writer. No recorder or model."""

import json
import os
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from dagger.dependencies import interpreter_environment
from dagger.robot_profile import resolve_robot


def generate_launch_description():
    vr = Path(os.environ["DAGGER_V4_RUNTIME_ROOT"])
    robot = resolve_robot(os.environ)
    here = Path(__file__).resolve().parent
    dry = "false" if os.environ["DAGGER_PUBLISH"] == "1" else "true"
    python = os.environ.get("DAGGER_ROS_PY", "/usr/bin/python3")
    vr_python = os.environ.get("DAGGER_VR_PY", "/home/ubuntu/ros2_ws/venvs/openarmx_v4_placo/bin/python")
    web_python = os.environ.get("DAGGER_WEB_PY", "/home/ubuntu/ros2_ws/venvs/hg_dagger_web/bin/python")
    prefix = "/openarmx_teleop_vr_306_v4"
    env = {
        "PYTHONPATH": os.pathsep.join((str(vr), str(here.parents[1]), os.environ.get("PYTHONPATH", "")))
    }

    def process(command, *, config=None, params=None, remaps=None):
        args = [*command, "--ros-args"]
        if config:
            args += ["--params-file", str(config)]
        for key, value in (params or {}).items():
            args += ["-p", f"{key}:={json.dumps(value) if isinstance(value, (list, dict)) else value}"]
        for source, target in (remaps or {}).items():
            args += ["-r", f"{source}:={target}"]
        process_env = {**env, **interpreter_environment(command[0], os.environ)}
        return ExecuteProcess(
            cmd=args,
            additional_env=process_env,
            output="screen",
            sigterm_timeout="15",
            sigkill_timeout="5",
        )

    gateway = process([python, "-m", "dagger.v4.node", "gateway"])
    controller = process(
        [vr_python, "-m", "openarmx_teleop_vr_306_v4.controller_node"],
        config=vr / "config/controller.yaml",
        params={
            "topic_suffix": robot.suffix,
            "dry_run": dry,
            "gripper_max_position": "360.0",
            "sync_hold_only_enable": "true",
            "hardware_session_mode": "sync",
            "require_sync_session_service": "true",
            "require_teleop_heartbeat": "true",
            "reset_before_hardware_enable": "false",
            "quick_reset_after_hardware_enable": "false",
            "quick_reset_open_grippers": "false",
            "body_height_control_enabled": "false",
            "allow_waist_in_ik": "true",
            "head_follow_enabled": "false",
            "waist_follow_profile": "forward_pitch_only",
            "waist_forward_assist_max_lean_deg": "10.0",
            "waist_forward_assist_command_lead_deg": "5.0",
            "follow_authority_topic": "/hg_dagger/control_state",
            "authority_heartbeat_topic": "/hg_dagger/authority_heartbeat",
            "input_target_topic": "/hg_dagger/selected/eef_target",
            "input_gripper_topic": "/hg_dagger/selected/gripper_target",
            "input_release_topic": "/hg_dagger/selected/release_hold",
            "input_joint_target_topic": "/hg_dagger/selected/joint_target",
            "input_body_height_topic": "/hg_dagger/disabled/body_height_command",
            "input_head_target_topic": "/hg_dagger/disabled/head_target",
            **robot.controller_params(vr, os.environ),
        },
        remaps={
            "__node": "independent_arm_controller_306_v4",
            f"{prefix}/set_hardware_enabled": "/hg_dagger/controller/set_hardware_enabled",
        },
    )
    mapper = process(
        [python, "-m", "dagger.v4.node", "mapper"],
        config=vr / "config/teleop.yaml",
        params={
            "topic_suffix": robot.suffix,
            "dry_run": dry,
            "quick_reset_enabled": "false",
            "gripper_filter_alpha": "1.0",
            "gripper_max_step_per_cycle": "350.0",
            "gripper_closed_position": "360.0",
        },
        remaps={
            **{
                f"{prefix}/{key}": f"/hg_dagger/expert/{key}"
                for key in ("eef_target", "gripper_target", "release_hold")
            },
            f"{prefix}/head_target": "/hg_dagger/disabled/head_target",
            f"{prefix}/set_hardware_enabled": "/hg_dagger/disabled/remote_enable",
        },
    )
    web = process(
        [web_python, "-m", "dagger.v4.node", "web"],
        params={
            "host": "0.0.0.0",
            "https_port": os.environ.get("DAGGER_WEB_PORT", "8447"),
            "rgbd_camera_enabled": "true",
            "status_topic": "/hg_dagger/web_teleop_status",
        },
        remaps={
            f"{prefix}/{name}": f"/hg_dagger/disabled/web/{name}"
            for name in (
                "set_hardware_enabled",
                "set_desktop_mode",
                "set_head_follow_enabled",
                "set_waist_follow_enabled",
            )
        },
    )
    processes = [gateway, controller, mapper, web]
    # Losing any control component ends the stack. IPC EOF stops the separate recorder.
    handlers = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=node, on_exit=[EmitEvent(event=Shutdown(reason="DAgger component exited"))]
            )
        )
        for node in processes
    ]
    return LaunchDescription([*handlers, *processes])
