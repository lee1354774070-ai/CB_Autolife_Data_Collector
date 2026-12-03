"""Identity routing and model boundaries without hardware or network access."""
import ast
import importlib.util
import os
from pathlib import Path
import types
import unittest
from unittest.mock import patch

from dagger.dependencies import command_publishers, command_conflicts
from dagger.robot_profile import resolve_robot, recorder_cpus

ROOT = Path(__file__).resolve().parents[2]


class RobotProfileTest(unittest.TestCase):
    def test_chassis_is_independent_of_robot_number(self):
        for rid in ("283", "300", "345", "367"):
            for kind, model in (("autolife_s2", "s2_v2_2"), ("autolife_s3", "s3_v3_1")):
                robot = resolve_robot({"ROBOT_TYPE":kind,"ROS_DOMAIN_ID":"211"}, hostname="robot-"+rid)
                self.assertEqual((robot.suffix, robot.model), ("211_"+rid, model))
                self.assertTrue(robot.lease_service.endswith(robot.suffix))
            with self.assertRaises(ValueError):
                resolve_robot({}, hostname="robot-"+rid)

    def test_site_for_another_robot_cannot_route_hardware_commands(self):
        with self.assertRaisesRegex(ValueError, "local robot hostname"):
            resolve_robot({"ROBOT_ID": "300", "ROBOT_TYPE": "autolife_s3"}, hostname="autolife-robot-344")

    def test_invalid_identity_or_mismatched_model_rejected(self):
        for value in ({'ROBOT_ID':'../300'}, {'ROBOT_ID':'0300'}, {'ROS_DOMAIN_ID':'233'},
                      {'ROS_DOMAIN_ID':'-1'}, {'DAGGER_ROBOT_PROFILE':'guessed'},
                      {'ROBOT_TYPE':'autolife_s3','DAGGER_ROBOT_PROFILE':'s2_v2_2'},
                      {'ROBOT_TYPE':'autolife_s2','DAGGER_ROBOT_PROFILE':'s3_v3_1'},
                      {'ROBOT_TYPE':'unknown','DAGGER_ROBOT_PROFILE':'s2_v2_2'},
                      {'ROBOT_TYPE':'unknown'}):
            with self.subTest(value=value), self.assertRaises(ValueError):
                resolve_robot({'ROBOT_ID':'300', **value})

    def test_command_allowlist_stays_robot_and_domain_specific(self):
        topics = command_publishers('211_347')
        self.assertTrue(all(t.endswith('_211_347') for t in topics))
        topic = '/topic_arm_whole_body_target_joints_position_211_347'
        vendor = '/node_arm_vr_control_service_211_347'
        self.assertFalse(any(command_conflicts({topic:[vendor]}, {}, suffix='211_347').values()))
        self.assertTrue(command_conflicts({topic:[vendor.replace('347','300')]}, {},
                                         suffix='211_347')['unknown_publishers'])
        self.assertTrue(command_conflicts({topic:[vendor]}, {topic:1},
                                         suffix='211_347')['active_commands'])

    def test_cpu_mask_keeps_300_default_and_never_selects_absent_cores(self):
        self.assertEqual(recorder_cpus(range(20),'s2_v2_2'), '12-19')
        self.assertEqual(recorder_cpus(range(22),'s3_v3_1'), '18,19,20,21')
        self.assertEqual(recorder_cpus([1,3,5,7],'s3_v3_1'), '5,7')
        with self.assertRaises(ValueError): recorder_cpus([0,1],'s3_v3_1')

    def test_launch_routes_all_consumers_and_keeps_model_reset_pose(self):
        class Process:
            def __init__(self,*args,**kw):self.__dict__.update(kw)
        mods={}
        for name, attrs in {
            'launch':dict(LaunchDescription=list),
            'launch.actions':dict(ExecuteProcess=Process,RegisterEventHandler=Process,EmitEvent=Process),
            'launch.event_handlers':dict(OnProcessExit=Process),
            'launch.events':dict(Shutdown=Process),
        }.items():
            module=types.ModuleType(name);module.__dict__.update(attrs);mods[name]=module
        for robot_id,model in (('300','s2_v2_2'),('328','s2_v2_2'),('347','s3_v3_1')):
            env=dict(ROBOT_ID=robot_id,ROS_DOMAIN_ID='211',DAGGER_ROBOT_PROFILE=model,
                     DAGGER_V4_RUNTIME_ROOT='/runtime',DAGGER_PUBLISH='0')
            with patch.dict(os.environ,env,clear=True),patch.dict('sys.modules',mods):
                spec=importlib.util.spec_from_file_location('profile_stack',ROOT/'dagger/v4/stack.launch.py')
                module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
                nodes=module.generate_launch_description()
            commands=[node.cmd for node in nodes if hasattr(node,'cmd')]
            gateway,controller,mapper,web=commands
            suffix=f'211_{robot_id}'
            self.assertIn("gateway", gateway)
            self.assertIn("web", web)
            self.assertIn(f'topic_suffix:={suffix}',controller)
            self.assertIn(f'topic_suffix:={suffix}',mapper)
            self.assertIn('sync_hold_only_enable:=true',controller)
            self.assertIn('require_sync_session_service:=true',controller)
            self.assertIn('dry_run:=true',controller)
            self.assertIn('gripper_max_position:=360.0',controller)
            self.assertIn('gripper_max_step_per_cycle:=350.0',mapper)
            self.assertNotIn('0_300',' '.join(sum(commands,[])))
            if model=='s3_v3_1':
                self.assertIn('quick_reset_left_arm_joints:=[20.0, 0.0, 0.0, -110.0, 0.0, 0.0, 0.0]',controller)
            else:
                self.assertIn('urdf_path:=/runtime/urdf/robot_v2_2_simplified.urdf',controller)


if __name__=='__main__':unittest.main()
