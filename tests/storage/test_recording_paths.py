"""Robot-367 storage layout, replayed offline. No mounts, ROS nodes or SSH required."""

from contextlib import redirect_stderr, redirect_stdout
import io
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

from recording_paths import data_root, guard_recording_paths
from scripts import _deploy_target as target
from scripts import deploy_collector as wizard


class Robot367StorageTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name) / "home/ubuntu"
        self.config = self.home / "autolife_config_v3"
        self.config.mkdir(parents=True)
        self.settings = self.config / "factory-settings"
        self.settings.write_bytes(b"do not modify")
        self.data = self.home / "collector_data"
        self.table = []
        self.add_mount("/", "/dev/nvme0n1p2", "259:2")
        self.add_mount(self.config, "/dev/nvme0n1p4", "259:4")
        self.host = dict(home=str(self.home), base=str(self.home/"miniconda3"), site={})
        self.conn = Mock()
        self.conn.worker.side_effect = self.worker
        p = patch.object(target, "mounts", side_effect=self.mounts)
        p.start()
        self.addCleanup(p.stop)

    def add_mount(self, path, source, dev, fsroot="/", fstype="ext4"):
        row = {"target":str(path), "source":source, "maj:min":dev, "id":len(self.table)+1,
               "fstype":fstype, "fsroot":fsroot}
        self.table.append(row)
        return row

    def mounts(self, path=None):
        if path is None:
            return self.table
        return [max((m for m in self.table if Path(path).is_relative_to(m["target"])),
                    key=lambda m: len(Path(m["target"]).parts))]

    def worker(self, phase, req):
        if phase == "disks":
            return target.disk_choices(self.home)
        self.assertEqual(phase, "storage")
        try:
            return {"disk":target.storage(req["path"], self.home, allow_create=req["create"], home_only=req["home_only"])}
        except ValueError as exc:
            return {"error":str(exc)}

    def test_367_sole_config_partition_is_never_a_candidate_new_install_defaults_to_home(self):
        self.assertEqual(target.disk_choices(self.home), [])
        with patch("builtins.input", return_value="") as prompt, redirect_stdout(io.StringIO()) as out:
            req = wizard.select_storage(self.conn, {"mode":"install"}, self.host)
        self.assertIn("Current recording directory: (not configured)", out.getvalue())
        prompt.assert_called_once_with(f"Desired recording directory [{self.data}]: ")
        self.assertEqual((req["data"], req["storage_expected"]["mount"]["source"]),
                         (str(self.data), "/dev/nvme0n1p2"))
        self.assertTrue(req["home_only"] and req["create_data"])
        self.assertFalse(self.data.exists())  # Still a plan, not approval.
        self.conn.worker.assert_called_once()
        self.data.mkdir()
        (self.data/"kept").touch()
        with patch("builtins.input", return_value=""), redirect_stdout(io.StringIO()):
            kept = wizard.select_storage(self.conn, {"mode":"install"}, self.host)
        self.assertFalse(kept["create_data"])
        self.assertTrue((self.data/"kept").exists())
        self.assertEqual(self.settings.read_bytes(), b"do not modify")

    def test_protected_paths_cannot_be_typed_reused_or_reached_via_alias(self):
        alias = self.home/"scratch"
        alias.mkdir()
        self.add_mount(alias, "/dev/nvme0n1p4", "259:4")
        link = self.home/"data_link"
        link.symlink_to(self.config)
        for path in (self.config, self.config/"task/dataset", alias/"nested", link/"nested",
                     self.home/"autolife-v3/config/camera", self.home/".config/autolife_collector/archive"):
            with self.subTest(path=path), self.assertRaisesRegex(ValueError, "Factory configuration"):
                target.storage(str(path), self.home, allow_create=True)
        self.assertEqual(target.disk_choices(self.home), [])
        with patch("builtins.input", side_effect=[str(self.config/"new"), "q"]), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(ValueError, "Cancelled"):
                wizard.select_storage(self.conn, {"mode":"install"}, self.host)
        self.host["site"]["OUTPUT_BASE_DIR"] = str(self.config)
        with patch("builtins.input", side_effect=["keep", "quit"]), redirect_stdout(io.StringIO()) as out:
            with self.assertRaisesRegex(ValueError, "preserved"):
                wizard.select_storage(self.conn, {"mode":"upgrade"}, self.host)
        self.assertIn("Factory configuration", out.getvalue())
        self.assertEqual(list(self.config.iterdir()), [self.settings])

    def test_separate_subtree_on_shared_device_needs_explicit_choice_but_is_not_blocked(self):
        # Two bind mounts of different subtrees on the same disk, not two
        # aliases of a partition dedicated entirely to factory configuration.
        self.table[1]["fsroot"] = "/factory"
        volume = self.home/"volume42"
        volume.mkdir()
        self.add_mount(volume, "/dev/nvme0n1p4[/sessions]", "259:4", fsroot="/sessions")
        self.assertEqual([d["path"] for d in target.disk_choices(self.home)], [str(volume)])
        for mode in ("install", "upgrade"):
            with self.subTest(mode=mode), patch("builtins.input", return_value="q") as ask, redirect_stdout(io.StringIO()):
                with self.assertRaisesRegex(ValueError, "Cancelled"):
                    wizard.select_storage(self.conn, {"mode":mode}, self.host)
                ask.assert_called_once()
        with patch("builtins.input", side_effect=["list","1"]), redirect_stdout(io.StringIO()):
            selected = wizard.select_storage(self.conn, {"mode":"upgrade"}, self.host)
        self.assertEqual(selected["data"], str(volume))
        self.host["site"]["OUTPUT_BASE_DIR"] = str(volume)
        for answer, expected in (("keep", volume), (str(volume), volume), ("", self.data)):
            with self.subTest(answer=answer), patch("builtins.input", return_value=answer), redirect_stdout(io.StringIO()):
                picked = wizard.select_storage(self.conn, {"mode":"upgrade"}, self.host)
            self.assertEqual(picked["data"], str(expected))
            self.assertEqual(picked["create_data"], expected == self.data)

    def test_home_default_never_silently_selects_an_overmount_or_a_network_home(self):
        self.data.mkdir()
        self.add_mount(self.data, "/dev/sdb1", "8:17")
        with self.assertRaisesRegex(ValueError, "verified local home"):
            target.storage(str(self.data), self.home, home_only=True)
        self.table.pop()
        self.add_mount(self.home, "storage:/homes", "0:99", fstype="nfs4")
        with self.assertRaisesRegex(ValueError, "verified local home"):
            target.storage(str(self.data), self.home, home_only=True)
        with patch("builtins.input", side_effect=["", "q"]), redirect_stdout(io.StringIO()) as out:
            with self.assertRaisesRegex(ValueError, "Cancelled"):
                wizard.select_storage(self.conn, {"mode":"install"}, self.host)
        self.assertIn("verified local home", out.getvalue())

    def test_remote_bootstrap_enforces_policy_without_an_installed_checkout(self):
        conn = wizard.Connection("unused.invalid", "ubuntu", "22", self.home/"unused", self.home/"socket")
        run = wizard.checked
        def local_transport(cmd, **kw):
            return run(["bash", "-c", cmd[-1]], cwd=self.home, **kw)
        with patch.object(wizard, "checked", side_effect=local_transport):
            result = conn.worker("storage", {"path":str(self.config), "base":str(self.home/"miniconda3"), "create":True})
        self.assertIn("Factory configuration", result["error"])

    def test_all_modes_and_recorder_reject_config_before_startup(self):
        from collector.recorder_config import parse_args
        root = Path(__file__).resolve().parents[2]
        env = dict(os.environ, HOME=str(self.home), OUTPUT_BASE_DIR=str(self.config),
                   ROBOT_ID="367", ROS_DOMAIN_ID="211", DAGGER_ROBOT_PROFILE="s3_v3_1",
                   XDG_RUNTIME_DIR=str(self.home),
                   ACTION_MODE="joint", VR_CONTROL="")
        for mode in ("keyboard", "vr", "subtask", "dagger"):
            with self.subTest(mode=mode):
                proc = subprocess.run(["bash", root/"start_lerobot_official_collect.sh", "isolated_test"],
                                      env=dict(env, COLLECTOR_MODE=mode, SUBTASKS_JSON='["step"]' if mode=="subtask" else "[]"),
                                      text=True, capture_output=True, timeout=8)
                self.assertNotEqual(proc.returncode, 0)
                self.assertIn("Factory configuration", proc.stderr)
        with redirect_stderr(io.StringIO()) as msg, self.assertRaises(SystemExit):
            parse_args(["--output-dir", str(self.config/"direct")])
        self.assertIn("Factory configuration", msg.getvalue())
        self.assertEqual(list(self.config.iterdir()), [self.settings])
        self.assertEqual(data_root({"HOME":str(self.home)}), self.data)
        self.assertEqual(data_root({"HOME":str(self.home), "OUTPUT_BASE_DIR":"/legacy/recordings"}), Path("/legacy/recordings"))
