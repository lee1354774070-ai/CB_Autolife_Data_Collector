"""No sudo or real hardware. Use two wrist hubs with deliberately unordered tty numbers."""
from contextlib import ExitStack
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from scripts import hand_sensor_ports as ports


class HandPortsTest(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.root = Path(stack.enter_context(TemporaryDirectory()))
        self.dev = self.root / "dev"
        (self.dev / "v4l/by-path").mkdir(parents=True)
        self.rule = self.root / "98-collector-hand-sensors.rules"
        self.props = {}
        self.serials = ["LEFT01", "RIGHT02"]
        stack.enter_context(patch.multiple(ports, DEV=self.dev, RULE=self.rule, properties=self.props.__getitem__))
        stack.enter_context(patch.object(ports.os, "geteuid", return_value=0))
        self.udev = stack.enter_context(patch.object(ports, "udev"))
        stack.enter_context(patch.object(ports, "operator_ports", side_effect=lambda: ports.read_ports(self.root)))
        self.layout()

    def layout(self, hubs=("8", "7")):
        for link in (self.dev / "v4l/by-path").iterdir():
            link.unlink()
        cameras = {}
        self.config = {"hwapi": {"robot_version": "v", "configuration": {"v": {"mod_camera_": cameras}}}}
        for i, side in enumerate(("left", "right")):
            prefix = f"pci-0000:00:14.0-usb-0:{hubs[i]}."
            cam = self.dev / f"video{i}"
            cam.touch()
            path = self.dev / "v4l/by-path" / (prefix + "1:1.0-video-index0")
            path.symlink_to(cam)
            cameras["mod_camera_hand_" + side] = {"settings": {"source": {"device_path": str(path)}}}
            self.props[cam] = {"ID_PATH": prefix + "1:1.0", "ID_V4L_CAPABILITIES": ":capture:"}
            for j, suffix in enumerate((("USB4", "USB6", "ACM5"), ("USB2", "USB5", "ACM4"))[i], 2):
                node = self.dev / ("tty" + suffix)
                node.touch()
                self.props[node] = {"ID_PATH": prefix + str(j) + ":1.0", "ID_VENDOR_ID": "1a86",
                                    "ID_MODEL_ID": "55d3" if j == 4 else "7523",
                                    "ID_SERIAL_SHORT": self.serials[i] if j == 4 else ""}
        self.source = self.root / "autolife_config_v3/media/sdk-source.json"
        self.source.parent.mkdir(parents=True, exist_ok=True)
        self.source.write_text(json.dumps(self.config))

    def plan(self):
        return ports.plan(ports.wrist_hubs(self.config), ports.inventory())

    def test_install_idempotence_and_removal(self):
        mapping = self.plan()
        review = ports.preview(self.root)
        self.assertEqual(review["layout"], "rewired")
        self.assertEqual(review["action"], "install")
        self.assertEqual(review["serials"], self.serials)
        self.assertEqual(review["hubs"], ["8", "7"])
        self.assertFalse(self.rule.exists())
        def events(nodes):
            self.assertEqual(set(nodes), {p.node for p in mapping})
            for port in mapping:
                for name in port.aliases:
                    if self.rule.exists():
                        (self.dev / name).symlink_to(port.node)
                    else:
                        (self.dev / name).unlink()
        with patch.object(ports, "refresh", side_effect=events) as refresh:
            ports.install(mapping, self.serials, review["digest"])
            self.assertEqual(ports.preview(self.root)["action"], "ready")
            text = self.rule.read_text()
            self.assertIn('8.4:1.0", ENV{ID_SERIAL_SHORT}=="LEFT01", SYMLINK+="ttyForceSensorHandLeft"', text)
            self.assertIn('7.2:1.0", SYMLINK+="ttyTactileHandRight1 ttyTactileHandRight"', text)
            self.assertNotIn("ttyUSB4", text)
            ports.install(mapping, self.serials)
            self.assertEqual(refresh.call_count, 1)
            (self.dev / "ttyTactileHandLeft1").unlink()
            partial = ports.preview(self.root)
            self.assertEqual(partial["action"], "refresh")
            with self.assertRaisesRegex(ValueError, "changed since review"):
                ports.install(mapping, self.serials, review["digest"])
            (self.dev / "ttyTactileHandLeft1").symlink_to(mapping[0].node)
            ports.remove()
            self.assertFalse(self.rule.exists())
            self.assertEqual(refresh.call_count, 2)

    def test_unchanged_factory_layout_needs_no_rules(self):
        self.layout(("6.3", "6.4"))
        mapping = self.plan()
        for p in mapping:
            for name in p.aliases:
                (self.dev / name).symlink_to(p.node)
        review = ports.preview(self.root)
        self.assertEqual((review["layout"], review["action"]), ("original", "ready"))
        ports.install(mapping, self.serials)
        self.udev.assert_not_called()
        self.assertFalse(self.rule.exists())

    def test_partial_or_conflicting_factory_mapping_never_proposes_a_repair(self):
        alias = self.dev / "ttyTactileHandLeft"
        alias.symlink_to(self.dev / "ttyUSB4")
        self.assertIn("Partial factory", ports.preview(self.root)["reason"])
        with self.assertRaisesRegex(ValueError, "Partial factory"):
            ports.install(self.plan(), self.serials)
        alias.unlink()
        alias.symlink_to(self.dev / "ttyUSB2")
        self.assertIn("refusing to override", ports.preview(self.root)["reason"])
        self.udev.assert_not_called()

    def test_changed_or_unknown_topology_is_not_approved(self):
        first = ports.preview(self.root)
        self.layout(("6.3", "6.4"))
        with self.assertRaisesRegex(ValueError, "changed since review"):
            ports.install(self.plan(), self.serials, first["digest"])
        self.layout(("9", "5"))
        self.assertIn("Unrecognized", ports.preview(self.root)["reason"])
        self.layout(("7", "8"))
        self.assertEqual(ports.preview(self.root)["action"], "unverified")
        self.source.write_text("{")
        self.assertEqual(ports.preview(self.root)["action"], "unverified")
        self.source.unlink()
        self.assertIn("Missing camera", ports.preview(self.root)["reason"])
        self.udev.assert_not_called()
        self.assertFalse(self.rule.exists())

    def test_swapped_serials_missing_or_wrong_devices(self):
        with self.assertRaisesRegex(ValueError, "serial mismatch"):
            ports.install(self.plan(), self.serials[::-1])
        self.props[self.dev / "ttyUSB2"]["ID_MODEL_ID"] = "9999"
        with self.assertRaisesRegex(ValueError, "Invalid tactile"):
            self.plan()
        (self.dev / "ttyUSB2").unlink()
        with self.assertRaisesRegex(ValueError, "Missing Right sensor"):
            self.plan()
        self.udev.assert_not_called()

    def test_no_replacement_of_foreign_files_or_aliases(self):
        self.rule.write_text("site settings\n")
        with self.assertRaisesRegex(ValueError, "Unrecognized"):
            ports.remove()
        with self.assertRaisesRegex(ValueError, "Unrecognized"):
            ports.install(self.plan(), self.serials)
        self.assertEqual(self.rule.read_text(), "site settings\n")
        self.rule.unlink()
        (self.dev / "ttyTactileHandLeft1").symlink_to(self.dev / "ttyUSB2")
        with self.assertRaisesRegex(ValueError, "refusing to override"):
            ports.install(self.plan(), self.serials)
        self.udev.assert_not_called()

    def test_failed_readback_reverts_new_rule(self):
        with patch.object(ports, "refresh") as refresh:
            with self.assertRaisesRegex(ValueError, "missing after reload"):
                ports.install(self.plan(), self.serials)
            self.assertEqual(refresh.call_count, 2)
        self.assertFalse(self.rule.exists())

    def test_device_replaced_during_reload_reverts_only_new_rule(self):
        mapping = self.plan()
        def replace_device(nodes):
            if self.rule.exists():
                for p in mapping:
                    for alias in p.aliases:
                        (self.dev / alias).symlink_to(p.node)
                self.props[self.dev / "ttyACM5"]["ID_SERIAL_SHORT"] = "REPLACED"
        with patch.object(ports, "refresh", side_effect=replace_device):
            with self.assertRaisesRegex(ValueError, "identity changed during reload"):
                ports.install(mapping, self.serials)
        self.assertFalse(self.rule.exists())

    def test_changed_camera_endpoint_rejected(self):
        self.props[self.dev / "video0"]["ID_PATH"] = "wrong"
        with self.assertRaisesRegex(ValueError, "identity mismatch"):
            self.plan()
