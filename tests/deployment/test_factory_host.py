"""Fresh-host regression fixtures; never contact a robot, package mirror or Docker daemon."""
import base64
import csv
from email.parser import BytesParser
import hashlib
import io
import json
import os
from pathlib import Path
from importlib import metadata
import subprocess
import sys
import tempfile
import time
import unittest
import venv
from unittest.mock import Mock, patch
import zipfile

from scripts import deploy_host as host, deploy_sdk as sdk, _deploy_target as target


class SDKTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.version = "3.0.7+build0"
        self.info = self.root / f"autolife_robot_sdk-{self.version}.dist-info"
        self.info.mkdir()
        self.package = self.root / "autolife_robot_sdk"
        self.package.mkdir()
        self.binary = self.package / "only.so"
        self.binary.write_bytes(bytes(range(256)))
        (self.info / "METADATA").write_text(f"Metadata-Version: 2.1\nName: autolife-robot-sdk\nVersion: {self.version}\n")
        (self.info / "WHEEL").write_text("Wheel-Version: 1.0\nGenerator: setuptools\n\nRoot-Is-Purelib: false\nTag: cp312-cp312-linux_x86_64\n")
        self.record = self.info / "RECORD"
        with self.record.open("w", newline="") as stream:
            writer = csv.writer(stream)
            for p in (self.binary, self.info/"WHEEL", self.info/"METADATA"):
                sha = base64.urlsafe_b64encode(hashlib.sha256(p.read_bytes()).digest()).rstrip(b"=").decode()
                writer.writerow([str(p.relative_to(self.root)), "sha256="+sha, p.stat().st_size])
            writer.writerows([["../../../bin/autolife-robot", "", ""], [str(self.record.relative_to(self.root)), "", ""]])
        self.dist = metadata.Distribution.at(self.info)
        self.spec = sdk.describe(self.dist)

    def exported(self):
        stream = io.BytesIO()
        sdk.export(self.dist, self.spec, stream)
        return stream.getvalue()

    def test_installed_only_and_original_wheel_with_vendor_header(self):
        archive = self.exported()
        with zipfile.ZipFile(io.BytesIO(archive)) as z:
            self.assertEqual(z.read("autolife_robot_sdk/only.so"), self.binary.read_bytes())
            self.assertEqual(BytesParser().parsebytes(z.read(self.info.name+"/WHEEL"))["Tag"], "cp312-cp312-linux_x86_64")
            self.assertIn(b"\n\nRoot-Is-Purelib", (self.info/"WHEEL").read_bytes())
        p = self.root / self.spec["filename"]
        p.write_bytes(archive)
        (self.info/"direct_url.json").write_text(json.dumps(dict(url=p.as_uri(), archive_info={
            "hashes":{"sha256":hashlib.sha256(archive).hexdigest()}})))
        self.binary.unlink()  # must have used the receipt-verified original wheel
        with zipfile.ZipFile(io.BytesIO(self.exported())) as z:
            self.assertEqual(z.read("autolife_robot_sdk/only.so"),bytes(range(256)))
        p.write_bytes(b"wrong archive")
        with self.assertRaisesRegex(ValueError,"receipt"): self.exported()

    def test_tamper_unknown_paths_and_symlinks_refused(self):
        self.binary.write_bytes(b"x"*256)
        with self.assertRaisesRegex(ValueError,"verification"): self.exported()
        self.binary.unlink()
        self.binary.symlink_to(self.info/"WHEEL")
        with self.assertRaisesRegex(ValueError,"regular"): self.exported()
        self.binary.unlink()
        self.binary.write_bytes(bytes(range(256)))
        for entry in ("../somewhere", "autolife_robot_sdk/../foo", "/tmp/file", "usercustomize.pth"):
            with self.subTest(entry=entry), patch.object(self.dist, "read_text", wraps=self.dist.read_text) as read:
                read.side_effect = lambda n: (f"{entry},,0\n" if n=="RECORD" else None)
                with self.assertRaisesRegex(ValueError,"Unexpected path"): self.exported()

    def test_export_subprocess_and_real_offline_pip_check(self):
        # Replace only Docker transport. Exercise both sides of the streaming
        # protocol and the actual pip wheel/platform check in an isolated prefix.
        prefix = self.root / "test-env"
        venv.EnvBuilder(with_pip=True, symlinks=False).create(prefix)
        def local_exec(layout, *args):
            src = 'import sys\nsys.path.insert(0,' + repr(str(self.root)) + ')\n' + Path(sdk.__file__).read_text()
            return [sys.executable, "-IB", "-c", src, *args]
        with patch.object(host,"sdk_command",side_effect=local_exec):
            host.install_sdk(prefix, {}, self.spec)
        installed = subprocess.check_output([prefix/"bin/python","-IB","-c",
            "from importlib.metadata import distribution; d=distribution('autolife-robot-sdk'); "
            "print(d.version,d.locate_file('autolife_robot_sdk/only.so').read_bytes()==bytes(range(256)))"],text=True)
        self.assertEqual(installed.strip(),self.version+" True")


class HostTests(unittest.TestCase):
    layout = {"media": {"id":"a"*64, "image":"sha256:"+"b"*64},
              "arm":{"id":"c"*64, "image":"sha256:"+"d"*64}, "domain":"13"}

    def test_scoped_docker_discovery_and_chassis_mismatch(self):
        def inspect(cmd, **kw):
            self.assertEqual(cmd[:3], host.DOCKER)
            role = "media" if cmd[-1] == host.MEDIA else "arm"
            row = self.layout[role]
            return subprocess.CompletedProcess(cmd,0, f"{row['id']} {row['image']} true host host\n","")
        with patch.object(host.shutil,"which",return_value="/usr/bin/docker"), patch.object(host.subprocess,"run",side_effect=inspect), \
             patch.object(host.subprocess,"check_output",return_value="555\n13\n"):
            self.assertEqual(host.factory("555"),self.layout)
            with self.assertRaisesRegex(ValueError,"robot ID"): host.factory("367")
        cmd = host.sdk_command(self.layout,"describe")
        self.assertEqual(cmd[:5], [*host.DOCKER,"exec",self.layout["media"]["id"]])
        self.assertNotIn("pip install",cmd[7])

    def test_partial_bootstrap_selects_only_missing_and_never_overwrites(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(host.platform,"freedesktop_os_release",
                return_value=dict(ID="ubuntu",VERSION_ID="24.04")), patch.object(host.shutil,"which",return_value="ok"), \
                patch.object(host,"missing_packages",return_value=[]):
            home = Path(tmp)
            (home/"miniforge3").mkdir()
            cfg = host.plan(home,self.layout,None)
            self.assertEqual(cfg["packages"],[])
            self.assertEqual(cfg["prefix"],str(home/"miniforge3-collector-1"))
            self.assertIsNone(host.plan(home,self.layout,"/existing/bin/conda"))
        for change in ("Remv foo", "Inst docker-ce [1]", "Inst linux-image-foo (new)", "Inst nvidia-utils-580 [old]"):
            with self.subTest(change=change), self.assertRaises(ValueError): host.apt_guard("header\n"+change)

    def test_bad_installer_hash_stops_before_sudo(self):
        def download(cmd, **kw):
            self.assertEqual(cmd[0],"curl")
            Path(cmd[cmd.index("-o")+1]).write_bytes(b"wrong")
            return subprocess.CompletedProcess(cmd,0)
        with tempfile.TemporaryDirectory() as tmp, patch.object(host.subprocess,"run",side_effect=download):
            with self.assertRaisesRegex(ValueError,"SHA-256"): host.prepare(dict(packages=["git"],ros_source=True),Path(tmp))

    def test_cancelled_or_changed_review_never_provisions(self):
        from scripts import deploy_collector as w
        req = dict(mode="install",robot_id="555")
        prep = dict(layout=self.layout, packages=["git"], prefix="/home/u/miniforge3")
        conn = Mock()
        conn.worker.return_value = dict(host_setup=prep)
        with patch.object(w,"snapshot",return_value="1"*40), patch.object(w,"confirm_target",return_value="exit"):
            self.assertEqual(w.install_or_upgrade(conn,req,{},None,None,w.Progress()),"exit")
        self.assertEqual([x.args[0] for x in conn.worker.call_args_list],["inspect"])
        with tempfile.TemporaryDirectory() as home, patch.object(target,"identity",return_value=dict(home=home)), \
                patch.object(target,"inspection",return_value={"host_setup":prep}), patch.object(host,"prepare") as install:
            with self.assertRaisesRegex(ValueError,"changed"):
                target.prepare_host(dict(req,approved_host=dict(prep,prefix="/different")))
            install.assert_not_called()

    def test_real_frames_required_for_each_stream(self):
        from scripts import check_host_cameras as probe
        import numpy as np
        from contextlib import redirect_stdout
        from types import SimpleNamespace
        readers = []
        def create(names):
            name, = names
            reader = Mock()
            readers.append(reader)
            def read():
                t=time.time()
                ts=int(t*1e9) if name != "hand_right" else int((t-10)*1e9)
                return [(name,None,SimpleNamespace(width=4,height=3,timestamp_ns=ts),t)]
            reader.read_frames.side_effect=read
            return reader
        out=io.StringIO()
        with patch.object(probe,"AlshmCameraReader",side_effect=create), patch.object(probe,"select_jpeg_decoder"), \
                patch.object(probe,"decode_camera_jpegs",return_value={}), patch.object(probe,"frame_to_hwc",
                return_value=np.zeros((3,4,3),np.uint8)), redirect_stdout(out):
            self.assertFalse(probe.observe(.08))
        self.assertIn("hand_right: NOT VERIFIED",out.getvalue())
        self.assertIn("hand_left: OBSERVED",out.getvalue())
        for reader in readers: reader.close.assert_called_once()
