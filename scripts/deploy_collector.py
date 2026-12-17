#!/usr/bin/env python3
"""Workstation wizard: install, upgrade, or restore SSH access without changing a running Collector."""
from __future__ import annotations

import argparse
import base64
import codecs
from contextlib import contextmanager
from dataclasses import dataclass
import ipaddress
import json
import os
from pathlib import Path
import re
import secrets
import shlex
import shutil
import subprocess
import sys
import tempfile
import zlib

if __package__:
    from .deploy_git import branch_refs, can_advance, has_entrypoints
    from .deploy_gpu import GPU_PACKAGES, GPU_SPACE_GIB
else:
    from deploy_git import branch_refs, can_advance, has_entrypoints
    from deploy_gpu import GPU_PACKAGES, GPU_SPACE_GIB


ROOT = Path(__file__).resolve().parents[1]
WORKER = Path(__file__).with_name("_deploy_target.py")
WORKER_MODULES = (ROOT / "recording_paths.py", *(WORKER.with_name(name + ".py") for name in
                  ("deploy_env_state", "deploy_git", "deploy_gpu", "deploy_site", "deploy_worktree", "deploy_sdk",
                   "deploy_host", "hand_sensor_ports")))
TELEOP_PROBE = WORKER.with_name("check_teleop.py")


@dataclass
class Progress:
    operation: str = "COLLECTOR DEPLOYMENT"
    step: str = "Workstation preflight"


def banner(title, *details, error=False):
    rule = "=" * 64
    print(f"\n{rule}", title, *details, rule, sep="\n", file=sys.stderr if error else sys.stdout, flush=True)


def failure_reason(raw, fallback):
    """Use the tool's diagnostic, not SSH's disconnect chatter or a wrapper command."""
    plain = re.sub(r"\x1b\[[0-?]*[ -/]*[@-~]", "", raw.decode(errors="replace"))
    wrapper = last = ""
    for line in reversed(plain.splitlines()):
        line = line.strip()
        if not line or line.startswith(("+ ", "Data directory ready:", "Checking ROS imports,", "Package access:")):
            continue
        if line.startswith(("Shared connection to ", "Connection to ")) and line.endswith("closed."):
            continue
        detail = line.removeprefix("Deployment stopped: ").removeprefix("ERROR: ")
        if detail.startswith("Command ") and (m := re.search(r"exit status (\d+)", detail)):
            wrapper = f"A subprocess exited with status {m[1]}."
            continue
        if detail != line or re.search(r"Error:|Exception:|^fatal:|^ssh:|permission denied|no space left|"
                                       r"has requirement|incompatible", line, re.I):
            return detail[:600]
        last = last or line
    return (wrapper or last or fallback)[:600]


def ask(label, default=None):
    while True:
        value = input(label + (f" [{default}]" if default not in (None, "") else "") + ": ").strip()
        if value or default is not None:
            return value or default
        print("A value is required.")


def choice(label, choices, default=None):
    while True:
        value = ask(f"{label} ({'/'.join(choices)})", default).lower()
        if value in choices:
            return value
        print("Choose one of:", ", ".join(choices))


def host_name(value):
    try:
        if "%" not in value:
            return str(ipaddress.ip_address(value))
    except ValueError:
        pass
    if (len(value) <= 253 and not value.endswith("..") and not re.fullmatch(r"[0-9.]+", value) and
            all(re.fullmatch(r"[a-zA-Z0-9](?:[a-zA-Z0-9-]{0,61}[a-zA-Z0-9])?", p)
                for p in value.rstrip(".").split("."))):
        return value
    raise ValueError("Use an IP or DNS hostname, not a URL or command.")


def user_name(value):
    if value == "root" or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.-]*", value):
        raise ValueError("Use a non-root robot account.")
    return value


def number(value, low, high, name):
    if not re.fullmatch(r"[0-9]+", str(value)) or not low <= int(value) <= high:
        raise ValueError(f"{name}: Expected an integer in [{low}, {high}].")
    return str(int(value))


def checked(cmd, *, capture=False, stream_output=False, **kwargs):
    if stream_output:
        # Preserve live prompts (even without a newline) and stdin. Keep only a
        # bounded tail for the failure summary, never a full installer transcript.
        tail = b""
        decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
        with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, **kwargs) as proc:
            while block := proc.stdout.read1(8192):
                print(decoder.decode(block), end="", flush=True)
                tail = (tail + block)[-16384:]
            print(decoder.decode(b"", final=True), end="", flush=True)
            code = proc.wait()
        output = None
    else:
        result = subprocess.run(cmd, stdout=subprocess.PIPE if capture else None, stderr=subprocess.PIPE, **kwargs)
        code, tail, output = result.returncode, result.stderr, result.stdout
        if tail and not code:
            print(tail.decode(errors="replace"), end="", file=sys.stderr, flush=True)
    if code:
        # Do not dump the SSH command: it contains the entire bootstrap program.
        tool = Path(str(cmd[0])).name
        if tool == "ssh" and code == 255:
            detail = failure_reason(tail, "")
            raise RuntimeError(f"SSH exited with status 255; the remote result is unconfirmed. {detail}".rstrip())
        raise RuntimeError(failure_reason(tail, f"{tool} exited with status {code} without a diagnostic."))
    return output.decode().strip() if capture else None


@dataclass
class Connection:
    host: str
    user: str
    port: str
    key: Path
    socket: Path

    def base(self):
        # Ignore inherited forwarding/multiplexing/extra identity settings. In
        # particular a pre-existing ControlMaster must not satisfy key verification.
        return ["ssh", "-F", "/dev/null", "-p", self.port, "-l", self.user, "-o", "IdentitiesOnly=yes",
                "-o", "ForwardAgent=no", "-o", "ClearAllForwardings=yes", "-o", "UpdateHostKeys=no",
                "-o", "ConnectTimeout=10", "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=3",
                *(["-i", str(self.key)] if self.key.is_file() else ["-o", "IdentityFile=none"])]

    @contextmanager
    def login(self):
        print("Match the administrator's host fingerprint before typing yes. SSH prompts for the password here (not echoed).", flush=True)
        try:
            while True:
                # A forked SSH master may retain stderr: use a file, not a pipe
                # that waits for EOF. OpenSSH's fingerprint/password prompts use /dev/tty.
                with tempfile.TemporaryFile() as log:
                    result = subprocess.run(self.base() + ["-S", str(self.socket), "-o", "ControlMaster=yes", "-o", "ControlPersist=no",
                                            "-o", "StrictHostKeyChecking=ask", "-fNT", self.host], stderr=log)
                    log.seek(0)
                    diagnostic = log.read()
                if diagnostic:
                    print(diagnostic.decode(errors="replace"), end="", file=sys.stderr, flush=True)
                if not result.returncode:
                    break
                print("SSH did not connect; nothing deployed. Check the address, network and SSH message. Verify any changed host key.")
                if choice("Retry SSH here?", ("retry", "quit"), "quit") == "quit":
                    raise RuntimeError(failure_reason(diagnostic, f"OpenSSH could not connect to {self.host}:{self.port} (exit {result.returncode})."))
            yield self
        finally:
            if self.socket.exists():
                subprocess.run(self.base() + ["-S", str(self.socket), "-O", "exit", self.host],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=8)

    def worker(self, phase, req, *, stream=None):
        # Binary Git data and interactive answers must never share a PTY. Stage
        # over the existing master, then attach the operator's terminal to apply.
        if phase == "apply" and stream is not None:
            payload = dict(req, bundle_id=secrets.token_hex(16))
            self.worker("stage", payload, stream=stream)
            try:
                return self.worker("apply", payload)
            finally:
                try:
                    self.worker("unstage", payload)
                except (OSError, RuntimeError) as exc:
                    print(f"Bundle cleanup not confirmed: {exc}", file=sys.stderr)
        # One compact argv fits Linux's single-argument limit, independent of
        # shell quoting, without consuming the binary bundle stream or sudo PTY.
        sources = [(p.stem, p.read_text()) for p in WORKER_MODULES]
        blob = base64.b64encode(zlib.compress(json.dumps([sources, WORKER.read_text()]).encode())).decode()
        bootstrap = ("import base64,json,sys,types,zlib\nmods,main=json.loads(zlib.decompress(base64.b64decode(sys.argv.pop(1))))\n"
                     "for name,src in mods:\n m=sys.modules[name]=types.ModuleType(name)\n"
                     " m.__source__=src\n exec(src,m.__dict__)\nexec(main)")
        program = shlex.join(["python3", "-I", "-B", "-c", bootstrap, blob, phase, json.dumps(req)])
        interactive = phase in ("apply", "prepare_host")
        live_output = interactive or phase in ("enroll", "stage", "unstage", "teleop", "cameras")
        result = checked(self.session() + ["-tt" if interactive else "-T", self.host, program],
                         capture=not live_output, stream_output=live_output,
                         stdin=None if interactive else (stream or subprocess.DEVNULL))
        if result is not None:
            return json.loads(result)

    def session(self):
        # No implicit second transport or password prompt if the master dies.
        return self.base() + ["-S", str(self.socket), "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ProxyCommand=false"]

    def shell(self):
        print("Robot shell in this terminal; type exit to return.", flush=True)
        code = subprocess.run(self.session() + ["-tt", self.host]).returncode
        if code:
            print(f"Interactive shell exited ({code}); prior deployment unchanged.")

    def key_login(self):
        return self.base() + ["-S", "none", "-o", "ControlMaster=no", "-o", "StrictHostKeyChecking=yes",
                              "-o", "PreferredAuthentications=publickey", "-o", "PasswordAuthentication=no",
                              "-o", "KbdInteractiveAuthentication=no"]

    def prove_key(self, expected_host, *, optional=False):
        # Do not add an unrestricted authorized_keys entry if the chosen key already
        # works via the site's existing certificate or externally managed key policy.
        result = subprocess.run(self.key_login() + ["-T", self.host, "hostname"], capture_output=True, text=True)
        if optional and result.returncode == 255:
            return False
        if result.returncode:
            raise ValueError("Independent public-key login failed: " + failure_reason(
                (result.stderr or "").encode(), f"OpenSSH exited with status {result.returncode}."))
        if result.stdout.strip() != expected_host:
            raise ValueError(f"Independent public-key login returned a different hostname; expected {expected_host}.")
        return True


def public_key(path):
    pub = Path(str(path) + ".pub")
    if not path.exists():
        if path.is_symlink() or pub.exists() or pub.is_symlink():
            raise ValueError("Incomplete SSH keypair; refusing to overwrite an existing path.")
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        print("Creating a workstation key; choose a local passphrase, not the robot password.", flush=True)
        checked(["ssh-keygen", "-t", "ed25519", "-f", str(path), "-C", "collector-workstation"])
        parts = pub.read_text().split()  # Generated together just now; don't prompt for the new passphrase again.
    else:
        # Existing .pub may be stale or missing. Derive the public half from the selected private key.
        parts = checked(["ssh-keygen", "-y", "-f", str(path)], capture=True).split()
    if len(parts) < 2:
        raise ValueError("Could not derive an OpenSSH public key.")
    return " ".join(parts[:2])


def confirm_target(conn, who, *, settings_editable=False):
    address = f"[{conn.host}]" if ":" in conn.host else conn.host
    print(f"Target robot: {who['host']} (ID {who['robot_id']}) at {conn.user}@{address}:{conn.port}", flush=True)
    answer = choice("Is this the target robot?", ("yes", "edit", "exit"), "yes")
    if answer == "edit":
        return choice("Edit", ("target", "settings"), "target") if settings_editable else "target"
    if answer == "exit":
        print("Cancelled; no key enrolled or deployment applied.")
    return answer


def authorize_key(conn, req, approved):
    if not conn.key.is_file() or not conn.prove_key(approved["host"], optional=True):
        conn.worker("enroll", dict(req, approved=approved, pub=public_key(conn.key)))
        conn.prove_key(approved["host"])
    print("Independent public-key SSH login verified.", flush=True)


def print_login(conn):
    print("Next login:", shlex.join(["ssh", "-F", "/dev/null", "-o", "IdentitiesOnly=yes",
          "-o", "StrictHostKeyChecking=yes", "-o", "PreferredAuthentications=publickey",
          "-p", conn.port, "-i", str(conn.key), "-l", conn.user, "--", conn.host]))


def probe_teleop(conn, req, seconds):
    with TELEOP_PROBE.open("rb") as source:
        conn.worker("teleop", dict(req, teleop_seconds=seconds), stream=source)


def snapshot(root):
    if Path(checked(["git", "-C", root, "rev-parse", "--show-toplevel"], capture=True)).resolve() != root:
        raise ValueError("Run this tool from a standalone Collector Git checkout.")
    sha = checked(["git", "-C", root, "rev-parse", "--verify", "HEAD^{commit}"], capture=True)
    dirty = checked(["git", "--no-optional-locks", "-C", root, "status", "--porcelain"], capture=True)
    print(f"Workstation checkout: {root}\nWorkstation HEAD: {sha}", flush=True)
    if dirty:
        print("Uncommitted paths excluded from the release:\n" + dirty, flush=True)
    return sha


def endpoint(value, user=None, port=None):
    """Allow ssh-style user@host:port in one answer, including bracketed IPv6."""
    login, sep, addr = value.rpartition("@")
    detected_port = None
    if addr.startswith("["):
        m = re.fullmatch(r"\[([^\]]+)\](?::([0-9]+))?", addr)
        if not m:
            raise ValueError("IPv6 format: [address]:port")
        addr, detected_port = m.groups()
    elif addr.count(":") == 1:
        addr, detected_port = addr.split(":")
    if (user and sep and user != login) or (port and detected_port and port != detected_port):
        raise ValueError("Conflicting login or port.")
    return host_name(addr), user_name(user or (login if sep else "ubuntu")), number(port or detected_port or "22", 1, 65535, "SSH port")


class StorageCancelled(ValueError):
    pass


def select_storage(conn, req, host):
    saved = host["site"].get("OUTPUT_BASE_DIR")
    current = saved or host.get("legacy_data")
    recommended = str(Path(host["home"]) / "collector_data")
    source = "site.env" if saved else "launcher default"
    print("Current recording directory:", f"{current} ({source})" if current else "(not configured)")
    print("Recommended recording directory:", recommended)
    print("Press Enter for the recommendation, or enter an absolute path on the robot."
          + (" Type keep to reuse the current directory." if current else ""))
    print("Type list for writable mounts or quit to cancel. Existing recordings are not moved.")
    disks = {}
    while True:
        answer = ask(f"Desired recording directory [{recommended}]", "")
        home_only = answer in ("", "local")
        listed_mount = None
        if answer in ("q", "quit", "exit"):
            raise StorageCancelled("Cancelled. Existing site and data preserved.")
        if answer in ("list", "r"):
            disks = {str(i): d for i, d in enumerate(conn.worker("disks", req), 1)}
            print("Choose a mount by number only if it is intended for recordings.")
            for i, d in disks.items():
                m = d["mount"]
                print(f"  {i}. {d['path']}  ({m['source']}, {m['fstype']}, {d['free_gib']} GiB free)")
            if not disks:
                print("No separate writable data mount detected.")
            continue
        if home_only:
            path = recommended
        elif answer == "keep" and current:
            path = current
        elif answer in disks:
            selected = disks[answer]
            path, listed_mount = selected["path"], selected["mount"]
        elif answer.startswith("/"):
            path = answer
        else:
            print("Enter an absolute path, choose a listed mount, or press Enter for the recommendation.")
            continue
        # Never recreate a disappeared mount label as an ordinary directory.
        create = listed_mount is None and (path != current or path == recommended)
        result = conn.worker("storage", dict(req, path=path, base=host["base"], create=create, home_only=home_only))
        disk = result.get("disk")
        if not disk:
            print(f"Cannot use {path}: {result['error']} Choose another path or restore the mount and retry.")
            continue
        if listed_mount is not None and listed_mount != disk["mount"]:
            print("Selected mount changed. Type list to refresh before choosing it again.")
            disks.clear()
            continue
        if disk["local"]:
            print(f"{path} is on OS/home storage, not a separate data mount; recordings can exhaust it.")
        print("Will create after approval:" if disk["create"] else "Reusing existing directory:", disk["path"])
        if "free_gib" in result:
            print(f"Currently available: {result['free_gib']} GiB")
        return dict(data=disk["path"], create_data=disk["create"], allow_local=disk["local"],
                    home_only=home_only, storage_expected=disk, previous_data=current)


def settings(conn, req, host, advanced):
    saved, envs, probes, factory = host["site"], host["envs"], host["interpreters"], host["factory"]
    base = Path(host["base"])
    labels = {"autolife_s2":"s2", "autolife_s3":"s3"}
    site_type = saved.get("ROBOT_TYPE")
    if site_type is not None and site_type not in labels:
        raise ValueError(f"Unsupported ROBOT_TYPE={site_type!r} in ~/.config/autolife_collector/site.env. "
                         "Check the chassis and set autolife_s2 or autolife_s3 before upgrading.")
    models = {**labels, "s2":"s2", "s3":"s3", "s2_v2_2":"s2", "s3_v3_1":"s3"}
    factory_type = factory.get("ROBOT_TYPE") or factory.get("DAGGER_ROBOT_PROFILE")
    model_hint = models.get((factory_type or "").lower())
    if factory_type and not model_hint:
        raise ValueError(f"Unsupported factory chassis {factory_type!r}. Verify the robot is S2 or S3 before deploying.")
    model = labels.get(site_type) or model_hint
    domain = saved.get("ROS_DOMAIN_ID") or factory.get("ROS_DOMAIN_ID") or "0"
    if factory.get("ROBOT_ID") and factory["ROBOT_ID"] != req["robot_id"]:
        raise ValueError("Factory robot ID disagrees with target.")
    if ((model_hint and saved.get("ROBOT_TYPE") and model_hint != model) or
        (saved.get("ROS_DOMAIN_ID") and factory.get("ROS_DOMAIN_ID") and domain != factory["ROS_DOMAIN_ID"])):
        raise ValueError("Site and factory model or ROS domain disagree; not overwriting.")
    if not model or advanced:
        model = choice("Chassis model from label", ("s2","s3"), model)
    else:
        source = "site.env" if "ROBOT_TYPE" in saved else "factory environment"
        print(f"Chassis model: {model} ({source})")
    src = "site.env" if "ROS_DOMAIN_ID" in saved else ("factory environment" if "ROS_DOMAIN_ID" in factory else "default")
    print(f"ROS_DOMAIN_ID={domain} ({src})")
    if advanced or not re.fullmatch(r"[0-9]+", domain) or int(domain) > 232:
        while True:
            try:
                domain = number(ask("ROS domain", domain), 0, 232, "ROS domain")
                break
            except ValueError as e:
                print(e)

    camera = saved.get("IMAGE_SOURCE") or "auto"
    if advanced:
        camera = choice("Camera transport", ("auto", "alshm", "shm", "ros"), camera)
    print(f"Camera markers: ALSHM={host['alshm']}, SHM={host['legacy']}; IMAGE_SOURCE={camera}")
    name = "lerobot" if req["mode"] == "upgrade" and "collector" not in envs and "lerobot" in envs else "collector"
    if saved.get("LEROBOT_PY"):
        name = Path(saved["LEROBOT_PY"]).parent.parent.name
        if Path(saved["LEROBOT_PY"]) != base/"envs"/name/"bin/python":
            raise ValueError("Site interpreter is outside the selected Conda installation.")
    if advanced:
        name = ask("Recorder environment name", name)
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name):
        raise ValueError("Invalid environment name.")
    recovery_for = None
    if req["mode"] == "install" and not host.get("code") and not saved and name == "collector":
        suggested = host.get("install_target", name)
        if suggested != name:
            recovery_for = str(base / "envs" / name)
            print(f"Leaving incomplete {name} untouched; using {suggested}.")
            name = suggested
    backend = req.get("requested_backend") or {"nvjpeg":"nvjpeg","opencv":"cpu","strict_cpu":"cpu"}.get(saved.get("JPEG_DECODER"),"auto")
    if advanced and not req.get("requested_backend"):
        backend = choice("Codec backend", ("auto","cpu","nvjpeg"), backend)
    usable = [p for p in probes if p["py312"]]
    def probe(path):
        return next((p for p in probes if p["path"] == path), None) or conn.worker("python", dict(req, path=path))
    preserve = host["site_digest"] is not None
    helper = saved.get("ROBOT_PY", "") if preserve else next((p["path"] for p in usable if p["helper"]), "")
    if helper:
        p = probe(helper)
        if preserve and not (p["py312"] and p["helper"]):
            raise ValueError("Saved helper failed the ROS/OpenCV import check.")
    if advanced or not helper and (camera == "ros" or saved.get("START_HAND_PRODUCER") == "1"):
        while True:
            path = ask("Helper Python path, - for keyboard/direct cameras only", helper or "-")
            if path == "-":
                helper = ""
                break
            if path.startswith("/"):
                p = probe(path)
                if p["py312"] and p["helper"]:
                    helper = path
                    break
            print("ROS/OpenCV imports failed; enter another absolute interpreter path.")
    if not helper and (camera == "ros" or saved.get("START_HAND_PRODUCER") == "1"):
        raise ValueError("ROS bridge or hand producer requires a helper interpreter.")
    sdk = next((p for p in usable if p["sdk"] and p["cloneable"]), None)
    layout = host.get("factory_layout")
    expect_sdk = camera == "alshm" or camera == "auto" and (layout or host["alshm"] or any(p["sdk"] for p in usable) and not host["legacy"])
    if layout and camera == "auto":
        camera = "alshm"  # A stopped publisher is not evidence of a switch to legacy SHM.
    container_sdk = host.get("factory_sdk") if expect_sdk and not sdk else None
    clone = ""
    if name not in envs and req["mode"] == "install":
        clone = str(Path(sdk["path"]).parents[1]) if expect_sdk and sdk else ""
        while (advanced or expect_sdk and not clone) and not container_sdk:
            value = ask("Clone source (name/prefix, - fresh, q quit)", clone or "-")
            if value == "q":
                raise ValueError("Cancelled; nothing installed.")
            if value == "-" and not expect_sdk:
                clone = ""
                break
            if value != "-" and (value.startswith("/") or re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", value)):
                prefix = Path(value) if value.startswith("/") else base/"envs"/value
                p = probe(str(prefix/"bin/python"))
                if p["py312"] and p["cloneable"] and (p["sdk"] or not expect_sdk):
                    clone = str(prefix)
                    break
            print("Supply a verified Python 3.12 prefix; ALSHM requires the camera SDK.")
    req["missing_sdk"] = bool(name in envs and expect_sdk and not probe(str(base/"envs"/name/"bin/python"))["sdk"])
    req.update(model=model, domain=domain, camera=camera, env_name=name, backend=backend, helper=helper,
               clone=clone, expect_sdk=bool(expect_sdk), recovery_for=recovery_for,
               container_sdk=container_sdk, factory_layout=layout)
    req.update(select_storage(conn, req, host))


def review_wrists(info, sha):
    if not info:
        return False
    action = info["action"]
    if action == "unverified":
        print(f"S3 wrist USB: NOT VERIFIED ({info['reason']}). No rules will change. "
              "Check wiring before using force or tactile recording.")
        return False
    left, right = info["hubs"]
    left_serial, right_serial = info["serials"]
    print(f"S3 wrist USB: {info['layout']} | left hub {left}, force {left_serial} | right hub {right}, force {right_serial}")
    if action == "ready":
        print("All six sensor ports match. No rules will change.")
        return False
    # Branch selection can deploy a release older than this wizard.
    helper = "scripts/hand_sensor_ports.py"
    blob = subprocess.run(["git", "-C", ROOT, "show", f"{sha}:{helper}"], capture_output=True)
    if blob.returncode or blob.stdout != (ROOT / helper).read_bytes():
        print("Selected release lacks a matching wrist helper. No rules will change; use a matching main checkout.")
        return False
    print(f"Proposed: {action} the persistent Collector wrist rule after software verification (sudo). "
          "No factory edits or ARM restart. Check camera sides, tactile order and force serials against physical labels "
          "or an independent inventory. Stop teleoperation, tasks and recording first.")
    return choice("Wiring verified, robot idle and safe to apply this rule?", ("yes", "skip"), "skip") == "yes"


def arguments(argv=None):
    p = argparse.ArgumentParser(description="Install, upgrade or reconnect in one workstation terminal.",
                                epilog="Install and upgrade detect S3 wrist USB layouts. Host packages or an approved "
                                       "wrist rule may prompt for sudo here. Passwords are not stored.")
    p.add_argument("--mode", choices=("install", "upgrade", "connect"),
                   help="Install, upgrade (keep or switch robot branch), or access only; default: detect")
    p.add_argument("--host", help="Robot IP address or DNS name; optionally [user@]host[:port]")
    p.add_argument("--robot-id", help="Optional explicit chassis ID to verify")
    p.add_argument("--user", help="Login (ubuntu)")
    p.add_argument("--port", help="Port (22)")
    p.add_argument("--identity", type=Path, help="Local private key path; never transferred")
    p.add_argument("--conda", help="Nonstandard robot Conda executable")
    p.add_argument("--backend", choices=("auto", "nvjpeg", "cpu"), help="Recorder JPEG backend; default: site setting or GPU autodetection")
    p.add_argument("--advanced", action="store_true", help="Review and override settings before confirmation")
    p.add_argument("--shell", action="store_true", help="Open robot shell in the same terminal after verification")
    p.add_argument("--check-teleop", action="store_true",
                   help="Only observe teleop inputs on an installed robot; do not install, enroll keys or start recording.")
    p.add_argument("--teleop-seconds", type=int, metavar="1-30", help="Observation window (default: 5 seconds).")
    offline = p.add_mutually_exclusive_group()
    offline.add_argument("--dry-run", action="store_true", help="Offline preview; no SSH or writes")
    offline.add_argument("--prepare-key", action="store_true", help="Prepare and display the public key offline")
    args = p.parse_args(argv)
    if args.backend and (args.mode == "connect" or args.prepare_key or args.check_teleop):
        p.error("--backend is only for installation or upgrade.")
    if args.prepare_key and any((args.mode, args.robot_id, args.host, args.user, args.port, args.conda, args.shell, args.advanced,
                                 args.check_teleop, args.teleop_seconds is not None)):
        p.error("--prepare-key accepts only --identity")
    if args.check_teleop and any((args.mode, args.shell, args.advanced, args.conda)):
        p.error("--check-teleop is a standalone read-only operation.")
    if args.teleop_seconds is not None and (not 1 <= args.teleop_seconds <= 30 or args.mode == "connect"):
        p.error("--teleop-seconds requires 1-30 seconds and cannot be used with access-only connect.")
    return args


def choose_upgrade_branch(old, robot_heads, workstation_head, initial=None):
    """Resolve an exact source ref without switching either checkout during planning."""
    current = old["branch"]
    refs = branch_refs(ROOT, include_origin=True)
    valid = {sha for sha in {v[1] for v in refs.values()} if has_entrypoints(ROOT, sha)}
    sources = {name: pair for name, pair in refs.items() if pair[1] in valid}
    targets = sorted(sources.keys() | robot_heads.keys())
    if current and robot_heads.get(current) != old["sha"]:
        raise ValueError("Robot branch changed during inspection; review a new plan.")
    print(f"Current robot branch: {current or '(detached)'} at {old['sha']}")
    while True:
        action = initial or choice("Upgrade branch: keep current, switch to main, choose another, or exit",
                                   ("keep", "main", "other", "exit"), "keep")
        initial = None
        if action == "exit":
            return None
        branch = current if action == "keep" else "main"
        if action == "other":
            print("Available branches (robot destination; workstation source):")
            numbers = {str(i): name for i, name in enumerate(targets, 1)}
            for i, name in numbers.items():
                location = "current" if name == current else "on robot" if name in robot_heads else "new on robot"
                source_ref = sources[name][0] if name in sources else "explicit workstation source required"
                print(f"  {i}. {name}  [{location}; {source_ref}]")
            omitted = sorted(refs.keys() - sources.keys())
            if omitted:
                print("Unavailable workstation sources (missing Collector deployment files):", ", ".join(omitted))
            pick = ask("Target branch number or name (Enter to go back)", "")
            if not pick:
                continue
            branch = numbers.get(pick, pick)
        if branch and branch not in targets:
            print("No such branch on the robot or workstation. Fetch missing branches on the workstation first.")
            continue
        base = robot_heads.get(branch) if branch else old["sha"]
        # Detached keep retains the original workstation-HEAD deployment behavior.
        source = sources.get(branch) if branch else ("HEAD", workstation_head)
        if not branch and workstation_head not in valid and not has_entrypoints(ROOT, workstation_head):
            source = None
        if source is None or not can_advance(ROOT, base, source[1]):
            if source is None:
                print(f"No deployable workstation source for {branch or '(detached)'}; no replacement was selected.")
            else:
                print(f"{source[0]} cannot fast-forward {branch or '(detached)'} at {base}.")
            print("Available workstation sources:", ", ".join(sorted(sources)))
            name = ask("Explicit source for this destination (Enter to go back)", "")
            if not name:
                continue
            source = sources.get(name)
            if source is None or not can_advance(ROOT, base, source[1]):
                print("Unknown source or not a fast-forward. No branch was changed.")
                continue
        return branch, source[0], source[1], base


def install_or_upgrade(conn, req, who, tmp, args, progress):
    progress.step = "Inspect workstation revision and robot installation"
    head = req["sha"] = snapshot(ROOT)
    while True:
        found = conn.worker("inspect", req)
        if prep := found.get("host_setup"):
            progress.step = "Prepare fresh robot host"
            print(f"Factory containers share host networking and IPC; ROS domain {prep['layout']['domain']}."
                  f"\nHost packages: {', '.join(prep['packages']) or '(reuse installed)'}"
                  f"\nMiniforge: {prep['prefix'] or '(reuse installed)'}"
                  "\nThis step may download packages and prompt for sudo in this terminal. "
                  "No container changes, drivers, password changes or robot commands.")
            answer = confirm_target(conn, who)
            if answer != "yes":
                return answer
            conn.worker("prepare_host", dict(req, approved_host=prep))
            continue
        if not found.get("needs_conda"):
            break
        value = ask("Conda path, shell to inspect here, or q", "q")
        if value == "q":
            raise ValueError("Vendor Conda installation required.")
        if value.startswith("/"):
            req["conda"] = value
        elif value == "shell":
            conn.shell()
            req["conda"] = None
    old = found["code"]
    if req["mode"] == "upgrade" and not old:
        raise ValueError("No existing checkout; select install.")
    upgrade = req["mode"] == "upgrade"
    if old and not upgrade and old["sha"] != head:
        raise ValueError("Different version already installed. Select upgrade.")
    progress.step = "Prepare and verify the deployment plan"
    advanced = args.advanced
    while True:
        branch, ref, sha = (old["branch"] if old else "main"), "HEAD", head
        if upgrade:
            chosen = choose_upgrade_branch(old, found["branches"], head, req.pop("branch_choice", None))
            if chosen is None:
                print("Cancelled; no key enrolled or deployment applied.")
                return "exit"
            branch, ref, sha, base = chosen
            req.update(target_branch=branch, source_ref=ref, sha=sha)
        settings(conn, req, found, advanced)
        approved = conn.worker("plan", req)
        if upgrade and (approved["old"] != old or approved["release"]["base"] != base):
            raise ValueError("Robot checkout or destination tip changed since selection; review a new plan.")
        m = approved["storage"]["mount"]
        rt = approved["runtime"]
        print(f"\nPlan: {req['mode']}  {who['host']}/{who['robot_id']}  {req['model']}  ROS_DOMAIN_ID={req['domain']}"
              f"\nRelease: {old['sha'] if old else '(new)'} -> {sha}\nWorkstation source: {ref}"
              f"\nRobot branch: {(old['branch'] or '(detached)') if old else '(new)'} -> {branch or '(detached)'}"
              f"\nCheckout: {approved['dest']}"
              f"\nData: {req['data']} ({m['target']} | {m['source']} | {m['fstype']}); create={req['create_data']}"
              f"\nEnvironment: {approved['environment']} {approved['settings']['LEROBOT_PY']}  backend={rt['backend']}"
              f"\nCamera: {req['camera']}; SDK check={approved['sdk']}"
              "\nNo services, controllers or recordings will be started.", flush=True)
        previous = approved.get("previous_data")
        if previous and previous != req["data"]:
            print(f"Recording directory change: {previous} -> {req['data']}. "
                  "Only future recordings use the new location; existing datasets stay where they are.")
        if rt["hardware"]:
            print(f"GPU: {rt['hardware']['name']}; driver {rt['hardware']['driver']}. Strict nvJPEG; no CPU fallback.")
            if rt["reason"]:
                print(f"GPU environment repair: {rt['reason']}\nKeep existing environment: {rt['owner']}")
            if approved["environment"] != "check":
                print(f"Packages: {GPU_PACKAGES}; disk: {GPU_SPACE_GIB} GiB minimum, "
                      f"{found['conda_free_gib']} GiB available. Clone: {rt['clone'] or '(fresh)'}")
        if req.get("container_sdk"):
            print(f"Import factory camera SDK {req['container_sdk']['version']} into the private recorder only; "
                  "the media container is read-only.")
        if upgrade and old["branch"] and branch != old["branch"]:
            print(f"After verification: DELETE robot-local branch '{old['branch']}'. "
                  "Its commit remains recoverable; workstation and GitHub branches are unchanged.")
        local = found.get("local_work")
        if upgrade and local and local["count"]:
            print(f"Robot-local changes ({local['count']} entries):",
                  ", ".join(repr(s) for s in local["examples"]))
            print("Unrelated files stay in place. If the release also changes an edited file, "
                  "you will be offered a private backup before it is replaced.")
        if approved["package_access"]:
            print("Package access: " + ("OFFLINE: local Conda packages and wheels only; no download."
                  if approved["package_access"] == "offline" else
                  "SITE: supported releases compare public conda-forge routes (fresh environments: upstream/Tsinghua) "
                  "and Torch routes (official/NJU) on the robot. Custom Conda channels and clones keep their site configuration."))
        print(f"After deployment: observe teleop inputs for {args.teleop_seconds or 5}s. No physical operation needed.")
        apply_wrist = review_wrists(approved.get("wrist"), sha)
        answer = confirm_target(conn, who, settings_editable=True)
        if answer == "yes":
            break
        if answer != "settings":
            return answer
        advanced = True
    progress.step = "Package the confirmed Git revision"
    bundle = Path(tmp)/"release.bundle"
    checked(["git", "-C", ROOT, "bundle", "create", str(bundle), ref])
    if checked(["git", "bundle", "list-heads", str(bundle)], capture=True) != f"{sha} {ref}":
        raise ValueError("Workstation source ref changed; review a new plan.")
    progress.step = "Verify independent SSH key access"
    authorize_key(conn, req, approved)
    progress.step = "Transfer, install and verify the release"
    print("Transferring committed release and checking environment ...", flush=True)
    with bundle.open("rb") as stream:
        conn.worker("apply", dict(req, approved=approved, apply_wrist=apply_wrist), stream=stream)
    # The activated release has already been verified. A passive check or
    # optional shell failure must not turn that result into a deployment failure.
    progress.operation, progress.step = "TELEOP CHECK", "Observe teleop inputs"
    try:
        probe_teleop(conn, req, args.teleop_seconds or 5)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        print(f"Teleop inputs: NOT VERIFIED ({exc}). Deployment remains verified; rerun --check-teleop separately.")
    if req.get("factory_layout") and req["camera"] == "alshm":
        try:
            conn.worker("cameras", req)
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
            print(f"Live RGB cameras: NOT VERIFIED ({exc}). Deployment remains installed.")
    details = [f"Robot: {who['host']} (ID {who['robot_id']})",
               f"Robot branch: {branch or '(detached)'}", f"Verified release: {sha}", f"Checkout: {approved['dest']}"]
    if wrist := approved.get("wrist"):
        if apply_wrist:
            details.append("S3 wrist aliases verified. Check live force and tactile streams separately.")
        elif wrist["action"] == "ready":
            details.append("S3 wrist aliases matched at inspection. Check live force and tactile streams separately.")
        else:
            details.append("S3 wrist aliases NOT VERIFIED. No rules changed; check before recording hand sensors.")
    banner("COLLECTOR DEPLOYMENT SUCCESSFUL", *details)
    return "yes"


def review_robot(conn, tmp, args, progress):
    rid = number(args.robot_id, 1, 999999999, "robot ID") if args.robot_id else None
    req = dict(user=conn.user, robot_id=rid, conda=args.conda, mode=args.mode, requested_backend=args.backend)
    progress.step = "Verify robot identity and select operation"
    who = conn.worker("identity", req)
    if args.check_teleop:
        req["mode"] = "teleop"
    elif not req["mode"]:
        req["mode"] = "install"
        if conn.worker("presence", req):
            pick = choice("Existing deployment: SSH only, update current, switch to main, list branches, or exit",
                          ("connect", "keep", "main", "other", "exit"), "connect")
            if pick == "exit":
                return "exit"
            req["mode"] = "connect" if pick == "connect" else "upgrade"
            req["branch_choice"] = pick
    rid = who["robot_id"]
    if not rid and req["mode"] != "connect":
        rid = conn.worker("id_hint", req)
    rid = number(rid or ask("Chassis ID"), 1, 999999999, "robot ID")
    req["robot_id"] = who["robot_id"] = rid
    print(f"Connected: {who['user']}@{who['host']}  Robot ID: {rid}")
    if req["mode"] in ("install", "upgrade"):
        answer = install_or_upgrade(conn, req, who, tmp, args, progress)
    else:
        teleop = args.check_teleop
        progress.operation = "TELEOP CHECK" if teleop else "SSH ACCESS"
        print("Observation only. No key enrollment, package changes, controllers or recordings." if teleop else
              "SSH access only; Collector, environment and data are not inspected or changed.")
        answer = confirm_target(conn, who)
        if answer == "yes":
            if teleop:
                progress.step = "Observe teleop inputs"
                probe_teleop(conn, req, args.teleop_seconds or 5)
                return
            progress.step = "Verify independent SSH key access"
            authorize_key(conn, req, who)
            print("SSH VERIFIED:", who["host"])
    if answer != "yes":
        return answer
    progress.operation, progress.step = "SSH ACCESS", "Open the optional robot shell"
    print_login(conn)
    if args.shell:
        conn.shell()


def main(argv=None, *, progress=None):
    progress = progress or Progress()
    os.environ.update(LC_ALL="C.UTF-8", LANGUAGE="en")
    args = arguments(argv)
    key = (args.identity or Path("~/.ssh/id_ed25519")).expanduser().absolute()
    if args.check_teleop or args.mode == "connect":
        progress.operation = "TELEOP CHECK" if args.check_teleop else "SSH ACCESS"
    if args.prepare_key:
        progress.operation = "SSH KEY PREPARATION"
        if not shutil.which("ssh-keygen") or (not key.is_file() and not sys.stdin.isatty()):
            raise ValueError("Use an interactive terminal with ssh-keygen.")
        value = public_key(key)
        fingerprint = checked(["ssh-keygen", "-lf", "-"], capture=True, input=(value + "\n").encode())
        print(f"Workstation public key:\n{value}\nFingerprint: {fingerprint}\nPrivate key stays here: {key}")
        return
    if args.dry_run:
        if args.host:
            print("Target:", endpoint(args.host, args.user, args.port))
        if args.check_teleop:
            print("OFFLINE PLAN ONLY: SSH -> verify target -> observe live state, targets and buttons. No SSH or writes.")
        else:
            print("OFFLINE PLAN ONLY: SSH -> identity and branch"
                  " -> review and confirm any missing host prerequisites on a fresh factory-container robot"
                  " -> choose recording directory and verify settings -> review S3 wrist USB mapping -> confirm"
                  " -> verify key -> stage code and any required private environment -> synthetic checks"
                  " -> activate -> passive teleop and applicable camera checks. connect = access only. No SSH or writes.")
        return
    if not sys.stdin.isatty():
        raise ValueError("Use an interactive terminal; do not pipe passwords.")
    for tool in ("ssh", "ssh-keygen", "git"):
        if not shutil.which(tool):
            raise ValueError(f"Install on workstation: {tool}")
    address = args.host
    operation = progress.operation
    while True:
        progress.operation, progress.step = operation, "Connect to robot over SSH"
        try:
            host, user, port = endpoint(address or ask("Enter your robot's IP address"), args.user, args.port)
        except ValueError as exc:
            if address:
                raise
            print(exc)
            continue
        print(f"Target: {user}@{host}:{port}   Workstation key: {key}", flush=True)
        with tempfile.TemporaryDirectory(prefix="cb-deploy-", dir="/tmp") as tmp:
            conn = Connection(host, user, port, key, Path(tmp)/"ssh")
            with conn.login():
                if review_robot(conn, tmp, args, progress) != "target":
                    return
        # Editing the target starts a fresh identity check and plan on a new
        # connection. Explicit --robot-id, --user and --port remain constraints.
        address = None


def cli(argv=None):
    progress = Progress()
    try:
        main(argv, progress=progress)
    except KeyboardInterrupt:
        print("\nInterrupted. Inspect the robot before retrying if installation had begun.", file=sys.stderr)
        return 130
    except StorageCancelled as exc:
        print(exc)
        return 0
    except (OSError, ValueError, RuntimeError, EOFError, subprocess.SubprocessError) as exc:
        reason = "Terminal input closed; no further step was approved." if isinstance(exc, EOFError) else str(exc)
        banner(f"{progress.operation} FAILED", f"Step: {progress.step}", f"Reason: {reason}", error=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(cli())
