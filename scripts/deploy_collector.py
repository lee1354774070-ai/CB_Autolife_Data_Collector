#!/usr/bin/env python3
"""Workstation wizard: install, upgrade, or restore SSH access without changing a running Collector."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import dataclass
import ipaddress
import json
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
WORKER = Path(__file__).with_name("_deploy_target.py")


def ask(label, default=None):
    value = input(label + (f" [{default}]" if default not in (None, "") else "") + ": ").strip()
    if not value and default is None:
        raise ValueError(f"{label}: required.")
    return value or default


def choice(label, choices, default=None):
    value = ask(f"{label} ({'/'.join(choices)})", default).lower()
    if value not in choices:
        raise ValueError(f"{label}: expected one of {', '.join(choices)}.")
    return value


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
    raise ValueError("Use a literal IP or DNS hostname, not a URL, SSH command or option.")


def user_name(value):
    if value == "root" or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.-]*", value):
        raise ValueError("Use the robot's non-root Linux login name.")
    return value


def number(value, low, high, name):
    if not re.fullmatch(r"[0-9]+", str(value)) or not low <= int(value) <= high:
        raise ValueError(f"{name} must be an integer in [{low}, {high}].")
    return str(int(value))


def checked(cmd, *, capture=False, **kwargs):
    result = subprocess.run(cmd, stdout=subprocess.PIPE if capture else None, **kwargs)
    if result.returncode:
        # Do not print the entire SSH command (it contains the bootstrap program).
        raise RuntimeError(f"{Path(str(cmd[0])).name} exited with {result.returncode}; see the message above.")
    return result.stdout.decode().strip() if capture else None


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
        print("核对管理员提供的 SSH 主机指纹。需要时 SSH 会在本机终端提示密码（不回显）。", flush=True)
        try:
            checked(self.base() + ["-S", str(self.socket), "-o", "ControlMaster=yes", "-o", "ControlPersist=no",
                                   "-o", "StrictHostKeyChecking=ask", "-fNT", self.host])
            yield self
        finally:
            if self.socket.exists():
                subprocess.run(self.base() + ["-S", str(self.socket), "-O", "exit", self.host],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=8)

    def worker(self, phase, req, *, stream=None):
        program = shlex.join(["python3", "-I", "-B", "-c", WORKER.read_text(), phase, json.dumps(req)])
        result = checked(self.base() + ["-S", str(self.socket), "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
                                        "-T", self.host, program], capture=phase in ("identity", "inspect", "plan"), stdin=stream or subprocess.DEVNULL)
        if result is not None:
            return json.loads(result)

    def key_login(self):
        return self.base() + ["-S", "none", "-o", "ControlMaster=no", "-o", "StrictHostKeyChecking=yes",
                              "-o", "PreferredAuthentications=publickey", "-o", "PasswordAuthentication=no",
                              "-o", "KbdInteractiveAuthentication=no"]

    def prove_key(self, expected_host, *, optional=False):
        # Do not add an unrestricted authorized_keys entry if the chosen key already
        # works via the site's existing certificate or externally managed key policy.
        result = subprocess.run(self.key_login() + ["-T", self.host, "hostname"], stdout=subprocess.PIPE,
                                stderr=subprocess.DEVNULL if optional else None, text=True)
        if optional and result.returncode == 255:
            return False
        if result.returncode or result.stdout.strip() != expected_host:
            raise ValueError("Independent public-key login did not verify the expected robot hostname.")
        return True


def public_key(path):
    pub = Path(str(path) + ".pub")
    if not path.exists():
        if path.is_symlink() or pub.exists() or pub.is_symlink():
            raise ValueError("Incomplete SSH keypair; refusing to overwrite an existing path.")
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        print("Creating a workstation key. Choose a local passphrase; never enter the robot password as the passphrase.", flush=True)
        checked(["ssh-keygen", "-t", "ed25519", "-f", str(path), "-C", "collector-workstation"])
    # Derive the public half from this actual private key. An unrelated/stale .pub cannot be installed.
    parts = checked(["ssh-keygen", "-y", "-f", str(path)], capture=True).split()
    if len(parts) < 2:
        raise ValueError("Could not derive an OpenSSH public key.")
    return " ".join(parts[:2])


def confirm_target(approved, rid):
    token = f"{approved['host']}/{rid}"
    if input(f"核实目标后输入 {token} 确认 (Enter = cancel): ").strip() == token:
        return True
    print("Cancelled. No key enrolled, release or environment changed.")
    return False


def authorize_key(conn, req, approved):
    if not conn.key.is_file() or not conn.prove_key(approved["host"], optional=True):
        conn.worker("enroll", dict(req, approved=approved, pub=public_key(conn.key)))
        conn.prove_key(approved["host"])
    print("Independent public-key SSH login verified.", flush=True)


def print_login(conn):
    print("Next login:", shlex.join(["ssh", "-F", "/dev/null", "-o", "IdentitiesOnly=yes",
          "-o", "StrictHostKeyChecking=yes", "-o", "PreferredAuthentications=publickey",
          "-p", conn.port, "-i", str(conn.key), "-l", conn.user, "--", conn.host]))


def snapshot(root):
    if Path(checked(["git", "-C", root, "rev-parse", "--show-toplevel"], capture=True)).resolve() != root:
        raise ValueError("Run this tool from a standalone Collector Git checkout.")
    sha = checked(["git", "-C", root, "rev-parse", "--verify", "HEAD^{commit}"], capture=True)
    dirty = checked(["git", "--no-optional-locks", "-C", root, "status", "--porcelain"], capture=True)
    print(f"Source: {root}\nCommitted HEAD: {sha}", flush=True)
    if dirty:
        print("注意：本地有未提交内容，本次只传上述已提交版本，不含未提交代码或文档。", flush=True)
    return sha


def settings(req, host):
    saved = host["site"]
    existing = host["site_digest"] is not None
    inferred = {"autolife_s1": "s2", "autolife_s3": "s3"}.get(saved.get("ROBOT_TYPE"))
    camera = choice("相机接口 / camera", ("auto", "shm", "alshm", "ros"), saved.get("IMAGE_SOURCE") or "auto")
    default_env = "lerobot" if req["mode"] == "upgrade" and "collector" not in host["envs"] and "lerobot" in host["envs"] else "collector"
    if saved.get("LEROBOT_PY"):
        interp = Path(saved["LEROBOT_PY"])
        if not interp.is_absolute() or interp.parent.name != "bin":
            raise ValueError("site.env LEROBOT_PY must be the robot's absolute Conda interpreter. Review it manually.")
        default_env = interp.parent.parent.name
    name = ask("采集 Conda 环境名 / env name", default_env)
    clone = ""
    if req["mode"] == "install" and name not in host["envs"]:
        sdk = camera == "alshm" or (camera == "auto" and host["alshm"])
        clone = ask("新环境克隆源 / clone source (- = fresh)", "robot_env" if sdk and "robot_env" in host["envs"] else "-")
        if clone == "-":
            clone = ""
    req.update(model=choice("机器人型号 / model", ("s2", "s3"), inferred),
               domain=number(ask("ROS_DOMAIN_ID", saved.get("ROS_DOMAIN_ID", "0")), 0, 232, "ROS domain"),
               data=ask("机器人上已挂载、可写的数据父目录 / existing data parent", saved.get("OUTPUT_BASE_DIR")),
               helper=ask("原厂辅助 Python 绝对路径 / helper Python (- = omit)",
                          (saved.get("ROBOT_PY") if existing else host["factory_python"]) or "-"),
               env_name=name, backend=choice("采集环境后端 / backend", ("auto", "cpu", "nvjpeg"), "auto"),
               clone=clone, camera=camera)
    if req["helper"] == "-":
        req["helper"] = ""


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__, epilog="No password argument. Credentials are prompted only by native OpenSSH.")
    p.add_argument("--mode", choices=("install", "upgrade", "connect"),
                   help="new install, clean fast-forward, or SSH access only (new workstation/network)")
    p.add_argument("--robot-id", help="physical robot number, not its IP")
    p.add_argument("--host", help="routable robot IP/DNS, not an SSH config alias")
    p.add_argument("--user", help="non-root Linux account (prompt default: ubuntu)")
    p.add_argument("--port", help="SSH port (prompt default: 22)")
    p.add_argument("--identity", type=Path, help="workstation SSH private key path (never transferred)")
    p.add_argument("--conda", help="optional absolute Conda executable path on the robot")
    offline = p.add_mutually_exclusive_group()
    offline.add_argument("--dry-run", action="store_true", help="offline preview: no SSH, file writes, key generation or package changes")
    offline.add_argument("--prepare-key", action="store_true", help="offline: create the workstation key if missing, then display only its public key and fingerprint")
    args = p.parse_args(argv)
    if args.prepare_key and any((args.mode, args.robot_id, args.host, args.user, args.port, args.conda)):
        p.error("--prepare-key takes only the optional --identity; no robot is contacted.")
    return args


def main(argv=None):
    args = arguments(argv)
    key = (args.identity or Path("~/.ssh/id_ed25519")).expanduser().absolute()
    if args.prepare_key:
        if not shutil.which("ssh-keygen") or (not key.is_file() and not sys.stdin.isatty()):
            raise ValueError("Use an interactive workstation terminal with ssh-keygen to prepare a new key.")
        value = public_key(key)
        fingerprint = checked(["ssh-keygen", "-lf", "-"], capture=True, input=(value + "\n").encode())
        print(f"Workstation public key (share this line with your administrator):\n{value}\nFingerprint: {fingerprint}\n"
              f"Private key stays on this computer: {key}")
        return
    mode = args.mode or choice("部署方式 / mode", ("install", "upgrade", "connect"), "install")
    rid = number(args.robot_id or ask("机身编号 / robot ID"), 1, 999999999, "robot ID")
    host = host_name(args.host or ask("机器人 IP 或 DNS / robot host"))
    user = user_name(args.user or ask("SSH 帐号 / login", "ubuntu"))
    port = number(args.port or ask("SSH 端口 / port", "22"), 1, 65535, "SSH port")
    sha = None if mode == "connect" else snapshot(ROOT)
    print(f"Target: {user}@{host}:{port}  robot={rid}  mode={mode}  identity={key}", flush=True)
    if args.dry_run:
        if mode == "connect":
            print("OFFLINE PLAN ONLY: verify host -> reuse/enroll the workstation key -> verify a fresh key-only login. No SSH or writes.")
            return
        print("OFFLINE PLAN ONLY: verify host -> review mount/revision -> authorize public key -> "
              "verify a fresh key-only login -> stage committed release -> environment probe -> activate. No connection or writes.")
        return
    if not sys.stdin.isatty():
        raise ValueError("Real deployment requires an interactive terminal; do not pipe passwords or confirmations.")
    for tool in ("ssh", "ssh-keygen"):
        if not shutil.which(tool):
            raise ValueError(f"Install {tool} on the workstation first.")
    req = dict(user=user, robot_id=rid, conda=args.conda, mode=mode, sha=sha)
    # Short private socket path also works with the small AF_UNIX limit on macOS.
    with tempfile.TemporaryDirectory(prefix="cb-deploy-", dir="/tmp") as tmp:
        conn = Connection(host, user, port, key, Path(tmp) / "ssh")
        with conn.login():
            if mode == "connect":
                who = conn.worker("identity", req)
                print(f"SSH access only: {who['user']}@{who['host']} / robot {rid}. "
                      "No checkout, environment, services or datasets will be inspected or changed.", flush=True)
                if confirm_target(who, rid):
                    authorize_key(conn, req, who)
                    print(f"SSH VERIFIED: {who['host']} / robot {rid}. Collector unchanged.")
                    print_login(conn)
                return
            found = conn.worker("inspect", req)
            print(f"Connected: {found['user']}@{found['host']}   Conda: {found['base']}   existing: {found['code']}", flush=True)
            if mode == "upgrade" and not found["code"]:
                raise ValueError("No existing checkout. Choose install.")
            if found["code"] and found["code"]["sha"] != sha:
                if mode != "upgrade":
                    raise ValueError("Different revision installed. Choose upgrade.")
                if subprocess.run(["git", "-C", ROOT, "merge-base", "--is-ancestor", found["code"]["sha"], sha]).returncode:
                    raise ValueError("Remote HEAD is not a known ancestor. Obtain full history and review divergence; no force update.")
            settings(req, found)
            approved = conn.worker("plan", req)
            print(f"\nTarget: {approved['host']} / robot {rid} / {req['model']} / domain {req['domain']}"
                  f"\nRelease: {approved['old']} -> {sha}\nCheckout: {approved['dest']}"
                  f"\nStorage: {req['data']}  [mount: {approved['mount']}]"
                  f"\nEnvironment: {approved['environment']} {approved['settings']['LEROBOT_PY']} ({req['backend']}, clone={req['clone'] or 'none'})"
                  f"\nSite configuration: {'preserve' if approved['site_digest'] else 'create'}; "
                  f"camera={req['camera']}, SDK import check={approved['sdk']}."
                  "\nNo services, controllers or recordings will be started.", flush=True)
            if not confirm_target(approved, rid):
                return
            bundle = Path(tmp) / "release.bundle"
            checked(["git", "-C", ROOT, "bundle", "create", str(bundle), "HEAD"])
            if checked(["git", "bundle", "list-heads", str(bundle), "HEAD"], capture=True).split()[0] != sha:
                raise ValueError("Local HEAD changed during deployment; rerun and review.")
            req["approved"] = approved
            authorize_key(conn, req, approved)
            print("Transferring the committed bundle ...", flush=True)
            with bundle.open("rb") as stream:
                conn.worker("apply", req, stream=stream)
            print_login(conn)
            print('On the robot: cd "$HOME/CB_Autolife_Data_Collector"\nsource scripts/source_ros_env.sh\n'
                  'source "$HOME/.config/autolife_collector/site.env"\n'
                  'Next: follow the stationary acceptance test in docs/NEW_ROBOT_DEPLOYMENT_zh.md.')


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, EOFError, subprocess.SubprocessError) as exc:
        sys.exit(f"Deployment stopped: {exc}")
    except KeyboardInterrupt:
        sys.exit("Interrupted. Inspect the target before retrying; no automatic rollback of operator data or SSH keys.")
