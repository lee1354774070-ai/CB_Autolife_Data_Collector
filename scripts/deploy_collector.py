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
import secrets
import shlex
import shutil
import subprocess
import sys
import tempfile


ROOT = Path(__file__).resolve().parents[1]
WORKER = Path(__file__).with_name("_deploy_target.py")
STORAGE_POLICY = ROOT / "recording_paths.py"
ENV_STATE = WORKER.with_name("deploy_env_state.py")


def ask(label, default=None):
    while True:
        value = input(label + (f" [{default}]" if default not in (None, "") else "") + ": ").strip()
        if value or default is not None:
            return value or default
        print("需要填写此项。/ A value is required.")


def choice(label, choices, default=None):
    while True:
        value = ask(f"{label} ({'/'.join(choices)})", default).lower()
        if value in choices:
            return value
        print("请从列出的选项中选择 / Choose one of:", ", ".join(choices))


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
    raise ValueError("请填写 IP 或 DNS 名称，不是网址或命令 / Use an IP or DNS hostname, not a URL or command.")


def user_name(value):
    if value == "root" or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.-]*", value):
        raise ValueError("请使用非 root 的机器人帐号 / Use a non-root robot account.")
    return value


def number(value, low, high, name):
    if not re.fullmatch(r"[0-9]+", str(value)) or not low <= int(value) <= high:
        raise ValueError(f"{name}: 请输入范围内整数 / Expected an integer in [{low}, {high}].")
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
        print("核对管理员提供的主机指纹，匹配才输入 yes。密码由 SSH 在本终端询问（不回显）。\n"
              "Match the administrator's host fingerprint before typing yes. SSH prompts for the password here (not echoed).", flush=True)
        try:
            while True:
                result = subprocess.run(self.base() + ["-S", str(self.socket), "-o", "ControlMaster=yes", "-o", "ControlPersist=no",
                                        "-o", "StrictHostKeyChecking=ask", "-fNT", self.host])
                if not result.returncode:
                    break
                print("SSH 未连接，尚未部署。检查地址、网络和上面的 SSH 提示；主机密钥变化请先核实。\n"
                      "SSH did not connect; nothing deployed. Check the address, network and SSH message. Verify any changed host key.")
                if choice("本终端重试 / Retry SSH here?", ("retry", "quit"), "quit") == "quit":
                    raise ValueError("已取消连接 / Connection cancelled.")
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
                    print(f"暂存包清理未确认 / Bundle cleanup not confirmed: {exc}", file=sys.stderr)
        bootstrap = ("import sys, types\nfor name in ('recording_paths','deploy_env_state'):\n"
                     " m = sys.modules[name] = types.ModuleType(name)\n"
                     " exec(sys.argv.pop(1), m.__dict__)\nexec(sys.argv.pop(1))")
        program = shlex.join(["python3", "-I", "-B", "-c", bootstrap, STORAGE_POLICY.read_text(),
                              ENV_STATE.read_text(), WORKER.read_text(), phase, json.dumps(req)])
        interactive = phase == "apply"
        result = checked(self.session() + ["-tt" if interactive else "-T", self.host, program],
                         capture=phase not in ("enroll", "apply", "stage", "unstage"),
                         stdin=None if interactive else (stream or subprocess.DEVNULL))
        if result is not None:
            return json.loads(result)

    def session(self):
        # No implicit second transport or password prompt if the master dies.
        return self.base() + ["-S", str(self.socket), "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes", "-o", "ProxyCommand=false"]

    def shell(self):
        print("进入同一终端的机器人 Shell；输入 exit 返回电脑。/ Robot shell in this terminal; type exit to return.", flush=True)
        code = subprocess.run(self.session() + ["-tt", self.host]).returncode
        if code:
            print(f"交互 Shell 已退出 / Interactive shell exited ({code}); 已完成的部署不回滚 / prior deployment unchanged.")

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
            raise ValueError("独立公钥登录未验证到预期主机 / Independent public-key login did not verify the expected robot hostname.")
        return True


def public_key(path):
    pub = Path(str(path) + ".pub")
    if not path.exists():
        if path.is_symlink() or pub.exists() or pub.is_symlink():
            raise ValueError("密钥配对不完整，不覆盖现有文件 / Incomplete SSH keypair; refusing to overwrite an existing path.")
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        print("正在本电脑生成密钥。按提示设置本地密钥口令，不是机器人密码。/ Creating a workstation key; choose a local passphrase, not the robot password.", flush=True)
        checked(["ssh-keygen", "-t", "ed25519", "-f", str(path), "-C", "collector-workstation"])
        parts = pub.read_text().split()  # Generated together just now; don't prompt for the new passphrase again.
    else:
        # Existing .pub may be stale or missing. Derive the public half from the selected private key.
        parts = checked(["ssh-keygen", "-y", "-f", str(path)], capture=True).split()
    if len(parts) < 2:
        raise ValueError("无法从此私钥获得有效的 OpenSSH 公钥 / Could not derive an OpenSSH public key.")
    return " ".join(parts[:2])


def confirm_target(approved, rid):
    token = f"{approved['host']}/{rid}"
    if input(f"核实目标后输入 / Type {token} to confirm (回车取消 / Enter = cancel): ").strip() == token:
        return True
    print("已取消，未写密钥或更改版本、环境。/ Cancelled; no key enrolled or release/environment changed.")
    return False


def authorize_key(conn, req, approved):
    if not conn.key.is_file() or not conn.prove_key(approved["host"], optional=True):
        conn.worker("enroll", dict(req, approved=approved, pub=public_key(conn.key)))
        conn.prove_key(approved["host"])
    print("独立公钥登录验证通过 / Independent public-key SSH login verified.", flush=True)


def print_login(conn):
    print("下次登录 / Next login:", shlex.join(["ssh", "-F", "/dev/null", "-o", "IdentitiesOnly=yes",
          "-o", "StrictHostKeyChecking=yes", "-o", "PreferredAuthentications=publickey",
          "-p", conn.port, "-i", str(conn.key), "-l", conn.user, "--", conn.host]))


def snapshot(root):
    if Path(checked(["git", "-C", root, "rev-parse", "--show-toplevel"], capture=True)).resolve() != root:
        raise ValueError("请使用独立 Collector 仓库 / Run this tool from a standalone Collector Git checkout.")
    sha = checked(["git", "-C", root, "rev-parse", "--verify", "HEAD^{commit}"], capture=True)
    dirty = checked(["git", "--no-optional-locks", "-C", root, "status", "--porcelain"], capture=True)
    print(f"电脑源码 / Source: {root}\n已提交版本 / Committed HEAD: {sha}", flush=True)
    if dirty:
        print("以下本地改动不会上传 / Uncommitted paths excluded from the release:\n" + dirty, flush=True)
    return sha


def endpoint(value, user=None, port=None):
    """Allow ssh-style user@host:port in one answer, including bracketed IPv6."""
    login, sep, addr = value.rpartition("@")
    detected_port = None
    if addr.startswith("["):
        m = re.fullmatch(r"\[([^\]]+)\](?::([0-9]+))?", addr)
        if not m:
            raise ValueError("IPv6 格式 / IPv6 format: [address]:port")
        addr, detected_port = m.groups()
    elif addr.count(":") == 1:
        addr, detected_port = addr.split(":")
    if (user and sep and user != login) or (port and detected_port and port != detected_port):
        raise ValueError("帐号或端口重复且不一致 / Conflicting login or port.")
    return host_name(addr), user_name(user or (login if sep else "ubuntu")), number(port or detected_port or "22", 1, 65535, "SSH port")


def select_storage(conn, req, host, advanced):
    saved = host["site"].get("OUTPUT_BASE_DIR")
    local_path = str(Path(host["home"]) / "collector_data")
    try_home = not (advanced or req.get("mode") == "upgrade" or host.get("code"))
    if not saved and (req.get("mode") == "upgrade" or host.get("code")):
        print("旧安装没有已登记的数据目录，请选择原路径或明确输入 local。/ "
              "No data path recorded for this existing install. Select the original location or explicitly choose local.")
    disks = None
    while True:
        home_only = False
        listed_mount = None
        if saved:
            home_only = saved == local_path
            path, create = saved, home_only
            print("核验已有数据目录 / Checking configured data path:", path)
        elif try_home:
            path, create, home_only = local_path, True, True
            print("先检查本机数据目录，不需要 NAS / Checking local recording directory; no NAS required:", path)
        else:
            if disks is None:
                disks = conn.worker("disks", req)
            print("挂载可写不等于可用于采集；确认用途后再选择。原厂配置目录不可用。\n"
                  "Writable mounts are candidates, not approved data volumes. Choose only confirmed recording storage; factory configuration is excluded.")
            print("\n数据目录 / Storage: 输入编号、绝对路径、r 重扫、shell 在本终端处理挂载，或 local 使用本地盘；q 退出。"
                  "\nEnter a number, absolute path, r to rescan, shell for site maintenance here, or local for home storage; q to quit.")
            for i, d in enumerate(disks, 1):
                m = d["mount"]
                print(f"  {i}. {d['path']}  ({m['source']}, {m['fstype']}, {d['free_gib']} GiB 可用/free)")
            if not disks:
                print("未发现已挂载且可写的独立数据盘 / No separate writable data mount detected.")
            print(f"local = {host['home']}/collector_data；可能写满系统/用户盘 / can fill OS or home storage.")
            answer = ask("数据父目录 / Data parent")
            if answer == "q":
                raise ValueError("已取消 / Cancelled.")
            if answer in ("r", "shell"):
                if answer == "shell":
                    conn.shell()
                disks = conn.worker("disks", req)
                continue
            if answer == "local":
                path, home_only = local_path, True
            elif answer.isdecimal() and 1 <= int(answer) <= len(disks):
                selected = disks[int(answer) - 1]
                path, listed_mount = selected["path"], selected["mount"]
            elif answer.startswith("/"):
                path = answer
            else:
                print("无效选择 / Invalid selection.")
                continue
            create = listed_mount is None
        try_home = False
        result = conn.worker("storage", dict(req, path=path, base=host["base"], create=create, home_only=home_only))
        disk = result.get("disk")
        if not disk:
            print(result["error"])
        elif listed_mount is not None and listed_mount != disk["mount"]:
            print("刚选择的挂载已变，请重新核对。/ Selected mount changed; review the refreshed list.")
            disks = conn.worker("disks", req)
            continue
        elif disk["local"]:
            print(f"注意：{path} 位于系统盘/用户盘，并非独立数据盘，录制可能占满磁盘。"
                  f"\n{path} is on OS/home storage, not a separate data mount; recordings can exhaust it.")
            if not home_only and choice("确认使用本地盘 / Accept local storage?", ("local", "back"), "back") != "local":
                disk = None
        if disk:
            print("确认后新建 / Will create after approval:" if disk["create"] else "复用已有目录 / Reusing existing directory:", path)
            if "free_gib" in result:
                print(f"当前可用 / Currently available: {result['free_gib']} GiB")
            return dict(data=path, create_data=disk["create"], allow_local=disk["local"],
                        home_only=home_only, storage_expected=disk)
        if saved:
            action = choice("不替换现有配置；检查原挂载 / Keep saved path; inspect or retry its mount",
                            ("retry", "shell", "quit"), "quit")
            if action == "shell":
                conn.shell()
            if action == "quit":
                raise ValueError("已保留原站点和数据 / Existing site and data preserved.")


def settings(conn, req, host, advanced):
    saved, envs, probes, factory = host["site"], host["envs"], host["interpreters"], host["factory"]
    base = Path(host["base"])
    models = {"autolife_s1":"s2", "autolife_s2":"s2", "autolife_s3":"s3", "s2":"s2", "s3":"s3",
              "s2_v2_2":"s2", "s3_v3_1":"s3"}
    model_hint = models.get((factory.get("ROBOT_TYPE") or factory.get("DAGGER_ROBOT_PROFILE") or "").lower())
    model = models.get(saved.get("ROBOT_TYPE")) or model_hint
    domain = saved.get("ROS_DOMAIN_ID") or factory.get("ROS_DOMAIN_ID") or "0"
    if factory.get("ROBOT_ID") and factory["ROBOT_ID"] != req["robot_id"]:
        raise ValueError("原厂设置的编号与目标不符 / Factory robot ID disagrees with target.")
    if ((model_hint and saved.get("ROBOT_TYPE") and model_hint != model) or
        (saved.get("ROS_DOMAIN_ID") and factory.get("ROS_DOMAIN_ID") and domain != factory["ROS_DOMAIN_ID"])):
        raise ValueError("站点与原厂型号或 ROS 域冲突，未覆盖 / Site and factory model or ROS domain disagree; not overwriting.")
    if not model or advanced:
        model = choice("机器人型号（看机身标签，不按编号猜）/ Chassis model from label", ("s2","s3"), model)
    else:
        source = "site.env" if "ROBOT_TYPE" in saved else "原厂设置 / factory environment"
        print(f"机身型号 / Chassis model: {model} ({source})")
    src = "site.env" if "ROS_DOMAIN_ID" in saved else ("原厂设置 / factory environment" if "ROS_DOMAIN_ID" in factory else "默认 / default")
    print(f"ROS_DOMAIN_ID={domain} ({src})")
    if advanced or not re.fullmatch(r"[0-9]+", domain) or int(domain) > 232:
        while True:
            try:
                domain = number(ask("ROS 域 / ROS domain", domain), 0, 232, "ROS domain")
                break
            except ValueError as e:
                print(e)

    camera = saved.get("IMAGE_SOURCE") or "auto"
    if advanced:
        camera = choice("相机接口 / Camera transport", ("auto", "alshm", "shm", "ros"), camera)
    print(f"相机标记 / Camera markers: ALSHM={host['alshm']}, SHM={host['legacy']}; IMAGE_SOURCE={camera}")
    name = "lerobot" if req["mode"] == "upgrade" and "collector" not in envs and "lerobot" in envs else "collector"
    if saved.get("LEROBOT_PY"):
        name = Path(saved["LEROBOT_PY"]).parent.parent.name
        if Path(saved["LEROBOT_PY"]) != base/"envs"/name/"bin/python":
            raise ValueError("站点 Python 不在选定的 Conda 下 / Site interpreter is outside the selected Conda installation.")
    if advanced:
        name = ask("采集环境名 / Recorder environment name", name)
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name):
        raise ValueError("无效环境名 / Invalid environment name.")
    recovery_for = None
    if req["mode"] == "install" and not host.get("code") and not saved and name == "collector":
        suggested = host.get("install_target", name)
        if suggested != name:
            recovery_for = str(base / "envs" / name)
            print(f"保留旧的不完整环境 / Leaving incomplete {name} untouched; 使用 / using {suggested}.")
            name = suggested
    backend = choice("编解码后端 / Codec backend", ("auto","cpu","nvjpeg"), "auto") if advanced else "auto"
    usable = [p for p in probes if p["py312"]]
    def probe(path):
        return next((p for p in probes if p["path"] == path), None) or conn.worker("python", dict(req, path=path))
    preserve = host["site_digest"] is not None
    helper = saved.get("ROBOT_PY", "") if preserve else next((p["path"] for p in usable if p["helper"]), "")
    if helper:
        p = probe(helper)
        if preserve and not (p["py312"] and p["helper"]):
            raise ValueError("已有辅助 Python 不能导入 ROS/OpenCV；请核实站点环境。/ Saved helper failed the ROS/OpenCV import check.")
    if (not helper and not preserve) or advanced:
        while True:
            path = ask("辅助 Python，- 仅键盘直接相机 / Helper Python path, - for keyboard/direct cameras only", helper or "-")
            if path == "-":
                helper = ""
                break
            if path.startswith("/"):
                p = probe(path)
                if p["py312"] and p["helper"]:
                    helper = path
                    break
            print("未通过 ROS/OpenCV 导入检查 / ROS/OpenCV imports failed; enter another absolute interpreter path.")
    if not helper and (camera == "ros" or saved.get("START_HAND_PRODUCER") == "1"):
        raise ValueError("ROS 图像桥/手部生产器需要辅助 Python / ROS bridge or hand producer requires a helper interpreter.")
    sdk = next((p for p in usable if p["sdk"] and p["cloneable"]), None)
    expect_sdk = camera == "alshm" or camera == "auto" and (host["alshm"] or any(p["sdk"] for p in usable) and not host["legacy"])
    clone = ""
    if name not in envs and req["mode"] == "install":
        clone = str(Path(sdk["path"]).parents[1]) if expect_sdk and sdk else ""
        while advanced or expect_sdk and not clone:
            value = ask("克隆源（Conda 环境名或绝对前缀；- 全新；q 退出）/ Clone source (name/prefix, - fresh, q quit)", clone or "-")
            if value == "q":
                raise ValueError("已取消，未安装 / Cancelled; nothing installed.")
            if value == "-" and not expect_sdk:
                clone = ""
                break
            if value != "-" and (value.startswith("/") or re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", value)):
                prefix = Path(value) if value.startswith("/") else base/"envs"/value
                p = probe(str(prefix/"bin/python"))
                if p["py312"] and p["cloneable"] and (p["sdk"] or not expect_sdk):
                    clone = str(prefix)
                    break
            print("需要通过导入检查的 Python 3.12 原厂环境；ALSHM 需要相机 SDK。/ Supply a verified Python 3.12 prefix; ALSHM requires the camera SDK.")
    if name in envs and expect_sdk and not probe(str(base/"envs"/name/"bin/python"))["sdk"]:
        raise ValueError("现有采集环境缺少 ALSHM SDK；不会修改现有环境。/ Existing recorder environment lacks the ALSHM SDK; not modifying it.")
    req.update(model=model, domain=domain, camera=camera, env_name=name, backend=backend, helper=helper,
               clone=clone, expect_sdk=expect_sdk, recovery_for=recovery_for)
    req.update(select_storage(conn, req, host, advanced))


def arguments(argv=None):
    p = argparse.ArgumentParser(description="一个终端部署、升级或重连 / Install, upgrade or reconnect in one workstation terminal.",
                                epilog="密码只由原生 SSH 提示，不存储 / Only native SSH prompts for passwords; they are not stored.")
    p.add_argument("--mode", choices=("install", "upgrade", "connect"), help="新装、升级或仅连接；默认自动判断 / Install, upgrade or access only; default: detect")
    p.add_argument("--host", help="机器人地址 / Robot address: [user@]host[:port]")
    p.add_argument("--robot-id", help="可选编号，用于核实 / Optional explicit chassis ID to verify")
    p.add_argument("--user", help="SSH 帐号 / Login (ubuntu)")
    p.add_argument("--port", help="SSH 端口 / Port (22)")
    p.add_argument("--identity", type=Path, help="电脑私钥路径，不传出 / Local private key path; never transferred")
    p.add_argument("--conda", help="非标准 Conda 路径 / Nonstandard robot Conda executable")
    p.add_argument("--advanced", action="store_true", help="手动选择参数和数据盘 / Review and override settings before confirmation")
    p.add_argument("--shell", action="store_true", help="完成后在本终端进入机器人 / Open robot shell in the same terminal after verification")
    offline = p.add_mutually_exclusive_group()
    offline.add_argument("--dry-run", action="store_true", help="离线预览，不连接或写文件 / Offline preview; no SSH or writes")
    offline.add_argument("--prepare-key", action="store_true", help="仅在电脑准备公钥 / Prepare and display the public key offline")
    args = p.parse_args(argv)
    if args.prepare_key and any((args.mode, args.robot_id, args.host, args.user, args.port, args.conda, args.shell, args.advanced)):
        p.error("--prepare-key 只接受 / accepts only --identity")
    return args


def main(argv=None):
    args = arguments(argv)
    key = (args.identity or Path("~/.ssh/id_ed25519")).expanduser().absolute()
    if args.prepare_key:
        if not shutil.which("ssh-keygen") or (not key.is_file() and not sys.stdin.isatty()):
            raise ValueError("需要带 ssh-keygen 的交互终端 / Use an interactive terminal with ssh-keygen.")
        value = public_key(key)
        fingerprint = checked(["ssh-keygen", "-lf", "-"], capture=True, input=(value + "\n").encode())
        print(f"电脑公钥 / Workstation public key:\n{value}\n指纹 / Fingerprint: {fingerprint}\n私钥不离开电脑 / Private key stays here: {key}")
        return
    if args.dry_run:
        if args.host:
            print("目标 / Target:", endpoint(args.host, args.user, args.port))
        print("离线预览 / OFFLINE PLAN ONLY: SSH -> identity -> discover settings/storage -> confirm -> verify independent key login"
              " -> stage committed revision -> synthetic checks -> activate. connect = access only. No SSH or writes.")
        return
    if not sys.stdin.isatty():
        raise ValueError("请使用交互终端，不要通过管道传密码 / Use an interactive terminal; do not pipe passwords.")
    for tool in ("ssh", "ssh-keygen", "git"):
        if not shutil.which(tool):
            raise ValueError(f"请先在电脑安装 / Install on workstation: {tool}")
    while True:
        try:
            host, user, port = endpoint(args.host or ask("机器人地址 / Robot address ([user@]host[:port])"), args.user, args.port)
            break
        except ValueError as exc:
            if args.host:
                raise
            print(exc)
    rid = number(args.robot_id, 1, 999999999, "robot ID") if args.robot_id else None
    req = dict(user=user, robot_id=rid, conda=args.conda, mode=args.mode)
    print(f"目标 / Target: {user}@{host}:{port}   电脑密钥 / Workstation key: {key}", flush=True)
    with tempfile.TemporaryDirectory(prefix="cb-deploy-", dir="/tmp") as tmp:
        conn = Connection(host, user, port, key, Path(tmp)/"ssh")
        with conn.login():
            who = conn.worker("identity", req)
            if not req["mode"]:
                req["mode"] = (choice("已有部署；只连或升级 / Existing deployment: access only or upgrade?",
                                      ("connect", "upgrade"), "connect") if conn.worker("presence", req) else "install")
            rid = who["robot_id"]
            if not rid and req["mode"] != "connect":
                rid = conn.worker("id_hint", req)
            rid = number(rid or ask("机身编号 / Chassis ID"), 1, 999999999, "robot ID")
            req["robot_id"] = who["robot_id"] = rid
            print(f"已连接 / Connected: {who['user']}@{who['host']}  机身编号 / Robot ID: {rid}")
            if req["mode"] == "connect":
                print("仅验证 SSH；不检查或更改采集、环境和数据 / SSH access only; Collector, environment and data are not inspected or changed.")
                if not confirm_target(who, rid):
                    return
                authorize_key(conn, req, who)
                print("连接验证通过 / SSH VERIFIED:", who["host"])
            else:
                sha = req["sha"] = snapshot(ROOT)
                while True:
                    found = conn.worker("inspect", req)
                    if not found.get("needs_conda"):
                        break
                    value = ask("未找到 Conda：填写可执行文件绝对路径，shell 同终端检查，q 退出 / Conda path, shell to inspect here, or q", "q")
                    if value == "q":
                        raise ValueError("需要原厂 Conda 环境 / Vendor Conda installation required.")
                    if value.startswith("/"):
                        req["conda"] = value
                    elif value == "shell":
                        conn.shell()
                        req["conda"] = None
                old = found["code"]
                if req["mode"] == "upgrade" and not old:
                    raise ValueError("未安装，请用 install / No existing checkout; select install.")
                if old and old["sha"] != sha:
                    if req["mode"] != "upgrade" or subprocess.run(["git", "-C", ROOT, "merge-base", "--is-ancestor", old["sha"], sha]).returncode:
                        raise ValueError("只允许干净的快进升级，不覆盖历史 / Only clean fast-forward upgrades; inspect divergence or select upgrade.")
                advanced = args.advanced
                while True:
                    settings(conn, req, found, advanced)
                    approved = conn.worker("plan", req)
                    m = approved["storage"]["mount"]
                    print(f"\n部署预览 / Plan: {req['mode']}  {who['host']}/{rid}  {req['model']}  ROS_DOMAIN_ID={req['domain']}"
                          f"\n版本 / Release: {old['sha'] if old else '(new)'} -> {sha}\n代码 / Checkout: {approved['dest']}"
                          f"\n数据 / Data: {req['data']} ({m['target']} | {m['source']} | {m['fstype']}); 新建目录 / create={req['create_data']}"
                          f"\n采集环境 / Environment: {approved['environment']} {approved['settings']['LEROBOT_PY']}  backend={req['backend']}"
                          f"\n克隆源 / Clone: {req['clone'] or '-'}   辅助 Python / Helper: {req['helper'] or '-'}"
                          f"\n相机 / Camera: {req['camera']}; SDK 检查 / SDK check={approved['sdk']}"
                          "\n不启动服务、遥操或录制 / No services, controllers or recordings will be started.", flush=True)
                    answer = input(f"核实目标：输入 / Type {who['host']}/{rid} to confirm, edit to revise, Enter to cancel: ").strip()
                    if answer == "edit":
                        advanced = True
                        continue
                    if answer != f"{who['host']}/{rid}":
                        print("已取消，未部署 / Cancelled; nothing deployed.")
                        return
                    break
                bundle = Path(tmp)/"release.bundle"
                checked(["git", "-C", ROOT, "bundle", "create", str(bundle), "HEAD"])
                if checked(["git", "bundle", "list-heads", str(bundle), "HEAD"], capture=True).split()[0] != sha:
                    raise ValueError("本地 HEAD 已变，请重新确认 / Local revision changed; review a new plan.")
                authorize_key(conn, req, approved)
                print("传输已提交版本并检查环境 / Transferring committed release and checking environment ...", flush=True)
                with bundle.open("rb") as stream:
                    conn.worker("apply", dict(req, approved=approved), stream=stream)
            print_login(conn)
            if args.shell:
                conn.shell()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, EOFError, subprocess.SubprocessError) as exc:
        sys.exit(f"部署停止 / Deployment stopped: {exc}")
    except KeyboardInterrupt:
        sys.exit("已中断；重试前检查状态，不自动撤销密钥或数据。/ Interrupted; inspect before retrying. No automatic rollback of keys or data.")
