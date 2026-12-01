"""Robot-side stages of the workstation deployment wizard. No ROS nodes or motion."""
from __future__ import annotations

import base64
import contextlib
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import pwd
import re
import shlex
import shutil
import socket
import stat
import subprocess
import sys
import tempfile

from recording_paths import guard_recording_paths, mounts
if __package__:
    from .deploy_env_state import PROTECTED, can_resume, install_target, receipt
else:
    from deploy_env_state import PROTECTED, can_resume, install_target, receipt


REPO = "CB_Autolife_Data_Collector"
ORIGIN = "https://github.com/lee1354774070-ai/CB_Autolife_Data_Collector.git"
ROS = Path("/opt/ros/jazzy/setup.bash")
ALSHM = Path("/dev/shm/alshm_camera_rgbd_head_rgbd")
LEGACY = Path("/dev/shm/camera_metadata_struct_rgbd_head_color")
PROC = Path("/proc")
SETTINGS = Path(".config/autolife_collector/site.env")
FIELDS = {"ROBOT_ID", "ROBOT_TYPE", "ROS_DOMAIN_ID", "OUTPUT_BASE_DIR", "LEROBOT_PY",
          "ROBOT_PY", "START_HAND_PRODUCER", "IMAGE_SOURCE"}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def output(*cmd):
    return subprocess.check_output(cmd, text=True).strip()


def git(repo, *args, capture=True):
    cmd = ["git", "-c", "core.hooksPath=/dev/null", "-c", "merge.autoStash=false", "-C", repo, *args]
    return output(*cmd) if capture else subprocess.run(cmd, check=True)


def idle(data=None):
    # Also find an orphaned save worker: a closed operator terminal is not proof of idleness.
    names = {b"record_lerobot_official.py", b"start_lerobot_official_collect.sh",
             b"vr_collector_control.py", b"background_saves.py"}
    dagger = (b"dagger/run.py", b"dagger/supervisor.py", b"dagger/runtime.py", b"dagger/stack.launch.py")
    dagger_suffixes = tuple(b"/" + d for d in dagger)
    for entry in PROC.glob("[0-9]*/cmdline"):
        try:
            args = entry.read_bytes().split(b"\0")[:10]
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if any(b"\n" not in arg and (arg.rsplit(b"/", 1)[-1] in names or
               arg in dagger or arg.endswith(dagger_suffixes)) for arg in args):
            raise ValueError(f"正在采集或运行 DAgger，不会停止进程 / Collection or DAgger is active (PID {entry.parent.name}); nothing will be stopped.")
    if data:
        for name in (".official_session.lock", ".dataset.collector.lock"):
            for lock in data.glob("*/" + name):
                try:
                    with lock.open("rb") as handle:
                        fcntl.flock(handle, fcntl.LOCK_SH | fcntl.LOCK_NB)
                except FileNotFoundError:
                    continue
                except BlockingIOError:
                    raise ValueError(f"采集锁被占用 / Collection lock is busy: {lock}") from None


def checkout(path):
    if not os.path.lexists(path):
        return None
    require(not path.is_symlink() and (path / ".git").is_dir() and not (path / ".git").is_symlink(),
            f"目标不是独立 Git 仓库 / Not a standalone robot checkout: {path}")
    require(Path(git(path, "rev-parse", "--show-toplevel")).resolve() == path.resolve(), "Git 根目录错误 / Wrong Git root.")
    require(not git(path, "status", "--porcelain", "--untracked-files=all"), "机器人仓库有未提交内容，请保留并核查 / Robot checkout is dirty; preserve and review local work.")
    for marker in ("MERGE_HEAD", "CHERRY_PICK_HEAD", "REVERT_HEAD", "rebase-apply", "rebase-merge", "BISECT_START", "sequencer", "index.lock"):
        require(not (path / ".git" / marker).exists(), f"Git 操作尚未完成 / Unfinished Git operation: {marker}")
    branch = git(path, "branch", "--show-current")
    require(branch in ("", "main"), f"只允许更新 main 或已锁定提交 / Refusing to update branch {branch!r}; only main or a pinned detached HEAD.")
    return {"sha": git(path, "rev-parse", "HEAD"), "branch": branch}


def site(path):
    """Never execute an operator-supplied shell file or return unrelated credentials."""
    if not os.path.lexists(path):
        return {}, None
    require(path.is_file() and not path.is_symlink(), "不支持此站点配置或符号链接 / Unsupported site.env file or symlink.")
    raw = path.read_bytes()
    found = {}
    for line in raw.decode().splitlines():
        words = shlex.split(line, comments=True)
        if words[:1] == ["export"]:
            words = words[1:]
        if not words:
            continue
        require(len(words) == 1 and re.fullmatch(r"[A-Za-z_]\w*=.*", words[0]),
                "站点配置只能包含静态赋值和注释 / site.env must contain plain assignments/comments; review complex shell configuration manually.")
        key, value = words[0].split("=", 1)
        if key in FIELDS:
            require(key not in found and not any(c in value for c in '$`\r\n;'),
                    f"站点存在重复或动态赋值，不覆盖 / Duplicate or dynamic {key} in site.env; not overwriting it.")
            found[key] = value
    return found, hashlib.sha256(raw).hexdigest()


def absolute(value):
    require(isinstance(value, str) and Path(value).is_absolute() and
            not any(ord(c) < 32 or c in '$`;' for c in value), "请输入机器人上的绝对路径，不含变量 / Expected a literal absolute path on the robot.")
    return Path(value)


def identity(req):
    """Access-only verification also works during a recording, on old installations, or without Conda."""
    name = socket.gethostname()
    account = pwd.getpwuid(os.getuid()).pw_name
    require(account == req["user"] and os.getuid() != 0, "SSH 帐号不符或为 root / SSH account mismatch or root login; use a normal robot account.")
    requested = req.get("robot_id")
    require(not requested or re.fullmatch(r"[1-9][0-9]{0,8}", requested), "无效机身编号 / Invalid robot number.")
    suffix = re.search(r"-(\d+)$", name.split(".")[0])
    require(not requested or not suffix or suffix[1] == requested,
            f"主机编号不匹配 / Hostname {name} disagrees with robot {requested}.")
    return dict(host=name, user=account, home=str(Path.home()), robot_id=requested or (suffix[1] if suffix else None))


def inspect_host(req):
    who = identity(req)
    home = Path(who["home"])
    require(platform.system() == "Linux" and platform.machine() in ("x86_64", "AMD64") and ROS.is_file(),
            "需要原厂 x86-64 Linux 和 ROS 2 Jazzy / Requires a vendor-provisioned Linux x86_64 robot with ROS 2 Jazzy.")
    idle()
    for parent in ((home / SETTINGS).parent.parent, (home / SETTINGS).parent):
        require(not parent.is_symlink(), f"不经过符号链接部署 / Refusing to provision through a symlink: {parent}")
    settings, digest = site(home / SETTINGS)
    require(settings.get("ROBOT_ID", req["robot_id"]) == req["robot_id"], "站点配置属于另一台机器人 / Existing site.env belongs to a different robot.")
    candidates = [absolute(req["conda"])] if req.get("conda") else [
        shutil.which("conda"), *(home / d / "bin/conda" for d in ("miniconda3", "anaconda3", "miniforge3", "mambaforge")),
        Path("/opt/conda/bin/conda"), Path("/opt/miniconda3/bin/conda")]
    conda = next((Path(x) for x in candidates if x and Path(x).is_file() and os.access(x, os.X_OK)), None)
    require(conda, "未找到 Conda / Conda not found.")
    try:
        base = absolute(subprocess.check_output([conda, "info", "--base"], text=True, timeout=15).strip())
        require(base.is_dir(), "Conda base missing")
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        raise ValueError("无法读取有效的 Conda 安装 / Conda not found.") from exc
    return dict(**who, code=checkout(home / REPO), site=settings,
                site_digest=digest, base=str(base), conda=str(conda), alshm=ALSHM.exists(), legacy=LEGACY.exists(),
                envs=sorted(p.parent.parent.name for p in (base / "envs").glob("*/bin/python") if p.is_file()))


def factory_settings():
    """Use only the known arm service's own process; never send its environment or credentials to the workstation."""
    keys = {"ROS_DOMAIN_ID", "ROBOT_TYPE", "ROBOT_ID", "DAGGER_ROBOT_PROFILE"}
    values = {k: os.environ[k] for k in keys if k in os.environ}
    try:
        pid = subprocess.check_output(["systemctl", "--user", "show", "arm-control-service.service",
                                       "--property=MainPID", "--value"], stderr=subprocess.DEVNULL, timeout=3, text=True).strip()
        if pid.isdecimal() and int(pid) > 1:
            for item in (PROC / pid / "environ").read_bytes().split(b"\0"):
                k, _, v = item.partition(b"=")
                if k.decode("ascii", "ignore") in keys:
                    values[k.decode("ascii")] = v.decode("ascii")
    except (OSError, UnicodeError, subprocess.SubprocessError):
        pass
    return values


def probe_python(path):
    """Bounded imports only: no ROS node, camera handles, device discovery, or package install."""
    path = absolute(path)
    result = dict(path=str(path), py312=False, helper=False, sdk=False,
                  cloneable=(path.parent.parent / "conda-meta/history").is_file())
    if not (path.is_file() and os.access(path, os.X_OK)):
        return result
    code = """import json, sys
def has(source):
    try: exec(source, {}); return True
    except Exception: return False
print(json.dumps(dict(py312=sys.version_info[:2]==(3,12),
    helper=has('import cv2, rclpy; from std_msgs.msg import String; from sensor_msgs.msg import Image'),
    sdk=has('from autolife_robot_sdk.shm.catalog import open_camera_channel, robot_camera_channels'))))
"""
    try:
        r = subprocess.run(["bash", "-ec", 'source "$1" >/dev/null; export LD_LIBRARY_PATH="$2/lib:${LD_LIBRARY_PATH:-}"; exec "$3" -B -s -c "$4"',
                            "collector-imports", str(ROS), str(path.parent.parent), str(path), code],
                           stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                           cwd="/", text=True, timeout=8, check=True)
        flags = json.loads(r.stdout.strip().splitlines()[-1])
        result.update({k:flags[k] is True for k in ("py312", "helper", "sdk")})
    except (ValueError, KeyError, IndexError, OSError, subprocess.SubprocessError):
        pass
    return result


def storage(value, home, *, allow_create=False, home_only=False, table=None):
    """Inspect the containing mount without creating a directory or confusing a mount name with a mount."""
    data = absolute(value)
    guard_recording_paths(data, table=mounts() if table is None else table)
    require(data == data.resolve(), "请使用无符号链接和 .. 的实际路径 / Use the canonical path without symlinks or '..'.")
    require(not data.is_relative_to(home / REPO), "数据不能放在代码目录 / Do not put collection data inside the checkout.")
    require(data not in (home, Path("/")) and not any(p.startswith(".") for p in data.parts)
            and (data.is_relative_to(home) or not any(data.is_relative_to(Path(p)) for p in
                 ("/dev", "/proc", "/sys", "/etc", "/run", "/usr", "/boot", "/tmp", "/var"))),
            "请选择专用数据目录 / Choose a dedicated persistent data directory.")
    create = not data.exists()
    require(not create or allow_create, "目录不存在 / Data parent must already exist.")
    anchor = data
    while not anchor.exists():
        anchor = anchor.parent
    require(anchor.is_dir() and os.access(anchor, os.W_OK | os.X_OK),
            "父目录不存在或不可写 / Directory must already exist and be writable (no sudo).")
    disk = mounts(anchor)[0]
    require(disk["fstype"] not in ("tmpfs","ramfs","squashfs","autofs","proc","sysfs","devtmpfs")
            and not os.statvfs(anchor).f_flag & os.ST_RDONLY, "临时或只读文件系统 / Temporary or read-only filesystem.")
    home_mount = mounts(home)[0]
    local = disk["maj:min"] in {mounts("/")[0]["maj:min"], home_mount["maj:min"]}
    if home_only:
        require(data == home / "collector_data" and disk == home_mount and
                disk["fstype"] in {"ext2", "ext3", "ext4", "xfs", "btrfs", "f2fs", "zfs", "bcachefs"},
                "默认目录不在可核实的本地主目录分区，请明确选择本地存储 / "
                "Default path is not on a verified local home filesystem; explicitly choose recording storage.")
    mount_name = any(re.fullmatch(r"nas(?:[0-9_-].*)?", part.lower()) for part in data.parts)
    require(not (local and (mount_name or data.is_relative_to(Path("/mnt")) or data.is_relative_to(Path("/media")))),
            "疑似数据盘未挂载，不在系统盘使用此路径 / Possible missing mount; refusing to use this path on the system disk.")
    return dict(path=str(data), mount=disk, local=local, create=create, anchor=str(anchor))


def disk_choices(home):
    choices = []
    table = mounts()
    for mount in table:
        anchor = Path(mount["target"])
        traditional = any(anchor.is_relative_to(Path(p)) for p in ("/mnt", "/media", "/srv", "/data")) or anchor.is_relative_to(home)
        network = mount["fstype"] in {"nfs", "nfs4", "cifs", "smb3", "ceph", "fuse.sshfs"}
        if not traditional and not (network or re.fullmatch(r"/(?:nas|data|disk)[0-9_-]*", str(anchor))):
            continue
        if anchor.is_relative_to(Path("/home")) and not anchor.is_relative_to(home):
            continue
        try:
            choice = storage(str(anchor), home, table=table)
            if not choice["local"] and choice["mount"]["id"] == mount["id"]:
                choices.append(dict(choice, free_gib=shutil.disk_usage(anchor).free // 1024**3))
        except (OSError, ValueError, subprocess.SubprocessError):
            continue
    return sorted(choices, key=lambda candidate: candidate["path"])


def discover(req):
    host = inspect_host(req)
    base, saved = Path(host["base"]), host["site"]
    names = ["robot_env_v3", "robot_env", req.get("env_name") or "collector", "lerobot"]
    if req["mode"] == "install" and not host["code"] and host["site_digest"] is None:
        dest = base / "envs" / "collector"
        host["install_target"] = install_target(dest)
        names.append(host["install_target"])
        # Never probe a partial interpreter as if it were a factory SDK or helper.
        host["envs"] = [n for n in host["envs"] if n not in names or
                        (receipt(dest.with_name(n)) or {}).get("status", "ready") == "ready"]
    paths = [saved.get("ROBOT_PY"), saved.get("LEROBOT_PY"),
             *(str(base/"envs"/n/"bin/python") for n in names if n in host["envs"]), "/usr/bin/python3"]
    return dict(host, factory=factory_settings(),
                interpreters=[probe_python(x) for x in dict.fromkeys(paths) if x])


def plan(req):
    host = inspect_host(req)
    require(req["mode"] in ("install", "upgrade") and re.fullmatch(r"[0-9a-f]{40}", req["sha"]), "部署方式或提交无效 / Invalid deployment mode/revision.")
    old = host["code"]
    if req["mode"] == "install":
        require(not old or old["sha"] == req["sha"], "已安装不同版本，请选 upgrade / Different version already installed. Select upgrade.")
    else:
        require(old, "标准目录下没有安装，请选 install / Nothing installed at the standard path. Select install.")
    require(req["model"] in ("s2", "s3") and re.fullmatch(r"0|[1-9][0-9]*", req["domain"]) and
            int(req["domain"]) <= 232, "型号或 ROS 域无效 / Invalid model or ROS domain.")
    name = req["env_name"]
    require(re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name), "无效的 Conda 环境名 / Invalid Conda environment name.")
    require(req["backend"] in ("auto", "nvjpeg", "cpu") and req["camera"] in ("auto", "shm", "alshm", "ros"), "未知后端或图像源 / Unknown backend/source.")
    home, data = Path(host["home"]), absolute(req["data"])
    dest = home / REPO
    saved_data = host["site"].get("OUTPUT_BASE_DIR")
    home_only = req.get("home_only") is True
    can_create = not saved_data or (home_only and saved_data == str(home / "collector_data"))
    disk = storage(str(data), home, allow_create=req.get("create_data") is True and can_create, home_only=home_only)
    require(not data.is_relative_to(Path(host["base"])), "请勿保存到 Conda 安装目录 / Do not store data inside Conda.")
    require(not disk["local"] or req.get("allow_local") is True, "系统盘须明确同意 / System disk requires explicit consent.")
    require(not req.get("storage_expected") or req["storage_expected"] == disk, "数据盘有变 / Data mount changed since selection.")
    idle(data)
    prefix = Path(host["base"]) / "envs" / name
    py = prefix / "bin/python"
    require(not prefix.is_symlink(), "不接受符号链接环境前缀 / Symlink environment prefix not supported.")
    record = receipt(prefix)
    if req.get("recovery_for"):
        original = prefix.parent / "collector"
        require(req["mode"] == "install" and not old and host["site_digest"] is None and
                str(original) == req["recovery_for"] and name != original.name and install_target(original) == name,
                "恢复目标已变 / Recovery target changed; review a new plan.")
    resume = bool(record and record["status"] != "ready")
    if resume:
        require(req["mode"] == "install" and not old and host["site_digest"] is None and name not in PROTECTED and
                can_resume(prefix, record) and record["spec"].get("clone") == (req.get("clone") or None) and
                record.get("recovery_for") == req.get("recovery_for"),
                "上次安装的归属或选项不符，保留原样 / Incomplete install or changed options; preserving the environment.")
    existing = py.is_file() and os.access(py, os.X_OK)
    require(not record or resume or existing, "已就绪的解释器缺失 / Environment marked ready but its interpreter is missing.")
    require(resume or existing or (not os.path.lexists(prefix) and req["mode"] == "install" and name not in PROTECTED),
            "升级需要有效环境，新装须使用未保护的名称 / Need a valid existing environment for upgrade, or a new unprotected name for install.")
    helper = req["helper"]
    if helper:
        require(absolute(helper).is_file() and os.access(helper, os.X_OK), "原厂辅助 Python 不存在或不可执行 / Factory helper Python is missing/not executable.")
    values = dict(ROBOT_ID=req["robot_id"], ROS_DOMAIN_ID=req["domain"], ROBOT_TYPE={"s2":"autolife_s1","s3":"autolife_s3"}[req["model"]],
                  OUTPUT_BASE_DIR=str(data), LEROBOT_PY=str(py))
    if host["site_digest"] is None:
        values["START_HAND_PRODUCER"] = "0"
    elif host["site"].get("START_HAND_PRODUCER"):
        # Never change whether a legacy site starts its own hand-camera producer.
        producer = host["site"]["START_HAND_PRODUCER"]
        require(producer in ("0", "1"), "站点的手部生产器参数无效 / Invalid START_HAND_PRODUCER in site.env; review it manually.")
        values["START_HAND_PRODUCER"] = producer
    if helper:
        values["ROBOT_PY"] = helper
    if req["camera"] != "auto":
        values["IMAGE_SOURCE"] = req["camera"]
    if host["site_digest"] is not None:
        differing = sorted(k for k in FIELDS if (host["site"].get(k) or None) != values.get(k))
        require(not differing, "现有站点配置不同，不覆盖 / site.env differs (" + ", ".join(differing) + "); not overwriting operator configuration.")
    use_sdk = req["camera"] == "alshm" or (req["camera"] == "auto" and (host["alshm"] or req.get("expect_sdk") is True))
    return dict(host=host["host"], user=host["user"], home=host["home"], dest=str(dest), old=old,
                site_digest=host["site_digest"], conda=host["conda"], settings=values, sdk=use_sdk,
                storage=disk, resume_digest=hashlib.sha256(json.dumps(record, sort_keys=True).encode()).hexdigest() if resume else None,
                environment="resume" if resume else ("check" if existing else "create"))


def enroll(home, pub):
    parts = pub.split()
    require(len(parts) == 2 and re.fullmatch(r"(ssh-|ecdsa-|sk-)[A-Za-z0-9@._+-]+", parts[0]) and
            16 < len(base64.b64decode(parts[1], validate=True)) < 16384, "无效公钥 / Invalid public key.")
    dot = home / ".ssh"
    require(not dot.is_symlink(), "拒绝符号链接 .ssh / Refusing symlink .ssh")
    dot.mkdir(mode=0o700, exist_ok=True)
    require(dot.stat().st_uid == os.getuid() and not dot.stat().st_mode & 0o022, "检查 .ssh 属主与权限 / Check ownership/permissions of ~/.ssh.")
    path = dot / "authorized_keys"
    fd = os.open(path, os.O_RDWR | os.O_APPEND | os.O_CREAT | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
    with os.fdopen(fd, "a+b") as keys:
        st = os.fstat(fd)
        require(stat.S_ISREG(st.st_mode) and st.st_nlink == 1 and st.st_uid == os.getuid() and not st.st_mode & 0o022,
                "authorized_keys 类型或权限不安全 / Unsafe authorized_keys file; check type, ownership, hard links and write permissions.")
        fcntl.flock(keys, fcntl.LOCK_EX)
        keys.seek(0)
        old = keys.read()
        # Even an entry with restrictions must not gain an unrestricted duplicate.
        if any(parts[1].encode() in line.split() for line in old.splitlines() if not line.lstrip().startswith(b"#")):
            return
        keys.write((b"\n" if old and not old.endswith(b"\n") else b"") + pub.encode() + b" collector-workstation\n")
        keys.flush()
        os.fsync(fd)


def check_candidate(repo, bundle, sha, old):
    repo.mkdir()
    git(repo, "init", "-q", "-b", "main", "--template=")
    git(repo, "fetch", "-q", "--no-tags", str(bundle), "HEAD")
    require(git(repo, "rev-parse", "FETCH_HEAD") == sha, "传输包提交与已批准版本不符 / Bundle HEAD does not match the confirmed revision.")
    if old:
        git(repo, "merge-base", "--is-ancestor", old["sha"], sha)
    git(repo, "checkout", "-q", "-B", "main", sha)
    git(repo, "remote", "add", "origin", ORIGIN)
    require((repo / "scripts/setup_collector_env.py").is_file() and
            (repo / "start_lerobot_official_collect.sh").is_file(), "不是支持的 Collector 版本 / Not a supported Collector revision.")


def qualify(candidate, req, state):
    cmd = [sys.executable, "-B", str(candidate / "scripts/setup_collector_env.py"), "--conda", state["conda"],
           "--name", req["env_name"], "--backend", req["backend"]]
    if state["environment"] == "check":
        cmd.append("--check")
    else:
        if req.get("clone"):
            cmd += ["--clone", req["clone"]]
        if req.get("recovery_for"):
            cmd += ["--recovery-for", req["recovery_for"]]
        if state["environment"] == "resume":
            cmd.append("--resume")
    subprocess.run(cmd, check=True, cwd=candidate)
    subprocess.run(["bash", candidate / "start_lerobot_official_collect.sh", "--help"], cwd=candidate,
                   stdout=subprocess.DEVNULL, check=True)
    if state["sdk"]:
        py = state["settings"]["LEROBOT_PY"]
        subprocess.run(["bash", "-ec", 'source "$1"; export LD_LIBRARY_PATH="$2/lib:${LD_LIBRARY_PATH:-}"; exec "$3" -B -c "$4"',
                        "collector-sdk-check", str(ROS), str(Path(py).parents[1]), py,
                        "from autolife_robot_sdk.shm.catalog import open_camera_channel, robot_camera_channels"],
                       check=True)


@contextlib.contextmanager
def site_guard(path, values, digest):
    """Publish only a new site file; never rewrite or roll back an operator-owned file."""
    require(site(path)[1] == digest, "部署期间站点配置发生变化 / site.env changed during deployment.")
    if digest is not None:
        yield
        return
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".site-", mode="wb") as tmp:
        raw = "".join(f"export {k}={shlex.quote(v)}\n" for k, v in values.items()).encode()
        tmp.write(raw)
        tmp.flush()
        os.fsync(tmp.fileno())
        os.link(tmp.name, path)  # Fails instead of overwriting a concurrently created config.
        try:
            yield
        except BaseException:
            if path.is_file() and not path.is_symlink() and path.samefile(tmp.name) and path.read_bytes() == raw:
                path.unlink()
            raise


def apply_release(req, approved, stream):
    state = plan(req)
    require(state == approved, "确认后目标发生变化，请重新预览 / Target changed since confirmation. Review a new plan.")
    home = Path(state["home"])
    settings = home / SETTINGS
    settings.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
    lock = os.open(settings.parent / ".deploy.lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    with os.fdopen(lock, "r+") as handle, tempfile.TemporaryDirectory(dir=home, prefix=".collector-deploy-") as tmp:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        bundle, candidate, dest = Path(tmp) / "release.bundle", Path(tmp) / "candidate", Path(state["dest"])
        with bundle.open("xb") as out:
            shutil.copyfileobj(stream, out, length=1024*1024)
        old, sha = state["old"], req["sha"]
        check_candidate(candidate, bundle, sha, old)
        disk = state["storage"]
        path = Path(disk["path"])
        idle(path)
        require(storage(str(path), home, allow_create=disk["create"], home_only=req.get("home_only", False)) == disk,
                "数据盘发生变化，未创建目录 / Data mount changed before directory setup.")
        ready = dict(disk, create=False, anchor=str(path))
        if disk["create"]:
            # Create only the approved missing suffix, anchored to a verified open
            # directory. Never follow a new symlink or remove pre-existing data.
            anchor = Path(disk["anchor"])
            flags = os.O_DIRECTORY | os.O_NOFOLLOW | os.O_RDONLY
            parent = os.open(anchor, flags)
            try:
                for leaf in path.relative_to(anchor).parts:
                    dev = os.fstat(parent).st_dev
                    require(f"{os.major(dev)}:{os.minor(dev)}" == disk["mount"]["maj:min"]
                            and os.path.samestat(os.fstat(parent), anchor.stat()) and mounts(anchor)[0] == disk["mount"],
                            "数据盘已改变 / Data parent changed.")
                    os.mkdir(leaf, mode=0o700, dir_fd=parent)
                    child = os.open(leaf, flags, dir_fd=parent)
                    os.close(parent)
                    parent = child
                    anchor = anchor / leaf
            finally:
                os.close(parent)
            require(storage(str(path), home) == ready, "新建目录的挂载发生变化 / New directory mount changed.")
        print("数据目录就绪 / Data directory ready:", path, flush=True)
        qualify(candidate, req, state)
        idle(path)
        require(checkout(dest) == old, "校验过程中代码发生变化，未启用 / Checkout changed during validation; not activating.")
        require(path.is_dir() and storage(str(path), home, home_only=req.get("home_only", False)) == ready,
                "数据盘发生变化，未启用新版本 / Data mount changed during validation.")
        with site_guard(settings, state["settings"], state["site_digest"]):
            if old is None:
                subprocess.run(["mv", "-nT", "--", candidate, dest], check=True)
                require(not candidate.exists(), "部署期间出现另一个仓库，不覆盖 / A checkout appeared during deployment; not replacing it.")
            elif old["sha"] != sha:
                git(dest, "fetch", "-q", "--no-tags", str(bundle), "HEAD")
                ref = "refs/collector/rollback/" + old["sha"]
                if not git(dest, "for-each-ref", "--format=%(objectname)", ref):
                    git(dest, "update-ref", ref, old["sha"], "0"*40)
                require(git(dest, "rev-parse", ref) == old["sha"], "回退引用有冲突 / Rollback reference conflict.")
                idle(Path(req["data"]))
                require(checkout(dest) == old, "获取期间仓库发生变化，不更新 HEAD / Checkout changed during the fetch; not advancing HEAD.")
                git(dest, "merge", "--ff-only", "--no-overwrite-ignore", "--no-autostash", sha, capture=False)
                print("已保留旧版本 / Previous commit retained at", ref, flush=True)
        require(git(dest, "rev-parse", "HEAD") == sha, "最终提交校验失败 / Final commit verification failed; inspect the checkout.")
        print(f"部署验证通过 / VERIFIED {state['host']}  {dest}  {sha}\n站点配置 / Site: {settings}\nPython: {state['settings']['LEROBOT_PY']}\n"
              "合成数据读写通过，未验真实传感器、VR 或运动 / Synthetic LeRobot round trip passed; live streams, VR and motion NOT tested.", flush=True)


def main():
    phase, req = sys.argv[1], json.loads(sys.argv[2])
    os.environ.update(GIT_OPTIONAL_LOCKS="0", GIT_TERMINAL_PROMPT="0", PYTHONDONTWRITEBYTECODE="1")
    os.umask(0o077)
    if phase == "identity":
        print(json.dumps(identity(req)))
    elif phase == "id_hint":
        declared = {v for v in (site(Path.home() / SETTINGS)[0].get("ROBOT_ID"), factory_settings().get("ROBOT_ID")) if v}
        require(len(declared) <= 1, "机身编号配置冲突 / Site and factory robot IDs disagree.")
        print(json.dumps(next(iter(declared), None)))
    elif phase == "presence":
        print(json.dumps(os.path.lexists(Path.home() / REPO)))
    elif phase == "inspect":
        try:
            found = discover(req)
        except ValueError as exc:
            if "Conda not found" not in str(exc):
                raise
            found = {"needs_conda": True}
        print(json.dumps(found))
    elif phase == "disks":
        print(json.dumps(disk_choices(Path.home())))
    elif phase == "storage":
        try:
            disk = storage(req["path"], Path.home(), allow_create=req.get("create", False), home_only=req.get("home_only", False))
            require(not Path(disk["path"]).is_relative_to(absolute(req["base"])), "不能写入 Conda / Do not store data inside Conda.")
            print(json.dumps({"disk": disk, "free_gib": shutil.disk_usage(disk["anchor"]).free // 1024**3}))
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            print(json.dumps({"error": str(exc)}))
    elif phase == "python":
        print(json.dumps(probe_python(req["path"])))
    elif phase == "plan":
        print(json.dumps(plan(req)))
    elif phase == "enroll":
        current = identity(req) if req["mode"] == "connect" else plan(req)
        require(current == req["approved"], "登记密钥前目标发生变化 / Target changed before key enrollment.")
        enroll(Path.home(), req["pub"])
    elif phase in ("stage", "apply", "unstage"):
        require(re.fullmatch(r"[0-9a-f]{32}", req["bundle_id"]), "Invalid bundle ID")
        path = Path.home() / (".collector-deploy-" + req["bundle_id"] + ".bundle")
        if phase == "stage":
            out = path.open("xb")
            try:
                with out:
                    shutil.copyfileobj(sys.stdin.buffer, out, length=1024*1024)
            except BaseException:
                path.unlink(missing_ok=True)
                raise
        elif phase == "unstage":
            path.unlink(missing_ok=True)
        else:
            fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
            with os.fdopen(fd, "rb") as stream:
                st = os.fstat(fd)
                require(stat.S_ISREG(st.st_mode) and st.st_uid == os.geteuid() and not st.st_mode & 0o077 and st.st_nlink == 1,
                        "暂存文件归属不明 / Unsafe staged bundle.")
                path.unlink()  # Open fd survives; disconnects cannot strand the transferred bundle.
                apply_release(req, req["approved"], stream)
    else:
        raise ValueError("未知部署阶段 / Unknown deployment stage.")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.SubprocessError) as exc:
        sys.exit(f"部署已停止，未强行覆盖 / Deployment stopped: {exc}")
