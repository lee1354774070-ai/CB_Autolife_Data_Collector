"""Host-only prerequisites for the Noble factory-container layout. Do not start robot services."""
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import tempfile

if __package__:
    from . import deploy_sdk
else:
    import deploy_sdk


ROS_PACKAGES = ("ros-jazzy-rclpy", "ros-jazzy-ros2topic", "ros-jazzy-rmw-cyclonedds-cpp",
                "ros-jazzy-std-msgs", "ros-jazzy-sensor-msgs", "ros-jazzy-geometry-msgs",
                "python3-opencv", "ffmpeg", "git")
ROS_SOURCE = ("ros2-source.deb", "f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296",
              ("https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.noble_all.deb",))
FORGE = ("Miniforge3-Linux-x86_64.sh", "bbaf16b3897da24c4be50315934ba74848f617b4495982841d6a0a60e0edbbdf",
         ("https://github.com/conda-forge/miniforge/releases/download/26.9.4-2/Miniforge3-Linux-x86_64.sh",
          "https://mirrors.nju.edu.cn/github-release/conda-forge/miniforge/LatestRelease/Miniforge3-Linux-x86_64.sh"))
DOCKER = ["docker", "--host", "unix:///var/run/docker.sock"]  # Never follow DOCKER_HOST to a different robot.
MEDIA, ARM = "autolife-v3-media-ros", "autolife-v3-arm"
FACTORY_PY = ("/home/ubuntu/miniconda3/envs/robot_env_v3/bin/python", "/opt/conda/envs/robot_env_v3/bin/python")


class DockerUnavailable(ValueError):
    pass


def image(name):
    if not shutil.which("docker"):
        return None
    fields = "{{.Id}} {{.Image}} {{.State.Running}} {{.HostConfig.NetworkMode}} {{.HostConfig.IpcMode}}"
    result = subprocess.run([*DOCKER, "inspect", "--type", "container", "--format", fields, name],
                            timeout=8, capture_output=True, text=True)
    if result.returncode:
        if "no such" in result.stderr.lower():
            return None
        raise DockerUnavailable("Cannot inspect local factory Docker. Check daemon and SSH account access; no containers were changed.")
    cid, digest, running, net, ipc = result.stdout.strip().split()
    if (not re.fullmatch("[a-f0-9]{64}", cid) or not re.fullmatch("sha256:[a-f0-9]{64}", digest)
            or (running, net, ipc) != ("true", "host", "host")):
        raise ValueError(f"{name} must already be running with host networking and IPC. Ask the site operator; not starting it.")
    return {"id": cid, "image": digest}


def factory(robot_id):
    """Match the known pair by role and immutable identity, never by chassis number."""
    media = image(MEDIA)
    if not media:
        return None
    arm = image(ARM)
    if not arm:
        raise ValueError("Factory media container found but arm container missing.")
    try:
        ids = subprocess.check_output([*DOCKER, "exec", arm["id"], "printenv", "ROBOT_ID", "ROS_DOMAIN_ID"],
                                      text=True, timeout=8).splitlines()
    except subprocess.SubprocessError as exc:
        raise ValueError("Cannot verify ROBOT_ID and ROS_DOMAIN_ID from the running factory arm container.") from exc
    if len(ids) != 2 or ids[0] != robot_id or not re.fullmatch(r"0|[1-9][0-9]{0,2}", ids[1]) or int(ids[1]) > 232:
        raise ValueError("Factory arm robot ID or ROS domain does not match the target.")
    return dict(media=media, arm=arm, domain=ids[1])


def sdk_command(layout, *args):
    source = getattr(deploy_sdk, "__source__", None) or Path(deploy_sdk.__file__).read_text()
    # Only read from an already running container, by its probed ID. -I -B avoids user-site and pyc writes.
    script = 'for p in ' + ' '.join(FACTORY_PY) + '; do if test -x "$p"; then exec "$p" -IB -c "$@"; fi; done; exit 127'
    return [*DOCKER, "exec", layout["media"]["id"], "sh", "-c", script, "collector-sdk", source, *args]


def sdk_spec(layout):
    try:
        spec = json.loads(subprocess.check_output(sdk_command(layout, "describe"), text=True, timeout=12))
        version, name = spec["version"], spec["filename"]
        if not re.fullmatch(r"3\.[a-z0-9.+-]+", version) or not re.fullmatch(
                r"autolife_robot_sdk-" + re.escape(version) + r"-cp312-cp312-(?:linux|manylinux[0-9_]+)_x86_64\.whl", name):
            raise ValueError
        return {"filename": name, "version": version}
    except (KeyError, TypeError, ValueError, subprocess.SubprocessError) as exc:
        raise ValueError("No supported CPython 3.12 vendor camera SDK in the running factory media image.") from exc


def missing_packages(packages):
    args = ["dpkg-query", "-W", "-f=${Package} ${db:Status-Status}\\n", *packages]
    r = subprocess.run(args, capture_output=True, text=True, timeout=15)
    if r.returncode not in (0, 1):
        raise ValueError("Cannot inspect installed host packages.")
    installed = {line.split()[0] for line in r.stdout.splitlines() if line.endswith(" installed")}
    return [p for p in packages if p not in installed]


def conda_paths(home):
    # A failed bootstrap never overwrites a pre-existing or partially installed base.
    return [home / n / "bin/conda" for n in ("miniconda3", "anaconda3", "miniforge3", "mambaforge",
                                             *(f"miniforge3-collector-{i}" for i in range(1, 11)))]


def plan(home, layout, conda):
    release = platform.freedesktop_os_release()
    if (release.get("ID"), release.get("VERSION_ID"), platform.machine()) != ("ubuntu", "24.04", "x86_64"):
        raise ValueError("Factory-container bootstrap supports Ubuntu 24.04 x86_64 only.")
    missing = missing_packages(ROS_PACKAGES)
    prefix = None
    if not conda:
        prefix = next((p.parents[1] for p in conda_paths(home) if p.parents[1].name.startswith("miniforge3")
                       and not os.path.lexists(p.parents[1])), None)
        if not prefix:
            raise ValueError("No unused Miniforge prefix; review existing installations.")
    if not missing and not prefix:
        return None
    if not shutil.which("curl") or missing and not shutil.which("sudo"):
        raise ValueError("Fresh host needs curl and, for system packages, sudo in the SSH terminal.")
    if os.getenv("CONDA_OFFLINE", "").lower() in ("true", "yes", "1", "on"):
        raise ValueError("Host bootstrap needs approved online package access; offline policy is set.")
    return dict(layout=layout, packages=missing, prefix=str(prefix) if prefix else None,
                ros_source=bool(any(p.startswith("ros-") for p in missing) and missing_packages(["ros2-apt-source"])))


def download(artifact, directory):
    name, digest, urls = artifact
    path = directory / name
    for url in urls:
        r = subprocess.run(["curl", "--disable", "--fail", "--silent", "--show-error", "--location", "--proto", "=https",
                            "--proto-redir", "=https", "--connect-timeout", "8", "--max-time", "300",
                            "--speed-limit", "102400", "--speed-time", "15", "-o", path, url])
        if not r.returncode:
            with path.open("rb") as f:
                if hashlib.file_digest(f, "sha256").hexdigest() != digest:
                    raise ValueError(f"SHA-256 mismatch for {name}; not executing it.")
            return path
    raise ValueError(f"Cannot download pinned {name} via HTTPS. Check robot network and retry.")


def apt_guard(simulation):
    protected = r"(?:docker|containerd|runc|nvidia|libnvidia|cuda|linux-(?:image|headers|modules)|openssh|systemd|autolife)"
    if re.search(r"^Remv |^Purg |^Inst " + protected, simulation, re.M):
        raise ValueError("APT would remove packages or touch protected runtime/driver packages. Arrange host maintenance separately.")


def prepare(config, directory):
    # Privilege is restricted to the fixed package operations. Native sudo reads
    # the password from the SSH PTY. Never capture it, run pip as root or install a driver.
    packages = config["packages"]
    if packages:
        sudo = ["sudo", "--", "env", "DEBIAN_FRONTEND=noninteractive", "NEEDRESTART_MODE=l",
                "NEEDRESTART_SUSPEND=1", "LC_ALL=C"]
        if config["ros_source"]:
            deb = download(ROS_SOURCE, directory)
            # Recheck a root-owned copy before dpkg, not a user-writable pathname.
            script = ('set -eu; umask 022; d=$(mktemp -d); trap \'rm -f "$d/source.deb"; rmdir "$d"\' EXIT; '
                      'install -m 600 -- "$1" "$d/source.deb"; printf "%s  %s\\n" "$2" "$d/source.deb" | sha256sum -c -; '
                      'dpkg -i "$d/source.deb"')
            subprocess.run([*sudo, "bash", "-c", script, "collector-source", deb, ROS_SOURCE[1]], check=True)
        subprocess.run([*sudo, "apt-get", "--error-on=any", "update"], check=True)
        args = ["--no-remove", "--no-install-recommends", "install", *packages]
        apt_guard(subprocess.check_output(["apt-get", "-s", *args], text=True))
        subprocess.run([*sudo, "apt-get", "-y", *args], check=True)
    if config["prefix"]:
        installer = download(FORGE, directory)
        base = Path(config["prefix"])
        if os.path.lexists(base):
            raise ValueError("The reviewed Miniforge target appeared; refusing to overwrite.")
        subprocess.run(["bash", installer, "-b", "-p", base], check=True)
        subprocess.run([base / "bin/conda", "--version"], check=True)


def install_sdk(runtime, layout, spec):
    """Only called for a receipt-verified private prefix, after the base environment passes."""
    if sdk_spec(layout) != spec:
        raise ValueError("Factory SDK changed after review.")
    with tempfile.TemporaryDirectory(prefix=".collector-sdk-", dir=runtime.parent) as tmp:
        wheel = Path(tmp) / spec["filename"]
        with wheel.open("xb") as out:
            subprocess.run(sdk_command(layout, "export", wheel.name), stdout=out, check=True, timeout=300)
        py = runtime / "bin/python"
        pip = [py, "-IB", "-m", "pip", "--isolated", "--disable-pip-version-check"]
        subprocess.run([*pip, "install", "--no-index", "--no-deps", "--no-user", "--no-cache-dir", "--force-reinstall",
                        "--only-binary=:all:", "--find-links", tmp, "autolife-robot-sdk==" + spec["version"]], check=True)
        subprocess.run([*pip, "check"], check=True)
