"""Preview or manage supplementary S3 wrist aliases. Never open a serial port."""
import argparse
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import pwd
import re
import stat
import subprocess
import sys
import tempfile


RULE = Path("/etc/udev/rules.d/98-collector-hand-sensors.rules")
DEV = Path("/dev")
HEADER = "# Collector wrist aliases v1 sha256="
HUB = r"pci-[0-9a-f]{4}:[0-9a-f]{2}:[0-9a-f]{2}\.[0-7]-usb-0:\d+(?:\.\d+)*"
SIDES = ("Left", "Right")
LAYOUTS = {("6.3", "6.4"): "original", ("8", "7"): "rewired"}


def require(ok, message):
    if not ok:
        raise ValueError(message)


def udev(*args):
    return subprocess.check_output(["/usr/bin/udevadm", *args], text=True, timeout=15)


def properties(node):
    output = udev("info", "--query=property", "--name", str(node))
    return dict(line.split("=", 1) for line in output.splitlines() if "=" in line)


def wrist_hubs(config):
    api = config["hwapi"]
    cameras = api["configuration"][api["robot_version"]]["mod_camera_"]
    hubs = []
    for side in SIDES:
        source = cameras["mod_camera_hand_" + side.lower()]["settings"]["source"]
        path = Path(source["device_path"])
        match = re.fullmatch(f"({HUB})" + r"\.1:1\.0-video-index0", path.name)
        require(path.parent == DEV / "v4l/by-path" and match, f"Unsupported {side} wrist path: {path}")
        node = path.resolve(strict=True)
        require(node.parent == DEV and re.fullmatch(r"video\d+", node.name), f"Unexpected camera node: {node}")
        props = properties(node)
        require(props["ID_PATH"] == path.name.removesuffix("-video-index0")
                and ":capture:" in props.get("ID_V4L_CAPABILITIES", ""), f"Camera identity mismatch: {path}")
        hubs.append(match[1])
    require(hubs[0] != hubs[1], "Wrist cameras must be on different hubs")
    return hubs


def inventory():
    ports = {}
    for pattern in ("ttyUSB[0-9]*", "ttyACM[0-9]*"):
        for node in DEV.glob(pattern):
            props = properties(node)
            path = props.get("ID_PATH")
            if not path or props.get("ID_VENDOR_ID") != "1a86":
                continue
            require(path not in ports, f"Ambiguous USB path: {path}")
            ports[path] = (node, props.get("ID_MODEL_ID"), props.get("ID_SERIAL_SHORT"))
    return ports


@dataclass(frozen=True)
class Port:
    node: Path
    path: str
    aliases: tuple
    serial: str = ""

    def missing(self):
        absent = []
        for alias in self.aliases:
            link = DEV / alias
            if not os.path.lexists(link):
                absent.append(alias)
            else:
                require(link.is_symlink() and link.resolve(strict=True) == self.node,
                        f"Existing {link} does not match {self.node}; refusing to override")
        return absent

    def rule(self):
        # Restrict even serial-numbered devices to this layout. A rewired hub
        # should require another preview, not silently swap left and right.
        kind, product = ("ACM", "55d3") if self.serial else ("USB", "7523")
        serial = f'ENV{{ID_SERIAL_SHORT}}=="{self.serial}", ' if self.serial else ""
        return (f'SUBSYSTEM=="tty", KERNEL=="tty{kind}[0-9]*", ENV{{ID_VENDOR_ID}}=="1a86", '
                f'ENV{{ID_MODEL_ID}}=="{product}", ENV{{ID_PATH}}=="{self.path}", '
                f'{serial}SYMLINK+="{" ".join(self.aliases)}"\n')


def plan(hubs, devices):
    # Each tested wrist hub has camera .1, two Agile adapters .2/.3 and HangKai .4.
    ports = []
    for side, hub in zip(SIDES, hubs, strict=True):
        for i in (2, 3, 4):
            path = f"{hub}.{i}:1.0"
            require(path in devices, f"Missing {side} sensor at {path}")
            node, product, serial = devices[path]
            if i == 4:
                require(product == "55d3" and re.fullmatch(r"ttyACM\d+", node.name)
                        and re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]*", serial or ""), f"Invalid force device: {path}")
                ports.append(Port(node, path, (f"ttyForceSensorHand{side}",), serial))
            else:
                require(product == "7523" and re.fullmatch(r"ttyUSB\d+", node.name),
                        f"Invalid tactile device: {path}")
                base = f"ttyTactileHand{side}"
                ports.append(Port(node, path, (base + "1", base) if i == 2 else (base + "2",)))
    require(len({p.node for p in ports}) == 6 and len({p.serial for p in ports if p.serial}) == 2,
            "Duplicate hand sensor identity")
    return ports


def render(ports):
    body = "".join(p.rule() for p in ports)
    return HEADER + hashlib.sha256(body.encode()).hexdigest() + "\n" + body


def installed():
    if not os.path.lexists(RULE):
        return None
    require(stat.S_ISREG(RULE.lstat().st_mode), f"Unexpected file: {RULE}")
    data = RULE.read_text()
    header, _, body = data.partition("\n")
    require(header == HEADER + hashlib.sha256(body.encode()).hexdigest(), f"Unrecognized or edited file: {RULE}")
    return data


def read_ports(home):
    source = home / "autolife_config_v3/media/sdk-source.json"
    require(source.is_file(), "Missing camera configuration: " + str(source))
    hubs = wrist_hubs(json.loads(source.read_bytes()))
    return plan(hubs, inventory())


def mapping_state(ports):
    existing = installed()
    require(not existing or existing == render(ports), "Another layout is installed; review and remove it first")
    missing = {p.node: aliases for p in ports if (aliases := p.missing())}
    if not missing:
        return "ready", missing
    # A single existing alias is enough to indicate a partial factory map,
    # even if every port still lacks at least one of its names.
    require(existing or sum(map(len, missing.values())) == sum(len(p.aliases) for p in ports),
            "Partial factory mapping; inspect it before applying rules")
    return ("refresh" if existing else "install"), missing


def describe(ports, action, missing):
    force = [p for p in ports if p.serial]
    hubs = tuple(p.path.split("-usb-0:")[1].removesuffix(".4:1.0") for p in force)
    require(hubs in LAYOUTS, f"Unrecognized left/right hub pair: {hubs}")
    # Pin both the persistent identities and the current kernel endpoints.
    snapshot = [action, render(ports), [(str(p.node), missing.get(p.node)) for p in ports]]
    return dict(action=action, layout=LAYOUTS[hubs], hubs=list(hubs), serials=[p.serial for p in force],
                digest=hashlib.sha256(json.dumps(snapshot).encode()).hexdigest())


def preview(home):
    """An optional or unidentifiable sensor kit must not block software installation."""
    try:
        ports = read_ports(home)
        return describe(ports, *mapping_state(ports))
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as exc:
        return dict(action="unverified", reason=ascii(str(exc))[1:-1][:240])


def refresh(nodes):
    udev("control", "--reload-rules")
    for node in nodes:
        require(re.fullmatch(r"tty(?:USB|ACM)\d+", node.name), f"Unexpected endpoint: {node}")
        udev("trigger", "--action=change", "--settle", f"/sys/class/tty/{node.name}")


def operator_ports():
    # Read user-controlled paths as the operator, not as root under sudo.
    uid = os.geteuid()
    operator = int(os.environ.get("SUDO_UID", uid)) if uid == 0 else uid
    try:
        if operator != uid:
            os.seteuid(operator)
        return read_ports(Path(pwd.getpwuid(operator).pw_dir))
    finally:
        if operator != uid:
            os.seteuid(uid)


def install(ports, expected, review=None):
    require([p.serial for p in ports if p.serial] == expected, "Force serial mismatch (expected left, then right)")
    action, missing = mapping_state(ports)
    if review is not None:
        require(describe(ports, action, missing)["digest"] == review, "Wrist topology changed since review; inspect it again")
    data = render(ports)
    if action == "ready":
        print("Aliases already match. No changes.")
        return
    pending = list(missing)
    require(os.geteuid() == 0, "Use sudo for --install")
    if action == "install":
        with tempfile.TemporaryDirectory(dir=RULE.parent) as temp:
            staged = Path(temp) / RULE.name
            staged.write_text(data)
            staged.chmod(0o644)
            udev("verify", str(staged))
            os.link(staged, RULE)  # never replace a file that appeared during the preview
    try:
        refresh(pending)
        require(installed() == data and not any(p.missing() for p in ports), "Some aliases are missing after reload")
        require(operator_ports() == ports, "Wrist device identity changed during reload")
    except BaseException:
        if action == "install" and installed() == data:
            RULE.unlink()
            refresh(pending)
        raise
    print(f"Verified aliases: {RULE}. Check live samples separately; no service was restarted.")


def remove():
    data = installed()
    if not data:
        print("No Collector wrist rules installed.")
        return
    require(os.geteuid() == 0, "Use sudo for --remove")
    # Removal must still work if the original hubs were disconnected or moved.
    paths = set(re.findall(r'ENV\{ID_PATH\}=="([^"]+)"', data))
    nodes = [node for path, (node, _, _) in inventory().items() if path in paths]
    require(installed() == data, "Rules changed during removal")
    RULE.unlink()
    refresh(nodes)
    print("Removed Collector wrist rules. Factory rules were left in place.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--install", nargs=2, metavar=("LEFT_SERIAL", "RIGHT_SERIAL"),
                      help="confirm both independently verified force serials and install the supplemental rules")
    mode.add_argument("--remove", action="store_true", help="remove only the supplemental rules")
    parser.add_argument("--review", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.remove:
        return remove()
    ports = operator_ports()
    for p in ports:
        print(f"{p.aliases[0]}: {p.node}  {p.path}  {p.serial}  {'MISSING' if p.missing() else 'OK'}")
    if args.install:
        install(ports, args.install, args.review)
    else:
        print("Preview only. Confirm wrist sides and both force serials independently before installation.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError, subprocess.SubprocessError) as exc:
        sys.exit(f"Wrist mapping stopped: {exc}")
