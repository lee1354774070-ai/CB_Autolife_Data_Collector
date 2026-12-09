"""Export just the installed camera SDK from a trusted factory interpreter, to stdout.

Executed with python -IB in the existing container. No temp files, pip, ROS nodes,
container installation or network access. All diagnostics go to stderr.
"""
import base64
import csv
from email.parser import BytesParser
import hashlib
from importlib import metadata
import io
import json
import os
from pathlib import Path, PurePosixPath
import platform
import re
import sys
from urllib.parse import unquote, urlsplit
import zipfile


PACKAGE = "autolife_robot_sdk"
LIMIT = 2 * 1024**3


def describe(dist):
    if sys.version_info[:2] != (3, 12) or platform.machine() != "x86_64":
        raise ValueError("Factory SDK requires the tested CPython 3.12 x86_64 ABI.")
    if not re.fullmatch(r"3\.[0-9]+(?:\.[0-9]+)?(?:[+.-][a-z0-9.]+)?", dist.version):
        raise ValueError("Unsupported factory SDK version (expected SDK 3.x).")
    header = fixed_header(dist.read_text("WHEEL").encode())
    tags = BytesParser().parsebytes(header).get_all("Tag", [])
    if len(tags) != 1 or not re.fullmatch(r"cp312-cp312-(?:linux|manylinux[0-9_]+)_x86_64", tags[0]):
        raise ValueError("Factory SDK wheel has an unsupported or ambiguous platform tag.")
    return dict(version=dist.version, filename=f"{PACKAGE}-{dist.version}-{tags[0]}.whl")


def fixed_header(raw):
    # One known vendor packaging error: an empty line terminates the headers
    # before Tag. Do not invent an ABI or change any compiled module.
    if not BytesParser().parsebytes(raw).get("Tag"):
        raw = re.sub(rb"(\r?\n)\r?\n(?=Root-Is-Purelib: false\r?\nTag: )", rb"\1", raw, count=1)
    return raw


def original_wheel(dist, filename):
    origin = json.loads(dist.read_text("direct_url.json") or "{}")
    url = urlsplit(origin.get("url", ""))
    sha = origin.get("archive_info", {}).get("hashes", {}).get("sha256", "")
    path = Path(unquote(url.path))
    if (url.scheme != "file" or url.netloc or not path.is_absolute() or path.name != filename
            or not re.fullmatch("[a-f0-9]{64}", sha) or not path.is_file()):
        return None
    with path.open("rb") as stream:
        if path.stat().st_size > LIMIT or hashlib.file_digest(stream, "sha256").hexdigest() != sha:
            raise ValueError("Factory SDK wheel disagrees with its installation receipt.")
    return path


def repack(out, record, read, version):
    info = f"{PACKAGE}-{version}.dist-info"
    receipt = info + "/RECORD"
    rows, seen, size = [], set(), 0
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=1) as wheel:
        for name, digest, length in csv.reader(io.StringIO(record)):
            if name in seen:
                raise ValueError("Duplicate SDK RECORD entry.")
            seen.add(name)
            if name == "../../../bin/autolife-robot":
                continue  # pip regenerates the declared console entry point.
            parts = PurePosixPath(name).parts
            if (not parts or parts[0] not in (PACKAGE, PACKAGE + ".libs", info)
                    or len(parts) < 2 or "\\" in name or ".." in parts or "/".join(parts) != name):
                raise ValueError("Unexpected path in camera SDK RECORD.")
            if (name in {receipt, *(info + "/" + k for k in ("INSTALLER", "REQUESTED", "direct_url.json"))}
                    or "__pycache__" in parts and name.endswith(".pyc")):
                continue
            if not length.isdecimal() or not digest.startswith("sha256=") or int(length) > 512 * 1024**2:
                raise ValueError(f"Missing or unsupported SDK file receipt: {name}")
            size += int(length)
            if size > LIMIT:
                raise ValueError("Factory SDK exceeds the export size limit.")
            data = read(name, int(length))
            def checksum(b):
                return "sha256=" + base64.urlsafe_b64encode(hashlib.sha256(b).digest()).rstrip(b"=").decode()
            if len(data) != int(length) or digest != checksum(data):
                raise ValueError(f"Camera SDK payload failed verification: {name}")
            if name == info + "/WHEEL":
                data = fixed_header(data)
                digest = checksum(data)
            wheel.writestr(name, data)
            rows.append((name, digest, str(len(data))))
        if not {info + "/WHEEL", info + "/METADATA", receipt} <= seen or not any(n.startswith(PACKAGE + "/") for n in seen):
            raise ValueError("Incomplete factory SDK distribution.")
        output = io.StringIO(newline="")
        csv.writer(output, lineterminator="\n").writerows([*rows, (receipt, "", "")])
        wheel.writestr(receipt, output.getvalue())


def export(dist, spec, out):
    record = f"{PACKAGE}-{spec['version']}.dist-info/RECORD"
    original = original_wheel(dist, spec["filename"])
    if original:
        with zipfile.ZipFile(original) as wheel:
            def read(name, length):
                if wheel.getinfo(name).file_size != length:
                    raise ValueError("Original SDK wheel size disagrees with RECORD.")
                return wheel.read(name)
            repack(out, wheel.read(record).decode(), read, spec["version"])
    else:
        root = Path(dist.locate_file("")).resolve()
        def read(name, length):
            path = root / name
            if path.resolve() != path or not path.is_file() or path.stat().st_size != length:
                raise ValueError(f"SDK file changed or is not a regular package file: {name}")
            return path.read_bytes()
        repack(out, dist.read_text("RECORD"), read, spec["version"])


if __name__ == "__main__":
    dist = metadata.distribution("autolife-robot-sdk")
    spec = describe(dist)
    if sys.argv[1:] == ["describe"]:
        print(json.dumps(spec))
    elif sys.argv[1:] == ["export", spec["filename"]]:
        os.nice(8)
        export(dist, spec, sys.stdout.buffer)
    else:
        sys.exit("Factory SDK changed or unrecognized operation.")
