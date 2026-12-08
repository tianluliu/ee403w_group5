"""Manual map export via an authenticated, separate SSH channel."""

from datetime import datetime
import fcntl
import io
from pathlib import Path
import re
import shlex
import struct
import subprocess
import sys
import tempfile
import zipfile
import zlib

from .manual_control import SOCKET_PATH

DEFAULT_DESTINATION = Path.home() / "Downloads" / "EE403W Maps"
MAX_MAP_BYTES = 64 * 1024 * 1024
EXPORT_LOCK = "map-export.lock"


def default_name():
    return datetime.now().strftime("map-%Y%m%d-%H%M%S")


def validate_name(name):
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]{0,63}", name):
        raise ValueError("Use 1–64 letters, numbers, underscores or hyphens for the map name.")
    return name


def export_busy(directory):
    with (directory / EXPORT_LOCK).open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


def save_remote(name):
    """Write only the two original map files to SSH stdout, after acknowledged DISARM."""
    import rclpy
    from std_srvs.srv import Trigger

    validate_name(name)
    parent = SOCKET_PATH.parent
    parent.mkdir(mode=0o700, exist_ok=True)
    with (parent / EXPORT_LOCK).open("a") as lock, tempfile.TemporaryDirectory() as temporary:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init(args=[])
        node = rclpy.create_node("manual_map_export")
        try:
            stop = node.create_client(Trigger, "/physical_base/stop")
            if not stop.wait_for_service(timeout_sec=3.0):
                raise RuntimeError("Physical base STOP service unavailable")
            request = stop.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, request, timeout_sec=3.0)
            if not request.done() or not request.result().success:
                raise RuntimeError("STOP/DISARM was not confirmed. Map export cancelled.")
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
        base = Path(temporary) / name
        result = subprocess.run(
            ["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(base),
             "--ros-args", "-p", "save_map_timeout:=10.0"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=16,
        )
        if result.returncode:
            raise RuntimeError("Map saver failed: " + result.stdout.decode(errors="replace")[-1000:])
        pgm, yaml = base.with_suffix(".pgm"), base.with_suffix(".yaml")
        if not pgm.is_file() or not yaml.is_file() or pgm.stat().st_size > MAX_MAP_BYTES:
            raise RuntimeError("Map saver did not produce a supported PGM and YAML")
        with zipfile.ZipFile(sys.stdout.buffer, "w") as package:
            for item in (pgm, yaml):
                package.write(item, item.name)


def png_from_pgm(pgm):
    # Nav2 writes binary P5 with comments and an 8-bit raster. Copy the
    # grayscale bytes in the original row order, with no resampling.
    header = re.match(rb"P5(?:(?:\s+)|(?:#[^\n]*\n))+"
                      rb"(\d+)(?:(?:\s+)|(?:#[^\n]*\n))+"
                      rb"(\d+)(?:(?:\s+)|(?:#[^\n]*\n))+255(?:\r\n|\s)", pgm)
    if header is None:
        raise ValueError("Map is not an 8-bit binary PGM")
    width, height = map(int, header.groups())
    raster = memoryview(pgm)[header.end():]
    if width <= 0 or height <= 0 or width * height != len(raster) or len(raster) > MAX_MAP_BYTES:
        raise ValueError("PGM dimensions and occupancy raster disagree")

    def chunk(kind, payload):
        return (struct.pack(">I", len(payload)) + kind + payload
                + struct.pack(">I", zlib.crc32(kind + payload)))

    output = zlib.compressobj()
    rows = bytearray()
    for offset in range(0, len(raster), width):
        rows.extend(output.compress(b"\x00"))
        rows.extend(output.compress(raster[offset:offset + width]))
    rows.extend(output.flush())
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", bytes(rows)) + chunk(b"IEND", b""))


def store_map(payload, destination, name):
    validate_name(name)
    if not zipfile.is_zipfile(io.BytesIO(payload)):
        raise ValueError("SSH did not return a valid map archive")
    try:
        with zipfile.ZipFile(io.BytesIO(payload)) as package:
            if sorted(package.namelist()) != [name + ".pgm", name + ".yaml"]:
                raise ValueError("Unexpected files in map download")
            if any(item.file_size > MAX_MAP_BYTES for item in package.infolist()):
                raise ValueError("Map download exceeds the supported size")
            pgm = package.read(name + ".pgm")
            metadata = package.read(name + ".yaml")
    except zipfile.BadZipFile as exc:
        raise ValueError("Map download was truncated or corrupt") from exc
    png = png_from_pgm(pgm)
    target = Path(destination).expanduser()
    target.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".export-", dir=target) as temporary:
        stage = Path(temporary) / "map"
        stage.mkdir()
        for suffix, data in (("pgm", pgm), ("yaml", metadata), ("png", png)):
            (stage / f"{name}.{suffix}").write_bytes(data)
        # Reserve a unique sibling and atomically replace its empty directory.
        folder = Path(tempfile.mkdtemp(prefix=name + "-", dir=target))
        try:
            stage.replace(folder)
        except OSError:
            folder.rmdir()
            raise
    return folder.resolve()


def download_map(host, destination, name):
    validate_name(name)
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9.-]{0,252}", host):
        raise ValueError("Enter a hostname or an IPv4 address.")
    remote = ("cd ~/ee403w_hardware_feedback && . /opt/ros/jazzy/setup.bash && "
              ". ros2_ws/install/setup.bash && export ROS_DOMAIN_ID=83 "
              "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset ROS_STATIC_PEERS && "
              "exec python3 scripts/manual_rover.py --export-map " + shlex.quote(name))
    result = subprocess.run(
        ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "ClearAllForwardings=yes",
         "-S", str(Path.home() / ".ssh/ee403w-%C"), f"robot@{host}", "bash -c " + shlex.quote(remote)],
        capture_output=True, timeout=35,
    )
    if result.returncode:
        raise RuntimeError(result.stderr.decode(errors="replace").strip() or "SSH map export failed")
    return store_map(result.stdout, destination, name)
