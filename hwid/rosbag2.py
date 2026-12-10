"""Read a rosbag2 sqlite3 file and decode the few message types hardware ID needs.

No ROS installation is needed: messages are CDR (little endian), and the decoders below
walk the fields of Twist, Odometry, Imu, LaserScan and TFMessage by hand. Alignment is
relative to the end of the 4-byte encapsulation header, as the CDR spec requires.
"""

from __future__ import annotations

import math
import sqlite3
import struct
from dataclasses import dataclass
from pathlib import Path


class Cdr:
    def __init__(self, data: bytes):
        self.b = data
        self.o = 4                                  # skip the encapsulation header

    def _align(self, n: int) -> None:
        r = (self.o - 4) % n
        if r:
            self.o += n - r

    def read(self, fmt: str, size: int) -> tuple:
        self._align(size)
        v = struct.unpack_from("<" + fmt, self.b, self.o)
        self.o += size * len(fmt)
        return v

    def string(self) -> str:
        n = self.read("I", 4)[0]
        s = self.b[self.o:self.o + n - 1].decode()
        self.o += n
        return s

    def header(self) -> tuple[float, str]:
        sec, nsec = self.read("iI", 4)
        return sec + nsec * 1e-9, self.string()


def yaw_of(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


@dataclass(frozen=True)
class Twist:
    vx: float
    vy: float
    wz: float


@dataclass(frozen=True)
class Odom:
    stamp: float
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    wz: float


@dataclass(frozen=True)
class Imu:
    stamp: float
    gz: float
    ax: float
    ay: float
    az: float


@dataclass(frozen=True)
class Scan:
    stamp: float
    angle_min: float
    angle_inc: float
    range_min: float
    range_max: float
    ranges: tuple[float, ...]


@dataclass(frozen=True)
class Transform:
    parent: str
    child: str
    xyz: tuple[float, float, float]
    yaw: float


def twist(data: bytes) -> Twist:
    r = Cdr(data)
    vx, vy, _ = r.read("ddd", 8)
    _, _, wz = r.read("ddd", 8)
    return Twist(vx, vy, wz)


def odom(data: bytes) -> Odom:
    r = Cdr(data)
    stamp, _ = r.header()
    r.string()                                      # child_frame_id
    x, y, _ = r.read("ddd", 8)
    q = r.read("dddd", 8)
    r.read("d" * 36, 8)
    vx, vy, _ = r.read("ddd", 8)
    _, _, wz = r.read("ddd", 8)
    return Odom(stamp, x, y, yaw_of(*q), vx, vy, wz)


def imu(data: bytes) -> Imu:
    r = Cdr(data)
    stamp, _ = r.header()
    r.read("dddd", 8)
    r.read("d" * 9, 8)
    _, _, gz = r.read("ddd", 8)
    r.read("d" * 9, 8)
    ax, ay, az = r.read("ddd", 8)
    return Imu(stamp, gz, ax, ay, az)


def scan(data: bytes) -> Scan:
    r = Cdr(data)
    stamp, _ = r.header()
    amin, _, ainc, _, _, rmin, rmax = r.read("fffffff", 4)
    n = r.read("I", 4)[0]
    return Scan(stamp, amin, ainc, rmin, rmax, r.read("f" * n, 4) if n else ())


def tf(data: bytes) -> list[Transform]:
    r = Cdr(data)
    out = []
    for _ in range(r.read("I", 4)[0]):
        _, parent = r.header()
        child = r.string()
        xyz = r.read("ddd", 8)
        out.append(Transform(parent, child, xyz, yaw_of(*r.read("dddd", 8))))
    return out


def uint16(data: bytes) -> int:
    return Cdr(data).read("H", 2)[0]


DECODERS = {
    "std_msgs/msg/UInt16": uint16,
    "geometry_msgs/msg/Twist": twist,
    "nav_msgs/msg/Odometry": odom,
    "sensor_msgs/msg/Imu": imu,
    "sensor_msgs/msg/LaserScan": scan,
    "tf2_msgs/msg/TFMessage": tf,
}


class Bag:
    """A read-only rosbag2 sqlite3 file. Times are seconds since the first message."""

    def __init__(self, path: str | Path):
        path = Path(path)
        if path.is_dir():
            path = next(path.glob("*.db3"))
        self.path = path
        self._db = sqlite3.connect(f"file:{path.as_posix()}?mode=ro", uri=True)
        self.topics = {name: (tid, typ) for tid, name, typ in
                       self._db.execute("select id, name, type from topics")}
        t0, t1, n = self._db.execute(
            "select min(timestamp), max(timestamp), count(*) from messages").fetchone()
        self.t0_ns = t0 or 0
        self.duration = ((t1 or 0) - self.t0_ns) / 1e9
        self.n_messages = n

    def counts(self) -> dict[str, tuple[str, int, float]]:
        """topic -> (type, count, mean rate in Hz)."""
        out = {}
        for name, (tid, typ) in sorted(self.topics.items()):
            n, a, b = self._db.execute(
                "select count(*), min(timestamp), max(timestamp) from messages where topic_id=?",
                (tid,)).fetchone()
            rate = (n - 1) / ((b - a) / 1e9) if n > 1 and b > a else 0.0
            out[name] = (typ, n, rate)
        return out

    def messages(self, topic: str):
        """Yield (t, decoded message) for a topic, t in seconds since the bag start."""
        if topic not in self.topics:
            return
        tid, typ = self.topics[topic]
        decode = DECODERS[typ]
        for ts, data in self._db.execute(
                "select timestamp, data from messages where topic_id=? order by timestamp", (tid,)):
            yield (ts - self.t0_ns) / 1e9, decode(data)
