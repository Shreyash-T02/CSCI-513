import math
import sqlite3
import struct

import pytest

from hwid import rosbag2
from hwid.report import geometry, report


class Enc:
    """Minimal CDR little-endian encoder, mirror of hwid.rosbag2.Cdr."""

    def __init__(self):
        self.b = bytearray(b"\x00\x01\x00\x00")

    def _align(self, n):
        while (len(self.b) - 4) % n:
            self.b.append(0)

    def put(self, fmt, size, *vals):
        self._align(size)
        self.b += struct.pack("<" + fmt, *vals)
        return self

    def string(self, s):
        raw = s.encode() + b"\x00"
        self.put("I", 4, len(raw))
        self.b += raw
        return self

    def header(self, stamp, frame):
        sec = int(stamp)
        return self.put("iI", 4, sec, int(round((stamp - sec) * 1e9))).string(frame)


def enc_twist(vx, wz):
    return bytes(Enc().put("ddd", 8, vx, 0.0, 0.0).put("ddd", 8, 0.0, 0.0, wz).b)


def enc_odom(stamp, x, y, yaw, vx):
    e = Enc().header(stamp, "odom").string("base_footprint")
    e.put("ddd", 8, x, y, 0.0).put("dddd", 8, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    e.put("d" * 36, 8, *[0.0] * 36).put("ddd", 8, vx, 0.0, 0.0).put("ddd", 8, 0.0, 0.0, 0.0)
    return bytes(e.put("d" * 36, 8, *[0.0] * 36).b)


def enc_tf(transforms):
    e = Enc().put("I", 4, len(transforms))
    for parent, child, xyz, yaw in transforms:
        e.header(0.0, parent).string(child).put("ddd", 8, *xyz)
        e.put("dddd", 8, 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    return bytes(e.b)


WHEELS = [("base_link", f"wheel_{n}_link", (x, y, 0.045), 0.0)
          for n, x, y in (("lf", 0.1, 0.09), ("rf", 0.1, -0.09), ("lb", -0.1, 0.09), ("rb", -0.1, -0.09))]


@pytest.fixture
def bag(tmp_path):
    path = tmp_path / "b_0.db3"
    db = sqlite3.connect(path)
    db.execute("create table topics(id integer primary key, name text, type text, "
               "serialization_format text, offered_qos_profiles text)")
    db.execute("create table messages(id integer primary key, topic_id integer, "
               "timestamp integer, data blob)")
    topics = {"/controller/cmd_vel": "geometry_msgs/msg/Twist",
              "/odom": "nav_msgs/msg/Odometry", "/tf_static": "tf2_msgs/msg/TFMessage"}
    for i, (n, t) in enumerate(topics.items(), 1):
        db.execute("insert into topics values (?,?,?,?,?)", (i, n, t, "cdr", ""))
    t0 = 1_000_000_000_000
    db.execute("insert into messages(topic_id,timestamp,data) values (3,?,?)",
               (t0, enc_tf(WHEELS + [("base_link", "lidar_frame", (0.1, 0, 0.13), math.pi)])))
    for k in range(40):                                   # 2 s at 20 Hz; command steps at 1 s
        t = t0 + k * 50_000_000
        v = 0.1 if k >= 20 else 0.0
        db.execute("insert into messages(topic_id,timestamp,data) values (1,?,?)", (t, enc_twist(v, 0.0)))
        db.execute("insert into messages(topic_id,timestamp,data) values (2,?,?)",
                   (t + 1, enc_odom(k * 0.05, 0.01 * k, 0.0, 0.25, v)))
    db.commit()
    db.close()
    return tmp_path


def test_decoders_round_trip():
    assert rosbag2.twist(enc_twist(0.3, -0.2)) == rosbag2.Twist(0.3, 0.0, -0.2)
    o = rosbag2.odom(enc_odom(12.5, 1.0, -2.0, 0.7, 0.4))
    assert (o.stamp, o.x, o.y, o.vx) == pytest.approx((12.5, 1.0, -2.0, 0.4))
    assert o.yaw == pytest.approx(0.7)
    tfs = rosbag2.tf(enc_tf(WHEELS[:2]))
    assert [t.child for t in tfs] == ["wheel_lf_link", "wheel_rf_link"]
    assert tfs[1].xyz == pytest.approx((0.1, -0.09, 0.045))


def test_bag_counts_and_messages(bag):
    b = rosbag2.Bag(bag)                                  # a directory works too
    counts = b.counts()
    assert counts["/controller/cmd_vel"][1] == 40
    assert counts["/controller/cmd_vel"][2] == pytest.approx(20.0)
    t, first = next(b.messages("/controller/cmd_vel"))
    assert t == 0.0 and first.vx == 0.0
    assert list(b.messages("/not_there")) == []


def test_geometry_from_static_tf(bag):
    g = geometry(rosbag2.Bag(bag))
    assert g["wheelbase_m"] == pytest.approx(0.2)
    assert g["track_m"] == pytest.approx(0.18)
    assert g["wheel_radius_m"] == pytest.approx(0.045)
    assert abs(g["lidar_yaw_deg"]) == pytest.approx(180.0)


def test_report_flags_echoing_odometry(bag):
    rep = report(bag)
    assert rep.cmd_topic == "/controller/cmd_vel"
    assert rep.odom_echoes_cmd["/odom"] is True          # synthetic odom jumps with the command
    assert rep.suggested["vehicle.wheelbase"] == pytest.approx(0.2)
    assert any("v_max" in s for s in rep.not_measured)
