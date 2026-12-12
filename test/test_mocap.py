"""Host checks for main/mocap.c. Run: python3 test/test_mocap.py (or pytest). Needs a C compiler."""
import ctypes as C
import math
import os
import random
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mocap_lib import (NONE, OK, STALE, F3, Vrpn, load, to_px4,  # noqa: E402
                       vrpn_desc, vrpn_msg, vrpn_pos_quat)

lib = load()
POS_QUAT, VELOCITY = 4, 5  # type IDs as Motive numbers them


def motive_session(r):
    """Descriptions the way Motive's VRPN server sends them on connect."""
    for i, name in enumerate(["VRPN Control", "go2", "go2_ee", "go2_2", "cde1302"]):
        r.feed(vrpn_desc(-1, i, name))
    for i, name in [(4, "vrpn_Tracker Pos_Quat"), (5, "vrpn_Tracker Velocity"), (15, "vrpn_Base text_message")]:
        r.feed(vrpn_desc(-2, i, name))


def test_cookies():
    ours = C.create_string_buffer(24)
    lib.vrpn_cookie(ours)
    assert ours.raw == b"vrpn: ver. 07.35  0".ljust(24, b"\0")
    assert lib.vrpn_cookie_ok(b"vrpn: ver. 07.20  0\x00\xf0\x01\x00\x00")  # what Motive sent
    assert not lib.vrpn_cookie_ok(b"vrpn: ver. 08.00  0".ljust(24, b"\0"))


def test_message_size_includes_padding():
    assert lib.vrpn_msg_size(struct.pack(">I", 24 + 64).ljust(24, b"\0")) == 88
    assert lib.vrpn_msg_size(struct.pack(">I", 24 + 30).ljust(24, b"\0")) == 56
    assert lib.vrpn_msg_size(struct.pack(">I", 10).ljust(24, b"\0")) == 0
    assert lib.vrpn_msg_size(struct.pack(">I", 1 << 20).ljust(24, b"\0")) == 0


def test_follows_only_our_body():
    r = Vrpn(lib, "cde1302")
    motive_session(r)
    assert (r.s.sender, r.s.type) == (4, POS_QUAT)
    assert r.s.names == b"go2, go2_ee, go2_2, cde1302"
    q = (0.0037, -0.0086, 0.6969, -0.7171)
    assert r.feed(vrpn_pos_quat(1, POS_QUAT, (9, 9, 9), (0, 0, 0, 1)))[0] == NONE   # go2
    assert r.feed(vrpn_msg(4, VELOCITY, bytes(64)))[0] == NONE                       # not a pose
    res, pos, quat = r.feed(vrpn_pos_quat(4, POS_QUAT, (0.5029, 0.0147, 0.0418), q))
    assert res == OK and pos == (0.5029, 0.0147, 0.0418) and quat == q


def test_name_is_case_sensitive_and_reports_need_descriptions():
    r = Vrpn(lib, "CDE1302")
    motive_session(r)
    assert r.s.sender == -1
    r = Vrpn(lib, "cde1302")  # report before any description: unknown IDs
    assert r.feed(vrpn_pos_quat(4, POS_QUAT, (1, 2, 3), (0, 0, 0, 1)))[0] == NONE


def test_frozen_or_bad_reports_are_stale():
    r = Vrpn(lib, "cde1302")
    motive_session(r)
    msg = vrpn_pos_quat(4, POS_QUAT, (1, 2, 3), (0, 0, 0, 1))
    assert r.feed(msg)[0] == OK
    assert r.feed(msg)[0] == STALE  # exact repeat: Motive re-sending a frozen pose
    assert r.feed(vrpn_pos_quat(4, POS_QUAT, (1, 2, 3.00001), (0, 0, 0, 1)))[0] == OK
    assert r.feed(vrpn_pos_quat(4, POS_QUAT, (math.nan, 2, 3), (0, 0, 0, 1)))[0] == STALE


def test_truncated_messages_are_safe():
    r = Vrpn(lib, "cde1302")
    motive_session(r)
    msg = vrpn_pos_quat(4, POS_QUAT, (1, 2, 3), (0, 0, 0, 1))
    for n in range(88):
        assert r.feed(msg[:n])[0] == NONE
    assert r.feed(vrpn_msg(9, -1, struct.pack(">i", 500) + b"x"))[0] == NONE  # name longer than body


def ref_to_px4(pos, q):
    """Independent reference: P = A R F (A: ENU -> NED world, F: FLU -> FRD body), then ZYX Euler."""
    x, y, z, w = q
    R = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    A = [[0, 1, 0], [1, 0, 0], [0, 0, -1]]
    F = [1, -1, -1]
    P = [[sum(A[i][k] * R[k][j] for k in range(3)) * F[j] for j in range(3)] for i in range(3)]
    att = (math.atan2(P[2][1], P[2][2]), -math.asin(max(-1, min(1, P[2][0]))), math.atan2(P[1][0], P[0][0]))
    return (pos[1], pos[0], -pos[2]), att


def about(axis, deg):
    s, c = math.sin(math.radians(deg) / 2), math.cos(math.radians(deg) / 2)
    return tuple(s * a for a in axis) + (c,)


def test_frame_signs():
    pos, att = to_px4(lib, (1, 2, 3), (0, 0, 0, 1))
    assert pos == (2, 1, -3)                       # 3 m up -> z = -3 (down is +)
    assert abs(att[2] - math.radians(90)) < 1e-6   # nose on VRPN +X = PX4 east = yaw 90 deg
    _, att = to_px4(lib, (0, 0, 0), about((0, 0, 1), 30))
    assert abs(att[2] - math.radians(60)) < 1e-6   # nose turned left 30 deg -> yaw 90 - 30
    _, att = to_px4(lib, (0, 0, 0), about((1, 0, 0), 20))
    assert abs(att[0] - math.radians(20)) < 1e-6   # left side up = right side down -> roll +
    _, att = to_px4(lib, (0, 0, 0), about((0, 1, 0), 10))
    assert abs(att[1] - math.radians(-10)) < 1e-6  # +10 deg about left axis = nose down -> pitch -
    _, att = to_px4(lib, (0, 0, 0), (0.0037, -0.0086, 0.6969, -0.7171))  # cde1302 on the floor
    assert abs(math.degrees(att[2]) - 178.5) < 0.5 and abs(att[0]) < 0.03 and abs(att[1]) < 0.03


def test_conversion_matches_reference():
    rng = random.Random(1)
    for _ in range(2000):
        q = [rng.gauss(0, 1) for _ in range(4)]
        n = math.sqrt(sum(v * v for v in q))
        q = tuple(v / n for v in q)
        p = tuple(rng.uniform(-5, 5) for _ in range(3))
        (pos, att), (rpos, ratt) = to_px4(lib, p, q), ref_to_px4(p, q)
        assert all(abs(a - b) < 1e-5 for a, b in zip(pos, rpos))
        if abs(abs(ratt[1]) - math.pi / 2) < 1e-2:
            continue  # gimbal lock: roll/yaw split is arbitrary
        assert all(abs(math.remainder(a - b, 2 * math.pi)) < 1e-4 for a, b in zip(att, ratt)), (q, att, ratt)


def test_mavlink_decodes_in_pymavlink():
    try:
        from pymavlink.dialects.v20 import common as mavlink2
    except ImportError:
        print("  skipped: pip install pymavlink")
        return
    buf = C.create_string_buffer(129)
    n = lib.mav_vision_pack(buf, 7, 1, 197, 123456789, F3(1.5, -2.25, -0.5), F3(0.1, -0.2, 3.0))
    m = mavlink2.MAVLink(None).parse_buffer(buf.raw[:n])[0]  # raises on a bad CRC
    assert m.get_type() == "VISION_POSITION_ESTIMATE"
    assert (m.get_srcSystem(), m.get_srcComponent(), m.get_seq()) == (1, 197, 7)
    assert m.usec == 123456789 and (m.x, m.y, m.z) == (1.5, -2.25, -0.5)
    assert all(abs(a - b) < 1e-6 for a, b in zip((m.roll, m.pitch, m.yaw), (0.1, -0.2, 3.0)))
    assert all(math.isnan(c) for c in m.covariance) and m.reset_counter == 0

    n = lib.mav_statustext_pack(buf, 8, 1, 197, 4, b"Mocap: no VRPN from Motive 192.168.1.2")
    m = mavlink2.MAVLink(None).parse_buffer(buf.raw[:n])[0]
    assert m.get_type() == "STATUSTEXT" and m.severity == 4 and m.text == "Mocap: no VRPN from Motive 192.168.1.2"
    n = lib.mav_statustext_pack(buf, 9, 1, 197, 6, b"x" * 80)  # cut to 50 chars
    assert mavlink2.MAVLink(None).parse_buffer(buf.raw[:n])[0].text == "x" * 50


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
