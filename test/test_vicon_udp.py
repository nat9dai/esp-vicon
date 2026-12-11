"""Host checks for main/vicon_udp.c. Run: python3 test/test_vicon_udp.py (or pytest). Needs a C compiler."""
import ctypes as C
import math
import os
import random
import struct
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "laptop"))
from vicon_bridge import vicon_to_px4 as py_vicon_to_px4  # noqa: E402  reference maths

_tmp = tempfile.mkdtemp()
_so = os.path.join(_tmp, "libvicon_udp.so")
subprocess.check_call(["cc", "-shared", "-fPIC", "-O2", "-Wall", "-Werror", "-o", _so,
                       os.path.join(ROOT, "main", "vicon_udp.c"), "-lm"])
lib = C.CDLL(_so)
D6, F3 = C.c_double * 6, C.c_float * 3
lib.vicon_find.argtypes = [C.c_char_p, C.c_size_t, C.c_char_p, D6]
lib.vicon_names.argtypes = [C.c_char_p, C.c_size_t, C.c_char_p, C.c_size_t]
lib.vicon_to_px4.argtypes = [D6, F3, F3]
lib.mav_vision_pack.argtypes = [C.c_char_p, C.c_uint8, C.c_uint8, C.c_uint8, C.c_uint64, F3, F3]
lib.mav_vision_pack.restype = C.c_size_t
NOT_FOUND, OCCLUDED, OK = 0, 1, 2


def packet(items, frame=1234):
    """items: [(name, (tx, ty, tz) mm, (rx, ry, rz) rad)] -> Tracker UDP Object Stream bytes."""
    b = struct.pack("<IB", frame, len(items))
    for name, t, r in items:
        b += struct.pack("<BH24s6d", 0, 72, name.encode(), *t, *r)
    return b


def find(pkt, name):
    pose = D6()
    return lib.vicon_find(pkt, len(pkt), name.encode(), pose), tuple(pose)


def euler_xyz(q):
    """Quaternion (w, x, y, z) -> Vicon Euler XYZ (a, b, c) with R = Rx(a) Ry(b) Rz(c)."""
    w, x, y, z = q
    r00, r01, r02 = 1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)
    r12, r22 = 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)
    return math.atan2(-r12, r22), math.asin(max(-1, min(1, r02))), math.atan2(-r01, r00)


def test_finds_object_among_others():
    pkt = packet([("wand", (1, 2, 3), (0, 0, 0)), ("cde1302", (100, -200, 300), (0.1, -0.2, 0.3))])
    r, pose = find(pkt, "cde1302")
    assert r == OK and pose == (100, -200, 300, 0.1, -0.2, 0.3)


def test_name_must_match_exactly():
    pkt = packet([("cde1302", (1, 2, 3), (0, 0, 0))])
    assert find(pkt, "cde130")[0] == NOT_FOUND
    assert find(pkt, "CDE1302")[0] == NOT_FOUND
    assert find(pkt, "cde13022")[0] == NOT_FOUND


def test_all_zero_pose_is_occluded():
    assert find(packet([("cde1302", (0, 0, 0), (0, 0, 0))]), "cde1302")[0] == OCCLUDED


def test_truncated_or_junk_packets_are_safe():
    pkt = packet([("wand", (1, 2, 3), (0, 0, 0)), ("cde1302", (1, 2, 3), (0, 0, 0))])
    for n in range(len(pkt)):  # every cut: never a pose from a partial item, never a crash
        assert find(pkt[:n], "cde1302")[0] == NOT_FOUND
    assert find(bytes(3), "cde1302")[0] == NOT_FOUND
    assert find(struct.pack("<IB", 0, 255), "cde1302")[0] == NOT_FOUND  # claims 255 items, has none


def test_names_for_the_not_found_log():
    pkt = packet([("wand", (1, 2, 3), (0, 0, 0)), ("drone22", (1, 2, 3), (0, 0, 0))])
    out = C.create_string_buffer(64)
    lib.vicon_names(pkt, len(pkt), out, 64)
    assert out.value == b"wand, drone22"


def test_conversion_matches_laptop_script():
    rng = random.Random(1)
    for _ in range(2000):
        q = [rng.gauss(0, 1) for _ in range(4)]
        n = math.sqrt(sum(v * v for v in q))
        q = [v / n for v in q]
        t = [rng.uniform(-5000, 5000) for _ in range(3)]
        pos, att = F3(), F3()
        lib.vicon_to_px4(D6(*t, *euler_xyz(q)), pos, att)
        (px, py, pz), (roll, pitch, yaw) = py_vicon_to_px4(t, q)
        assert all(abs(a - b) < 1e-4 for a, b in zip(pos, (px, py, pz)))
        if abs(abs(pitch) - math.pi / 2) < 1e-2:
            continue  # gimbal lock: roll/yaw split is arbitrary
        for a, b in zip(att, (roll, pitch, yaw)):
            assert abs(math.remainder(a - b, 2 * math.pi)) < 1e-4, (q, list(att), (roll, pitch, yaw))


def test_mavlink_bytes_decode_in_pymavlink():
    try:
        from pymavlink.dialects.v20 import common as mavlink2
    except ImportError:
        print("  skipped: pip install pymavlink")
        return
    buf = C.create_string_buffer(129)
    n = lib.mav_vision_pack(buf, 7, 1, 197, 123456789, F3(1.5, -2.25, -0.5), F3(0.1, -0.2, 3.0))
    msgs = mavlink2.MAVLink(None).parse_buffer(buf.raw[:n])  # raises on a bad CRC
    assert msgs and len(msgs) == 1
    m = msgs[0]
    assert m.get_type() == "VISION_POSITION_ESTIMATE"
    assert (m.get_srcSystem(), m.get_srcComponent(), m.get_seq()) == (1, 197, 7)
    assert m.usec == 123456789 and (m.x, m.y, m.z) == (1.5, -2.25, -0.5)
    assert all(abs(a - b) < 1e-6 for a, b in zip((m.roll, m.pitch, m.yaw), (0.1, -0.2, 3.0)))
    assert all(math.isnan(c) for c in m.covariance) and m.reset_counter == 0


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
