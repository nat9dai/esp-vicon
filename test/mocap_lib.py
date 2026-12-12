"""Compile main/mocap.c for this laptop and load it with ctypes (shared by the tests and motive_live.py)."""
import ctypes as C
import os
import struct
import subprocess
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
D3, D4, F3 = C.c_double * 3, C.c_double * 4, C.c_float * 3
NONE, STALE, OK = 0, 1, 2


class VrpnState(C.Structure):  # must match vrpn_state_t in main/mocap.h
    _fields_ = [("body", C.c_char_p), ("sender", C.c_int32), ("type", C.c_int32),
                ("names", C.c_char * 160), ("last", C.c_uint8 * 56)]


def load():
    so = os.path.join(tempfile.mkdtemp(), "libmocap.so")
    subprocess.check_call(["cc", "-shared", "-fPIC", "-O2", "-Wall", "-Wextra", "-Werror", "-o", so,
                           os.path.join(ROOT, "main", "mocap.c"), "-lm"])
    lib = C.CDLL(so)
    lib.vrpn_cookie.argtypes = [C.c_char_p]
    lib.vrpn_cookie_ok.argtypes = [C.c_char_p]
    lib.vrpn_cookie_ok.restype = C.c_bool
    lib.vrpn_msg_size.argtypes = [C.c_char_p]
    lib.vrpn_msg_size.restype = C.c_size_t
    lib.vrpn_init.argtypes = [C.POINTER(VrpnState), C.c_char_p]
    lib.vrpn_feed.argtypes = [C.POINTER(VrpnState), C.c_char_p, C.c_size_t, D3, D4]
    lib.enu_to_px4.argtypes = [D3, D4, F3, F3]
    lib.mav_vision_pack.argtypes = [C.c_char_p, C.c_uint8, C.c_uint8, C.c_uint8, C.c_uint64, F3, F3]
    lib.mav_vision_pack.restype = C.c_size_t
    lib.mav_statustext_pack.argtypes = [C.c_char_p, C.c_uint8, C.c_uint8, C.c_uint8, C.c_uint8, C.c_char_p]
    lib.mav_statustext_pack.restype = C.c_size_t
    return lib


class Vrpn:
    """The ESP32's VRPN reader state, driven from Python."""

    def __init__(self, lib, body):
        self.lib, self._body = lib, body.encode()  # keep the name alive for the C pointer
        self.s = VrpnState()
        lib.vrpn_init(C.byref(self.s), self._body)

    def feed(self, msg):
        pos, q = D3(), D4()
        r = self.lib.vrpn_feed(C.byref(self.s), msg, len(msg), pos, q)
        return r, tuple(pos), tuple(q)


def to_px4(lib, pos, q):
    p, att = F3(), F3()
    lib.enu_to_px4(D3(*pos), D4(*q), p, att)
    return tuple(p), tuple(att)


def vrpn_msg(sender, mtype, body):
    """One VRPN message as Motive sends it: big-endian header, body, zero padding to 8."""
    return struct.pack(">IIIiiI", 24 + len(body), 0, 0, sender, mtype, 0) + body + bytes(-len(body) % 8)


def vrpn_desc(kind, ident, name):
    """kind -1 names a sender, -2 names a message type."""
    return vrpn_msg(ident, kind, struct.pack(">i", len(name) + 1) + name.encode() + b"\0")


def vrpn_pos_quat(sender, mtype, pos, q, sensor=0):
    return vrpn_msg(sender, mtype, struct.pack(">ii7d", sensor, sensor, *pos, *q))
