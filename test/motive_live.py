#!/usr/bin/env python3
"""Read Motive's VRPN exactly like the ESP32 does (same C code) and print the pose PX4 would get.

Run it from a laptop on the drone network, before flashing:
    python3 test/motive_live.py                       # Motive at 192.168.1.2, body cde1302
    python3 test/motive_live.py --motive 192.168.1.2 --body cde1302 --seconds 20
"""
import argparse
import ctypes as C
import math
import os
import socket
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mocap_lib import OK, STALE, Vrpn, load, to_px4  # noqa: E402


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--motive", default="192.168.1.2", help="Motive PC IP")
    p.add_argument("--body", default="cde1302", help="rigid body name in Motive")
    p.add_argument("--seconds", type=float, default=10)
    a = p.parse_args()
    lib = load()

    try:
        s = socket.create_connection((a.motive, 3883), timeout=3)
    except OSError as e:
        sys.exit(f"Cannot reach Motive's VRPN at {a.motive}:3883 ({e}). Is VRPN streaming on?")
    cookie = C.create_string_buffer(24)
    lib.vrpn_cookie(cookie)
    s.sendall(cookie.raw)
    buf = b""

    def fill(n):  # a timeout keeps what arrived, so a message is never half-consumed
        nonlocal buf
        while len(buf) < n:
            d = s.recv(65536)
            if not d:
                sys.exit("Motive closed the connection")
            buf += d

    def take(n):
        nonlocal buf
        fill(n)
        out, buf = buf[:n], buf[n:]
        return out

    s.settimeout(3)
    theirs = take(24)
    s.settimeout(0.5)
    print(f"server cookie {theirs[:19]!r}: {'ok' if lib.vrpn_cookie_ok(theirs) else 'NOT compatible'}")
    r = Vrpn(lib, a.body)
    ok = stale = 0
    t0 = last_print = time.time()
    while time.time() - t0 < a.seconds:
        try:
            fill(24)
            size = lib.vrpn_msg_size(buf[:24])
            if size == 0:
                sys.exit("corrupt VRPN header")
            res, pos, q = r.feed(take(size))
        except socket.timeout:
            continue  # Motive sends nothing while nothing is tracked
        ok += res == OK
        stale += res == STALE
        if res == OK and time.time() - last_print >= 0.5:
            (x, y, z), (roll, pitch, yaw) = to_px4(lib, pos, q)
            print(f"PX4: x={x:+.3f} y={y:+.3f} z={z:+.3f} m  roll={math.degrees(roll):+6.1f} "
                  f"pitch={math.degrees(pitch):+6.1f} yaw={math.degrees(yaw):+6.1f} deg")
            last_print = time.time()

    secs = time.time() - t0
    print(f"\nrigid bodies: {r.s.names.decode() or '(none)'}")
    if r.s.sender < 0:
        print(f"No rigid body '{a.body}' in Motive (names are case-sensitive).")
    elif ok == 0:
        print(f"Motive knows '{a.body}' but sent no poses: it is not tracked now (Motive paused, or markers hidden).")
    print(f"'{a.body}': {ok} fresh reports in {secs:.0f} s ({ok / secs:.0f} Hz), {stale} frozen")


if __name__ == "__main__":
    main()
