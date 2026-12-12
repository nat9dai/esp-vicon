#!/usr/bin/env python3
"""Fly a circle around the mocap origin in PX4 offboard mode, from the laptop.

Type a command, then Enter:
  ttt  arm, climb to 1.2 m in place, then fly to the origin (0, 0) and hover
  ccc  fly to (R, 0), then circle the origin (clockwise seen from above)
  lll  brake hard, fly back to the origin, descend and disarm (all in offboard, heading held)
Ctrl+C hands over to PX4 Land where the drone is. Switching mode on the RC takes over at once.

    python3 laptop/circle.py --speed 1.0 [--radius 1.5] [--lead 0.07]

MAVLink goes to PX4 through the ESP32; PX4's replies arrive on UDP 14540, so QGC (14550) can stay open.
Moves use min-jerk curves like realflight_ws offboard_state_machine (peak 0.8 m/s, at least 3 s).
"""
import argparse
import collections
import math
import queue
import sys
import threading
import time

import numpy as np

ALT = 1.2          # m above the mocap origin
MOVE_SPEED = 0.8   # m/s, peak speed of takeoff and goto moves
MIN_MOVE = 3.0     # s, shortest move
ACCEL = 0.5        # m/s^2, circle and descent speed-up
STOP_ACCEL = 4.0   # m/s^2, braking after lll: 3 m/s stops in 0.75 s and 1.1 m
LAND_SPEED = 0.3   # m/s, descent speed (offboard_state_machine landing_max_vel)
FALLBACK = 5.0     # s with the setpoint below the floor and no touchdown before handing over to PX4 Land
LEAD = 0.07        # s, setpoints run ahead by PX4's tracking lag (measured 2026-12-12, MPC_XY_P 1.3)
TOL = 0.1          # m, close enough to a move's end
RATE = 50          # Hz, setpoint stream
MAX_RADIUS, MAX_SPEED = 1.75, 3.0


def move_time(p0, p1, speed=MOVE_SPEED):
    """Duration of a rest-to-rest move whose peak speed is speed (min-jerk peak = 1.875 d / T)."""
    return max(1.875 * np.linalg.norm(p1 - p0) / speed, MIN_MOVE)


def min_jerk(p0, p1, T, t):
    """Position, velocity and acceleration at time t of a rest-to-rest move p0 -> p1 taking T s."""
    s, d = min(max(t / T, 0.0), 1.0), p1 - p0
    return (p0 + d * (10 * s**3 - 15 * s**4 + 6 * s**5),
            d / T * (30 * s**2 - 60 * s**3 + 30 * s**4),
            d / T**2 * (60 * s - 180 * s**2 + 120 * s**3))


class Circle:
    """Circle around the origin (NED), starting at rest at (R, 0); speeds up at ACCEL, stops at STOP_ACCEL."""

    def __init__(self, radius, speed, z):
        self.r, self.z, self.target, self.v, self.theta, self.accel = radius, z, speed, 0.0, 0.0, ACCEL

    def stop(self):
        self.target, self.accel = 0.0, STOP_ACCEL

    @property
    def done(self):
        return self.target == 0.0 and self.v == 0.0

    def step(self, dt):
        """Advance dt s. Returns position, velocity and acceleration (m, m/s, m/s^2, NED)."""
        v0 = self.v
        self.v += min(max(self.target - self.v, -self.accel * dt), self.accel * dt)
        self.theta += (v0 + self.v) / 2 * dt / self.r
        a_t = (self.v - v0) / dt if dt > 0 else 0.0
        c, s = math.cos(self.theta), math.sin(self.theta)
        radial, tangent = np.array([c, s, 0.0]), np.array([-s, c, 0.0])
        return (self.r * radial + [0.0, 0.0, self.z], self.v * tangent,
                a_t * tangent - self.v**2 / self.r * radial)


class Line:
    """Straight path from p0 whose velocity goes from v0 to v1 at accel, then stays v1: braking, and the descent."""

    def __init__(self, p0, v0, v1, accel):
        self.p, self.v, self.v1, self.accel = np.array(p0, float), np.array(v0, float), np.array(v1, float), accel

    @property
    def done(self):
        return np.array_equal(self.v, self.v1)

    def step(self, dt):
        """Advance dt s. Returns position, velocity and acceleration (m, m/s, m/s^2, NED)."""
        v0, dv = self.v, self.v1 - self.v
        n = np.linalg.norm(dv)
        self.v = self.v1.copy() if n <= self.accel * dt + 1e-9 else v0 + dv * (self.accel * dt / n)
        self.p = self.p + (v0 + self.v) / 2 * dt
        return self.p.copy(), self.v.copy(), (self.v - v0) / dt if dt > 0 else np.zeros(3)


class Mission:
    """IDLE -ttt-> ARMING -> TAKEOFF -> GOTO -> HOVER -ccc-> GOTO -> CIRCLE; lll from any of those -> STOP -> GOTO -> LANDING -> IDLE.

    update() runs at RATE. It returns the setpoint (pos, vel, acc), or None for "send nothing",
    and the requests for main() to send, in order: "offboard", "arm", "disarm", "land".
    Every setpoint is taken lead s ahead, so the drone, lagging by about that much, lands on the path.
    """

    def __init__(self, radius, speed, lead=LEAD):
        self.radius, self.speed, self.lead, self.state, self.t = radius, speed, lead, "IDLE", 0.0

    def _move(self, t, p1, state, then, speed=MOVE_SPEED):
        p1 = np.array(p1, float)
        self.seg, self.state, self.then = (self.sp, p1, move_time(self.sp, p1, speed), t), state, then

    def _hover(self, t):
        self.state = "HOVER"

    def _circle(self, t):
        self.state, self.path = "CIRCLE", Circle(self.radius, self.speed, -ALT)
        self.path.step(self.lead)

    def _land(self, t):
        # Descend in offboard (PX4 Land mode briefly aims the nose north on entry and yaws the drone), and keep
        # sinking below the floor: PX4 only detects touchdown while the setpoint still asks to go down.
        self.state, self.path = "LANDING", Line(self.sp, np.zeros(3), [0.0, 0.0, LAND_SPEED], ACCEL)
        self.path.step(self.lead)
        self.t_req, self.t_floor, self.fallback = -math.inf, None, False

    def update(self, t, pos, armed, offboard, cmd=None, landed=False):
        dt, self.t = t - self.t, t
        commanding = self.state not in ("IDLE", "ARMING") and not (self.state == "LANDING" and self.fallback)
        if commanding and not (armed and offboard):
            self.state = "IDLE"  # the pilot switched mode, or it disarmed: stop commanding at once

        if self.state == "IDLE":
            if cmd != "ttt":
                return None, ()
            self.state, self.sp, self.vel, self.t0, self.t_req = "ARMING", np.array(pos, float), np.zeros(3), t, -math.inf

        if self.state == "ARMING":
            if cmd == "lll":
                self.state = "IDLE"
                return None, ()
            if armed and offboard:
                self._move(t, [*self.sp[:2], -ALT], "TAKEOFF", lambda t: self._move(t, [0.0, 0.0, -ALT], "GOTO", self._hover))
            elif t - self.t0 >= 1.0 and t - self.t_req >= 1.0:  # PX4 wants setpoints streaming before offboard
                self.t_req = t
                return (self.sp, np.zeros(3), np.zeros(3)), ("offboard", "arm")
            if self.state == "ARMING":
                return (self.sp, np.zeros(3), np.zeros(3)), ()

        if self.state == "LANDING":
            if self.fallback:  # PX4 Land mode has it
                if not armed:
                    self.state = "IDLE"
                elif t - self.t_req >= 1.0:
                    self.t_req = t
                    return None, ("land",)
                return None, ()
            sp, acts = self.path.step(dt), ()
            if landed and t - self.t_req >= 1.0:
                self.t_req, acts = t, ("disarm",)
            elif not landed and sp[0][2] >= 0.0:  # the setpoint is below the floor (mocap z = 0)
                self.t_floor = t if self.t_floor is None else self.t_floor
                if t - self.t_floor >= FALLBACK:  # no touchdown seen: let PX4 Land finish it
                    self.fallback, self.t_req = True, t
                    return None, ("land",)
            return sp, acts

        if cmd == "lll" and (self.state in ("TAKEOFF", "HOVER", "CIRCLE") or (self.state == "GOTO" and self.then != self._land)):
            if self.state == "CIRCLE":
                self.path.stop()  # brakes along the circle, so it stays over the flown area
            else:  # brakes straight on from the last setpoint
                self.path = Line(self.sp, self.vel, np.zeros(3), STOP_ACCEL)
            self.state = "STOP"
        elif self.state == "HOVER" and cmd == "ccc":
            self._move(t, [self.radius, 0.0, -ALT], "GOTO", self._circle)

        if self.state in ("CIRCLE", "STOP"):
            sp = self.path.step(dt)
            self.sp, self.vel = sp[0], sp[1]
            if self.state == "STOP" and self.path.done and np.linalg.norm(np.asarray(pos) - self.sp) < TOL:
                self._move(t, [0.0, 0.0, -ALT], "GOTO", self._land)  # settled where it stopped: now home
            return sp, ()
        if self.state == "HOVER":
            return (self.sp, np.zeros(3), np.zeros(3)), ()

        p0, p1, T, t0 = self.seg
        sp = min_jerk(p0, p1, T, t - t0 + self.lead)
        self.sp, self.vel = sp[0], sp[1]  # where lll brakes from
        if t - t0 + self.lead >= T and np.linalg.norm(np.asarray(pos) - p1) < TOL:
            self.then(t)
        return sp, ()


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--speed", type=float, required=True, help=f"circle speed, m/s (max {MAX_SPEED})")
    p.add_argument("--radius", type=float, default=1.5, help=f"circle radius, m (max {MAX_RADIUS})")
    p.add_argument("--lead", type=float, default=LEAD, help=f"s, setpoints run this far ahead (default {LEAD}; re-measure after retuning)")
    p.add_argument("--port", type=int, default=14540, help="UDP port the ESP32 sends PX4's messages to")
    a = p.parse_args(argv)
    if not 0 < a.speed <= MAX_SPEED:
        p.error(f"--speed must be above 0 and at most {MAX_SPEED} m/s")
    if not 0 < a.radius <= MAX_RADIUS:
        p.error(f"--radius must be above 0 and at most {MAX_RADIUS} m")
    if not 0 <= a.lead <= 0.5:
        p.error("--lead must be between 0 and 0.5 s")
    return a


def main():
    a = parse_args()
    from pymavlink import mavutil
    mav = mavutil.mavlink_connection(f"udpin:0.0.0.0:{a.port}", source_system=254, source_component=191)
    if not mav.wait_heartbeat(timeout=5):
        sys.exit(f"No PX4 heartbeat on UDP {a.port}. Is the drone on, and its ESP32 firmware new enough to send here?")
    M = mavutil.mavlink
    cmd_long = lambda c, *p: mav.mav.command_long_send(mav.target_system, mav.target_component, c, 0, *p, *[0] * (7 - len(p)))
    cmd_long(M.MAV_CMD_SET_MESSAGE_INTERVAL, M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 1e6 / RATE)
    send = {"offboard": lambda: cmd_long(M.MAV_CMD_DO_SET_MODE, 1, 6),     # PX4 main mode 6 = OFFBOARD
            "arm": lambda: cmd_long(M.MAV_CMD_COMPONENT_ARM_DISARM, 1),
            "disarm": lambda: cmd_long(M.MAV_CMD_COMPONENT_ARM_DISARM, 0),
            "land": lambda: cmd_long(M.MAV_CMD_DO_SET_MODE, 1, 4, 6)}      # AUTO.LAND

    cmds = queue.Queue()
    threading.Thread(target=lambda: [cmds.put(line.strip()) for line in sys.stdin], daemon=True).start()
    m = Mission(a.radius, a.speed, a.lead)
    pos, yaw, hold_yaw, armed, offboard, landed, last_print = None, 0.0, 0.0, False, False, False, 0.0
    sent = collections.deque(maxlen=RATE)  # last second of (time, setpoint position)
    print(f"Connected to PX4. Circle R={a.radius} m at {a.speed} m/s.  ttt: take off   ccc: circle   lll: land")
    t_next = time.monotonic()
    try:
        while True:
            while (msg := mav.recv_match(blocking=False)) is not None:
                kind = msg.get_type()
                if kind == "LOCAL_POSITION_NED":
                    pos = np.array([msg.x, msg.y, msg.z])
                elif kind == "ATTITUDE":
                    yaw = msg.yaw
                elif kind == "HEARTBEAT" and (msg.get_srcSystem(), msg.get_srcComponent()) == (mav.target_system, 1):
                    armed, offboard = bool(msg.base_mode & 128), (msg.custom_mode >> 16) & 0xFF == 6
                elif kind == "EXTENDED_SYS_STATE":
                    landed = msg.landed_state == M.MAV_LANDED_STATE_ON_GROUND
                elif kind == "STATUSTEXT" and msg.get_srcComponent() == 1:
                    print(f"PX4: {msg.text}")
                elif kind == "COMMAND_ACK" and msg.result not in (0, 5):  # 5 = in progress
                    print(f"PX4 refused command {msg.command} (result {msg.result})")
            cmd = None if cmds.empty() else cmds.get()
            if cmd and cmd not in ("ttt", "ccc", "lll"):
                print("commands: ttt, ccc, lll")
            if pos is not None:
                before = m.state
                sp, actions = m.update(time.monotonic(), pos, armed, offboard, cmd, landed)
                if before != m.state:
                    print(f"{before} -> {m.state}")
                    hold_yaw = yaw if m.state == "ARMING" else hold_yaw  # keep the heading it took off with
                for act in actions:
                    send[act]()
                if sp is not None:
                    p, v, acc = sp
                    sent.append((time.monotonic(), p))
                    mav.mav.set_position_target_local_ned_send(
                        int(time.monotonic() * 1000) & 0xFFFFFFFF, mav.target_system, mav.target_component,
                        M.MAV_FRAME_LOCAL_NED, 0b100000000000, *p, *v, *acc, hold_yaw, 0)  # all but yaw rate
                    if m.state == "CIRCLE" and time.monotonic() - last_print >= 1.0:
                        last_print = time.monotonic()
                        # Setpoints run lead s ahead, so the one sent lead s ago is where it should be now.
                        ref = next((q for tq, q in reversed(sent) if tq <= time.monotonic() - a.lead), p)
                        print(f"  tracking error {np.linalg.norm(pos - ref) * 100:.0f} cm")
            t_next += 1 / RATE
            time.sleep(max(0.0, t_next - time.monotonic()))
    except KeyboardInterrupt:
        if armed and m.state != "IDLE":
            send["land"]()
            print("\nLanding where it is.")


if __name__ == "__main__":
    main()
