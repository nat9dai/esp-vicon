"""Checks for circle.py without a drone. Run: python3 laptop/test_circle.py (or pytest)."""
import contextlib
import copy
import io
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from circle import Circle, Line, Mission, min_jerk, move_time, parse_args  # noqa: E402

DT = 0.02  # s, the script's 50 Hz loop


def test_move_starts_and_ends_at_rest():
    p0, p1 = np.array([0.0, 0.0, 0.0]), np.array([2.0, -1.0, -1.2])
    pos, vel, acc = min_jerk(p0, p1, 4.0, 0.0)
    assert np.allclose(pos, p0) and np.allclose(vel, 0) and np.allclose(acc, 0)
    pos, vel, acc = min_jerk(p0, p1, 4.0, 4.0)
    assert np.allclose(pos, p1) and np.allclose(vel, 0) and np.allclose(acc, 0)
    assert np.allclose(min_jerk(p0, p1, 4.0, 9.0)[0], p1)  # holds the end after T
    assert np.allclose(min_jerk(p0, p1, 4.0, 2.0)[0], [1.0, -0.5, -0.6])  # halfway at T/2


def test_move_peak_speed_is_the_limit():
    # A 3 m move at 0.8 m/s: min-jerk peak speed is 1.875 d / T, so T = 1.875 * 3 / 0.8 = 7.03 s.
    p0, p1 = np.zeros(3), np.array([3.0, 0.0, 0.0])
    T = move_time(p0, p1)
    assert abs(T - 7.03125) < 1e-9
    peak = max(np.linalg.norm(min_jerk(p0, p1, T, t)[1]) for t in np.arange(0, T, DT))
    assert abs(peak - 0.8) < 1e-3
    assert move_time(p0, np.array([0.1, 0, 0])) == 3.0  # short moves still take 3 s


def test_circle_ramps_up_then_holds_speed_on_the_radius():
    c = Circle(radius=1.5, speed=1.0, z=-1.2)
    pos, vel, _ = c.step(0.0)
    assert np.allclose(pos, [1.5, 0, -1.2]) and np.allclose(vel, 0)  # starts at rest at (R, 0)
    for _ in range(int(1.0 / DT)):
        pos, vel, acc = c.step(DT)
    assert abs(np.linalg.norm(vel) - 0.5) < 0.02  # 0.5 m/s^2 ramp: 0.5 m/s after 1 s
    for _ in range(int(3.0 / DT)):
        pos, vel, acc = c.step(DT)
    assert abs(np.linalg.norm(pos[:2]) - 1.5) < 1e-9 and pos[2] == -1.2
    assert abs(np.linalg.norm(vel) - 1.0) < 1e-9
    assert abs(np.linalg.norm(acc) - 1.0 / 1.5) < 1e-9          # v^2 / R, pointing at the centre
    assert np.allclose(acc[:2] / np.linalg.norm(acc[:2]), -pos[:2] / 1.5)


def test_circle_feedforward_matches_its_own_motion():
    c = Circle(radius=1.2, speed=1.5, z=-1.2)
    prev = c.step(0.0)
    for _ in range(int(6.0 / DT)):  # covers the ramp and steady flight
        cur = c.step(DT)
        assert np.allclose((cur[0] - prev[0]) / DT, (cur[1] + prev[1]) / 2, atol=2e-3)
        assert np.allclose((cur[1] - prev[1]) / DT, cur[2], atol=0.05)  # misses the 0.5 ramp or 1.9 centripetal
        prev = cur


def test_circle_stop_slows_to_rest_without_leaving_the_circle():
    c = Circle(radius=1.75, speed=2.0, z=-1.2)
    for _ in range(int(5.0 / DT)):
        c.step(DT)
    c.stop()
    steps = 0
    while not c.done:
        pos, vel, _ = c.step(DT)
        assert abs(np.linalg.norm(pos[:2]) - 1.75) < 1e-9
        steps += 1
    assert np.allclose(vel, 0)
    assert abs(steps * DT - 2.0 / 4.0) < 0.03  # stops at 4 m/s^2: 2 m/s takes 0.5 s


def test_line_brakes_straight_to_rest():
    b = Line([1.0, 2.0, -1.2], [0.8, 0.0, 0.0], [0.0, 0.0, 0.0], 4.0)
    steps, prev = 0, np.array([1.0, 2.0, -1.2])
    while not b.done:
        pos, vel, acc = b.step(DT)
        assert np.allclose(pos[1:], [2.0, -1.2]) and pos[0] >= prev[0]   # straight on, never backwards
        assert np.allclose(acc, [-4.0, 0, 0])
        prev, steps = pos, steps + 1
    assert np.allclose(vel, 0) and abs(steps * DT - 0.2) < 1e-9            # 0.8 m/s at 4 m/s^2: 0.2 s
    assert abs(pos[0] - 1.08) < 1e-9                                       # v^2 / 2a = 8 cm
    assert np.allclose(b.step(DT)[0], pos)                                 # then holds


class FakeDrone:
    """Follows every setpoint exactly (never below the floor, z = 0) and obeys mode/arm/disarm/land requests.

    Like PX4 1.15's land detector, it reports touchdown only after 1 s on the floor with a descent of at
    least 0.092 m/s (1.1 * LNDMC_Z_VEL_MAX) still commanded.
    """

    def __init__(self, pos, detects_landing=True):
        self.pos, self.armed, self.offboard, self.landing = np.array(pos, float), False, False, False
        self.detects_landing, self.pushed = detects_landing, 0.0

    @property
    def landed(self):
        return self.detects_landing and self.pushed >= 1.0

    def apply(self, setpoint, actions):
        for act in actions:  # in the order sent, like PX4: arming before offboard is refused
            if act == "offboard":
                self.offboard = True
            elif act == "arm" and self.offboard:
                self.armed = True
            elif act == "land":
                self.offboard, self.landing = False, True
            elif act == "disarm" and self.landed:
                self.armed = False
        if self.landing:
            self.pos[2] = min(self.pos[2] + 0.7 * DT, 0.0)
            self.armed = self.pos[2] < 0.0
        elif setpoint is not None and self.armed:
            self.pos = setpoint[0].copy()
            self.pos[2] = min(self.pos[2], 0.0)
            pushed = self.pos[2] >= 0.0 and setpoint[1][2] >= 0.092
            self.pushed = self.pushed + DT if pushed else 0.0


def fly(mission, drone, t, seconds, cmd=None, log=None):
    """Run the loop; returns the time and every setpoint position sent. log collects (t, state, sp, actions)."""
    sent = []
    for i in range(int(seconds / DT)):
        sp, actions = mission.update(t, drone.pos, drone.armed, drone.offboard, cmd if i == 0 else None, drone.landed)
        drone.apply(sp, actions)
        if sp is not None:
            sent.append(sp[0].copy())
        if log is not None:
            log.append((t, mission.state, None if sp is None else sp[0].copy(), tuple(actions)))
        t += DT
    return t, sent


def test_full_flight_takeoff_circle_land():
    drone = FakeDrone([0.4, -0.3, -0.04])  # on the floor, off the origin
    m = Mission(radius=1.5, speed=1.0)
    t, sent = fly(m, drone, 0.0, 30, "ttt")
    assert drone.armed and m.state == "HOVER"
    assert np.allclose(drone.pos, [0, 0, -1.2])
    climb = [p for p in sent if p[2] > -1.19]
    assert np.allclose([p[:2] for p in climb], [0.4, -0.3])  # climbs in place, then moves

    t, sent = fly(m, drone, t, 20, "ccc")
    assert m.state == "CIRCLE"
    radii = [np.linalg.norm(p[:2]) for p in sent]
    assert max(radii) <= 1.5 + 1e-9 and abs(radii[-1] - 1.5) < 1e-9
    assert all(abs(p[2] + 1.2) < 1e-9 for p in sent)

    t, _ = fly(m, drone, t, 30, "lll")
    assert m.state == "IDLE" and not drone.armed
    assert np.allclose(drone.pos, 0, atol=1e-6)  # landed at the origin


def test_lll_on_a_fast_circle_brakes_along_it_then_returns_to_the_origin_and_lands():
    drone, log = FakeDrone([0, 0, -0.04]), []
    m = Mission(radius=1.5, speed=3.0)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    t, sent = fly(m, drone, t, 15, "ccc")
    fly(m, drone, t, 30, "lll", log)
    states = [st for _, st, _, _ in log]
    stop = [sp for _, st, sp, _ in log if st == "STOP"]
    home = [sp for _, st, sp, _ in log if st == "GOTO"]                    # the first is the last brake step
    assert states.index("GOTO") == len(stop)                               # STOP, then GOTO, nothing between
    spot = home[0]
    assert all(abs(np.linalg.norm(sp[:2]) - 1.5) < 1e-9 for sp in stop + [spot])  # brakes on the circle
    assert (len(stop) + 1) * DT <= 3.0 / 4.0 + 2 * DT                      # 3 m/s at 4 m/s^2: 0.75 s
    assert np.linalg.norm(spot[:2] - sent[-1][:2]) <= 3.0**2 / (2 * 4.0)   # within 1.125 m of where lll came
    assert all(np.linalg.norm(sp[:2]) <= 1.5 + 1e-9 for sp in home)        # then straight in, no overshoot
    land = [sp for _, st, sp, _ in log if st == "LANDING" and sp is not None][1:]
    assert land and all(np.allclose(sp[:2], 0) for sp in land)              # straight down at the origin
    assert m.state == "IDLE" and not drone.armed


def test_commands_out_of_order_do_nothing():
    drone = FakeDrone([0, 0, -0.04])
    m = Mission(radius=1.5, speed=1.0)
    for cmd in ("ccc", "lll"):
        sp, actions = m.update(0.0, drone.pos, False, False, cmd)
        assert sp is None and not actions and m.state == "IDLE"
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    fly(m, drone, t, 1, "ttt")  # already flying: ignored
    assert m.state == "HOVER"


def test_pilot_taking_over_stops_the_script():
    drone = FakeDrone([0, 0, -0.04])
    m = Mission(radius=1.5, speed=1.0)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    t, _ = fly(m, drone, t, 10, "ccc")
    drone.offboard = False  # pilot switched mode on the RC
    sp, actions = m.update(t, drone.pos, drone.armed, drone.offboard, None)
    assert sp is None and not actions and m.state == "IDLE"


def test_offboard_is_requested_after_a_second_of_setpoints_then_once_a_second():
    m = Mission(radius=1.5, speed=1.0)
    requests = []
    for i in range(int(3.5 / DT)):  # PX4 refuses: the drone stays disarmed
        sp, actions = m.update(i * DT, np.array([0, 0, -0.04]), False, False, "ttt" if i == 0 else None)
        assert sp is not None  # PX4 rejects offboard unless setpoints already stream
        if actions:
            assert list(actions) == ["offboard", "arm"]  # PX4 refuses to arm for offboard before the mode switch
            requests.append(i * DT)
    assert len(requests) == 3 and np.allclose(requests, [1.0, 2.0, 3.0], atol=0.03), requests


def test_lll_mid_move_brakes_from_where_the_setpoint_is_and_lands_there():
    drone = FakeDrone([0, 0, -0.04])
    m = Mission(radius=1.5, speed=1.0)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    t, sent = fly(m, drone, t, 2.0, "ccc")  # about halfway to (1.5, 0), near its 0.8 m/s peak
    assert sent[-1][0] > 0.5 and m.state == "GOTO"
    t, after = fly(m, drone, t, 30, "lll")
    v = (sent[-1] - sent[-2]) / DT
    assert np.linalg.norm(after[0] - (sent[-1] + v * DT)) < 0.01          # carries on smoothly, no jump
    assert max(p[0] for p in after) <= sent[-1][0] + 0.8**2 / (2 * 4.0) + 0.01  # stops within 8 cm
    assert m.state == "IDLE" and not drone.armed and np.allclose(drone.pos, 0, atol=1e-6)


def test_lll_again_on_the_way_home_changes_nothing():
    drone = FakeDrone([0, 0, -0.04])
    m = Mission(radius=1.5, speed=1.0)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    t, _ = fly(m, drone, t, 15, "ccc")
    t, _ = fly(m, drone, t, 1.0, "lll")
    assert m.state == "GOTO"
    n, twin = copy.deepcopy(m), copy.deepcopy(drone)
    _, once = fly(m, drone, t, 2.0)
    _, twice = fly(n, twin, t, 2.0, "lll")
    assert len(once) == 100 and np.allclose(once, twice)  # the return carries on as if lll came once


def test_moves_run_lead_seconds_ahead():
    # Climb from z=-0.04 to -1.2 is 1.16 m: its 3 s minimum applies, so with lead 0.1 it reaches -1.2 at 2.9 s.
    drone, log = FakeDrone([0, 0, -0.04]), []
    m = Mission(radius=1.5, speed=1.0, lead=0.1)
    fly(m, drone, 0.0, 6, "ttt", log)
    t0 = next(t for t, st, _, _ in log if st == "TAKEOFF")
    z_at = {round(t - t0, 2): sp[2] for t, st, sp, _ in log if sp is not None and t >= t0}
    assert z_at[2.9] == -1.2 and z_at[2.84] > -1.2 + 1e-6


def test_circle_runs_lead_seconds_ahead():
    drone, log = FakeDrone([0, 0, -0.04]), []
    m = Mission(radius=1.5, speed=1.0, lead=0.1)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    fly(m, drone, t, 15, "ccc", log)
    circ = [sp for _, st, sp, _ in log if st == "CIRCLE"][1:]   # the first CIRCLE tick still sends the move's end
    ref = Circle(1.5, 1.0, -1.2)
    ref.step(0.1)
    for sp in circ:
        assert np.allclose(sp, ref.step(DT)[0], atol=1e-9)


def test_lll_lands_in_offboard_then_disarms_on_touchdown():
    drone, log = FakeDrone([0, 0, -0.04]), []
    m = Mission(radius=1.5, speed=1.0)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    fly(m, drone, t, 30, "lll", log)
    assert not any("land" in acts for *_, acts in log)          # never PX4 Land mode: it yaws on entry
    down = [(t, sp) for t, st, sp, _ in log if st == "LANDING" and sp is not None]
    assert down and all(np.allclose(sp[:2], 0) for _, sp in down)
    speeds = [abs(b[1][2] - a[1][2]) / DT for a, b in zip(down, down[1:])]
    assert max(speeds) <= 0.3 + 1e-3                            # descends no faster than 0.3 m/s
    assert any("disarm" in acts for *_, acts in log)
    assert m.state == "IDLE" and not drone.armed and np.allclose(drone.pos, [0, 0, 0], atol=1e-6)


def test_px4_land_is_the_fallback_when_touchdown_is_never_detected():
    drone, log = FakeDrone([0, 0, -0.04], detects_landing=False), []
    m = Mission(radius=1.5, speed=1.0)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    fly(m, drone, t, 30, "lll", log)
    land_t = [t for t, _, _, acts in log if "land" in acts]
    floor_t = min(t for t, st, sp, _ in log if st == "LANDING" and sp is not None and sp[2] >= 0.0)
    assert land_t and 4.95 < land_t[0] - floor_t < 5.05                    # 5 s after the setpoint passes the floor
    assert m.state == "IDLE" and not drone.armed


def test_pilot_taking_over_during_the_descent_stops_the_script():
    drone, log = FakeDrone([0, 0, -0.04], detects_landing=False), []
    m = Mission(radius=1.5, speed=1.0)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    t, _ = fly(m, drone, t, 5, "lll")                # into the descent
    assert m.state == "LANDING"
    drone.offboard = False                           # pilot switched mode on the RC
    fly(m, drone, t, 10, None, log)
    assert m.state == "IDLE" and not any(acts for *_, acts in log) and all(sp is None for _, _, sp, _ in log)

def test_pilot_taking_over_while_braking_stops_the_script():
    drone, log = FakeDrone([0, 0, -0.04]), []
    m = Mission(radius=1.5, speed=3.0)
    t, _ = fly(m, drone, 0.0, 30, "ttt")
    t, _ = fly(m, drone, t, 15, "ccc")
    t, _ = fly(m, drone, t, 0.2, "lll")
    assert m.state == "STOP"
    drone.offboard = False                           # pilot switched mode on the RC
    fly(m, drone, t, 2, None, log)
    assert m.state == "IDLE" and all(sp is None and not acts for _, _, sp, acts in log)


def test_cli_limits():
    a = parse_args(["--speed", "1.2"])
    assert a.speed == 1.2 and a.radius == 1.5 and a.lead == 0.07
    for bad in (["--speed", "0"], ["--speed", "4"], ["--speed", "1", "--radius", "1.8"],
                ["--speed", "1", "--lead", "-0.1"], ["--speed", "1", "--lead", "0.6"]):
        try:
            with contextlib.redirect_stderr(io.StringIO()):  # argparse prints the error
                parse_args(bad)
        except SystemExit:
            continue
        raise AssertionError(f"accepted {bad}")


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
