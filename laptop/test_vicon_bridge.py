"""Frame-conversion checks. Run: python3 test_vicon_bridge.py (or pytest)."""
import math

from vicon_bridge import vicon_to_px4

S = math.sqrt(0.5)  # sin/cos of 45 deg


def close(a, b):
    return all(abs(x - y) < 1e-9 for x, y in zip(a, b))


def test_position_flips_y_and_z():
    pos, att = vicon_to_px4((1000, 2000, 500), (1, 0, 0, 0))
    assert close(pos, (1.0, -2.0, -0.5))  # 0.5 m above the floor -> z = -0.5 (down is +)
    assert close(att, (0, 0, 0))


def test_nose_left_is_negative_yaw():
    _, (r, p, y) = vicon_to_px4((0, 0, 0), (S, 0, 0, S))  # +90 deg about Vicon Z-up
    assert close((r, p, y), (0, 0, -math.pi / 2))


def test_right_side_down_is_positive_roll():
    _, (r, p, y) = vicon_to_px4((0, 0, 0), (math.cos(0.1), math.sin(0.1), 0, 0))  # +0.2 rad about Vicon X
    assert close((r, p, y), (0.2, 0, 0))


def test_nose_down_is_negative_pitch():
    _, (r, p, y) = vicon_to_px4((0, 0, 0), (math.cos(0.1), 0, math.sin(0.1), 0))  # +0.2 rad about Vicon Y (left)
    assert close((r, p, y), (0, -0.2, 0))


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
