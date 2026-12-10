#!/usr/bin/env python3
"""Stream one Vicon object's pose to PX4 through the esp-vicon WiFi bridge.

Example:
    python3 vicon_bridge.py --vicon 192.168.10.1 --object drone22 --esp 192.168.1.222
"""
import argparse
import math
import os
import time

ESP_PORT = 8888  # must match UDP_IN_PORT in main/main.c


def vicon_to_px4(t_mm, q_wxyz):
    """Convert a Vicon pose (Z-up world, X-fwd/Y-left/Z-up body) to PX4 (Z-down world, FRD body).

    Args:
        t_mm: (x, y, z) object position in the Vicon world frame, mm.
        q_wxyz: (w, x, y, z) object-to-world rotation, Vicon frames.

    Returns:
        ((x, y, z) in m, (roll, pitch, yaw) in rad), ready for VISION_POSITION_ESTIMATE.
        Vicon +X becomes PX4 "north" (x); Vicon +Y (left) becomes PX4 -y.
    """
    # Both frames turn 180 deg about X, so y and z flip sign (for the quaternion too).
    x, y, z = t_mm[0] / 1000.0, -t_mm[1] / 1000.0, -t_mm[2] / 1000.0
    w, qx, qy, qz = q_wxyz[0], q_wxyz[1], -q_wxyz[2], -q_wxyz[3]
    roll = math.atan2(2 * (w * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * qy - qz * qx))))
    yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return (x, y, z), (roll, pitch, yaw)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--vicon", required=True, help="Vicon PC IP (DataStream, port 801)")
    p.add_argument("--object", required=True, help="object name in Vicon Tracker, case-sensitive")
    p.add_argument("--esp", required=True, help="drone ESP32 IP, e.g. 192.168.1.222")
    p.add_argument("--rate", type=float, default=50, help="Hz sent to PX4 (PX4 wants 30-50)")
    a = p.parse_args()

    os.environ["MAVLINK20"] = "1"  # MAVLink 2, so the covariance field is sent
    from pymavlink import mavutil
    import pyvicon_datastream as pv

    px4 = mavutil.mavlink_connection(
        f"udpout:{a.esp}:{ESP_PORT}", source_system=1,
        source_component=mavutil.mavlink.MAV_COMP_ID_VISUAL_INERTIAL_ODOMETRY)
    vicon = pv.PyViconDatastream()
    if vicon.connect(a.vicon) != pv.Result.Success:
        raise SystemExit(f"Cannot reach Vicon at {a.vicon}:801. Is Tracker running? Can you ping it?")
    vicon.enable_segment_data()  # default stream mode (ClientPull) always returns the newest frame
    print(f"Vicon {a.vicon} -> '{a.object}' -> ESP {a.esp}:{ESP_PORT} at {a.rate:.0f} Hz. Ctrl+C to stop.")

    nan_cov = [float("nan")] * 21  # NaN = "unknown", so PX4 uses EKF2_EVP_NOISE / EKF2_EVA_NOISE
    period = 1.0 / a.rate
    next_send = time.monotonic()
    last_print, sent, lost, pose, warned = 0.0, 0, 0, None, False

    while True:
        if vicon.get_frame() != pv.Result.Success:
            continue
        seg = vicon.get_subject_root_segment_name(a.object)
        t = vicon.get_segment_global_translation(a.object, seg) if seg else None
        q = vicon.get_segment_global_quaternion(a.object, seg) if seg else None  # (w, x, y, z)

        if t is None or q is None:
            # Hidden or unknown object: send nothing. PX4 must time out, never trust a stale pose.
            lost += 1
            if seg is None and not warned:
                names = [vicon.get_subject_name(i) for i in range(vicon.get_subject_count())]
                print(f"\nObject '{a.object}' not found. Vicon is tracking: {names}")
                warned = True
        else:
            pose = vicon_to_px4(t, q)
            (x, y, z), (roll, pitch, yaw) = pose
            # usec is ignored without MAVLink timesync: PX4 stamps on arrival and EKF2_EV_DELAY covers the lag.
            px4.mav.vision_position_estimate_send(int(time.time() * 1e6), x, y, z, roll, pitch, yaw, nan_cov, 0)
            sent += 1

        now = time.monotonic()
        if now - last_print >= 1.0:
            if pose:
                (x, y, z), (_, _, yaw) = pose
                print(f"\rx={x:+.2f} y={y:+.2f} z={z:+.2f} m  yaw={math.degrees(yaw):+6.1f} deg  "
                      f"sent {sent}/s  lost {lost}/s   ", end="", flush=True)
            last_print, sent, lost = now, 0, 0

        next_send = max(next_send + period, now)
        time.sleep(max(0.0, next_send - time.monotonic()))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped. PX4 now flies on IMU only and will soon failsafe, so land first.")
