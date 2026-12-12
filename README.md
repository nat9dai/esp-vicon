# esp-vicon

ESP32-S3 firmware that flies the CDE1302 drone on OptiTrack Motive. It reads the drone's pose from Motive's VRPN server, converts it to PX4's frame, and sends it to PX4 as `VISION_POSITION_ESTIMATE`. It also bridges QGroundControl over WiFi and posts its own status there (`Mocap: ...`). (The repo name is from an earlier Vicon version.)

```text
Motive 192.168.1.2 ──VRPN, TCP 3883──> ESP32-S3 ──UART 3 Mbaud, TELEM1──> PX4
              QGC <──UDP 14550── ESP32 <── PX4
```

## Setup

1. Put your WiFi in `sdkconfig.local` (gitignored):
   ```text
   CONFIG_WIFI_SSID="CoreLab-Test"
   CONFIG_WIFI_PASSWORD="..."
   ```
2. Other settings are defaults in `main/Kconfig.projbuild`: `DRONE_IP` (`192.168.1.222`), `HOST_IP` (QGC laptop), `MOCAP_IP` (Motive PC), `MOCAP_BODY` (`cde1302`, case-sensitive), `MOCAP_RATE_HZ` (`50`), `PX4_BAUD` (`3000000`), UART pins (TX GPIO5, RX GPIO4).
3. Check Motive from the laptop, with the same code the ESP32 runs:
   ```bash
   python3 test/motive_live.py
   ```
4. Build, flash and open the monitor (quit: **Ctrl+]**, or **Ctrl+T** then **Ctrl+X**):
   ```bash
   ./flash_drone.sh            # or: ./flash_drone.sh /dev/cu.usbmodem01
   ```
   The config is rebuilt every run, so edit the files above, not `menuconfig`.

## PX4 parameters

Reboot PX4 after changing these.

| Parameter | Value | Why |
|---|---|---|
| `MAV_x_CONFIG` | `TELEM 1` | the ESP32's port; any one MAVLink instance (`MAV_0` on CDE1302) |
| `MAV_x_MODE` | `Normal` | messages for QGC |
| `SER_TEL1_BAUD` | `3000000` | must match `PX4_BAUD` |
| `EKF2_EV_CTRL` | `11` | mocap horizontal position + height + yaw |
| `EKF2_HGT_REF` | `Vision` | height from mocap |
| `EKF2_EV_DELAY` | `20` ms | measured about 22 ms in flight |
| `EKF2_OF_CTRL`, `EKF2_RNG_CTRL`, `EKF2_BARO_CTRL` | `0` | mocap is the only position and height source |
| `EKF2_MAG_TYPE`, `SYS_HAS_MAG` | `None`, `0` | mocap gives yaw |
| `EKF2_EV_POS_X/Y/Z` | offset, m, FRD | only if the marker centre is more than a few cm from the flight controller |

To change the baud: set `SER_TEL1_BAUD` first (don't reboot), flash the ESP32, then power-cycle. QGC reaches PX4 over the same UART, so the other order cuts it off.

## Circle trajectory

```bash
python3 laptop/circle.py --speed 1.0 --radius 1.5   # radius at most 1.75 m, speed at most 3 m/s
```

Type `ttt` (take off to 1.2 m in place, then fly to the origin), `ccc` (fly to (R, 0), then circle the origin), `lll` (brake at 4 m/s², along the circle if circling, fly back to the origin, descend at 0.3 m/s and disarm on touchdown). Everything stays in offboard with the takeoff heading held. The descent keeps sinking below the floor, because PX4 only detects touchdown while a descent is still commanded; PX4 Land mode is only a fallback 5 s after that, because it yaws the drone on entry. Ctrl+C hands over to PX4 Land; switching mode on the RC takes over at once.

Setpoints run `--lead` seconds ahead (default 0.07) to cancel PX4's tracking lag, measured with `MPC_XY_P` 1.3; re-measure after retuning. The printed tracking error compares against the on-time setpoint. Moves follow min-jerk curves (peak 0.8 m/s, as in `realflight_ws` `offboard_state_machine`). PX4's messages reach the script on UDP 14540, so QGC can stay open. Needs `pip install pymavlink numpy`.

## Frame

Same as the Jetson's `vicon_px4_bridge`: the VRPN world is read as ENU and turned into NED (PX4 x = VRPN y, y = VRPN x, z = −VRPN z), and the body goes FLU → FRD. A report that repeats exactly (a frozen pose) is not forwarded.

## Before flying (props off)

QGC shows `Mocap: tracking 'cde1302'`. In **MAVLink Inspector**, watch `LOCAL_POSITION_NED` and `ATTITUDE` while you carry the drone: toward VRPN +Y → x up; toward +X → y up; lift → z down; nose left → yaw down; right side down → roll up.

If Motive loses the drone, PX4 drifts on its IMU and fails safe. Keep the RC kill switch in reach.

## Troubleshooting

- `Mocap: no VRPN from Motive ...`: wrong `MOCAP_IP`, Motive closed, or its VRPN streaming off.
- `Mocap: no rigid body 'cde1302'`: the name doesn't match; the serial log lists Motive's rigid bodies.
- `Mocap: 'cde1302' not tracked`: Motive can't see enough markers. `(frozen)`: it re-sends the last pose.
- QGC can't connect: the laptop's IP isn't `HOST_IP`, or `SER_TEL1_BAUD` isn't `PX4_BAUD`.
- Stuck at `Connecting to '...'`: wrong WiFi in `sdkconfig.local`, or a 5 GHz-only router.

## Tests

```bash
python3 test/test_mocap.py      # VRPN parsing, frames, MAVLink; needs cc, pymavlink optional
python3 laptop/test_circle.py   # circle trajectory and state machine, no drone needed
```
