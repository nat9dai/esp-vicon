# esp-vicon

Fly the CDE1302 drone with Vicon instead of optical flow.

The laptop reads the drone's pose from Vicon, turns it into PX4's frame, and sends it over WiFi. The ESP32 on the drone just passes it to PX4. PX4's EKF2 then uses it for position, height and heading.

```text
Vicon PC ──DataStream──> laptop: vicon_bridge.py ──WiFi, UDP 8888──> ESP32-S3 ──UART 921600──> PX4
                                         QGroundControl <──UDP 14550── ESP32 <── PX4
```

QGroundControl still works over the same WiFi, so you can watch the drone and change parameters as usual.

## What you need

- The course drone: ESP32-S3 wired to PX4 TELEM2 (ESP TX = GPIO5, RX = GPIO4).
- ESP-IDF. Use the same one as the course repo (`tools/idf-pin.env` there). Builds clean on ESP-IDF v6.3-dev too.
- A laptop with Python 3.10+ that can reach **both** the Vicon PC and the drone WiFi. A common setup: Ethernet cable to the Vicon network, WiFi to the drone router.
- Vicon Tracker running on the Vicon PC.

The examples below use drone ID 22. Swap in your own ID.

| Thing | Rule | Drone 22 |
|---|---|---|
| Drone (ESP32) IP | `192.168.1.(200 + ID)` | `192.168.1.222` |
| Laptop IP (for QGC) | `192.168.1.(100 + ID)` | `192.168.1.122` |
| Vicon object name | `drone<ID>` | `drone22` |

## 1. Vicon: create and name the object

1. Stick 4 or more markers on the drone. Make the pattern lopsided, and different on every drone, so Vicon never mixes up the front and back or two drones.
2. Put the drone flat on the floor in the middle of the space, **nose pointing along Vicon's +X axis** (see the axis arrows in the 3D view). A new object copies the world axes at the moment you create it, so this is how Vicon learns where "forward" is.
3. In Tracker, open the **Objects** tab. In the 3D view, hold **Alt** and drag a box around the drone's markers.
4. Type the name, `drone22`, in the box at the bottom of the Objects tab and click **Create**.
5. Right-click the object and **Save** it, so it is still there next time. Keep its tick box on, or it won't be tracked.

The name is case-sensitive and must match `--object` exactly. If it doesn't, the script prints the names Vicon is tracking.

Vicon puts the object's origin at the centre of the markers. If that is more than a few cm from the flight controller, set `EKF2_EV_POS_X/Y/Z` (below) to the offset of the marker centre from the flight controller, in metres, front-right-down.

Menu names above are from Tracker 3; other versions are close. The script assumes Vicon's default Z-up world.

## 2. Flash the ESP32

This replaces the course firmware. To go back, flash `esp-everything-qgc-bridge` again.

```bash
cd esp-vicon
. ../esp-idf/export.sh        # wherever your ESP-IDF is
idf.py set-target esp32s3     # first time only
idf.py menuconfig             # open "esp-vicon" and set the values below
idf.py -p /dev/ttyACM0 flash monitor
```

All settings live in `idf.py menuconfig` → **esp-vicon** (defined in `main/Kconfig.projbuild`):

| Setting | Default | Change it to |
|---|---|---|
| WiFi name / password | `safmc-wifi` / `CHANGE_ME` | your lab router |
| This drone's static IP | `192.168.1.222` | `192.168.1.(200 + ID)` |
| Laptop IP (for QGC) | `192.168.1.122` | `192.168.1.(100 + ID)` |
| WiFi router IP / netmask | `192.168.1.1` / `255.255.255.0` | only if your router differs |
| ESP32 TX / RX pin | `5` / `4` | only if you rewired |
| PX4 TELEM baud rate | `921600` | must match `SER_TEL2_BAUD` |

A good boot looks like this:

```text
PX4 UART: TX=GPIO5 RX=GPIO4 @ 921600 baud
WiFi up. Drone IP 192.168.1.222
Bridge up: UDP :8888 -> PX4, PX4 -> 192.168.1.122:14550
last 5 s: laptop->PX4 0 B, PX4->QGC 41230 B
```

`laptop->PX4` stays at 0 until you start the laptop script in step 4.

## 3. PX4 parameters

Set these in QGC (**Vehicle Setup → Parameters**), then **reboot** the flight controller.

| Parameter | Value | Why |
|---|---|---|
| `MAV_2_CONFIG` | `TELEM 2` | the port the ESP32 is wired to |
| `MAV_2_MODE` | `Onboard` | |
| `SER_TEL2_BAUD` | `921600` | must match the ESP32 |
| `EKF2_EV_CTRL` | `11` | use Vicon for horizontal position (1) + height (2) + yaw (8) |
| `EKF2_HGT_REF` | `Vision` | height comes from Vicon |
| `EKF2_EV_DELAY` | `30` ms | WiFi and UART lag; fine-tune later from flight logs |
| `EKF2_OF_CTRL` | `0` | turn off optical flow |
| `EKF2_RNG_CTRL` | `0` | turn off the range sensor, so Vicon is the only height source |
| `EKF2_MAG_TYPE` | `None` | Vicon gives yaw; the compass is unreliable indoors |
| `SYS_HAS_MAG` | `0` | only if arming still complains about the compass |

The first three are probably already set if the course firmware worked.

On PX4 v1.13 or older, use `EKF2_AID_MASK = 24` and `EKF2_HGT_MODE = 3` instead of `EKF2_EV_CTRL` and `EKF2_HGT_REF`.

## 4. Run the laptop bridge

```bash
python3 -m pip install -r laptop/requirements.txt
python3 laptop/vicon_bridge.py --vicon 192.168.10.1 --object drone22 --esp 192.168.1.222
```

`--vicon` is your Vicon PC's IP (192.168.10.1 is just an example). `pyvicon-datastream` compiles during install, so you need a C compiler: `xcode-select --install` on macOS, `sudo apt install build-essential python3-dev` on Ubuntu.

While it runs, it prints once a second:

```text
x=+0.02 y=-0.01 z=-0.05 m  yaw=  +1.2 deg  sent 50/s  lost 0/s
```

This is the pose PX4 receives: x forward along Vicon +X, y to the right, z **down** (so it goes negative as you lift the drone), yaw positive when the nose turns right. `lost` counts frames where Vicon could not see the drone; nothing is sent for those.

The frame conversion has tests: `cd laptop && python3 test_vicon_bridge.py`.

## 5. Check before you fly (props off)

1. The ESP32 monitor shows `laptop->PX4` around 32000 B every 5 s (50 Hz).
2. In QGC, open **Analyze Tools → MAVLink Inspector → LOCAL_POSITION_NED**. Its x, y, z should match the script's printout.
3. Carry the drone by hand and watch the script:
   - move toward Vicon +X → x goes up
   - move toward Vicon +Y (left) → y goes **down**
   - lift it → z goes **down** (more negative)
   - turn the nose left → yaw goes **down**

   If any of these is wrong, the object's axes are off. Delete it and create it again with the nose on +X.
4. Props on. Take off in **Position** mode, low, and check it holds still before you try anything else.

If Vicon loses the drone (`lost` keeps climbing), PX4 flies on its IMU alone, drifts, and soon triggers its failsafe. Stay inside the tracked space and keep your RC kill switch in reach.

## Troubleshooting

- **`Cannot reach Vicon`**: ping the Vicon PC. Check Tracker is running and nothing blocks TCP port 801.
- **`Object 'X' not found`**: the name doesn't match. The script lists what Vicon is tracking.
- **`laptop->PX4 0 B`**: wrong `--esp` IP, laptop not on the drone WiFi, or a firewall on the laptop.
- **`PX4->QGC 0 B`**: TX/RX swapped, wrong baud rate, or `MAV_2_CONFIG` not set.
- **QGC doesn't connect**: the laptop doesn't have the IP set as "Laptop IP" in menuconfig. The Vicon script works from any IP; only QGC needs this one.
- **Drone circles or drifts in Position mode**: redo the hand check in step 5, then tune `EKF2_EV_DELAY`.

## What's in here

- `main/main.c`: the ESP32 bridge. UDP 8888 → PX4 UART, PX4 UART → laptop UDP 14550. It never reads the MAVLink itself.
- `main/Kconfig.projbuild`: the menuconfig settings.
- `laptop/vicon_bridge.py`: Vicon → `VISION_POSITION_ESTIMATE` at 50 Hz (`--rate` to change).
- `laptop/test_vicon_bridge.py`: frame-conversion tests.

Anything else that speaks MAVLink (QGC, MAVSDK, pymavlink) can also send to `<drone IP>:8888` and it goes straight to PX4.
