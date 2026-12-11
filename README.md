# esp-vicon

Fly the CDE1302 drone with Vicon instead of optical flow.

Vicon Tracker sends the drone's pose straight to the ESP32 over WiFi. The ESP32 turns it into PX4's frame and hands it to PX4 as `VISION_POSITION_ESTIMATE`. PX4's EKF2 then uses it for position, height and heading. No laptop is needed in the Vicon path.

```text
Vicon PC (Tracker) ──UDP Object Stream, port 51001──> ESP32-S3 ──UART 921600──> PX4
             QGroundControl <──UDP 14550── ESP32 <── PX4
```

QGroundControl still works over the same WiFi, so you can watch the drone and change parameters as usual.

## What you need

- The course drone: ESP32-S3 wired to PX4 TELEM2 (ESP TX = GPIO5, RX = GPIO4).
- ESP-IDF, the same one as the course repo (`tools/idf-pin.env` there). `flash_drone.sh` finds it at `$IDF_PATH`, `../esp-idf`, `~/esp/esp-idf` or `~/esp-idf`.
- Vicon **Tracker** on a PC that is on the drone router's network, e.g. `192.168.1.2` by Ethernet to the router. Tracker's UDP Object Stream is what the ESP32 reads.

The examples below use drone ID 22. Swap in your own ID.

| Thing | Rule | Drone 22 |
|---|---|---|
| Drone (ESP32) IP | `192.168.1.(200 + ID)` | `192.168.1.222` |
| Laptop IP (for QGC) | `192.168.1.(100 + ID)` | `192.168.1.122` |
| Vicon object name | fixed in firmware | `cde1302` |

## 1. Vicon: create the object and stream it

1. Stick 4 or more markers on the drone. Make the pattern lopsided, so Vicon never mixes up the front and back.
2. Put the drone flat on the floor in the middle of the space, **nose pointing along Vicon's +X axis**. A new object copies the world axes at the moment you create it, so this is how Vicon learns where "forward" is.
3. In Tracker, open the **Objects** tab. In the 3D view, hold **Alt** and drag a box around the drone's markers.
4. Type `cde1302` in the box at the bottom of the Objects tab and click **Create**. Right-click it and **Save**. Keep its tick box on.
5. Open the **System** tab, click **Local Vicon System**, and in **Properties** find **UDP Object Stream**. Turn it on, set the IP address to the **drone's IP** (`192.168.1.222`) and the port to `51001`.

Tracker sends to the drone, so the ESP32 never needs the Vicon PC's IP. The ESP32 logs where the stream comes from, as a check.

The name is case-sensitive. To use another name, change `VICON_OBJECT` in `main/Kconfig.projbuild`. If the name doesn't match, the ESP32 logs the names it does see.

Vicon puts the object's origin at the centre of the markers. If that is more than a few cm from the flight controller, set `EKF2_EV_POS_X/Y/Z` (below) to the offset of the marker centre from the flight controller, in metres, front-right-down.

## 2. Build and flash

This replaces the course firmware. To go back, flash `esp-everything-qgc-bridge` again.

```bash
./flash_drone.sh 22
```

It sources ESP-IDF, builds drone 22 in `build/drone22`, checks the built config, flashes, and opens the serial monitor (Ctrl+] to quit). It uses the USB port if only one is plugged in; otherwise pass it: `./flash_drone.sh 22 /dev/cu.usbmodem01`.

The first run asks for the WiFi name and password and saves them in `wifi.env` (not committed). Delete that file to change them, or set `WIFI_SSID` / `WIFI_PASSWORD` in the environment.

Other settings are defaults in `main/Kconfig.projbuild`; edit them there (the script rebuilds the config every run, so `menuconfig` changes don't stick):

| Setting | Default | Change it when |
|---|---|---|
| `VICON_OBJECT` | `cde1302` | your Tracker object has another name |
| `VICON_PORT` | `51001` | Tracker uses another port; `0` turns it off |
| `VICON_RATE_HZ` | `50` | you want another pose rate into PX4 |
| `PX4_TX_PIN` / `PX4_RX_PIN` | `5` / `4` | you rewired |
| `PX4_BAUD` | `921600` | `SER_TEL2_BAUD` differs |

A good boot looks like this:

```text
PX4 UART: TX=GPIO5 RX=GPIO4 @ 921600 baud
WiFi up. Drone IP 192.168.1.222
Bridge up: UDP :8888 -> PX4, PX4 -> 192.168.1.122:14550
Vicon: listening on UDP :51001 for 'cde1302', up to 50 Hz to PX4
Vicon stream arriving from 192.168.1.2
last 5 s: laptop->PX4 0 B, PX4->QGC 41230 B
Vicon: 500 pkts, 250 poses -> PX4, 0 lost | x=+0.02 y=-0.01 z=-0.05 m yaw=+1.2 deg
```

The pose is in PX4's frame: x forward along Vicon +X, y to the right, z **down** (negative as you lift the drone), yaw positive when the nose turns right. `lost` counts frames where Vicon could not see the drone; nothing is sent for those.

## 3. PX4 parameters

Set these in QGC (**Vehicle Setup → Parameters**), then **reboot** the flight controller.

| Parameter | Value | Why |
|---|---|---|
| `MAV_2_CONFIG` | `TELEM 2` | the port the ESP32 is wired to |
| `MAV_2_MODE` | `Onboard` | |
| `SER_TEL2_BAUD` | `921600` | must match the ESP32 |
| `EKF2_EV_CTRL` | `11` | use Vicon for horizontal position (1) + height (2) + yaw (8) |
| `EKF2_HGT_REF` | `Vision` | height comes from Vicon |
| `EKF2_EV_DELAY` | `20` ms | WiFi and UART lag; fine-tune later from flight logs |
| `EKF2_OF_CTRL` | `0` | turn off optical flow |
| `EKF2_RNG_CTRL` | `0` | turn off the range sensor, so Vicon is the only height source |
| `EKF2_MAG_TYPE` | `None` | Vicon gives yaw; the compass is unreliable indoors |
| `SYS_HAS_MAG` | `0` | only if arming still complains about the compass |

The first three are probably already set if the course firmware worked.

On PX4 v1.13 or older, use `EKF2_AID_MASK = 24` and `EKF2_HGT_MODE = 3` instead of `EKF2_EV_CTRL` and `EKF2_HGT_REF`.

## 4. Check before you fly (props off)

1. The monitor shows `Vicon: ... 250 poses -> PX4` every 5 s (50 Hz) and `0 lost`.
2. In QGC, open **Analyze Tools → MAVLink Inspector**. Watch **LOCAL_POSITION_NED** and **ATTITUDE** while you carry the drone by hand:
   - move toward Vicon +X → x goes up
   - move toward Vicon +Y (left) → y goes **down**
   - lift it → z goes **down** (more negative)
   - turn the nose left → yaw goes **down**
   - tip the right side down → roll goes **up**

   If any of these is wrong, the object's axes are off. Delete it and create it again with the nose on +X.
3. Props on. Take off in **Position** mode, low, and check it holds still before you try anything else.

If Vicon loses the drone (`lost` keeps climbing), PX4 flies on its IMU alone, drifts, and soon triggers its failsafe. Stay inside the tracked space and keep your RC kill switch in reach.

## Troubleshooting

- **`Vicon: no packets on UDP :51001`**: the UDP Object Stream is off, or its IP/port is wrong. The Vicon PC must be on `192.168.1.x`. Check the Windows firewall on the Vicon PC.
- **`'cde1302' not in stream. Objects seen: ...`**: the Tracker name doesn't match `VICON_OBJECT`.
- **`PX4->QGC 0 B`**: TX/RX swapped, wrong baud rate, or `MAV_2_CONFIG` not set.
- **QGC doesn't connect**: the laptop doesn't have IP `192.168.1.(100 + ID)`.
- **Drone circles or drifts in Position mode**: redo the hand check in step 4, then tune `EKF2_EV_DELAY`.

## Without Tracker's UDP stream

If your Vicon software has no UDP Object Stream, a laptop can relay the pose instead: `laptop/vicon_bridge.py` reads Vicon's DataStream (TCP 801) and sends to the ESP32's port 8888, which passes it to PX4.

```bash
python3 -m pip install -r laptop/requirements.txt
python3 laptop/vicon_bridge.py --vicon 192.168.1.2 --object cde1302 --esp 192.168.1.222
```

`pyvicon-datastream` compiles during install, so you need a C compiler: `xcode-select --install` on macOS, `sudo apt install build-essential python3-dev` on Ubuntu.

Turn off the UDP Object Stream (or set `VICON_PORT` to `0`) while you do this, so PX4 gets one pose stream, not two.

## Tests

```bash
python3 test/test_vicon_udp.py      # firmware parsing, frames, MAVLink (needs cc; pymavlink optional)
python3 laptop/test_vicon_bridge.py # laptop frame conversion
```

## What's in here

- `flash_drone.sh`: build, check and flash one drone.
- `main/main.c`: WiFi, UART and the main loop. Vicon UDP → PX4, UDP 8888 → PX4, PX4 → laptop UDP 14550.
- `main/vicon_udp.c`: parses Tracker's UDP Object Stream, converts to PX4's frame, packs the MAVLink message. Plain C.
- `main/Kconfig.projbuild`: the settings.
- `test/test_vicon_udp.py`: checks `vicon_udp.c` on a laptop: parsing, frames (against `laptop/vicon_bridge.py`) and MAVLink (with pymavlink).
- `laptop/vicon_bridge.py`: the laptop relay, for when there is no UDP stream.
