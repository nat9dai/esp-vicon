#!/usr/bin/env bash
#
# Build and flash esp-vicon for one drone, then open the serial monitor.
#
#   ./flash_drone.sh                       # asks for the drone ID
#   ./flash_drone.sh 22                    # drone 22; uses the USB port if only one is plugged in
#   ./flash_drone.sh 22 /dev/cu.usbmodem01
#
# Drone N gets ESP32 IP 192.168.1.(200+N) and QGC laptop 192.168.1.(100+N).
# The Vicon object name is fixed in main/Kconfig.projbuild (VICON_OBJECT, "cde1302").
# Each drone builds in build/droneN from sdkconfig.defaults + these values, so no tracked file changes.
# WiFi: $WIFI_SSID / $WIFI_PASSWORD if set, else wifi.env (gitignored; asked once, then reused).

set -euo pipefail

NET="192.168.1"
GATEWAY="$NET.1"
NETMASK="255.255.255.0"
ID_MAX=30                  # same range as the course firmware

die()  { printf '\nERROR: %s\n' "$*" >&2; exit 1; }
step() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_DIR"

# ------------------------------------------------------------------ drone ID
ID="${1:-}"
if [ -z "$ID" ]; then
    read -r -p "Drone ID (0-$ID_MAX): " ID || die "drone ID is required"
fi
case "$ID" in ''|*[!0-9]*) die "drone ID must be a whole number 0-$ID_MAX";; esac
[ "${#ID}" -le 2 ] || die "drone ID must be 0-$ID_MAX"
ID=$((10#$ID))                                  # 08 -> 8, not octal
[ "$ID" -le "$ID_MAX" ] || die "drone ID must be 0-$ID_MAX"
DRONE_IP="$NET.$((200 + ID))"
HOST_IP="$NET.$((100 + ID))"

# ---------------------------------------------------------------------- WiFi
step "WiFi"
WIFI_FILE="$PROJECT_DIR/wifi.env"
if [ -z "${WIFI_SSID:-}" ] && [ -f "$WIFI_FILE" ]; then
    WIFI_SSID="$(sed -n 's/^WIFI_SSID=//p' "$WIFI_FILE")"
    WIFI_PASSWORD="$(sed -n 's/^WIFI_PASSWORD=//p' "$WIFI_FILE")"
fi
if [ -z "${WIFI_SSID:-}" ]; then
    [ -t 0 ] || die "no WiFi set: export WIFI_SSID and WIFI_PASSWORD, or run once in a terminal"
    IFS= read -r -p "WiFi name [safmc-wifi]: " WIFI_SSID
    WIFI_SSID="${WIFI_SSID:-safmc-wifi}"
    IFS= read -r -s -p "WiFi password: " WIFI_PASSWORD; echo
    ( umask 077; printf 'WIFI_SSID=%s\nWIFI_PASSWORD=%s\n' "$WIFI_SSID" "$WIFI_PASSWORD" > "$WIFI_FILE" )
    echo "saved to wifi.env; delete it to change"
fi
WIFI_PASSWORD="${WIFI_PASSWORD:-}"
[ -z "$WIFI_PASSWORD" ] || [ "${#WIFI_PASSWORD}" -ge 8 ] || die "WiFi password must be 8+ characters (edit wifi.env)"
echo "'$WIFI_SSID'"

# ------------------------------------------------------------------- ESP-IDF
step "ESP-IDF"
find_idf() {
    for c in "${IDF_PATH:-}" "$PROJECT_DIR/../esp-idf" "$HOME/esp/esp-idf" "$HOME/esp-idf"; do
        if [ -n "$c" ] && [ -f "$c/export.sh" ]; then ( cd "$c" && pwd ); return 0; fi
    done
    return 1
}
if ! command -v idf.py >/dev/null 2>&1; then
    IDF_PATH="$(find_idf)" || die "ESP-IDF not found. Set IDF_PATH, or clone it next to this folder as ../esp-idf"
    export IDF_PATH
    LOG="$(mktemp -t idf_export)"
    set +eu                                     # export.sh is not -e/-u clean
    . "$IDF_PATH/export.sh" >"$LOG" 2>&1
    set -eu
    command -v idf.py >/dev/null 2>&1 || { cat "$LOG" >&2; die "export.sh did not put idf.py on PATH"; }
    rm -f "$LOG"
fi
echo "$(idf.py --version 2>/dev/null) at ${IDF_PATH:-?}"

# -------------------------------------------------------------------- config
step "Configuring drone $ID"
BUILD="$PROJECT_DIR/build/drone$ID"
mkdir -p "$BUILD"
q() { local s="${1//\\/\\\\}"; printf '"%s"' "${s//\"/\\\"}"; }   # sdkconfig string escaping
cat > "$BUILD/drone.defaults" <<EOF
CONFIG_WIFI_SSID=$(q "$WIFI_SSID")
CONFIG_WIFI_PASSWORD=$(q "$WIFI_PASSWORD")
CONFIG_DRONE_IP="$DRONE_IP"
CONFIG_HOST_IP="$HOST_IP"
CONFIG_WIFI_GATEWAY="$GATEWAY"
CONFIG_WIFI_NETMASK="$NETMASK"
EOF
chmod 600 "$BUILD/drone.defaults"
rm -f "$BUILD/sdkconfig"    # regenerate from the defaults, so this script's values always win
echo "ESP32 $DRONE_IP, QGC laptop $HOST_IP"

IDF=(idf.py -B "$BUILD" -D IDF_TARGET=esp32s3 -D "SDKCONFIG=$BUILD/sdkconfig"
     -D "SDKCONFIG_DEFAULTS=$PROJECT_DIR/sdkconfig.defaults;$BUILD/drone.defaults")

# --------------------------------------------------------------------- build
step "Building drone $ID"
"${IDF[@]}" build

# Trust the generated header, not what we asked for.
HDR="$BUILD/config/sdkconfig.h"
for want in "DRONE_IP \"$DRONE_IP\"" "HOST_IP \"$HOST_IP\"" "IDF_TARGET \"esp32s3\""; do
    grep -Fxq "#define CONFIG_$want" "$HDR" || die "built firmware has the wrong CONFIG_${want%% *} -- not flashing"
done
echo "verified: drone $ID, Vicon object $(sed -n 's/^#define CONFIG_VICON_OBJECT //p' "$HDR")"

# --------------------------------------------------------------------- flash
step "Flashing drone $ID"
ports() { ls /dev/cu.usbmodem* /dev/cu.usbserial* /dev/cu.wchusbserial* /dev/cu.SLAB* \
             /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true; }
PORT="${2:-}"
if [ -z "$PORT" ]; then
    FOUND="$(ports)"
    if [ -n "$FOUND" ] && [ "$(printf '%s\n' "$FOUND" | wc -l)" -eq 1 ]; then
        PORT="$FOUND"
        echo "using $PORT (the only USB serial port)"
    else
        [ -n "$FOUND" ] && printf 'USB serial ports:\n%s\n' "$FOUND"
        [ -t 0 ] || die "give the port as the 2nd argument"
        read -r -p "Port for drone $ID: " PORT
    fi
fi
[ -e "$PORT" ] || die "port not found: $PORT. Plugged in: $(ports | tr '\n' ' ')"

if [ -t 0 ] && [ -t 1 ]; then
    echo "flashing, then opening the monitor (Ctrl+] to quit)"
    exec "${IDF[@]}" -p "$PORT" flash monitor
fi
"${IDF[@]}" -p "$PORT" flash
echo "flashed drone $ID on $PORT"
