#!/usr/bin/env bash
#
# Build and flash esp-vicon, then open the serial monitor (Ctrl+] to quit).
#
#   ./flash_drone.sh                        # uses the USB port if only one is plugged in
#   ./flash_drone.sh /dev/cu.usbmodem01
#
# Settings come from main/Kconfig.projbuild, sdkconfig.defaults and your sdkconfig.local (WiFi, not in git).
# The config is regenerated each run, so edits there always reach the firmware.

set -euo pipefail

die()  { printf '\nERROR: %s\n' "$*" >&2; exit 1; }
step() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_DIR"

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

# --------------------------------------------------------------------- build
step "Building"
BUILD="$PROJECT_DIR/build"
rm -f "$BUILD/sdkconfig"    # an old sdkconfig would keep old values over new defaults
touch sdkconfig.local       # optional file; ESP-IDF errors on a missing defaults file
IDF=(idf.py -B "$BUILD" -D IDF_TARGET=esp32s3 -D "SDKCONFIG=$BUILD/sdkconfig"
     -D "SDKCONFIG_DEFAULTS=$PROJECT_DIR/sdkconfig.defaults;$PROJECT_DIR/sdkconfig.local")
"${IDF[@]}" build

# Show what was actually built, so a wrong WiFi or IP is caught before flashing.
HDR="$BUILD/config/sdkconfig.h"
cfg() { sed -n "s/^#define CONFIG_$1 //p" "$HDR"; }
[ "$(cfg WIFI_PASSWORD)" != '"CHANGE_ME"' ] || die "put your WiFi in sdkconfig.local (see README)"
echo "WiFi $(cfg WIFI_SSID), drone IP $(cfg DRONE_IP), QGC laptop $(cfg HOST_IP), Motive $(cfg MOCAP_IP) body $(cfg MOCAP_BODY)"

# --------------------------------------------------------------------- flash
step "Flashing"
ports() { ls /dev/cu.usbmodem* /dev/cu.usbserial* /dev/cu.wchusbserial* /dev/cu.SLAB* \
             /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true; }
PORT="${1:-}"
case "$PORT" in
    ''|*[!0-9]*) ;;
    *) echo "ignoring '$PORT': no drone ID needed, settings come from main/Kconfig.projbuild"; PORT="" ;;
esac
if [ -z "$PORT" ]; then
    FOUND="$(ports)"
    if [ -n "$FOUND" ] && [ "$(printf '%s\n' "$FOUND" | wc -l)" -eq 1 ]; then
        PORT="$FOUND"
        echo "using $PORT (the only USB serial port)"
    else
        [ -n "$FOUND" ] && printf 'USB serial ports:\n%s\n' "$FOUND"
        [ -t 0 ] || die "give the port as the argument"
        read -r -p "Port: " PORT
    fi
fi
[ -e "$PORT" ] || die "port not found: $PORT. Plugged in: $(ports | tr '\n' ' ')"

if [ -t 0 ] && [ -t 1 ]; then
    echo "flashing, then opening the monitor. Quit: Ctrl+]  (or Ctrl+T then Ctrl+X)"
    exec "${IDF[@]}" -p "$PORT" flash monitor
fi
"${IDF[@]}" -p "$PORT" flash
echo "flashed on $PORT"
