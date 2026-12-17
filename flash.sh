#!/usr/bin/env bash
# Build, upload and monitor any board without editing platformio.ini or looking up ports.
#
#   ./flash.sh register anchor1   once per board, with ONLY that board plugged in
#   ./flash.sh anchor1            build and upload
#   ./flash.sh anchor1 monitor    build, upload, then open the serial monitor
#   ./flash.sh monitor anchor1    serial monitor only
#   ./flash.sh all                upload to every registered board that is plugged in
#   ./flash.sh build              compile everything (no boards needed)
#
# Boards: anchor1 anchor2 anchor3 tag1 tag2
# Skip the port lookup with: PORT=/dev/cu.xxx ./flash.sh anchor1
set -euo pipefail
cd "$(dirname "$0")"

BOARDS="anchor1 anchor2 anchor3 tag1 tag2"
REGISTRY=".boards"   # "<board> <chip MAC address>" per line

die() { echo "error: $*" >&2; exit 1; }

# PlatformIO's own install folder usually isn't on PATH, so check there first.
PIO="$HOME/.platformio/penv/bin/platformio"
[ -x "$PIO" ] || PIO=$(command -v pio || command -v platformio) ||
    die "PlatformIO not found in ~/.platformio/penv/bin or on PATH"

usage() { sed -n '2,12p' "$(basename "$0")" | sed 's/^# \{0,1\}//'; exit 1; }

is_board() { case " $BOARDS " in *" $1 "*) return 0 ;; *) return 1 ;; esac; }

# anchor1 -> examples/PositionCode/Anchor1
sketch_dir() {
    case $1 in
        anchor*) echo "examples/PositionCode/Anchor${1#anchor}" ;;
        tag*)    echo "examples/PositionCode/Tag${1#tag}" ;;
    esac
}

# Each board gets its own build folder so switching boards doesn't rebuild everything.
pio_run() {
    local board=$1; shift
    PLATFORMIO_SRC_DIR="$PWD/$(sketch_dir "$board")" \
    PLATFORMIO_BUILD_DIR="$PWD/.pio/build/$board" \
        "$PIO" run -e esp32dev "$@"
}

list_ports() {
    local p
    for p in /dev/cu.usbserial* /dev/cu.wchusbserial* /dev/cu.SLAB_USBtoUART* /dev/cu.usbmodem* /dev/ttyUSB* /dev/ttyACM*; do
        if [ -e "$p" ]; then echo "$p"; fi
    done
}

read_mac() {
    "$PIO" pkg exec -p tool-esptoolpy -- esptool.py --port "$1" read_mac 2>/dev/null |
        awk '/^MAC:/ { mac = $2 } END { print mac }' || true
}

# Prints "<mac> <port>" for every board that is plugged in.
scan() {
    local port mac
    for port in $(list_ports); do
        mac=$(read_mac "$port")
        if [ -n "$mac" ]; then echo "$mac $port"; fi
    done
}

registered_mac() {
    if [ -f "$REGISTRY" ]; then awk -v b="$1" '$1 == b { print $2 }' "$REGISTRY"; fi
}

find_port() {
    local board=$1 mac ports port
    if [ -n "${PORT:-}" ]; then echo "$PORT"; return; fi
    ports=$(list_ports)
    [ -n "$ports" ] || die "no boards found. Is one plugged in with a data-capable USB cable?"
    mac=$(registered_mac "$board")
    if [ -z "$mac" ]; then
        # Not registered yet: only safe to guess when there is exactly one port.
        [ "$(echo "$ports" | wc -l)" -eq 1 ] ||
            die "several ports found. Unplug all but $board and run: ./flash.sh register $board"
        echo "$ports"; return
    fi
    port=$(scan | awk -v m="$mac" '$1 == m && !found { print $2; found = 1 }')
    [ -n "$port" ] || die "$board is not plugged in (or its port is busy: close any open serial monitor)"
    echo "$port"
}

register() {
    local board=$1 found mac tmp
    found=$(scan | awk '{ print $1 }' | sort -u)
    [ -n "$found" ] || die "no board answered. Check the cable and close any open serial monitor."
    [ "$(echo "$found" | wc -l)" -eq 1 ] || die "more than one board is plugged in. Leave only $board connected."
    mac=$found
    tmp=$(mktemp)
    # Drop any old entry for this name or this physical board.
    if [ -f "$REGISTRY" ]; then awk -v b="$board" -v m="$mac" '$1 != b && $2 != m' "$REGISTRY" > "$tmp"; fi
    echo "$board $mac" >> "$tmp"
    mv "$tmp" "$REGISTRY"
    echo "Registered $board ($mac)"
}

monitor() { "$PIO" device monitor -p "$1" -b 115200; }

upload() {
    local port
    port=$(find_port "$1")
    echo "==> $1 on $port"
    pio_run "$1" -t upload --upload-port "$port"
}

case "${1:-}" in
    register)
        is_board "${2:-}" || usage
        register "$2" ;;
    monitor)
        is_board "${2:-}" || usage
        port=$(find_port "$2")
        monitor "$port" ;;
    build)
        for board in $BOARDS; do echo "==> $board"; pio_run "$board"; done ;;
    all)
        connected=$(scan)
        for board in $BOARDS; do
            mac=$(registered_mac "$board")
            port=$(echo "$connected" | awk -v m="$mac" 'm != "" && $1 == m && !found { print $2; found = 1 }')
            if [ -z "$port" ]; then echo "==> $board: not connected, skipping"; continue; fi
            echo "==> $board on $port"
            pio_run "$board" -t upload --upload-port "$port"
        done ;;
    *)
        is_board "${1:-}" || usage
        upload "$1"
        if [ "${2:-}" = "monitor" ]; then
            port=$(find_port "$1")
            monitor "$port"
        fi ;;
esac
