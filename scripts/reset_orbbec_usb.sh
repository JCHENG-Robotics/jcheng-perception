#!/usr/bin/env bash
# Reset the Orbbec USB cameras without a physical replug.
#
# A SIGKILLed SDK process can leave the UVC interface wedged: the USB devices
# still enumerate but /dev/video* does not come back. Toggling each Orbbec
# device's `authorized` flag forces a re-enumeration so uvcvideo binds again.
# The live_fused_target.py SIGTERM handler makes this unnecessary for a normal
# `kill`; this script is the recovery path for SIGKILL / power-loss cases.
#
# Run as root: sudo scripts/reset_orbbec_usb.sh
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
    echo "run as root (sudo $0)" >&2
    exit 1
fi

found=0
for device in /sys/bus/usb/devices/*; do
    [ -f "$device/idVendor" ] || continue
    [ "$(cat "$device/idVendor")" = "2bc5" ] || continue
    found=1
    echo "reset $(basename "$device") (product $(cat "$device/idProduct"))"
    echo 0 > "$device/authorized"
    sleep 1
    echo 1 > "$device/authorized"
done
if [ "$found" -eq 0 ]; then
    echo "no Orbbec USB device found" >&2
    exit 1
fi

nodes=0
for _ in $(seq 1 15); do
    nodes=$(ls /dev/video* 2>/dev/null | wc -l)
    if [ "$nodes" -ge 8 ]; then
        echo "video nodes: $nodes"
        exit 0
    fi
    sleep 1
done
echo "video nodes did not return (found $nodes)" >&2
exit 1
