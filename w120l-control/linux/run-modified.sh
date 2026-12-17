#!/bin/sh
set -eu
cd "$(dirname "$0")"
[ -x ./qemu-system-arm ] || chmod +x ./qemu-system-arm
echo "Allow a few minutes for startup. Use sh w120l-control.sh for buttons and Bluetooth."
exec python3 -B companion/boot_radio.py modified
