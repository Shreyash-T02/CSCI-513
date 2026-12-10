#!/bin/bash
# Run on the HOST OS:  sudo bash ~/docker/tmp/jetauto_toolkit/host/revert_boot.sh
# Restores the original boot menu so the robot boots from the SD card again.
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
conf=/boot/extlinux/extlinux.conf
[ -f "$conf.before-ssd" ] || { echo "no backup at $conf.before-ssd"; exit 1; }
cp "$conf.before-ssd" "$conf" && echo "Restored $conf. Reboot to boot from the SD card."
