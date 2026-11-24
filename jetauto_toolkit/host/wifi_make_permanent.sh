#!/bin/bash
# Run on the robot's HOST OS:  bash ~/docker/tmp/wifi_make_permanent.sh
# Makes the robot join your saved Wi-Fi on every boot instead of starting the HW- hotspot.
# Undo:  sudo systemctl enable --now hw_wifi.service
LOG=~/docker/tmp/wifi_log.txt
exec > >(tee "$LOG") 2>&1
date
echo "== Disable Hiwonder hotspot at boot"
sudo systemctl disable hw_wifi.service
systemctl is-enabled hw_wifi.service

echo "== NetworkManager must not ignore wlan0"
grep -n 'unmanaged' /etc/NetworkManager/NetworkManager.conf || echo "OK: wlan0 is managed"

echo "== Saved Wi-Fi connection: auto-connect on boot"
CON=$(nmcli -t -f NAME,DEVICE con show --active | awk -F: '$2=="wlan0"{print $1}')
if [ -n "$CON" ]; then
    sudo nmcli con mod "$CON" connection.autoconnect yes connection.autoconnect-priority 10
    nmcli -f connection.id,connection.autoconnect,connection.autoconnect-priority con show "$CON"
else
    echo "wlan0 is not connected right now; connect from the top-bar menu first, then rerun."
fi
nmcli dev status | grep -E 'wlan0|eth0'
echo "Done. Reboot to test: sudo reboot"
