#!/bin/bash
# Run on the robot's HOST OS (desktop terminal, NOT inside Docker):
#   bash ~/docker/tmp/wifi_setup.sh
# Stops the Hiwonder hotspot, gives wlan0 back to NetworkManager, and joins your Wi-Fi.
# Log: ~/docker/tmp/wifi_log.txt (inside Docker: ~/share/tmp/wifi_log.txt). No passwords logged.
LOG=~/docker/tmp/wifi_log.txt
exec > >(tee "$LOG") 2>&1
say() { echo -e "\n\033[1;36m== $*\033[0m"; }
date

say "1. Stop the Hiwonder hotspot"
sudo systemctl stop hw_wifi.service
sudo pkill -f create_ap; sudo pkill hostapd
sleep 2

say "2. Hiwonder Wi-Fi config (for reference)"
grep -nE 'conf|mode|MODE|ssid|SSID' ~/hiwonder-toolbox/hw_wifi.py | grep -viE 'pass|psk' | head -20
ls ~/hiwonder-toolbox/

say "3. Let NetworkManager manage wlan0"
grep -rn 'unmanaged' /etc/NetworkManager/ 2>/dev/null
for f in $(grep -rlE 'unmanaged-devices.*wlan0' /etc/NetworkManager/ 2>/dev/null); do
    sudo cp "$f" "$f.bak.hiwonder"
    sudo sed -i -E '/unmanaged-devices/ s/(interface-name:)?wlan0[,;]?//g; /unmanaged-devices\s*=\s*$/d' "$f"
    echo "edited $f (backup: $f.bak.hiwonder)"; cat "$f"
done
echo "Restarting NetworkManager (ethernet blips for a few seconds)..."
sudo systemctl restart NetworkManager
sleep 8
sudo nmcli dev set wlan0 managed yes
sudo nmcli radio wifi on
sleep 4
nmcli dev status | grep -E 'wlan0|eth0'

say "4. Networks in range"
for i in 1 2 3; do
    sudo nmcli dev wifi rescan 2>/dev/null; sleep 5
    LIST=$(nmcli -f SSID,SIGNAL,SECURITY dev wifi list)
    [ "$(echo "$LIST" | wc -l)" -gt 1 ] && break
    echo "scan empty, retrying ($i)..."
done
echo "$LIST" | head -25

read -rp "Network name (SSID) to join, exactly as listed: " SSID
SEC=$(nmcli -t -f SSID,SECURITY dev wifi list | grep -F "$SSID:" | head -1 | cut -d: -f2)
echo "Joining '$SSID' (security: ${SEC:-NOT FOUND IN SCAN})"
sudo nmcli con delete "$SSID" >/dev/null 2>&1
if [[ "$SEC" == *802.1X* ]]; then
    read -rp "Username (e.g. yourname@usc.edu): " USER_ID
    read -rsp "Password: " PASS; echo
    sudo nmcli con add type wifi ifname wlan0 con-name "$SSID" ssid "$SSID" \
        wifi-sec.key-mgmt wpa-eap 802-1x.eap peap 802-1x.phase2-auth mschapv2 \
        802-1x.identity "$USER_ID" 802-1x.password "$PASS" connection.autoconnect yes
    sudo nmcli con up "$SSID"
else
    read -rsp "Password (blank if open): " PASS; echo
    if [ -n "$PASS" ]; then sudo nmcli dev wifi connect "$SSID" password "$PASS" ifname wlan0
    else sudo nmcli dev wifi connect "$SSID" ifname wlan0; fi
fi

say "5. Result"
sleep 6
nmcli dev status | grep -E 'wlan0|eth0'
ip -4 -br addr show wlan0
if ping -c2 -W3 -I wlan0 8.8.8.8 >/dev/null; then
    echo "Internet over Wi-Fi: OK"
    read -rp "Keep Wi-Fi after reboot? This turns OFF the HW- hotspot at boot (undo: sudo systemctl enable hw_wifi) [y/N] " KEEP
    [[ "$KEEP" =~ ^[Yy] ]] && sudo systemctl disable hw_wifi.service && echo "hw_wifi disabled at boot."
else
    echo "Internet over Wi-Fi: FAILED"
    journalctl -u NetworkManager --since "-2 min" --no-pager | grep -iE 'wlan0|supplicant|reason|fail' \
        | grep -v 'Authorization check' | tail -25
fi
echo -e "\nLog saved to $LOG"
