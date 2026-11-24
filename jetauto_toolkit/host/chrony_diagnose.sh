#!/bin/bash
# Run on the robot's HOST OS (desktop terminal, NOT inside Docker):
#   bash ~/docker/tmp/jetauto_toolkit/host/chrony_diagnose.sh
# Collects why chrony won't start, then makes sure the clock is synced again (timesyncd)
# if chrony is not running. Changes nothing else.
# Log: ~/docker/tmp/chrony_diag.txt (inside Docker: ~/share/tmp/chrony_diag.txt).
LOG=~/docker/tmp/chrony_diag.txt
exec > >(tee "$LOG") 2>&1
say() { echo -e "\n== $*"; }
date; lsb_release -ds 2>/dev/null; uname -r

say "chrony service status"
systemctl status chrony --no-pager -l | tail -20
say "chrony journal"
journalctl -u chrony -n 40 --no-pager
say "unit file"
systemctl cat chrony --no-pager
say "config and folders"
cat /etc/chrony/chrony.conf; ls -la /var/log/chrony /var/lib/chrony /etc/chrony 2>&1
say "try chronyd in the foreground for 8 s (shows the exact error)"
sudo timeout 8 chronyd -d -f /etc/chrony/chrony.conf 2>&1 | tail -15
say "AppArmor / kernel messages about chronyd"
dmesg 2>/dev/null | grep -iE "chrony|apparmor.*chronyd" | tail -10
say "who uses UDP 123 / 323"
sudo ss -ulpn | grep -E ":123 |:323 " || echo "nothing"

say "make sure the clock is synced"
if systemctl is-active --quiet chrony; then
    echo "chrony is running"; chronyc tracking
else
    sudo systemctl enable --now systemd-timesyncd
    echo "chrony not running -> systemd-timesyncd: $(systemctl is-active systemd-timesyncd)"
fi
timedatectl status | grep -E "synchronized|NTP service"
