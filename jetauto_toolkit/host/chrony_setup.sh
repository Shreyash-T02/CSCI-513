#!/bin/bash
# Run on the robot's HOST OS (desktop terminal, NOT inside Docker):
#   bash ~/docker/tmp/jetauto_toolkit/host/chrony_setup.sh [laptop-ip]
# Replaces systemd-timesyncd with chrony so the clock never jumps during a run:
#   makestep 1.0 3 -> the clock may be stepped only during chrony's first 3 updates after it
#   starts (and only if it is off by more than 1 s); after that it is only slewed (run a little
#   fast or slow), never jumped. timesyncd, Ubuntu's default, steps whenever it is off > 0.4 s.
# With a laptop IP, the robot also follows the laptop's clock (run chrony on the laptop too),
# which keeps robot and laptop within about a millisecond on the local Wi-Fi.
# Log: ~/docker/tmp/chrony_log.txt (inside Docker: ~/share/tmp/chrony_log.txt).
LOG=~/docker/tmp/chrony_log.txt
exec > >(tee "$LOG") 2>&1
say() { echo -e "\n\033[1;36m== $*\033[0m"; }
LAPTOP=$1
date

say "1. Time service now"
timedatectl status 2>/dev/null | grep -E "synchronized|NTP service|Time zone" || timedatectl
for s in systemd-timesyncd ntp chrony; do echo "$s: $(systemctl is-active $s 2>/dev/null)"; done

say "2. Install chrony"
sudo apt-get install -y chrony

say "3. Write /etc/chrony/chrony.conf (original kept as chrony.conf.orig)"
[ -f /etc/chrony/chrony.conf.orig ] || sudo cp /etc/chrony/chrony.conf /etc/chrony/chrony.conf.orig
sudo tee /etc/chrony/chrony.conf >/dev/null <<EOF
# Robot Shazam time sync for HIL runs (written by chrony_setup.sh)
pool pool.ntp.org iburst maxsources 4
server time.google.com iburst
${LAPTOP:+server $LAPTOP iburst prefer}
keyfile /etc/chrony/chrony.keys
driftfile /var/lib/chrony/chrony.drift
logdir /var/log/chrony
# Step only in the first 3 updates after start, and only if off by > 1 s; then slew only.
makestep 1.0 3
rtcsync
EOF
cat /etc/chrony/chrony.conf

say "4. Use chrony instead of timesyncd (only one service may adjust the clock)"
sudo systemctl disable --now systemd-timesyncd 2>/dev/null
sudo systemctl disable --now ntp 2>/dev/null
sudo systemctl enable chrony
# Not "restart": chrony 3.2's start script refuses to start while the old chronyd is still
# exiting ("Another chronyd may already be running"), which leaves nothing running.
sudo systemctl stop chrony
for i in $(seq 1 20); do pgrep -x chronyd >/dev/null || break; sleep 0.5; done
sudo pkill -x chronyd 2>/dev/null; sleep 1
sudo systemctl start chrony
sleep 3
if ! systemctl is-active --quiet chrony; then
    say "chrony did not start: putting timesyncd back so the clock stays synced"
    systemctl status chrony --no-pager -l | tail -15
    journalctl -u chrony -n 25 --no-pager
    sudo systemctl disable chrony
    sudo systemctl enable --now systemd-timesyncd
    echo "systemd-timesyncd: $(systemctl is-active systemd-timesyncd)"
    exit 1
fi

say "5. Wait 30 s for the first updates, then check"
sleep 30
chronyc tracking
chronyc sources -v
echo
echo "Ready for runs when 'Leap status' is Normal and 'System time' is small."
echo "Undo: sudo cp /etc/chrony/chrony.conf.orig /etc/chrony/chrony.conf; sudo systemctl disable --now chrony; sudo systemctl enable --now systemd-timesyncd"
