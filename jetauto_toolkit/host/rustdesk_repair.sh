#!/bin/bash
# Run on the ROBOT DESKTOP (host) as jetauto (it asks for sudo itself):
#     bash ~/docker/tmp/jetauto_toolkit/host/rustdesk_repair.sh
# Removes the broken RustDesk install, installs an Ubuntu-18.04-compatible version,
# adds the Desktop icon and sets a permanent password. Log: ~/docker/tmp/rustdesk_log.txt
LOG="$HOME/docker/tmp/rustdesk_log.txt"
exec > >(tee "$LOG") 2>&1
say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
cd "$(mktemp -d)"

say "1. Remove broken RustDesk package"
sudo dpkg --remove --force-remove-reinstreq rustdesk 2>/dev/null
sudo apt-get -f install -y
sudo dpkg --configure -a

say "2. Install RustDesk (18.04-compatible version)"
ok=
HERE="$(dirname "$(readlink -f "$0")")"
sudo rm -f /usr/bin/rustdesk          # stale link from the first failed install
# Patched RustDesk 1.2.3 (built by Claude): dropped gstreamer1.0-pipewire dependency
# (Wayland-only, not in 18.04) and made the postinst symlink step not fail.
if sudo apt-get install -y "$HERE/rustdesk-1.2.3-jetauto-arm64.deb" && /usr/bin/rustdesk --version; then
    ok=1.2.3
fi
[ -n "$ok" ] || { echo "RustDesk install FAILED. Tell Claude: the log is in ~/docker/tmp/rustdesk_log.txt"; exit 1; }
echo "Installed RustDesk $ok"
sudo systemctl enable --now rustdesk 2>/dev/null; sleep 2
echo "Service: $(systemctl is-active rustdesk 2>/dev/null)"

say "3. Desktop icon"
bash "$HERE/rustdesk_icon_fix.sh"

say "4. Permanent password"
echo "Choose a STRONG password (12+ chars). Anyone with ID + password controls this robot."
while true; do
    read -rsp "RustDesk password: " p1; echo
    read -rsp "Repeat: " p2; echo
    [ "$p1" = "$p2" ] && [ ${#p1} -ge 12 ] && break
    echo "Passwords differ or shorter than 12 characters, try again."
done
sudo /usr/bin/rustdesk --password "$p1" >/dev/null 2>&1 || /usr/bin/rustdesk --password "$p1" >/dev/null 2>&1
unset p1 p2; sleep 2
say "Done"
echo "RustDesk ID: $(sudo /usr/bin/rustdesk --get-id 2>/dev/null || /usr/bin/rustdesk --get-id)"
echo "On your laptop/phone: install RustDesk, enter this ID, then your password."
