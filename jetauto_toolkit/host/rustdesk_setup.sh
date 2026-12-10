#!/bin/bash
# Run on the ROBOT DESKTOP (host OS, Ubuntu 18.04), not inside Docker:
#     bash ~/docker/tmp/jetauto_toolkit/host/rustdesk_setup.sh
# Installs RustDesk, starts it at boot, sets a permanent password, prints the ID.
set -e
DESK="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"; mkdir -p "$DESK"
say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }
say "RustDesk remote desktop"
if ! command -v rustdesk >/dev/null; then
    arch=$(dpkg --print-architecture)   # arm64 on the Jetson
    url=$(curl -fsSL https://api.github.com/repos/rustdesk/rustdesk/releases/latest \
          | grep -o "https://[^\"]*aarch64\.deb" | head -1)
    [ "$arch" = arm64 ] && [ -n "$url" ] || { echo "Could not find RustDesk arm64 .deb"; exit 1; }
    tmp=$(mktemp -d); echo "Downloading $url"
    curl -fL -o "$tmp/rustdesk.deb" "$url"
    sudo apt-get install -y "$tmp/rustdesk.deb" || { sudo dpkg -i "$tmp/rustdesk.deb"; sudo apt-get -f install -y; }
fi
if ! rustdesk --version >/dev/null 2>&1; then
    echo "Latest RustDesk won't run on this Ubuntu 18.04; installing 1.2.3 (last 18.04-compatible)"
    tmp=$(mktemp -d)
    curl -fL -o "$tmp/rd.deb" https://github.com/rustdesk/rustdesk/releases/download/1.2.3/rustdesk-1.2.3-aarch64.deb
    sudo apt-get install -y --allow-downgrades "$tmp/rd.deb"
fi
echo "RustDesk version: $(rustdesk --version 2>/dev/null)"
sudo systemctl enable --now rustdesk 2>/dev/null || true
[ -f /usr/share/applications/rustdesk.desktop ] && cp /usr/share/applications/rustdesk.desktop "$DESK/" \
  && chmod +x "$DESK/rustdesk.desktop" && gio set "$DESK/rustdesk.desktop" metadata::trusted true 2>/dev/null || true
if gsettings get org.gnome.shell favorite-apps >/dev/null 2>&1; then
    fav=$(gsettings get org.gnome.shell favorite-apps)
    grep -q rustdesk <<<"$fav" || gsettings set org.gnome.shell favorite-apps "${fav%]*}, 'rustdesk.desktop']"
fi

echo
echo "Choose a STRONG permanent RustDesk password (12+ chars). Anyone with the ID + password"
echo "can control this robot, so don't reuse a password and don't share it publicly."
while true; do
    read -rsp "RustDesk password: " p1; echo
    read -rsp "Repeat: " p2; echo
    [ "$p1" = "$p2" ] && [ ${#p1} -ge 12 ] && break
    echo "Passwords differ or shorter than 12 characters, try again."
done
sudo rustdesk --password "$p1" >/dev/null 2>&1 || rustdesk --password "$p1"
unset p1 p2
sleep 2
echo; echo "RustDesk ID: $(sudo rustdesk --get-id 2>/dev/null || rustdesk --get-id)"
echo "Install RustDesk on your laptop/phone, enter this ID, then the password."

say "Done"
echo "Tip: if the RustDesk screen is black when connecting, a monitor (or HDMI dummy plug) must be attached and the user logged in."
