#!/bin/bash
# Run on the ROBOT DESKTOP (host OS, not Docker):
#     bash ~/docker/tmp/jetauto_toolkit/host/desktop_setup.sh
# 1. VS Code icon on the Desktop + pinned to the dock/menu. VS Code runs inside the
#    ROS 2 Docker container (where ROS, the scripts and Claude Code live).
# 2. RustDesk remote desktop: installed, starts at boot, permanent password you choose.
set -e
CONTAINER_HINT=72d9da07797c
DESK="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
APPS="$HOME/.local/share/applications"
BIN="$HOME/.local/bin"
mkdir -p "$DESK" "$APPS" "$BIN"
say() { printf '\n\033[1;36m== %s\033[0m\n' "$*"; }

say "1. VS Code launcher"
DOCKER=docker; docker ps >/dev/null 2>&1 || DOCKER="sudo docker"
cid=$($DOCKER ps -a --no-trunc --format '{{.ID}}' | grep "^$CONTAINER_HINT" | head -1)
[ -n "$cid" ] || { echo "ROS container $CONTAINER_HINT not found:"; $DOCKER ps -a; exit 1; }
name=$($DOCKER inspect -f '{{.Name}}' "$cid" | tr -d /)
echo "ROS container: $name ($CONTAINER_HINT)"

cat > "$BIN/jetauto-vscode" <<EOF
#!/bin/bash
# Opens VS Code (inside the ROS 2 container) on this screen.
DOCKER=docker; docker ps >/dev/null 2>&1 || DOCKER="pkexec docker"
\$DOCKER start $name >/dev/null 2>&1
xhost +local: >/dev/null 2>&1
exec \$DOCKER exec -d -u ubuntu -e DISPLAY="\${DISPLAY:-:0}" -e LANG=C.UTF-8 -e LC_ALL=C.UTF-8 \\
    -w /home/ubuntu/jetauto_toolkit $name \\
    bash -lc 'code --no-sandbox /home/ubuntu/jetauto_toolkit'
EOF
chmod +x "$BIN/jetauto-vscode"

ICON=/usr/share/icons/hicolor/256x256/apps/code.png
$DOCKER cp "$name:/usr/share/pixmaps/vscode.png" "$HOME/.local/share/vscode-jetauto.png" 2>/dev/null \
  && ICON="$HOME/.local/share/vscode-jetauto.png" || ICON=utilities-terminal

cat > "$APPS/jetauto-vscode.desktop" <<EOF
[Desktop Entry]
Type=Application
Name=VS Code (JetAuto)
Comment=VS Code with ROS 2, SLAM tasks and Claude Code
Exec=$BIN/jetauto-vscode
Icon=$ICON
Terminal=false
Categories=Development;IDE;
StartupWMClass=Code
EOF
cp "$APPS/jetauto-vscode.desktop" "$DESK/"
chmod +x "$DESK/jetauto-vscode.desktop" "$APPS/jetauto-vscode.desktop"
gio set "$DESK/jetauto-vscode.desktop" metadata::trusted true 2>/dev/null || true

# Pin to the dock (GNOME / Ubuntu dock) if present
if gsettings get org.gnome.shell favorite-apps >/dev/null 2>&1; then
    fav=$(gsettings get org.gnome.shell favorite-apps)
    if ! grep -q jetauto-vscode <<<"$fav"; then
        if [ "$fav" = "@as []" ]; then new="['jetauto-vscode.desktop']"
        else new="${fav%]*}, 'jetauto-vscode.desktop']"; fi
        gsettings set org.gnome.shell favorite-apps "$new" && echo "Pinned to dock."
    fi
else
    echo "(No GNOME dock found: use the Desktop icon, or right-click it in the app menu to add to panel.)"
fi
echo "VS Code icon on Desktop: $DESK/jetauto-vscode.desktop"

say "2. RustDesk remote desktop"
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
echo "Desktop icons: VS Code (JetAuto), RustDesk. Double-click them; if asked, choose 'Trust and Launch'."
