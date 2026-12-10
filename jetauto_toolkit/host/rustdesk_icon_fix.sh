#!/bin/bash
# Run on the ROBOT DESKTOP (host), as user jetauto (NOT with sudo):
#     bash ~/docker/tmp/jetauto_toolkit/host/rustdesk_icon_fix.sh
# Puts a RustDesk icon on the Desktop, in the app menu and the dock, then opens RustDesk.
[ "$(id -u)" = 0 ] && { echo "Run WITHOUT sudo (as jetauto)."; exit 1; }
BIN=$(command -v rustdesk || ls /usr/bin/rustdesk /usr/lib/rustdesk/rustdesk 2>/dev/null | head -1)
[ -n "$BIN" ] || { echo "RustDesk is NOT installed. Run rustdesk_setup.sh first."; exit 1; }
ICON=$(ls /usr/share/icons/hicolor/256x256/apps/rustdesk.png /usr/share/icons/hicolor/*/apps/rustdesk.* \
          /usr/share/rustdesk/files/rustdesk.png 2>/dev/null | head -1); ICON=${ICON:-rustdesk}
DESK="$(xdg-user-dir DESKTOP 2>/dev/null)"; [ -d "$DESK" ] || DESK="$HOME/Desktop"
APPS="$HOME/.local/share/applications"; mkdir -p "$DESK" "$APPS"

cat > "$APPS/rustdesk.desktop" <<EOD
[Desktop Entry]
Type=Application
Name=RustDesk
Comment=Remote desktop
Exec=$BIN
Icon=$ICON
Terminal=false
Categories=Network;RemoteAccess;
EOD
cp "$APPS/rustdesk.desktop" "$DESK/rustdesk.desktop"
chmod +x "$APPS/rustdesk.desktop" "$DESK/rustdesk.desktop"
gio set "$DESK/rustdesk.desktop" metadata::trusted true 2>/dev/null
gio set "$DESK/rustdesk.desktop" metadata::trusted yes 2>/dev/null
update-desktop-database "$APPS" 2>/dev/null

# Ubuntu 18.04 GNOME: make sure desktop icons are switched on
gsettings set org.gnome.desktop.background show-desktop-icons true 2>/dev/null
# Pin to dock
if fav=$(gsettings get org.gnome.shell favorite-apps 2>/dev/null) && ! grep -q rustdesk <<<"$fav"; then
    [ "$fav" = "@as []" ] && new="['rustdesk.desktop']" || new="${fav%]*}, 'rustdesk.desktop']"
    gsettings set org.gnome.shell favorite-apps "$new"
fi
# Refresh desktop
pcmanfm --desktop-off >/dev/null 2>&1 && (pcmanfm --desktop >/dev/null 2>&1 &)
nohup "$BIN" >/dev/null 2>&1 &

echo "--- diagnostic info (include this in a bug report if the icon is still missing) ---"
echo "Desktop session : ${XDG_CURRENT_DESKTOP:-?} / ${DESKTOP_SESSION:-?}"
echo "Desktop folder  : $DESK"; ls -la "$DESK" | grep -i rustdesk
echo "RustDesk binary : $BIN  ($($BIN --version 2>/dev/null))"
echo "Icon            : $ICON"
echo "Service         : $(systemctl is-active rustdesk 2>/dev/null)"
echo "RustDesk ID     : $($BIN --get-id 2>/dev/null)"
echo "RustDesk window should open now. Also find it via the app menu / dock (search 'RustDesk')."
echo "If the Desktop icon shows as a text file: right-click it -> 'Allow Launching'."
