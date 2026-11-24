#!/bin/bash
# Run on the robot's HOST OS (desktop terminal, NOT inside Docker):
#   sudo bash ~/docker/tmp/jetauto_toolkit/host/move_to_ssd.sh
#
# Moves the robot's system from the failing SD card to the SanDisk USB SSD:
#   1. ERASES the SSD and formats it ext4 (label JETAUTO_ROOT)
#   2. Copies the running system (SD card) onto it, logging unreadable files
#   3. Adds an "ssd" boot entry and makes it the default. The SD card entry stays
#      in the boot menu as "primary", and the SD card itself is not modified apart
#      from that boot menu file (backup saved next to it).
# Log: ~/docker/tmp/ssd_log.txt   Undo boot change: sudo bash .../revert_boot.sh
set -uo pipefail
LOG=/home/jetauto/docker/tmp/ssd_log.txt
exec > >(tee "$LOG") 2>&1
die() { echo -e "\033[1;31mSTOP: $*\033[0m"; exit 1; }
say() { echo -e "\n\033[1;36m== $*\033[0m"; }
[ "$(id -u)" = 0 ] || die "run with sudo"
date

say "1. Safety checks"
for t in rsync parted wipefs mkfs.ext4 blkid partprobe python3 findmnt; do
    command -v $t >/dev/null || die "missing tool: $t (install with: sudo apt install rsync parted)"
done
ROOTDEV=$(findmnt -no SOURCE /)
echo "running system is on: $ROOTDEV"
SSD=""
for b in /sys/block/sd*; do
    [ -e "$b" ] || continue
    model=$(cat "$b/device/model" | xargs)
    gb=$(( $(cat "$b/size") / 2 / 1024 / 1024 ))
    echo "found /dev/$(basename "$b"): $model, $gb GB"
    [[ "$model" == *"Portable SSD"* && $gb -gt 500 ]] && SSD=/dev/$(basename "$b")
done
[ -n "$SSD" ] || die "SanDisk Portable SSD not found"
[[ "$ROOTDEV" == "$SSD"* ]] && die "system is already running from the SSD"
lsblk -o NAME,SIZE,FSTYPE,LABEL,MOUNTPOINT "$SSD"
echo
echo "Everything on $SSD (including the WinToUSB Windows install) will be ERASED."
read -rp "Type ERASE to continue: " ok
[ "$ok" = ERASE ] || die "cancelled, nothing changed"

say "2. Partition and format the SSD"
for p in $(lsblk -lno NAME "$SSD" | tail -n +2); do umount "/dev/$p" 2>/dev/null; done
wipefs -a "$SSD" || die "wipefs failed"
parted -s "$SSD" mklabel gpt mkpart JETAUTO_ROOT ext4 1MiB 100% || die "parted failed"
partprobe "$SSD"; sleep 3
PART=${SSD}1
mkfs.ext4 -F -L JETAUTO_ROOT "$PART" || die "mkfs failed"
PARTUUID=$(blkid -s PARTUUID -o value "$PART")
echo "new partition $PART PARTUUID=$PARTUUID"

say "3. Copy the system (about 50 GB, 20-40 minutes)"
mkdir -p /mnt/ssd && mount "$PART" /mnt/ssd || die "mount failed"
rsync -aAXHx --numeric-ids --info=progress2 --exclude=/swapfile / /mnt/ssd/ 2> /tmp/rsync_err.txt
rc=$?
grep -iE 'error|failed|cannot' /tmp/rsync_err.txt > /home/jetauto/docker/tmp/ssd_unreadable_files.txt
echo "rsync exit code $rc ($(wc -l < /home/jetauto/docker/tmp/ssd_unreadable_files.txt) file errors, list in docker/tmp/ssd_unreadable_files.txt)"
[ $rc -eq 0 ] || [ $rc -eq 23 ] || [ $rc -eq 24 ] || die "copy failed (rc=$rc)"
mkdir -p /mnt/ssd/{proc,sys,dev,run,tmp,mnt,media}; chmod 1777 /mnt/ssd/tmp
grep -q swapfile /mnt/ssd/etc/fstab && sed -i '/swapfile/ s/^/#/' /mnt/ssd/etc/fstab
df -h /mnt/ssd | tail -1

say "4. Boot menu: add 'ssd' entry as default"
CHANGED=0
for conf in /boot/extlinux/extlinux.conf /mnt/ssd/boot/extlinux/extlinux.conf; do
    [ -f "$conf" ] || continue
    grep -q "root=/dev/mmcblk1p1" "$conf" || { echo "skip $conf (no root=/dev/mmcblk1p1)"; continue; }
    cp -n "$conf" "$conf.before-ssd"
    python3 - "$conf" "$PARTUUID" <<'PY'
import re, sys
path, partuuid = sys.argv[1], sys.argv[2]
text = open(path).read()
if 'LABEL ssd' in text:
    sys.exit(0)
# copy the first LABEL block (the SD card entry) and point it at the SSD
m = re.search(r'(?m)^LABEL\s+\S+\n(?:[ \t]+\S.*(?:\n|\Z))*', text)
block = m.group(0)
ssd = re.sub(r'(?m)^LABEL\s+\S+', 'LABEL ssd', block, count=1)
ssd = re.sub(r'(?m)^(\s*MENU LABEL).*', r'\1 JetAuto on USB SSD', ssd)
ssd = ssd.replace('root=/dev/mmcblk1p1', f'root=PARTUUID={partuuid} rootwait rootdelay=5')
text = text.replace(block, ssd.rstrip('\n') + '\n\n' + block, 1)
text = re.sub(r'(?m)^DEFAULT\s+\S+', 'DEFAULT ssd', text)
text = re.sub(r'(?m)^TIMEOUT\s+\d+', 'TIMEOUT 50', text)
open(path, 'w').write(text)
PY
    echo "--- $conf changes:"; diff "$conf.before-ssd" "$conf"
    CHANGED=1
done
[ $CHANGED = 1 ] || die "no boot config found to update; SSD has the copy but boot is unchanged"
sync; umount /mnt/ssd

say "Done"
echo "Reboot with:  sudo reboot"
echo "After reboot, check:  findmnt /   (should show $PART)"
echo "If it does not boot: watch the HDMI screen during boot and pick 'primary' in the menu"
echo "(5 s window), or unplug the SSD. Then run revert_boot.sh."
