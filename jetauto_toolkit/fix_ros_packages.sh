#!/bin/bash
# Repairs the ROS 2 packages damaged by the old SD card (run INSIDE Docker).
# Reinstalls the EXACT same versions from the official ROS snapshot archive
# (snapshots.ros.org/humble/2024-05-23), SHA256-checked, plus rolls back the
# half-installed 2026 rmw-cyclonedds-cpp to its matching 2024 version.
set -euo pipefail
# REPAIR_DIR must hold debs/ (the downloaded .deb files) and snap_Packages (the snapshot index).
S=${REPAIR_DIR:?set REPAIR_DIR to the folder with debs/ and snap_Packages}
B=~/repair_backup_20261102
mkdir -p "$B"

echo "== backups -> $B"
sudo cp -a /var/lib/dpkg/info/ros-humble-rmw-implementation.list "$B/"
cp -a /opt/ros/humble/local/lib/python3.10/dist-packages/message_filters/__init__.py "$B/message_filters__init__.py"

echo "== re-verify downloaded packages"
cd "$S"
ok=0
for d in debs/*.deb; do
  f=pool/main/r/$(dpkg-deb -f "$d" Package)/$(basename "$d")
  want=$(awk -v f="$f" '/^Filename:/{fn=$2} /^SHA256:/{if(fn==f) print $2}' snap_Packages)
  echo "$want  $d" | sha256sum -c --quiet || { echo "CHECKSUM FAIL $d"; exit 1; }
  ok=$((ok+1))
done
echo "$ok packages verified"

echo "== rebuild corrupted dpkg file list for rmw-implementation"
dpkg-deb -c debs/ros-humble-rmw-implementation_*.deb \
  | awk '{p=$6; sub(/^\./,"",p); sub(/\/$/,"",p); if(p=="") p="/."; print p}' > rmw_impl.list
sudo cp rmw_impl.list /var/lib/dpkg/info/ros-humble-rmw-implementation.list

echo "== reinstall"
sudo DEBIAN_FRONTEND=noninteractive dpkg -i debs/*.deb
sudo dpkg --configure -a
sudo dpkg --audit && echo "dpkg: all packages configured"

echo "== test"
source /opt/ros/humble/setup.bash
ros2 pkg list | wc -l
echo "Done. Re-run your ROS checks to confirm the repair."
