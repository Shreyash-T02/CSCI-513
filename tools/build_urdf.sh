#!/usr/bin/env bash
# Flatten the ROS2 xacro robot descriptions into plain .urdf files that any
# URDF viewer can open without a ROS installation.
#
# Usage: tools/build_urdf.sh
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/Robot_Description files"
OUT="$ROOT/viewer"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

MENTORPI="$SRC/Robot_we_are_going_to_buy"
JETACKER="$SRC/Shaili's_Robot"

mkdir -p "$OUT/pkg"
# Stable, space-free paths for the mesh files.
ln -sfn "$MENTORPI" "$OUT/pkg/mentorpi_description"
ln -sfn "$JETACKER" "$OUT/pkg/jetacker_description"

# xacro resolves $(find <pkg>) through ament, which does not exist here.
# Pre-substitute it with the real directory in a scratch copy instead.
prepare() {
    local pkg="$1" dir="$2"
    rm -rf "$TMP/$pkg"
    cp -R "$dir/urdf" "$TMP/$pkg"
    find "$TMP/$pkg" -type f -name '*.xacro' -exec \
        sed -i '' "s|\$(find $pkg)/urdf|$TMP/$pkg|g" {} +
}

# Flatten one entry point, then point package:// at the symlinks above.
build() {
    local pkg="$1" entry="$2" out="$3"
    xacro "$TMP/$pkg/$entry" -o "$OUT/$out" >/dev/null
    sed -i '' "s|package://|pkg/|g" "$OUT/$out"
    printf '  %-26s %s\n' "$out" "$(grep -c '<link' "$OUT/$out") links"
}

prepare mentorpi_description "$MENTORPI"
prepare jetacker_description "$JETACKER"

echo "Building URDFs into $OUT:"
MACHINE_TYPE=MentorPi_Mecanum build mentorpi_description mentorpi.xacro mentorpi_mecanum.urdf
MACHINE_TYPE=MentorPi_Acker   build mentorpi_description mentorpi.xacro mentorpi_acker.urdf
LIDAR_TYPE=A1                 build jetacker_description jetacker.xacro jetacker_a1.urdf
LIDAR_TYPE=A1                 build jetacker_description jetacker_steering.xacro jetacker_steering.urdf
LIDAR_TYPE=G4                 build jetacker_description jetacker.xacro jetacker_g4.urdf

cp "$ROOT/tools/viewer.html" "$OUT/index.html"
echo "  index.html                 browser viewer"
