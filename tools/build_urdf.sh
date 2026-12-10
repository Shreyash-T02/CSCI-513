#!/usr/bin/env bash
# Flatten the ROS2 xacro robot descriptions into plain .urdf files that any
# URDF viewer can open, with no ROS installation required.
#
#   tools/build_urdf.sh          build the URDFs
#   tools/build_urdf.sh --serve  build, then serve the viewer and open a browser
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/Robot_Description files"
OUT="$ROOT/viewer"
PORT="${PORT:-8531}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

MENTORPI="$SRC/Robot_we_are_going_to_buy"
JETACKER="$SRC/Shaili's_Robot"

# --- dependencies ------------------------------------------------------------
command -v python3 >/dev/null || { echo "error: python3 is required."; exit 1; }

if ! command -v xacro >/dev/null && ! python3 -c 'import xacro' 2>/dev/null; then
    echo "xacro not found - installing it (pip install xacro)..."
    python3 -m pip install --quiet xacro || {
        echo "error: could not install xacro. Install it manually:"
        echo "         python3 -m pip install xacro"
        exit 1; }
fi

# The pip package may land as a console script or as an importable module only.
if command -v xacro >/dev/null; then XACRO=(xacro)
else XACRO=(python3 -c 'import sys,xacro; sys.argv[0]="xacro"; xacro.main()'); fi

# sed -i differs between BSD (macOS) and GNU (Linux), so substitute in python.
subst() { # subst <file> <find> <replace>
    python3 -c 'import sys,pathlib
p=pathlib.Path(sys.argv[1]); p.write_text(p.read_text().replace(sys.argv[2], sys.argv[3]))' "$@"
}

# --- build -------------------------------------------------------------------
mkdir -p "$OUT/pkg"
# Stable, space-free paths for the mesh files.
ln -sfn "$MENTORPI" "$OUT/pkg/mentorpi_description"
ln -sfn "$JETACKER" "$OUT/pkg/jetacker_description"

# xacro resolves $(find <pkg>) through ament, which does not exist here.
# Pre-substitute it with the real directory in a scratch copy instead.
prepare() {
    local pkg="$1" dir="$2" f
    rm -rf "$TMP/$pkg"
    cp -R "$dir/urdf" "$TMP/$pkg"
    for f in "$TMP/$pkg"/*.xacro; do
        subst "$f" "\$(find $pkg)/urdf" "$TMP/$pkg"
    done
}

# Flatten one entry point, then point package:// at the symlinks above.
build() {
    local pkg="$1" entry="$2" out="$3"
    "${XACRO[@]}" "$TMP/$pkg/$entry" -o "$OUT/$out" >/dev/null
    subst "$OUT/$out" "package://" "pkg/"
    # xacro stamps its input path into a header comment; that is a scratch
    # directory, so rewrite it to the real source for reproducible output.
    subst "$OUT/$out" "$TMP/$pkg/" "Robot_Description files/.../$pkg/urdf/"
    printf '  %-26s %s links\n' "$out" "$(grep -c '<link' "$OUT/$out")"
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

# --- optional: serve ---------------------------------------------------------
# The viewer must be served over http; opening index.html as a file:// URL is
# blocked by the browser (ES modules and fetch are not allowed from file://).
if [ "${1:-}" = "--serve" ]; then
    URL="http://127.0.0.1:$PORT/"
    if curl -s -o /dev/null --max-time 2 "$URL"; then
        echo "Already serving at $URL"
    else
        echo "Serving $OUT at $URL  (Ctrl+C to stop)"
        python3 -m http.server "$PORT" --bind 127.0.0.1 --directory "$OUT" >/dev/null 2>&1 &
        sleep 1
    fi
    if   command -v open     >/dev/null; then open "$URL"
    elif command -v xdg-open >/dev/null; then xdg-open "$URL"
    else echo "Open $URL in your browser."; fi
    wait 2>/dev/null || true
fi
