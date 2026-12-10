#!/bin/bash
# Copy the team's MuJoCo campus twin (1:10 USC map + JetAuto) from origin/shreyash-dev into
# jetauto_toolkit/twin_assets/ (gitignored). The team branch itself is never changed or merged.
#   ./fetch_twin_assets.sh              without the 29 MB point cloud
#   ./fetch_twin_assets.sh --pointcloud with it
# Settings: twin section of twin_dashboard.yaml (source branch, folder).
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
TOOLKIT="$(cd "$HERE/../.." && pwd)"
CFG="$HERE/twin_dashboard.yaml"
get() { python3 -c "import yaml;c=yaml.safe_load(open('$CFG'));print(c$1)"; }
BRANCH="$(get "['twin']['source_branch']")"
SRC="$(get "['twin']['source_dir']")"
OUT="$TOOLKIT/$(get "['twin']['assets_dir']")"
if [ -d "$TOOLKIT/../coord_core" ]; then REPO="$(cd "$TOOLKIT/.." && pwd)"; else REPO="$TOOLKIT/CSCI-513"; fi
echo "+ git -C $REPO fetch origin ${BRANCH#origin/}"
git -C "$REPO" fetch origin "${BRANCH#origin/}"
EXCL=(":(exclude)$SRC/source" ":(exclude,glob)$SRC/*.png")
[ "$1" = "--pointcloud" ] || EXCL+=(":(exclude)$SRC/assets/pointcloud")
TMP="$(mktemp -d)"
echo "+ git -C $REPO archive $BRANCH -- $SRC ${EXCL[*]} | tar -x -C $TMP"
git -C "$REPO" archive "$BRANCH" -- "$SRC" "${EXCL[@]}" | tar -x -C "$TMP"
rm -rf "$OUT" && mkdir -p "$(dirname "$OUT")" && mv "$TMP/$SRC" "$OUT" && rm -rf "$TMP"
git -C "$REPO" rev-parse "$BRANCH" > "$OUT/SOURCE_COMMIT"
echo "$BRANCH:$SRC" >> "$OUT/SOURCE_COMMIT"
echo "Twin assets in $OUT ($(du -sh "$OUT" | cut -f1)), from $(head -1 "$OUT/SOURCE_COMMIT")"
