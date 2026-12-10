#!/bin/bash
# One video per CSCI-513 scenario on the 1:10 USC campus twin, ready for Final Cut Pro:
# whole campus -> zoom to the road -> the run (robot + ghost cars, lock states) -> result card.
# Settings (scenarios, sites, speed, resolution, codec): twin_dashboard/render_video.yaml
#   ./render_videos.sh                              all scenarios, 1920x1080 .mp4
#   ./render_videos.sh --only campus_cross_2        just one
#   ./render_videos.sh --quick                      960x540 at twice the speed: a fast preview
# Videos go to CSCI-513/jetauto_recordings/scenario_videos/<date_time>/ (a Mac/laptop job: needs MuJoCo).
TOOLKIT="$(cd "$(dirname "$0")/.." && pwd)"
HERE="$TOOLKIT/scripts/twin_dashboard"

command -v ffmpeg >/dev/null || { echo "ffmpeg missing. Mac: brew install ffmpeg   Ubuntu: sudo apt install ffmpeg"; exit 1; }
MISSING=()
for pair in numpy:numpy yaml:pyyaml mujoco:mujoco PIL:pillow; do
    python3 -c "import ${pair%%:*}" 2>/dev/null || MISSING+=("${pair#*:}")
done
if [ ${#MISSING[@]} -gt 0 ]; then
    echo "+ python3 -m pip install --user ${MISSING[*]}"
    python3 -m pip install --user "${MISSING[@]}" || exit 1
fi
if [ ! -f "$TOOLKIT/twin_assets/map_scaled/usc_drive_1to10.xml" ]; then
    echo "+ $HERE/fetch_twin_assets.sh"
    "$HERE/fetch_twin_assets.sh" || exit 1
fi
echo "+ python3 $HERE/render_video.py $*"
exec python3 "$HERE/render_video.py" "$@"
