#!/usr/bin/env bash
# Local workstation only. ROS domain and Zenoh routing are inherited.
set -eo pipefail
source "$(dirname "$0")/runtime_env.sh"
scene="${1:-$PROJECT3_ROOT/maps/scene_002}"
[[ -s "$scene/elevation_map.pcd" ]] || { echo "找不到 $scene/elevation_map.pcd" >&2; exit 2; }
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 "$PROJECT3_ROOT/scripts/prior/rviz_prior.py" "$scene" &
view=$!
QT_SCREEN_SCALE_FACTORS=1 QT_SCALE_FACTOR=1 rviz2 -d "$PROJECT3_ROOT/rviz/prior.rviz" &
gui=$!
cleanup() {
  kill "$view" "$gui" 2>/dev/null || true
  wait "$view" "$gui" 2>/dev/null || true
}
trap cleanup EXIT
wait -n "$view" "$gui"
