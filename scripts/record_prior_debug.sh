#!/usr/bin/env bash
# Record a second traversal for offline PCD matching and loop-closure checks.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/runtime_env.sh"
export PYTHONNOUSERSITE=1
extra=()
if [[ "${1:-}" == --raw ]]; then
  extra=(/front_lidar /rear_lidar /front_lidar/imu)
  shift
  echo "同时录制原始双雷达与 IMU，便于重新运行 Sapphire。请关注磁盘空间。"
fi
if (( $# > 1 )) || [[ "${1:-}" == -* ]]; then
  echo "用法 bash scripts/record_prior_debug.sh [--raw] [新目录]" >&2
  exit 2
fi
out="${1:-$HOME/prior_debug_$(date +%Y%m%d_%H%M%S)}"
if [[ -e "$out" || -L "$out" ]]; then
  echo "录包目录已存在，请换一个新目录 $out" >&2
  exit 2
fi
echo "录制回环和先验匹配数据到 $out"
echo "保持原定位运行，回到起点并停稳后按 Ctrl+C 结束录制。"
# Leave discovery on. Prior status topics only exist in the optional PCD mode.
# Subscribing to /sapphire/pgo/map would trigger expensive map reconstruction.
exec ros2 bag record -s sqlite3 -o "$out" --max-cache-size 134217728 \
  --qos-profile-overrides-path "$PROJECT3_ROOT/scripts/qos_prior_record.yaml" \
  /sapphire/odometry /local_mapping/lidar_world \
  /tf /tf_static /sapphire/pgo/graph /sapphire/trajectory \
  /sapphire/pgo/constraints /sapphire/pgo/map_from_odom /sapphire/diagnostics \
  /sapphire/pgo/pcd_observation /elevation/prior_metrics \
  /elevation_mapping_node/height_map_masked \
  /elevation/prior_status /elevation/relocalization_status \
  /elevation/map_from_odom /elevation/fused "${extra[@]}"
