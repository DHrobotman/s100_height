#!/usr/bin/env bash
# Replay processed localization outputs; never start Sapphire again.
set -e
source "$(dirname "${BASH_SOURCE[0]}")/runtime_env.sh"
export ROS_DOMAIN_ID="${REPLAY_ROS_DOMAIN_ID:-25}"
exec /usr/bin/python3 "$PROJECT3_ROOT/scripts/replay.py" "$@"
