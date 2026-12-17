#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/runtime_env.sh"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1
exec python3 "$PROJECT3_ROOT/scripts/prior/build_scene.py" "$@"
