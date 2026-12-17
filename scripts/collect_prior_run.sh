#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source scripts/runtime_env.sh
export OPENBLAS_NUM_THREADS=1 PYTHONNOUSERSITE=1
exec /usr/bin/python3 -u scripts/collect_prior_run.py "$@"
