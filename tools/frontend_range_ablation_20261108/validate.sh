#!/usr/bin/env bash
set -euo pipefail
base=/home/lw/slam-research
run=$base/results/diagnosis/corridor01-observation-range50-target-20261108-001
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/fast_lio_ws:/ws:ro" -v "$base/frontend_diagnostics/range-20261108-001/source:/diag:ro" \
 -v "$base/results/diagnosis/corridor01-frontend-diagnosis-20261108-001:/reference:ro" \
 -v "$run:/run-experiment:ro" -v "$here:/tools-range:ro" \
 slam-research-fastlio-scpgo:noetic-gtsam403-v1 /run-experiment/ros.sh python3 /tools-range/validate.py \
 2>&1 | tee "$run/checks/static-validation.log"
bash -n "$run/run.sh" "$run/ros.sh"
sha256sum -c "$run/config/frozen.sha256" > "$run/checks/frozen-validation.log"
