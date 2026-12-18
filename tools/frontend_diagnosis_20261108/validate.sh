#!/usr/bin/env bash
set -euo pipefail
base=/home/lw/slam-research
run=$base/results/diagnosis/corridor01-frontend-diagnosis-20261108-001
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/fast_lio_ws:/ws:ro" -v "$base/frontend_diagnostics/20261108-001/source:/diag:ro" \
 -v "$run:/run-experiment:ro" -v /mnt/d/projects/fast-lio2-learning/tools/frontend_diagnosis_20261108:/tools:ro \
 slam-research-fastlio-scpgo:noetic-gtsam403-v1 /run-experiment/ros.sh python3 /tools/validate_prepared.py \
 2>&1 | tee "$run/checks/launch-static.log"
bash -n "$run/run.sh" "$run/ros.sh"
sha256sum -c "$base/results/baseline/corridor01-full-b1-20261103-001/config/executable.sha256"
