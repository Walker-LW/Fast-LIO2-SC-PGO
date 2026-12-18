#!/usr/bin/env bash
set -euo pipefail
base=/home/lw/slam-research
here=$(cd -- "$(dirname -- "$0")" && pwd)
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/frontend_diagnostics/range-20261108-001/source:/source:ro" \
 -v "$here:/tools-range:ro" -v /mnt/d/projects/fast-lio2-learning/tools/frontend_diagnosis_20261108:/tools-old:ro \
 slam-research-fastlio-scpgo:noetic-gtsam403-v1 \
 -lc 'source /opt/ros/noetic/setup.bash; mkdir /test-log; g++ -std=c++14 -O2 -I/usr/include/eigen3 -I/source /tools-range/test_policy.cpp -o /policy && /policy /test-log && g++ -std=c++14 -O2 -I/usr/include/eigen3 -I/source /tools-range/test_fixture.cpp -o /fixture && python3 /tools-range/test_analysis.py' \
 2>&1 | tee "$base/frontend_diagnostics/range-20261108-001/tests-$(date +%s).log"
