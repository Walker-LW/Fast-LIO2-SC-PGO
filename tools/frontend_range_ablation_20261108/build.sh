#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
base=/home/lw/slam-research
python3 "$here/generate.py"
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/fast_lio_ws:/ws:ro" -v "$base/frontend_diagnostics/range-20261108-001:/work" \
 slam-research-fastlio-scpgo:noetic-gtsam403-v1 \
 -lc 'source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; cmake -S /work/source -B /work/build && cmake --build /work/build -j2 && cp /work/build/fastlio_mapping_diag /work/source/scripts/' \
 2>&1 | tee "$base/frontend_diagnostics/range-20261108-001/build.log"
