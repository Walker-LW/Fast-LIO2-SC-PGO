#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
base=/home/lw/slam-research
dest=$base/frontend_diagnostics/20261108-001
cp "$here/diagnostic.hpp" "$here/CMakeLists.txt" "$dest/source/"
docker run --rm --network none --entrypoint /bin/bash -v "$base/fast_lio_ws:/ws:ro" -v "$dest:/work" \
 slam-research-fastlio-scpgo:noetic-gtsam403-v1 -lc 'source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; cmake -S /work/source -B /work/build && cmake --build /work/build -j2 && cp /work/build/fastlio_mapping_diag /work/source/scripts/' \
 2>&1 | tee "$dest/rebuild-$(date +%s).log"
sha256sum "$dest/source/scripts/fastlio_mapping_diag" "$base/fast_lio_ws/devel/lib/fast_lio/fastlio_mapping" > "$dest/binaries.sha256"
