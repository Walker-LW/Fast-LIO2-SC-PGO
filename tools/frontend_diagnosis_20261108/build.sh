#!/usr/bin/env bash
set -euo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd)
base=/home/lw/slam-research
dest=$base/frontend_diagnostics/20261108-001
mkdir -p "$base/frontend_diagnostics"
mkdir "$dest"
python3 "$here/instrument.py" "$base/fast_lio_ws/src/M3DGR/baseline_systems/Fast_LIO2_M3DGR/src/fast_lio2" "$dest/source"
cp "$here/diagnostic.hpp" "$here/CMakeLists.txt" "$dest/source/"
mkdir "$dest/source/scripts" "$dest/source/Log" "$dest/source/PCD"
cat > "$dest/source/package.xml" <<'XML'
<package format="2"><name>fastlio_diagnostics</name><version>0.0.1</version><description>Record-only isolated FAST-LIO2 diagnosis</description><maintainer email="local@example.invalid">Local</maintainer><license>GPL-2.0</license><buildtool_depend>catkin</buildtool_depend></package>
XML
docker run --rm --network none --entrypoint /bin/bash \
 -v "$base/fast_lio_ws:/ws:ro" -v "$dest:/work" \
 slam-research-fastlio-scpgo:noetic-gtsam403-v1 \
 -lc 'source /opt/ros/noetic/setup.bash; source /ws/devel/setup.bash; cmake -S /work/source -B /work/build && cmake --build /work/build -j2 && cp /work/build/fastlio_mapping_diag /work/source/scripts/' \
 2>&1 | tee "$dest/build.log"
sha256sum "$dest/source/scripts/fastlio_mapping_diag" "$base/fast_lio_ws/devel/lib/fast_lio/fastlio_mapping" > "$dest/binaries.sha256"
echo "Build complete: $dest"
