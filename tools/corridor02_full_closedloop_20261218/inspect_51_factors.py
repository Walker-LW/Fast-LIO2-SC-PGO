"""Inspect all 51 accepted loop factors and 202 ICP candidates in scpgo-corridor02-extrinsic-on-20261216-001."""
import json
import math
from pathlib import Path

run = Path("/home/lw/slam-research/results/scpgo/scpgo-corridor02-extrinsic-on-20261216-001")
times = [float(x) for x in (run / "backend/times.txt").read_text().strip().splitlines()]
odom = []
for line in (run / "backend/odom_poses.txt").read_text().strip().splitlines():
    v = [float(x) for x in line.split()]
    odom.append((v[3], v[7], v[11]))

arc = [0.0]
for i in range(1, len(odom)):
    d = math.sqrt(sum((odom[i][k] - odom[i - 1][k]) ** 2 for k in range(3)))
    arc.append(arc[-1] + d)

icp_last = {}
factors = []
consumed = {}
with (run / "diagnostics/backend.jsonl").open() as f:
    for line in f:
        d = json.loads(line)
        ev = d["event"]
        if ev == "icp":
            icp_last[(d["previous"], d["current"])] = d
        elif ev == "loop_factor_added":
            factors.append(d)
        elif ev == "loop_factor_consumed":
            consumed[d["factor_id"]] = d

print(f"Total factors={len(factors)}, total_arc={arc[-1]:.2f} m, keyframes={len(odom)}")
print("fid | prev->cur | dt_s   | arc_m  | odom_d | meas_t | conf_m | conf/arc | src_n | gate_n | recip | full_mse | gate_mse")
for fac in factors:
    fid = fac["factor_id"]
    p, c = fac["previous"], fac["current"]
    dt = times[c] - times[p]
    da = arc[c] - arc[p]
    od = math.sqrt(sum((odom[c][k] - odom[p][k]) ** 2 for k in range(3)))
    m = fac["measurement_current_to_history"]
    mt = math.sqrt(m[0][3] ** 2 + m[1][3] ** 2 + m[2][3] ** 2) if isinstance(m[0], list) else math.sqrt(m[3] ** 2 + m[7] ** 2 + m[11] ** 2)
    con = consumed.get(fid, {})
    ue = con.get("post_update_unwhitened_error", [0] * 6)
    conf = math.sqrt(ue[3] ** 2 + ue[4] ** 2 + ue[5] ** 2)
    ic = icp_last.get((p, c), {})
    print(
        f"{fid:3d} | {p:3d}->{c:3d}  | {dt:6.1f} | {da:6.1f} | {od:6.2f} | {mt:6.2f} | "
        f"{conf:6.2f} | {conf / max(da, 1e-3):8.3f} | "
        f"{ic.get('source_n', 0):5d} | {ic.get('gate_n', 0):6d} | {ic.get('reciprocal_gate', 0):5d} | "
        f"{ic.get('full_mse', 0):8.4f} | {ic.get('gate_mse', 0):8.4f}"
    )

# Also check ALL 202 ICP candidates whose odom_dist < 15m (possible genuine revisit candidates!)
print("\n=== All ICP candidates with odom_dist < 15 m ===")
print("prev->cur | prev_t | cur_t  | arc_m  | odom_d | acc | src_n | gate_n | recip | full_mse | gate_mse")
for (p, c), ic in sorted(icp_last.items(), key=lambda kv: (kv[0][1], kv[0][0])):
    if c >= len(odom) or p >= len(odom):
        continue
    od = math.sqrt(sum((odom[c][k] - odom[p][k]) ** 2 for k in range(3)))
    if od < 15.0:
        da = arc[c] - arc[p]
        print(
            f"{p:3d}->{c:3d}  | {times[p]-times[0]:6.1f} | {times[c]-times[0]:6.1f} | {da:6.1f} | {od:6.2f} | "
            f"{str(ic.get('formal_accepted'))[0]}   | {ic.get('source_n',0):5d} | {ic.get('gate_n',0):6d} | "
            f"{ic.get('reciprocal_gate',0):5d} | {ic.get('full_mse',0):8.3f} | {ic.get('gate_mse',0):8.4f}"
        )
