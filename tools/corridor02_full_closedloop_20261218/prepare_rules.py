"""Prepare generic rule-based loop factor list from scpgo-corridor02-extrinsic-on-20261216-001
and run GTSAM ISAM2 replay comparing:
  - sys1_orig_backend:    ext=on frontend + original B backend (all 51 factors, Cauchy=1, v=0.5)
  - sys3a_rule1_only:     ext=on frontend + Rule 1 (odom drift<=15%) on accepted factors + Cauchy=10, v=0.02
  - sys3b_rule1_and_2:    ext=on frontend + Rule 1 + Rule 2 (gate_mse<=0.15, gate_ratio>=0.90, recip>=300) + Cauchy=10, v=0.02
  - sys3c_rule1_2_v005:   same as 3b with v=0.05 (sensitivity check)

No hardcoded frame IDs anywhere; loop selection is 100% driven by the physical/geometric rules.
"""
import json
import math
from pathlib import Path
import numpy as np


def main():
    run = Path("/new_run")
    out = Path("/out")

    times = [float(x) for x in (run / "backend/times.txt").read_text().strip().splitlines()]
    odom_mats = []
    for line in (run / "backend/odom_poses.txt").read_text().strip().splitlines():
        M = np.eye(4)
        M[:3, :] = np.array([float(x) for x in line.split()]).reshape(3, 4)
        odom_mats.append(M)
    n_kf = len(odom_mats)

    # Cumulative arc length
    arc = [0.0]
    for i in range(1, n_kf):
        arc.append(arc[-1] + float(np.linalg.norm(odom_mats[i][:3, 3] - odom_mats[i - 1][:3, 3])))

    # Parse all ICP events (deduplicated by (prev, cur) keeping first occurrence in stream order)
    # and all original loop_factor_added events
    icp_events = []
    seen_pairs = set()
    orig_factors = []
    with (run / "diagnostics/backend.jsonl").open() as f:
        for line in f:
            d = json.loads(line)
            ev = d["event"]
            if ev == "icp":
                p, c = d["previous"], d["current"]
                if p < n_kf and c < n_kf:
                    # Transform matrix_current_to_history -> compute conflict against odom
                    # In SC-PGO: factor measurement z = T_prev_cur (current to history)
                    # BetweenFactor(prev, cur, z) expects T_prev^-1 * T_cur == z
                    M_meas = np.array(d["matrix_current_to_history"], dtype=float)
                    if M_meas.size == 16:
                        M_meas = M_meas.reshape(4, 4)
                    M_odom_rel = np.linalg.inv(odom_mats[p]) @ odom_mats[c]
                    conflict_m = float(np.linalg.norm(M_odom_rel[:3, 3] - M_meas[:3, 3]))
                    da = arc[c] - arc[p]
                    drift_ratio = conflict_m / max(da, 1e-3)
                    src_n = int(d.get("source_n", 0))
                    gate_n = int(d.get("gate_n", 0))
                    recip = int(d.get("reciprocal_gate", 0))
                    gate_mse = float(d["gate_mse"]) if d.get("gate_mse") is not None else 1e9
                    full_mse = float(d.get("full_mse", 1e9))
                    gate_ratio = gate_n / max(src_n, 1)

                    # Generic physical rules (zero frame-ID hardcoding):
                    # Rule 1: Odometry physical consistency (conflict <= max(5.0 m, 0.15 * arc))
                    pass_r1 = conflict_m <= max(5.0, 0.15 * da)
                    # Rule 2: Common effective support domain scoring
                    pass_r2 = (gate_mse <= 0.15) and (gate_ratio >= 0.90) and (recip >= 300)

                    if (p, c) not in seen_pairs:
                        seen_pairs.add((p, c))
                        icp_events.append({
                            "prev": p, "cur": c,
                            "formal_accepted": bool(d.get("formal_accepted", False)),
                            "pass_r1": pass_r1, "pass_r2": pass_r2,
                            "conflict_m": round(conflict_m, 4),
                            "arc_m": round(da, 2),
                            "drift_ratio": round(drift_ratio, 4),
                            "src_n": src_n, "gate_n": gate_n, "recip": recip,
                            "gate_ratio": round(gate_ratio, 4),
                            "gate_mse": round(gate_mse, 5),
                            "full_mse": round(full_mse, 5),
                            "matrix": M_meas.tolist(),
                        })
            elif ev == "loop_factor_added":
                M_meas = np.array(d["measurement_current_to_history"], dtype=float).reshape(4, 4)
                orig_factors.append({"prev": d["previous"], "cur": d["current"], "matrix": M_meas.tolist()})

    sel_r1_orig = [e for e in icp_events if e["formal_accepted"] and e["pass_r1"]]
    sel_r1_r2 = [e for e in icp_events if e["pass_r1"] and e["pass_r2"]]

    print(f"Total unique ICP pairs evaluated: {len(icp_events)}")
    print(f"Original accepted factors: {len(orig_factors)}")
    print(f"Selected by Rule 1 (on original accepted): {[(e['prev'], e['cur'], e['conflict_m'], e['drift_ratio']) for e in sel_r1_orig]}")
    print(f"Selected by Rule 1 + Rule 2 (all ICP):     {[(e['prev'], e['cur'], e['conflict_m'], e['drift_ratio'], e['recip'], e['gate_mse']) for e in sel_r1_r2]}")

    # Write input files for C++ GTSAM solver
    with (out / "odom_poses.txt").open("w") as f:
        for M in odom_mats:
            f.write(" ".join(f"{M[i, j]:.17g}" for i in range(3) for j in range(4)) + "\n")

    def write_loops(fname, loop_list):
        with (out / fname).open("w") as f:
            f.write(f"{len(loop_list)}\n")
            for e in loop_list:
                M = e["matrix"]
                f.write(f"{e['prev']} {e['cur']} " + " ".join(f"{M[i][j]:.17g}" for i in range(4) for j in range(4)) + "\n")

    write_loops("loops_orig51.txt", orig_factors)
    write_loops("loops_r1.txt", sel_r1_orig)
    write_loops("loops_r1_r2.txt", sel_r1_r2)

    selection_report = {
        "rules": {
            "rule1_odom_consistency": "conflict_m <= max(5.0, 0.15 * arc_m)",
            "rule2_common_support": "gate_mse <= 0.15 and gate_n/src_n >= 0.90 and reciprocal_gate >= 300",
        },
        "total_unique_icp": len(icp_events),
        "orig_accepted_factors": len(orig_factors),
        "rule1_on_orig_accepted": [{k: v for k, v in e.items() if k != "matrix"} for e in sel_r1_orig],
        "rule1_and_rule2_all_icp": [{k: v for k, v in e.items() if k != "matrix"} for e in sel_r1_r2],
    }
    (out / "selection.json").write_text(json.dumps(selection_report, indent=2, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    main()
