"""Evaluate SC-PGO backend run on extrinsic_est_en=true frontend output.

Runs inside frozen Docker image with read-only mounts:
  /new_run  -> /home/lw/slam-research/results/scpgo/scpgo-corridor02-extrinsic-on-20261216-001
  /orig_b   -> /home/lw/slam-research/results/scpgo/scpgo-corridor02-indoor-b-20261111-001
  /tools    -> /mnt/d/projects/fast-lio2-learning/tools
  /out      -> /mnt/d/projects/fast-lio2-learning/tools/corridor02_extrinsic_scpgo_20261216/results-001
"""
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_poses(path: Path):
    mats = []
    for line in path.read_text().strip().splitlines():
        vals = [float(x) for x in line.split()]
        M = np.eye(4)
        M[:3, :] = np.array(vals).reshape(3, 4)
        mats.append(M)
    return mats


def read_pcd_xyz(path: Path):
    with path.open("rb") as f:
        header = []
        while True:
            line = f.readline().decode("ascii")
            header.append(line.strip())
            if line.startswith("DATA"):
                break
        sizes = [int(x) for x in [l for l in header if l.startswith("SIZE")][0].split()[1:]]
        points = int([l for l in header if l.startswith("POINTS")][0].split()[1])
        stride = sum(sizes)
        raw = f.read(points * stride)
        arr = np.frombuffer(raw, dtype=np.uint8).reshape(points, stride)
        return arr[:, :12].copy().view(np.float32).reshape(points, 3)


def pose_diff(T_est, T_ref):
    dt = float(np.linalg.norm(T_est[:3, 3] - T_ref[:3, 3]))
    dR = T_ref[:3, :3].T @ T_est[:3, :3]
    tr = float(np.clip((np.trace(dR) - 1.0) / 2.0, -1.0, 1.0))
    dr = math.degrees(math.acos(tr))
    dxyz = (T_est[:3, 3] - T_ref[:3, 3]).tolist()
    return {"trans_err_m": round(dt, 4), "rot_err_deg": round(dr, 3), "dxyz_m": [round(x, 4) for x in dxyz]}


def nearest_kf(times, t_ref):
    k = int(np.argmin(np.abs(times - t_ref)))
    return k, float(times[k] - t_ref)


def main():
    new_run = Path("/new_run")
    orig_b = Path("/orig_b")
    tools = Path("/tools")
    out = Path("/out")

    closed = json.loads((new_run / "checks/closed.json").read_text())
    expected_in = json.loads((new_run / "checks/expected-frontend-input.json").read_text())

    # Load new run poses and timestamps
    times = np.array([float(x) for x in (new_run / "backend/times.txt").read_text().strip().splitlines()])
    odom_poses = load_poses(new_run / "backend/odom_poses.txt")
    opt_poses = load_poses(new_run / "backend/optimized_poses.txt")
    n_kf = len(times)
    assert len(odom_poses) == n_kf and len(opt_poses) == n_kf
    t0 = float(times[0])

    # Load historical B reference timestamps for window 10/259 and doorway 15/243
    orig_times = [float(x) for x in (orig_b / "backend/times.txt").read_text().strip().splitlines()]
    win_ref = np.array([float(x) for x in (tools / "corridor02_factor64_20261119/results-002/replacement.txt").read_text().split()]).reshape(4, 4)
    door_ref = np.array(json.loads((tools / "corridor02_avia_doorway_20261122/results-001/15-243/result.json").read_text())["stages"]["local"]["matrix"], dtype=float)

    # Parse backend.jsonl
    events = {"pg_pair": 0, "keyframe": 0, "sc_query": 0, "loop_enqueued": 0, "icp": 0, "icp_accepted": 0, "loop_factor_added": 0, "loop_factor_consumed": 0}
    revisit_icp = []
    accepted_factors = []
    consumed_by_id = {}
    with (new_run / "diagnostics/backend.jsonl").open() as f:
        for line in f:
            d = json.loads(line)
            ev = d["event"]
            if ev in events:
                events[ev] += 1
            if ev == "icp":
                if d.get("formal_accepted"):
                    events["icp_accepted"] += 1
                cur = d["current"]
                prev = d["previous"]
                if cur < n_kf and (times[cur] - t0) >= 255.0:
                    revisit_icp.append({
                        "prev": prev, "cur": cur,
                        "prev_rel_s": round(float(times[prev] - t0), 2),
                        "cur_rel_s": round(float(times[cur] - t0), 2),
                        "accepted": bool(d["formal_accepted"]),
                        "full_mse": round(float(d["full_mse"]), 5),
                        "gate_n": int(d["gate_n"]),
                        "source_n": int(d["source_n"]),
                        "gate_mse": round(float(d["gate_mse"]), 5) if d["gate_mse"] is not None else None,
                    })
            elif ev == "loop_factor_added":
                accepted_factors.append({
                    "factor_id": d["factor_id"],
                    "prev": d["previous"], "cur": d["current"],
                    "prev_rel_s": round(float(times[d["previous"]] - t0), 2) if d["previous"] < n_kf else None,
                    "cur_rel_s": round(float(times[d["current"]] - t0), 2) if d["current"] < n_kf else None,
                })
            elif ev == "loop_factor_consumed":
                consumed_by_id[d["factor_id"]] = {
                    "update_id": d["update_id"],
                    "cauchy_weight": round(float(d["post_update_cauchy_model_weight"]), 6),
                    "whitened_norm": round(float(d["post_update_base_whitened_norm"]), 4),
                    "unwhitened_trans_m": round(float(np.linalg.norm(d["post_update_unwhitened_error"][3:6])), 4),
                }

    for af in accepted_factors:
        if af["factor_id"] in consumed_by_id:
            af.update(consumed_by_id[af["factor_id"]])

    # Revisit accepted factors (cur_rel_s >= 255s)
    revisit_accepted = [af for af in accepted_factors if af["cur_rel_s"] is not None and af["cur_rel_s"] >= 255.0]

    # Anchor evaluation (note: nearest keyframe in new run might have small dt vs orig B keyframes; record dt explicitly)
    anchors = {}
    for label, ka_orig, kb_orig, ref_m in [
        ("window_10_259", 10, 259, win_ref),
        ("doorway_15_243", 15, 243, door_ref),
    ]:
        ka, dta = nearest_kf(times, orig_times[ka_orig])
        kb, dtb = nearest_kf(times, orig_times[kb_orig])
        rel_odom = np.linalg.inv(odom_poses[ka]) @ odom_poses[kb]
        rel_opt = np.linalg.inv(opt_poses[ka]) @ opt_poses[kb]
        anchors[label] = {
            "kf_a": ka, "dt_a_s": round(dta, 3),
            "kf_b": kb, "dt_b_s": round(dtb, 3),
            "before_pgo": pose_diff(rel_odom, ref_m),
            "after_pgo": pose_diff(rel_opt, ref_m),
        }

    # Global PGO displacement stats
    disps = [float(np.linalg.norm(opt_poses[k][:3, 3] - odom_poses[k][:3, 3])) for k in range(n_kf)]
    max_k = int(np.argmax(disps))
    end_before = float(np.linalg.norm(odom_poses[-1][:3, 3] - odom_poses[0][:3, 3]))
    end_after = float(np.linalg.norm(opt_poses[-1][:3, 3] - opt_poses[0][:3, 3]))
    z_before = np.array([p[2, 3] for p in odom_poses])
    z_after = np.array([p[2, 3] for p in opt_poses])

    # Side-by-side 2D preview (same keyframes, 40m filter, stride 10, common XY bounds & aspect)
    scans_dir = new_run / "backend/Scans"
    body_pts = []
    total_raw = 0
    for k in range(n_kf):
        xyz = read_pcd_xyz(scans_dir / f"{k:06d}.pcd")
        total_raw += len(xyz)
        d2 = np.sum(xyz * xyz, axis=1)
        mask = np.isfinite(d2) & (d2 <= 40.0 * 40.0)
        body_pts.append(xyz[mask][::10])

    def build_xy(ps):
        pts = [(ps[k][:3, :3] @ body_pts[k].T).T[:, :2] + ps[k][:2, 3] for k in range(n_kf) if len(body_pts[k])]
        return np.vstack(pts), np.array([p[:3, 3] for p in ps])

    xy_bef, tr_bef = build_xy(odom_poses)
    xy_aft, tr_aft = build_xy(opt_poses)
    all_x = np.concatenate([xy_bef[:, 0], xy_aft[:, 0]])
    all_y = np.concatenate([xy_bef[:, 1], xy_aft[:, 1]])
    xmin, xmax = float(np.quantile(all_x, 0.002)) - 2.0, float(np.quantile(all_x, 0.998)) + 2.0
    ymin, ymax = float(np.quantile(all_y, 0.002)) - 2.0, float(np.quantile(all_y, 0.998)) + 2.0

    fig, axes = plt.subplots(1, 2, figsize=(14, 6.5), sharex=True, sharey=True)
    for ax, title, xy, tr in [
        (axes[0], "Before PGO (extrinsic_est_en=true Frontend)", xy_bef, tr_bef),
        (axes[1], "After SC-PGO (Original B Backend Params)", xy_aft, tr_aft),
    ]:
        ax.scatter(xy[:, 0], xy[:, 1], s=0.18, c="#3b6e8c", alpha=0.35, rasterized=True)
        ax.plot(tr[:, 0], tr[:, 1], color="#d62728", lw=1.3, label="trajectory")
        ax.scatter([tr[0, 0]], [tr[0, 1]], color="#2ca02c", s=45, zorder=5, label="KF 0")
        ax.set_title(title, fontsize=11)
        ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(alpha=0.25)
    axes[0].legend(loc="lower left", fontsize=8)
    fig.suptitle("Corridor02 (extrinsic_est_en=true) + SC-PGO: Before vs After PGO (Common Frame, Bounds & Scale)", fontsize=12)
    fig.tight_layout()
    map_png = out / "maps-before-after.png"
    fig.savefig(map_png, dpi=160); plt.close(fig)

    summary = {
        "closed": closed,
        "expected_frontend_input": expected_in,
        "keyframes": n_kf,
        "events": events,
        "max_pgo_disp_m": round(disps[max_k], 5),
        "max_pgo_disp_kf": max_k,
        "end_dist_before_m": round(end_before, 4),
        "end_dist_after_m": round(end_after, 4),
        "z_span_before_m": round(float(z_before.max() - z_before.min()), 4),
        "z_span_after_m": round(float(z_after.max() - z_after.min()), 4),
        "anchors": anchors,
        "revisit_icp_count_t_ge_255s": len(revisit_icp),
        "revisit_icp_events_t_ge_255s": revisit_icp,
        "revisit_accepted_factors_t_ge_255s": revisit_accepted,
        "total_raw_scan_points": total_raw,
        "displayed_points_per_panel": int(len(xy_bef)),
        "common_xy_bounds": [xmin, xmax, ymin, ymax],
        "map_png_sha256": hashlib.sha256(map_png.read_bytes()).hexdigest(),
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
