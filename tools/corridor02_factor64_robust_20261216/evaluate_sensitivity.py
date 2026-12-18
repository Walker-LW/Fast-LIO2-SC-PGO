"""Evaluate factor 64 Cauchy/variance sensitivity arms against:
1. Exact reproduction of historical B (baseline_c1 vs results-002/poses-original.txt)
2. Window 10/259 local 3-frame reference (verified factor 64 anchor)
3. Doorway 15/243 independent local reference (no loop factor on 15/243)
4. Global trajectory displacement & side-by-side 2D map preview (same keyframes/bounds/scale)
"""
import csv
import hashlib
import json
import math
import struct
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load_poses(path):
    mats = []
    for line in Path(path).read_text().strip().splitlines():
        vals = [float(x) for x in line.split()]
        M = np.eye(4)
        M[:3, :] = np.array(vals).reshape(3, 4)
        mats.append(M)
    return mats


def load_4x4(path):
    vals = [float(x) for x in Path(path).read_text().split()]
    return np.array(vals).reshape(4, 4)


def rel_pose(T_a, T_b):
    return np.linalg.inv(T_a) @ T_b


def pose_diff(T_est, T_ref):
    dt = np.linalg.norm(T_est[:3, 3] - T_ref[:3, 3])
    dR = T_ref[:3, :3].T @ T_est[:3, :3]
    tr = np.clip((np.trace(dR) - 1.0) / 2.0, -1.0, 1.0)
    dr = math.degrees(math.acos(tr))
    return float(dt), float(dr), (T_est[:3, 3] - T_ref[:3, 3]).tolist()


def read_pcd_xyz(path):
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline().decode("ascii")
            header.append(line.strip())
            if line.startswith("DATA"):
                break
        data_type = header[-1].split()[1]
        fields = [l for l in header if l.startswith("FIELDS")][0].split()[1:]
        sizes = [int(x) for x in [l for l in header if l.startswith("SIZE")][0].split()[1:]]
        points = int([l for l in header if l.startswith("POINTS")][0].split()[1])
        stride = sum(sizes)
        if data_type == "binary":
            raw = f.read(points * stride)
            arr = np.frombuffer(raw, dtype=np.uint8).reshape(points, stride)
            xyz = arr[:, :12].copy().view(np.float32).reshape(points, 3)
            return xyz
        else:
            raise RuntimeError(f"Unsupported PCD data type: {data_type}")


def main():
    out = Path("/out")
    ref = Path("/ref")
    door_json = Path("/tools/corridor02_avia_doorway_20261122/results-001/15-243/result.json")
    scans_dir = Path("/original/backend/Scans")

    # 1. Load references
    hist_poses = load_poses(ref / "poses-original.txt")
    raw_odom_lines = (ref / "graph-input-odom.tum").read_text().strip().splitlines()
    # Build raw odom poses from TUM (tx ty tz qx qy qz qw)
    raw_poses = []
    for line in raw_odom_lines:
        _, x, y, z, qx, qy, qz, qw = [float(v) for v in line.split()]
        R = np.array([
            [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
            [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
            [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)],
        ])
        M = np.eye(4); M[:3, :3] = R; M[:3, 3] = [x, y, z]
        raw_poses.append(M)

    win_ref = load_4x4(ref / "replacement.txt")
    door_data = json.loads(door_json.read_text(encoding="utf-8"))
    door_ref = np.array(door_data["stages"]["local"]["matrix"], dtype=float)

    # Read arm metrics from C++ output
    arm_rows = list(csv.DictReader((out / "arm-metrics.csv").open()))
    arms = [r["arm"] for r in arm_rows]
    poses_by_arm = {a: load_poses(out / f"poses-{a}.txt") for a in arms}

    # Check exact baseline reproduction against historical results-002/poses-original.txt
    base_max_diff = max(
        float(np.max(np.abs(poses_by_arm["baseline_c1"][k] - hist_poses[k])))
        for k in range(281)
    )

    eval_rows = []
    for r in arm_rows:
        a = r["arm"]
        ps = poses_by_arm[a]
        # Window 10/259
        w_dt, w_dr, w_dxyz = pose_diff(rel_pose(ps[10], ps[259]), win_ref)
        # Doorway 15/243 (independent holdout anchor)
        d_dt, d_dr, d_dxyz = pose_diff(rel_pose(ps[15], ps[243]), door_ref)
        # Start-end 0/280 distance
        se_dist = float(np.linalg.norm(ps[280][:3, 3] - ps[0][:3, 3]))
        # Max displacement vs baseline_c1
        disps = [float(np.linalg.norm(ps[k][:3, 3] - poses_by_arm["baseline_c1"][k][:3, 3])) for k in range(281)]
        max_k = int(np.argmax(disps))
        z_span = float(max(p[2, 3] for p in ps) - min(p[2, 3] for p in ps))
        eval_rows.append({
            **r,
            "win_10_259_trans_err_m": round(w_dt, 4),
            "win_10_259_rot_err_deg": round(w_dr, 3),
            "win_dZ_m": round(w_dxyz[2], 4),
            "door_15_243_trans_err_m": round(d_dt, 4),
            "door_15_243_rot_err_deg": round(d_dr, 3),
            "door_dZ_m": round(d_dxyz[2], 4),
            "end_0_280_dist_m": round(se_dist, 4),
            "z_span_m": round(z_span, 4),
            "max_disp_vs_base_m": round(disps[max_k], 4),
            "max_disp_kf": max_k,
        })

    # Write evaluation CSV
    with (out / "evaluation.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(eval_rows[0].keys()))
        w.writeheader()
        w.writerows(eval_rows)

    # 2. Build side-by-side 2D map preview (same 281 keyframes, stride 10, common XY bounds & aspect)
    # Preload body scans (stride 10 per scan, deterministic)
    body_pts = []
    total_raw_pts = 0
    for k in range(281):
        pcd_path = scans_dir / f"{k:06d}.pcd"
        xyz = read_pcd_xyz(pcd_path)
        total_raw_pts += len(xyz)
        # Keep finite points within 40m for clean indoor overview (same subset across all panels)
        d2 = np.sum(xyz * xyz, axis=1)
        mask = np.isfinite(d2) & (d2 <= 40.0 * 40.0)
        body_pts.append(xyz[mask][::10])

    panels = [
        ("Before PGO (Frontend Odom)", raw_poses),
        ("Original B (Cauchy=1, v=0.5)", poses_by_arm["baseline_c1"]),
        ("Factor 64: Cauchy=20, v=0.5", poses_by_arm["cauchy_20"]),
        ("Factor 64: Gaussian, v=0.5", poses_by_arm["gaussian_v05"]),
        ("Factor 64: Gaussian, v=0.05", poses_by_arm["gaussian_v005"]),
        ("Factor 64: Gaussian, v=0.01", poses_by_arm["gaussian_v001"]),
    ]

    clouds_xy = []
    trajs_xyz = []
    for _, ps in panels:
        pts_list = []
        for k in range(281):
            p = body_pts[k]
            if len(p) == 0:
                continue
            pw = (ps[k][:3, :3] @ p.T).T + ps[k][:3, 3]
            pts_list.append(pw[:, :2])
        clouds_xy.append(np.vstack(pts_list))
        trajs_xyz.append(np.array([p[:3, 3] for p in ps]))

    # Common XY bounds across all panels
    all_x = np.concatenate([c[:, 0] for c in clouds_xy])
    all_y = np.concatenate([c[:, 1] for c in clouds_xy])
    xmin, xmax = float(np.quantile(all_x, 0.002)) - 2.0, float(np.quantile(all_x, 0.998)) + 2.0
    ymin, ymax = float(np.quantile(all_y, 0.002)) - 2.0, float(np.quantile(all_y, 0.998)) + 2.0

    fig, axes = plt.subplots(2, 3, figsize=(16, 10), sharex=True, sharey=True)
    for ax, (title, _), cxy, tr in zip(axes.flat, panels, clouds_xy, trajs_xyz):
        ax.scatter(cxy[:, 0], cxy[:, 1], s=0.15, c="#3b6e8c", alpha=0.35, rasterized=True)
        ax.plot(tr[:, 0], tr[:, 1], color="#d62728", lw=1.2, label="trajectory")
        ax.scatter([tr[0, 0]], [tr[0, 1]], color="#2ca02c", s=35, zorder=5, label="KF 0")
        ax.scatter([tr[10, 0], tr[259, 0]], [tr[10, 1], tr[259, 1]], color="#ff7f0e", s=25, zorder=5, label="KF 10/259")
        ax.set_title(title, fontsize=10)
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(alpha=0.25)
    axes[0, 0].legend(loc="lower left", fontsize=7, markerscale=1.2)
    fig.suptitle("Corridor02 B Factor 64 (Window 10/259) Robust Scale & Variance Sensitivity (Common XY Frame & Scale)", fontsize=12)
    fig.tight_layout()
    map_png = out / "maps-side-by-side.png"
    fig.savefig(map_png, dpi=160)
    plt.close(fig)

    # Also plot Z-profile comparison across all arms
    fig, ax = plt.subplots(figsize=(11, 4.5))
    kf_idx = np.arange(281)
    for label, ps in panels:
        zs = [p[2, 3] for p in ps]
        ax.plot(kf_idx, zs, lw=1.4, label=label)
    ax.axvline(10, color="gray", ls="--", lw=0.8)
    ax.axvline(259, color="gray", ls="--", lw=0.8)
    ax.set_xlabel("Keyframe Index")
    ax.set_ylabel("Estimated Z [m]")
    ax.set_title("Corridor02 B: Estimated Z Trajectory under Factor 64 Robust/Variance Sweep")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    z_png = out / "z-trajectory-comparison.png"
    fig.savefig(z_png, dpi=150)
    plt.close(fig)

    meta = {
        "baseline_max_abs_matrix_diff_vs_results002": base_max_diff,
        "keyframes": 281,
        "total_raw_scan_points": total_raw_pts,
        "displayed_points_per_panel": int(len(clouds_xy[0])),
        "range_filter_m": 40.0,
        "stride": 10,
        "common_xy_bounds": [xmin, xmax, ymin, ymax],
        "map_png_sha256": hashlib.sha256(map_png.read_bytes()).hexdigest(),
        "z_png_sha256": hashlib.sha256(z_png.read_bytes()).hexdigest(),
        "arms": eval_rows,
    }
    (out / "summary.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n")
    print(f"Baseline max matrix diff vs historical results-002: {base_max_diff:.3e}")
    print(json.dumps(eval_rows, indent=2))


if __name__ == "__main__":
    main()
