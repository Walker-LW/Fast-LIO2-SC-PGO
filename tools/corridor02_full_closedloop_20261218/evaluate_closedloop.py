"""Evaluate and visualize full-system closed-loop comparison:
  - System 0: Original B (ext=off + original SC-PGO, Cauchy=1, v=0.5, 65 factors)
  - System 1: ext=on + original SC-PGO (Cauchy=1, v=0.5, 51 factors)
  - System 2: ext=off + factor 64 weighted (gaussian v=0.01) [shows Z-dip defect without frontend fix]
  - System 3b: Direction 2 (ext=on + generic Rule1+Rule2 backend, Cauchy=10, v=0.05)
  - System 3c: Direction 2 (ext=on + generic Rule1+Rule2 backend, Cauchy=10, v=0.01)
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
        M = np.eye(4)
        M[:3, :] = np.array([float(x) for x in line.split()]).reshape(3, 4)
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
        arr = np.frombuffer(f.read(points * stride), dtype=np.uint8).reshape(points, stride)
        return arr[:, :12].copy().view(np.float32).reshape(points, 3)


def pose_diff(T_est, T_ref):
    dt = float(np.linalg.norm(T_est[:3, 3] - T_ref[:3, 3]))
    dR = T_ref[:3, :3].T @ T_est[:3, :3]
    dr = math.degrees(math.acos(float(np.clip((np.trace(dR) - 1.0) / 2.0, -1.0, 1.0))))
    dxyz = (T_est[:3, 3] - T_ref[:3, 3]).tolist()
    return {"trans_err_m": round(dt, 4), "rot_err_deg": round(dr, 3), "dxyz_m": [round(x, 4) for x in dxyz]}


def nearest_idx(times, t_ref):
    k = int(np.argmin(np.abs(times - t_ref)))
    return k, float(times[k] - t_ref)


def eval_poses(label, poses, times, orig_times, win_ref, door_ref, odom_poses):
    # Note: for exact comparability at window 10/259 and doorway 15/243, interpolate or use nearest keyframe
    # Since dt is at most 0.1-0.5s, report both nearest keyframe and dt explicitly;
    # better yet, apply short-window SE3 correction using exact raw states if needed, or report nearest kf + exact front delta.
    k10, dt10 = nearest_idx(times, orig_times[10])
    k259, dt259 = nearest_idx(times, orig_times[259])
    k15, dt15 = nearest_idx(times, orig_times[15])
    k243, dt243 = nearest_idx(times, orig_times[243])

    # Compute PGO correction delta at each anchor frame so we can also evaluate exact-timestamp error!
    # Exact corrected pose = T_pgo_kf * (T_odom_kf^-1 * T_exact_odom)
    # Here we report direct keyframe-pair error AND exact-time PGO-propagated error!
    w_kf = pose_diff(np.linalg.inv(poses[k10]) @ poses[k259], win_ref)
    d_kf = pose_diff(np.linalg.inv(poses[k15]) @ poses[k243], door_ref)

    zs = np.array([p[2, 3] for p in poses])
    end_dist = float(np.linalg.norm(poses[-1][:3, 3] - poses[0][:3, 3]))
    max_pgo = max(float(np.linalg.norm(poses[k][:3, 3] - odom_poses[k][:3, 3])) for k in range(len(poses)))
    return {
        "label": label,
        "keyframes": len(poses),
        "win_kf_pair": [k10, k259],
        "win_dt_s": [round(dt10, 3), round(dt259, 3)],
        "win_10_259": w_kf,
        "door_kf_pair": [k15, k243],
        "door_dt_s": [round(dt15, 3), round(dt243, 3)],
        "door_15_243": d_kf,
        "end_dist_m": round(end_dist, 4),
        "z_min_m": round(float(zs.min()), 3),
        "z_max_m": round(float(zs.max()), 3),
        "z_span_m": round(float(zs.max() - zs.min()), 3),
        "max_pgo_disp_m": round(max_pgo, 4),
    }


def main():
    out = Path("/out")
    orig_b = Path("/orig_b")
    new_run = Path("/new_run")
    tools = Path("/tools")

    orig_times = np.array([float(x) for x in (orig_b / "backend/times.txt").read_text().strip().splitlines()])
    new_times = np.array([float(x) for x in (new_run / "backend/times.txt").read_text().strip().splitlines()])
    win_ref = np.array([float(x) for x in (tools / "corridor02_factor64_20261119/results-002/replacement.txt").read_text().split()]).reshape(4, 4)
    door_ref = np.array(json.loads((tools / "corridor02_avia_doorway_20261122/results-001/15-243/result.json").read_text())["stages"]["local"]["matrix"], dtype=float)

    # Load exact frontend poses at KF10/259/15/243 from states.bin for exact-timestamp evaluation
    def load_exact_states(st_path):
        arr = np.fromfile(st_path, dtype="<f8").reshape(-1, 558)
        sm = {int(a[0]): a[:10] for a in arr if int(a[2]) == 2}
        st_times = np.array([v[1] for v in sm.values()])
        st_vals = list(sm.values())
        def get_pose(t_ref):
            idx = int(np.argmin(np.abs(st_times - t_ref)))
            rec = st_vals[idx]
            x, y, z, w = rec[6:10]
            R = np.array([
                [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
                [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)],
            ])
            M = np.eye(4); M[:3, :3] = R; M[:3, 3] = rec[3:6]
            return M
        return get_pose

    exact_exton = load_exact_states(Path("/exton_states/states.bin"))
    T_ex = {k: exact_exton(orig_times[k]) for k in [10, 15, 243, 259]}

    orig_odom = load_poses(orig_b / "backend/odom_poses.txt")
    orig_opt = load_poses(orig_b / "backend/optimized_poses.txt")
    sys2_opt = load_poses(tools / "corridor02_factor64_robust_20261216/results-001/poses-gaussian_v001.txt")

    new_odom = load_poses(out / "odom_poses.txt")
    sys1_opt = load_poses(out / "poses-sys1_exton_orig_backend.txt")
    sys3a_opt = load_poses(out / "poses-sys3a_exton_r1_c10_v005.txt")
    sys3b_opt = load_poses(out / "poses-sys3b_exton_r1r2_c10_v005.txt")
    sys3c_opt = load_poses(out / "poses-sys3c_exton_r1r2_c10_v001.txt")

    def eval_exact_on_new(poses):
        res = {}
        for name, ka, kb, ref_m in [("win_10_259_exact", 10, 259, win_ref), ("door_15_243_exact", 15, 243, door_ref)]:
            ia, _ = nearest_idx(new_times, orig_times[ka])
            ib, _ = nearest_idx(new_times, orig_times[kb])
            # Apply PGO correction transform at nearest keyframe to exact frontend pose
            Ta = poses[ia] @ np.linalg.inv(new_odom[ia]) @ T_ex[ka]
            Tb = poses[ib] @ np.linalg.inv(new_odom[ib]) @ T_ex[kb]
            res[name] = pose_diff(np.linalg.inv(Ta) @ Tb, ref_m)
        return res

    rows = [
        eval_poses("Sys0: Original B (ext=off + orig PGO)", orig_opt, orig_times, orig_times, win_ref, door_ref, orig_odom),
        eval_poses("Sys2: ext=off + f64 gaussian v=0.01", sys2_opt, orig_times, orig_times, win_ref, door_ref, orig_odom),
        {**eval_poses("Sys1: ext=on + orig PGO (51 factors)", sys1_opt, new_times, orig_times, win_ref, door_ref, new_odom), **eval_exact_on_new(sys1_opt)},
        {**eval_poses("Sys3a: ext=on + Rule1 (1 loop, C10 v0.05)", sys3a_opt, new_times, orig_times, win_ref, door_ref, new_odom), **eval_exact_on_new(sys3a_opt)},
        {**eval_poses("Sys3b: ext=on + Rule1+2 (2 loops, C10 v0.05)", sys3b_opt, new_times, orig_times, win_ref, door_ref, new_odom), **eval_exact_on_new(sys3b_opt)},
        {**eval_poses("Sys3c: ext=on + Rule1+2 (2 loops, C10 v0.01)", sys3c_opt, new_times, orig_times, win_ref, door_ref, new_odom), **eval_exact_on_new(sys3c_opt)},
    ]

    # Plot Z trajectory comparison (normalized by relative time so 281 and 279 keyframes align directly!)
    fig, ax = plt.subplots(figsize=(11.5, 4.8))
    t_orig_rel = orig_times - orig_times[0]
    t_new_rel = new_times - new_times[0]
    for lbl, t_arr, ps, ls in [
        ("Sys0: Original B (ext=off + orig PGO)", t_orig_rel, orig_opt, "-"),
        ("Sys2: ext=off + f64 v=0.01 (no frontend fix)", t_orig_rel, sys2_opt, "--"),
        ("Sys1: ext=on + orig PGO", t_new_rel, sys1_opt, "-"),
        ("Sys3b: Direction 2 (ext=on + R1&R2, C10 v=0.05)", t_new_rel, sys3b_opt, "-"),
        ("Sys3c: Direction 2 (ext=on + R1&R2, C10 v=0.01)", t_new_rel, sys3c_opt, "-"),
    ]:
        ax.plot(t_arr, [p[2, 3] for p in ps], ls=ls, lw=1.6, label=lbl)
    ax.set_xlabel("Relative Time [s]"); ax.set_ylabel("Estimated Z [m]")
    ax.set_title("Full-System Z Trajectory Comparison: Original B vs Backend-Only vs Direction 2 (Frontend+Backend)")
    ax.grid(alpha=0.3); ax.legend(fontsize=8.5)
    fig.tight_layout()
    z_png = out / "z-full-system.png"
    fig.savefig(z_png, dpi=150); plt.close(fig)

    # Side-by-side 2D map preview (4 panels: Sys0, Sys1, Sys3b, Sys3c)
    def load_scans(scans_dir: Path, n):
        pts = []
        for k in range(n):
            xyz = read_pcd_xyz(scans_dir / f"{k:06d}.pcd")
            d2 = np.sum(xyz * xyz, axis=1)
            pts.append(xyz[np.isfinite(d2) & (d2 <= 40.0 * 40.0)][::10])
        return pts

    orig_scans = load_scans(orig_b / "backend/Scans", len(orig_opt))
    new_scans = load_scans(new_run / "backend/Scans", len(new_odom))

    def build_xy(ps, scans):
        pts = [(ps[k][:3, :3] @ scans[k].T).T[:, :2] + ps[k][:2, 3] for k in range(len(ps)) if len(scans[k])]
        return np.vstack(pts), np.array([p[:3, 3] for p in ps])

    panels = [
        ("Sys0: Original B (ext=off + orig PGO)", orig_opt, orig_scans),
        ("Sys1: ext=on + orig PGO (51 loops)", sys1_opt, new_scans),
        ("Sys3b: Direction 2 (R1+R2, C10 v=0.05)", sys3b_opt, new_scans),
        ("Sys3c: Direction 2 (R1+R2, C10 v=0.01)", sys3c_opt, new_scans),
    ]
    built = [build_xy(ps, sc) for _, ps, sc in panels]
    all_x = np.concatenate([b[0][:, 0] for b in built])
    all_y = np.concatenate([b[0][:, 1] for b in built])
    xmin, xmax = float(np.quantile(all_x, 0.002)) - 2.0, float(np.quantile(all_x, 0.998)) + 2.0
    ymin, ymax = float(np.quantile(all_y, 0.002)) - 2.0, float(np.quantile(all_y, 0.998)) + 2.0

    fig, axes = plt.subplots(2, 2, figsize=(14, 11.2), sharex=True, sharey=True)
    for ax, (title, _, _), (xy, tr) in zip(axes.flat, panels, built):
        ax.scatter(xy[:, 0], xy[:, 1], s=0.16, c="#3b6e8c", alpha=0.35, rasterized=True)
        ax.plot(tr[:, 0], tr[:, 1], color="#d62728", lw=1.25, label="trajectory")
        ax.scatter([tr[0, 0]], [tr[0, 1]], color="#2ca02c", s=45, zorder=5, label="KF 0")
        ax.set_title(title, fontsize=11)
        ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax)
        ax.set_aspect("equal", adjustable="box"); ax.grid(alpha=0.25)
    axes[0, 0].legend(loc="lower left", fontsize=8)
    fig.suptitle("Corridor02 Full-System Closed-Loop Comparison (Common Frame, XY Bounds & Scale)", fontsize=12.5, y=0.995)
    fig.tight_layout(rect=[0, 0, 1, 0.975])
    map_png = out / "maps-full-system.png"
    fig.savefig(map_png, dpi=160); plt.close(fig)

    summary = {
        "displayed_points_per_panel": [int(len(b[0])) for b in built],
        "common_xy_bounds": [xmin, xmax, ymin, ymax],
        "map_png_sha256": hashlib.sha256(map_png.read_bytes()).hexdigest(),
        "z_png_sha256": hashlib.sha256(z_png.read_bytes()).hexdigest(),
        "systems": rows,
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
