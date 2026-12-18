"""Evaluate Plan B (extrinsic_est_en=true + time_offset_lidar_to_imu=+0.0075s)
and produce four-way comparison across:
  0. Original B (ext=off, gyr=0.1, toff=0)
  1. ext=on, gyr=0.1, toff=0
  2. Plan A (ext=on, gyr=0.001, bg=1e-6, toff=0)
  3. Plan B (ext=on, gyr=0.1, toff=+0.0075s)
"""
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ], dtype=float)


def R_to_rpy_deg(R):
    sy = math.hypot(R[0, 0], R[1, 0])
    if sy > 1e-6:
        return (
            math.degrees(math.atan2(R[2, 1], R[2, 2])),
            math.degrees(math.atan2(-R[2, 0], sy)),
            math.degrees(math.atan2(R[1, 0], R[0, 0])),
        )
    return math.degrees(math.atan2(-R[1, 2], R[1, 1])), math.degrees(math.atan2(-R[2, 0], sy)), 0.0


def rot_to_rotvec_deg(R):
    tr = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    ang = math.acos(tr)
    if ang < 1e-9:
        return np.zeros(3)
    s = 2.0 * math.sin(ang)
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / s * math.degrees(ang)


def load_states(run_dir: Path):
    arr = np.fromfile(run_dir / "diagnostics/direction/states.bin", dtype="<f8").reshape(-1, 558)
    sm = {(int(a[0]), int(a[2])): a[:29] for a in arr}
    scans = sorted(sc for (sc, st) in sm if st == 2)
    origin = float(min(sm[(s, 2)][1] for s in scans))
    return sm, scans, origin


def pose_4x4(rec):
    M = np.eye(4)
    M[:3, :3] = quat_to_R(rec[6:10])
    M[:3, 3] = rec[3:6]
    return M


def nearest_scan(sm, scans, t_abs):
    best = min(scans, key=lambda s: abs(sm[(s, 2)][1] - t_abs))
    return best, float(sm[(best, 2)][1] - t_abs)


def pose_diff(T_est, T_ref):
    dt = float(np.linalg.norm(T_est[:3, 3] - T_ref[:3, 3]))
    dR = T_ref[:3, :3].T @ T_est[:3, :3]
    dr = math.degrees(math.acos(float(np.clip((np.trace(dR) - 1.0) / 2.0, -1.0, 1.0))))
    dxyz = (T_est[:3, 3] - T_ref[:3, 3]).tolist()
    rpy_e = R_to_rpy_deg(T_est[:3, :3])
    rpy_r = R_to_rpy_deg(T_ref[:3, :3])
    return {
        "trans_err_m": round(dt, 4),
        "rot_err_deg": round(dr, 3),
        "dxyz_m": [round(x, 4) for x in dxyz],
        "est_rpy_deg": [round(x, 2) for x in rpy_e],
        "dyaw_deg": round(((rpy_e[2] - rpy_r[2] + 180) % 360) - 180, 2),
    }


def corr_slope(x, y):
    x = np.asarray(x, dtype=float); y = np.asarray(y, dtype=float)
    xm = x - x.mean(); ym = y - y.mean()
    sxx = float(np.dot(xm, xm)); syy = float(np.dot(ym, ym)); sxy = float(np.dot(xm, ym))
    return round(sxy / math.sqrt(sxx * syy), 4) if sxx > 0 and syy > 0 else 0.0, round(sxy / sxx, 5) if sxx > 0 else 0.0


def extract_body_clouds(raw_dir: Path, target_stamps, range_m=40.0, stride=10):
    target_arr = np.array(target_stamps, dtype=float)
    found = {}
    for bf in sorted(raw_dir.glob("interfaces*.bag")):
        with rosbag.Bag(str(bf), "r") as bag:
            for _, msg, _ in bag.read_messages(topics=["/cloud_registered_body"]):
                ts = msg.header.stamp.to_sec()
                idx = int(np.argmin(np.abs(target_arr - ts)))
                if abs(target_arr[idx] - ts) < 0.005 and idx not in found:
                    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.width * msg.height, msg.point_step)
                    xyz = buf[:, :12].copy().view(np.float32).reshape(-1, 3)
                    d2 = np.sum(xyz * xyz, axis=1)
                    found[idx] = xyz[np.isfinite(d2) & (d2 <= range_m * range_m)][::stride]
    return found


def analyze_arm(label, run_dir: Path, kf_times, win_ref, door_ref):
    sm, scans, origin = load_states(run_dir)
    closed = json.loads((run_dir / "checks/closed.json").read_text()) if (run_dir / "checks/closed.json").exists() else None
    receipts = json.loads((run_dir / "checks/input-receipt-check.json").read_text()) if (run_dir / "checks/input-receipt-check.json").exists() else None

    anchors = {}
    for name, ka, kb, ref_m in [("window_10_259", 10, 259, win_ref), ("doorway_15_243", 15, 243, door_ref)]:
        sa, dta = nearest_scan(sm, scans, kf_times[ka])
        sb, dtb = nearest_scan(sm, scans, kf_times[kb])
        T_rel = np.linalg.inv(pose_4x4(sm[(sa, 2)])) @ pose_4x4(sm[(sb, 2)])
        anchors[name] = {"dt_a_ms": round(dta * 1000, 3), "dt_b_ms": round(dtb * 1000, 3), **pose_diff(T_rel, ref_m)}

    s0, _ = nearest_scan(sm, scans, kf_times[0])
    s280, _ = nearest_scan(sm, scans, kf_times[280])
    end_dist = float(np.linalg.norm(sm[(s280, 2)][3:6] - sm[(s0, 2)][3:6]))

    ts = np.array([sm[(s, 2)][1] - origin for s in scans])
    zs = np.array([sm[(s, 2)][5] for s in scans])
    ext_rpy = R_to_rpy_deg(quat_to_R(sm[(scans[-1], 2)][10:14]))
    grav = np.array([sm[(s, 2)][26:29] for s in scans])
    g_tilt = np.array([math.degrees(math.acos(np.clip(-g[2] / np.linalg.norm(g), -1.0, 1.0))) for g in grav])

    wz_all, dwz_all, oz_all = [], [], []
    prev_iz = None
    turn_defs = [("Turn1", 44, 50), ("Turn2", 116, 122), ("Turn3", 174, 180), ("Turn4", 234, 244), ("T2_wall", 118.0, 118.7), ("T3_wall", 176.0, 177.1)]
    turns = {k: {"imu_z": 0.0, "obs_z": 0.0} for k, _, _ in turn_defs}
    for s in scans:
        t = sm[(s, 2)][1] - origin
        R0, R1, R2 = quat_to_R(sm[(s, 0)][6:10]), quat_to_R(sm[(s, 1)][6:10]), quat_to_R(sm[(s, 2)][6:10])
        iz = float(rot_to_rotvec_deg(R0.T @ R1)[2])
        oz = float(rot_to_rotvec_deg(R1.T @ R2)[2])
        if prev_iz is not None and 15.0 <= t <= 270.0:
            wz_all.append(iz); dwz_all.append(iz - prev_iz); oz_all.append(oz)
        prev_iz = iz
        for k, t0, t1 in turn_defs:
            if t0 <= t < t1:
                turns[k]["imu_z"] += iz
                turns[k]["obs_z"] += oz
    turns = {k: {kk: round(v, 3) for kk, v in d.items()} for k, d in turns.items()}
    r_w, sl_w = corr_slope(wz_all, oz_all)
    r_a, sl_a = corr_slope(dwz_all, oz_all)

    return {
        "label": label,
        "updated_frames": len(scans),
        "closed": closed,
        "input_receipts": receipts,
        "anchors": anchors,
        "end_0_280_dist_m": round(end_dist, 4),
        "z_span_m": round(float(zs.max() - zs.min()), 3),
        "grav_tilt_end_deg": round(float(g_tilt[-1]), 2),
        "ext_rpy_final_deg": [round(x, 3) for x in ext_rpy],
        "obs_dz_vs_imu_wz": [r_w, sl_w],
        "obs_dz_vs_imu_dwz": [r_a, sl_a],
        "equiv_lag_ms": round(sl_a * 100.0, 2),
        "turns": turns,
        "_series": {"ts": ts, "zs": zs, "sm": sm, "scans": scans},
    }


def main():
    out = Path("/out")
    kf_times = [float(x) for x in Path("/original/backend/times.txt").read_text().strip().splitlines()]
    win_ref = np.array([float(x) for x in Path("/tools/corridor02_factor64_20261119/results-002/replacement.txt").read_text().split()]).reshape(4, 4)
    door_ref = np.array(json.loads(Path("/tools/corridor02_avia_doorway_20261122/results-001/15-243/result.json").read_text())["stages"]["local"]["matrix"], dtype=float)

    arms = [
        analyze_arm("Original B (ext=off, gyr=0.1, toff=0)", Path("/run_0"), kf_times, win_ref, door_ref),
        analyze_arm("ext=on, gyr=0.1, toff=0", Path("/run_1"), kf_times, win_ref, door_ref),
        analyze_arm("Plan A (ext=on, gyr=0.001, bg=1e-6)", Path("/run_2"), kf_times, win_ref, door_ref),
        analyze_arm("Plan B (ext=on, gyr=0.1, toff=+7.5ms)", Path("/run_3"), kf_times, win_ref, door_ref),
    ]

    # Z comparison
    fig, ax = plt.subplots(figsize=(11, 4.5))
    for a in arms:
        s = a["_series"]
        ax.plot(s["ts"], s["zs"], lw=1.4, label=a["label"])
    ax.set_xlabel("Relative Time [s]"); ax.set_ylabel("Estimated Z [m]")
    ax.set_title("Corridor02 Pure Frontend Four-Way Z Trajectory Comparison")
    ax.grid(alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout()
    z_png = out / "z-four-way.png"
    fig.savefig(z_png, dpi=150); plt.close(fig)

    # Four-way 2D map preview (2x2)
    clouds = [extract_body_clouds(Path(f"/run_{i}/raw"), kf_times, 40.0, 10) for i in range(4)]
    common_kfs = sorted(set(clouds[0]) & set(clouds[1]) & set(clouds[2]) & set(clouds[3]))
    xys, trajs = [], []
    for i, a in enumerate(arms):
        ser = a["_series"]
        pts, tr = [], []
        for k in common_kfs:
            sc, _ = nearest_scan(ser["sm"], ser["scans"], kf_times[k])
            M = pose_4x4(ser["sm"][(sc, 2)])
            tr.append(M[:3, 3])
            p = clouds[i][k]
            if len(p):
                pts.append(((M[:3, :3] @ p.T).T + M[:3, 3])[:, :2])
        xys.append(np.vstack(pts)); trajs.append(np.array(tr))

    all_x = np.concatenate([c[:, 0] for c in xys])
    all_y = np.concatenate([c[:, 1] for c in xys])
    xmin, xmax = float(np.quantile(all_x, 0.002)) - 2.0, float(np.quantile(all_x, 0.998)) + 2.0
    ymin, ymax = float(np.quantile(all_y, 0.002)) - 2.0, float(np.quantile(all_y, 0.998)) + 2.0

    fig, axes = plt.subplots(2, 2, figsize=(14, 11), sharex=True, sharey=True)
    for ax, a, xy, tr in zip(axes.flat, arms, xys, trajs):
        ax.scatter(xy[:, 0], xy[:, 1], s=0.16, c="#3b6e8c", alpha=0.35, rasterized=True)
        ax.plot(tr[:, 0], tr[:, 1], color="#d62728", lw=1.2, label="trajectory")
        ax.scatter([tr[0, 0]], [tr[0, 1]], color="#2ca02c", s=40, zorder=5, label="KF 0")
        i10, i259 = common_kfs.index(10), common_kfs.index(259)
        i15, i243 = common_kfs.index(15), common_kfs.index(243)
        ax.scatter([tr[i10, 0], tr[i259, 0]], [tr[i10, 1], tr[i259, 1]], color="#ff7f0e", s=28, zorder=5, label="KF 10/259")
        ax.scatter([tr[i15, 0], tr[i243, 0]], [tr[i15, 1], tr[i243, 1]], color="#9467bd", s=28, zorder=5, label="KF 15/243")
        ax.set_title(a["label"], fontsize=10)
        ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax)
        ax.set_aspect("equal", adjustable="box"); ax.grid(alpha=0.25)
    axes[0, 0].legend(loc="lower left", fontsize=8)
    fig.suptitle("Corridor02 Pure Frontend Four-Way Comparison (Common 281 Keyframes, Frame & XY Scale)", fontsize=12)
    fig.tight_layout()
    map_png = out / "maps-four-way.png"
    fig.savefig(map_png, dpi=160); plt.close(fig)

    for a in arms:
        a.pop("_series")
    summary = {
        "common_keyframes_plotted": len(common_kfs),
        "points_plotted": [int(len(c)) for c in xys],
        "common_xy_bounds": [xmin, xmax, ymin, ymax],
        "map_png_sha256": hashlib.sha256(map_png.read_bytes()).hexdigest(),
        "z_png_sha256": hashlib.sha256(z_png.read_bytes()).hexdigest(),
        "arms": arms,
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
