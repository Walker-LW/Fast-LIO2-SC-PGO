"""Evaluate single-factor frontend A/B test on Corridor02 B:
  Arm A (frozen): corridor02-b-direction-20261117-001 (extrinsic_est_en=false)
  Arm B (new):    corridor02-b-extrinsic-on-20261216-001 (extrinsic_est_en=true)

Runs inside frozen Docker image (read-only mounts to both runs & references, writes only to /out).
"""
import hashlib
import json
import math
import struct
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
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0.0
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def rot_to_rotvec_deg(R):
    tr = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    ang = math.acos(tr)
    if ang < 1e-9:
        return np.zeros(3)
    s = 2.0 * math.sin(ang)
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / s
    return axis * math.degrees(ang)


def load_states(run_dir: Path):
    path = run_dir / "diagnostics/direction/states.bin"
    arr = np.fromfile(path, dtype="<f8").reshape(-1, 558)
    sm = {(int(a[0]), int(a[2])): a[:29] for a in arr}
    scans = sorted(sc for (sc, st) in sm if st == 2)
    origin = float(min(sm[(s, 2)][1] for s in scans))
    return sm, scans, origin


def pose_4x4(rec):
    M = np.eye(4)
    M[:3, :3] = quat_to_R(rec[6:10])
    M[:3, 3] = rec[3:6]
    return M


def pose_diff(T_est, T_ref):
    dt = float(np.linalg.norm(T_est[:3, 3] - T_ref[:3, 3]))
    dR = T_ref[:3, :3].T @ T_est[:3, :3]
    tr = float(np.clip((np.trace(dR) - 1.0) / 2.0, -1.0, 1.0))
    dr = math.degrees(math.acos(tr))
    dxyz = (T_est[:3, 3] - T_ref[:3, 3]).tolist()
    rpy_e = R_to_rpy_deg(T_est[:3, :3])
    rpy_r = R_to_rpy_deg(T_ref[:3, :3])
    return {
        "trans_err_m": round(dt, 4),
        "rot_err_deg": round(dr, 3),
        "dxyz_m": [round(x, 4) for x in dxyz],
        "est_rpy_deg": [round(x, 2) for x in rpy_e],
        "ref_rpy_deg": [round(x, 2) for x in rpy_r],
    }


def nearest_scan(sm, scans, t_abs):
    best = min(scans, key=lambda s: abs(sm[(s, 2)][1] - t_abs))
    return best, float(sm[(best, 2)][1] - t_abs)


def extract_body_clouds_from_bags(raw_dir: Path, target_stamps: list, range_m=40.0, stride=10):
    """Read /cloud_registered_body for matching target timestamps (within 5 ms)."""
    bag_files = sorted(raw_dir.glob("interfaces*.bag"))
    target_arr = np.array(target_stamps, dtype=float)
    found = {}
    for bf in bag_files:
        with rosbag.Bag(str(bf), "r") as bag:
            for _, msg, _ in bag.read_messages(topics=["/cloud_registered_body"]):
                ts = msg.header.stamp.to_sec()
                idx = int(np.argmin(np.abs(target_arr - ts)))
                if abs(target_arr[idx] - ts) < 0.005 and idx not in found:
                    step = msg.point_step
                    n_pts = msg.width * msg.height
                    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(n_pts, step)
                    xyz = buf[:, :12].copy().view(np.float32).reshape(n_pts, 3)
                    d2 = np.sum(xyz * xyz, axis=1)
                    mask = np.isfinite(d2) & (d2 <= range_m * range_m)
                    found[idx] = xyz[mask][::stride]
    return found


def corr_slope(x, y):
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    xm = x - x.mean()
    ym = y - y.mean()
    sxx = float(np.dot(xm, xm))
    syy = float(np.dot(ym, ym))
    sxy = float(np.dot(xm, ym))
    r = sxy / math.sqrt(sxx * syy) if sxx > 0 and syy > 0 else 0.0
    sl = sxy / sxx if sxx > 0 else 0.0
    return round(r, 4), round(sl, 5)


def analyze_arm(name, run_dir: Path, kf_times, win_ref, door_ref):
    sm, scans, origin = load_states(run_dir)
    closed = json.loads((run_dir / "checks/closed.json").read_text()) if (run_dir / "checks/closed.json").exists() else None
    receipts = json.loads((run_dir / "checks/input-receipt-check.json").read_text()) if (run_dir / "checks/input-receipt-check.json").exists() else None

    # Anchor evaluations: window 10/259 and doorway 15/243
    anchors = {}
    for label, ka, kb, ref_m in [
        ("window_10_259", 10, 259, win_ref),
        ("doorway_15_243", 15, 243, door_ref),
    ]:
        sa, dta = nearest_scan(sm, scans, kf_times[ka])
        sb, dtb = nearest_scan(sm, scans, kf_times[kb])
        T_rel = np.linalg.inv(pose_4x4(sm[(sa, 2)])) @ pose_4x4(sm[(sb, 2)])
        anchors[label] = {
            "scan_a": sa, "dt_a_ms": round(dta * 1000, 3),
            "scan_b": sb, "dt_b_ms": round(dtb * 1000, 3),
            **pose_diff(T_rel, ref_m),
        }

    # Start-end 0/280 distance and full Z span
    s0, _ = nearest_scan(sm, scans, kf_times[0])
    s280, _ = nearest_scan(sm, scans, kf_times[280])
    end_dist = float(np.linalg.norm(sm[(s280, 2)][3:6] - sm[(s0, 2)][3:6]))
    zs = np.array([sm[(s, 2)][5] for s in scans])
    ts = np.array([sm[(s, 2)][1] - origin for s in scans])

    # Straight legs slopes
    legs = {}
    for lname, t0, t1 in [("Leg1", 18, 42), ("Leg2", 55, 114), ("Leg3", 125, 170), ("Leg4", 182, 232), ("Leg5", 242, 264)]:
        ls = [s for s in scans if t0 <= (sm[(s, 2)][1] - origin) <= t1]
        p0, p1 = sm[(ls[0], 2)][3:6], sm[(ls[-1], 2)][3:6]
        dp = p1 - p0
        horiz = math.hypot(dp[0], dp[1])
        legs[lname] = {
            "horiz_m": round(horiz, 2),
            "dZ_m": round(float(dp[2]), 3),
            "slope_deg": round(math.degrees(math.atan2(dp[2], horiz)), 2),
            "heading_deg": round(math.degrees(math.atan2(dp[1], dp[0])), 2),
        }

    # Extrinsic & gravity trajectory
    ext_rpy = np.array([R_to_rpy_deg(quat_to_R(sm[(s, 2)][10:14])) for s in scans])
    ext_t_cm = np.array([sm[(s, 2)][14:17] * 100.0 for s in scans])
    grav = np.array([sm[(s, 2)][26:29] for s in scans])
    g_tilt = np.array([math.degrees(math.acos(np.clip(-g[2] / np.linalg.norm(g), -1.0, 1.0))) for g in grav])

    # Body-frame rotation coupling regression (t in [15, 270])
    wz_list, ox_list, oy_list, oz_list = [], [], [], []
    turns = {}
    turn_defs = [("Turn1", 44, 50), ("Turn2", 116, 122), ("Turn3", 174, 180), ("Turn4", 234, 244)]
    turn_acc = {k: {"imu": np.zeros(3), "obs": np.zeros(3)} for k, _, _ in turn_defs}
    for s in scans:
        t = sm[(s, 2)][1] - origin
        R0, R1, R2 = quat_to_R(sm[(s, 0)][6:10]), quat_to_R(sm[(s, 1)][6:10]), quat_to_R(sm[(s, 2)][6:10])
        iw = rot_to_rotvec_deg(R0.T @ R1)
        ow = rot_to_rotvec_deg(R1.T @ R2)
        if 15.0 <= t <= 270.0:
            wz_list.append(iw[2]); ox_list.append(ow[0]); oy_list.append(ow[1]); oz_list.append(ow[2])
        for k, t0, t1 in turn_defs:
            if t0 <= t < t1:
                turn_acc[k]["imu"] += iw
                turn_acc[k]["obs"] += ow
    for k in turn_acc:
        turns[k] = {
            "imu_body_deg": [round(float(x), 2) for x in turn_acc[k]["imu"]],
            "obs_body_deg": [round(float(x), 2) for x in turn_acc[k]["obs"]],
        }

    coupling = {
        "obs_dx_vs_imu_wz": corr_slope(wz_list, ox_list),
        "obs_dy_vs_imu_wz": corr_slope(wz_list, oy_list),
        "obs_dz_vs_imu_wz": corr_slope(wz_list, oz_list),
    }

    return {
        "name": name,
        "updated_frames": len(scans),
        "closed": closed,
        "input_receipts": receipts,
        "anchors": anchors,
        "end_0_280_dist_m": round(end_dist, 4),
        "z_min_m": round(float(zs.min()), 3),
        "z_max_m": round(float(zs.max()), 3),
        "z_span_m": round(float(zs.max() - zs.min()), 3),
        "grav_tilt_start_deg": round(float(g_tilt[0]), 2),
        "grav_tilt_end_deg": round(float(g_tilt[-1]), 2),
        "grav_tilt_max_deg": round(float(g_tilt.max()), 2),
        "ext_rpy_final_deg": [round(float(x), 3) for x in ext_rpy[-1]],
        "ext_t_final_cm": [round(float(x), 3) for x in ext_t_cm[-1]],
        "legs": legs,
        "turns": turns,
        "coupling": coupling,
        "_series": {"ts": ts, "zs": zs, "ext_rpy": ext_rpy, "ext_t_cm": ext_t_cm, "g_tilt": g_tilt, "sm": sm, "scans": scans},
    }


def main():
    out = Path("/out")
    run_a = Path("/run_a")
    run_b = Path("/run_b")
    orig_b = Path("/original")
    ref_win = Path("/tools/corridor02_factor64_20261119/results-002/replacement.txt")
    ref_door = Path("/tools/corridor02_avia_doorway_20261122/results-001/15-243/result.json")

    kf_times = [float(x) for x in (orig_b / "backend/times.txt").read_text().strip().splitlines()]
    assert len(kf_times) == 281
    win_ref = np.array([float(x) for x in ref_win.read_text().split()]).reshape(4, 4)
    door_ref = np.array(json.loads(ref_door.read_text())["stages"]["local"]["matrix"], dtype=float)

    res_a = analyze_arm("B_extrinsic_off", run_a, kf_times, win_ref, door_ref)
    res_b = analyze_arm("B_extrinsic_on", run_b, kf_times, win_ref, door_ref)

    # 1. Plot extrinsic convergence + gravity tilt
    sb = res_b["_series"]
    sa = res_a["_series"]
    fig, axs = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    for idx, lbl in enumerate(["roll", "pitch", "yaw"]):
        axs[0].plot(sb["ts"], sb["ext_rpy"][:, idx], lw=1.3, label=f"offset_R {lbl} [deg]")
    axs[0].set_ylabel("Extrinsic R [deg]")
    axs[0].set_title("Corridor02 B (extrinsic_est_en=true): Online Extrinsic Convergence & Gravity Tilt")
    axs[0].legend(loc="best", fontsize=8); axs[0].grid(alpha=0.3)

    for idx, lbl in enumerate(["tx", "ty", "tz"]):
        axs[1].plot(sb["ts"], sb["ext_t_cm"][:, idx], lw=1.3, label=f"offset_T {lbl} [cm]")
    axs[1].set_ylabel("Extrinsic T [cm]")
    axs[1].legend(loc="best", fontsize=8); axs[1].grid(alpha=0.3)

    axs[2].plot(sa["ts"], sa["g_tilt"], lw=1.4, label="extrinsic_est_en=false (Original B)")
    axs[2].plot(sb["ts"], sb["g_tilt"], lw=1.4, label="extrinsic_est_en=true")
    axs[2].set_ylabel("Gravity Tilt [deg]")
    axs[2].set_xlabel("Relative Time [s]")
    axs[2].legend(loc="best", fontsize=8); axs[2].grid(alpha=0.3)
    fig.tight_layout()
    conv_png = out / "extrinsic-convergence.png"
    fig.savefig(conv_png, dpi=150); plt.close(fig)

    # 2. Plot Z trajectory comparison
    fig, ax = plt.subplots(figsize=(11, 4.5))
    ax.plot(sa["ts"], sa["zs"], lw=1.5, label="extrinsic_est_en=false (Original B)")
    ax.plot(sb["ts"], sb["zs"], lw=1.5, label="extrinsic_est_en=true")
    for t_mark, lbl in [(17.2, "KF15"), (46.7, "Turn1"), (118.5, "Turn2"), (176.6, "Turn3"), (264.1, "KF243")]:
        ax.axvline(t_mark, color="gray", ls="--", lw=0.8)
        ax.text(t_mark + 1.0, ax.get_ylim()[1] * 0.85, lbl, fontsize=8, color="dimgray")
    ax.set_xlabel("Relative Time [s]")
    ax.set_ylabel("Estimated Z [m]")
    ax.set_title("Corridor02 B Pure Frontend Z Trajectory: extrinsic_est_en=false vs true")
    ax.legend(); ax.grid(alpha=0.3)
    fig.tight_layout()
    z_png = out / "z-trajectory-comparison.png"
    fig.savefig(z_png, dpi=150); plt.close(fig)

    # 3. Side-by-side 2D map preview using common 281 keyframe timestamps (exact common frame set & XY scale)
    clouds_a = extract_body_clouds_from_bags(run_a / "raw", kf_times, range_m=40.0, stride=10)
    clouds_b = extract_body_clouds_from_bags(run_b / "raw", kf_times, range_m=40.0, stride=10)
    common_kfs = sorted(set(clouds_a.keys()) & set(clouds_b.keys()))

    def build_xy_and_traj(ser, clouds_map):
        pts_all = []
        traj = []
        for k in common_kfs:
            sc, _ = nearest_scan(ser["sm"], ser["scans"], kf_times[k])
            M = pose_4x4(ser["sm"][(sc, 2)])
            traj.append(M[:3, 3])
            p = clouds_map[k]
            if len(p):
                pw = (M[:3, :3] @ p.T).T + M[:3, 3]
                pts_all.append(pw[:, :2])
        return np.vstack(pts_all), np.array(traj)

    xy_a, tr_a = build_xy_and_traj(sa, clouds_a)
    xy_b, tr_b = build_xy_and_traj(sb, clouds_b)
    all_x = np.concatenate([xy_a[:, 0], xy_b[:, 0]])
    all_y = np.concatenate([xy_a[:, 1], xy_b[:, 1]])
    xmin, xmax = float(np.quantile(all_x, 0.002)) - 2.0, float(np.quantile(all_x, 0.998)) + 2.0
    ymin, ymax = float(np.quantile(all_y, 0.002)) - 2.0, float(np.quantile(all_y, 0.998)) + 2.0

    fig, axes = plt.subplots(1, 2, figsize=(14, 6.5), sharex=True, sharey=True)
    for ax, title, xy, tr in [
        (axes[0], "Original B Frontend (extrinsic_est_en=false)", xy_a, tr_a),
        (axes[1], "Single-Factor Test (extrinsic_est_en=true)", xy_b, tr_b),
    ]:
        ax.scatter(xy[:, 0], xy[:, 1], s=0.18, c="#3b6e8c", alpha=0.35, rasterized=True)
        ax.plot(tr[:, 0], tr[:, 1], color="#d62728", lw=1.3, label="trajectory")
        ax.scatter([tr[0, 0]], [tr[0, 1]], color="#2ca02c", s=45, zorder=5, label="KF 0")
        if 10 in common_kfs and 259 in common_kfs:
            i10, i259 = common_kfs.index(10), common_kfs.index(259)
            ax.scatter([tr[i10, 0], tr[i259, 0]], [tr[i10, 1], tr[i259, 1]], color="#ff7f0e", s=30, zorder=5, label="KF 10/259")
        if 15 in common_kfs and 243 in common_kfs:
            i15, i243 = common_kfs.index(15), common_kfs.index(243)
            ax.scatter([tr[i15, 0], tr[i243, 0]], [tr[i15, 1], tr[i243, 1]], color="#9467bd", s=30, zorder=5, label="KF 15/243")
        ax.set_title(title, fontsize=11)
        ax.set_xlim(xmin, xmax); ax.set_ylim(ymin, ymax)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(alpha=0.25)
    axes[0].legend(loc="lower left", fontsize=8)
    fig.suptitle("Corridor02 B Pure Frontend A/B: extrinsic_est_en=false vs true (Common Frame, Bounds & Scale)", fontsize=12)
    fig.tight_layout()
    map_png = out / "maps-side-by-side.png"
    fig.savefig(map_png, dpi=160); plt.close(fig)

    # Strip internal series before saving JSON
    res_a.pop("_series"); res_b.pop("_series")
    summary = {
        "common_keyframes_plotted": len(common_kfs),
        "points_plotted_a": int(len(xy_a)),
        "points_plotted_b": int(len(xy_b)),
        "range_filter_m": 40.0,
        "stride": 10,
        "common_xy_bounds": [xmin, xmax, ymin, ymax],
        "map_png_sha256": hashlib.sha256(map_png.read_bytes()).hexdigest(),
        "z_png_sha256": hashlib.sha256(z_png.read_bytes()).hexdigest(),
        "conv_png_sha256": hashlib.sha256(conv_png.read_bytes()).hexdigest(),
        "arm_a": res_a,
        "arm_b": res_b,
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
