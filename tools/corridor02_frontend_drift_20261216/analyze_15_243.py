"""Read-only diagnostic analysis of Corridor02 B frontend divergence between KF15 and KF243.

Inputs (read-only):
- D:/projects/fast-lio2-learning/tools/b_direction_diagnosis_20261117/final/corridor02-frames-aligned.csv
- D:/projects/fast-lio2-learning/tools/corridor02_avia_doorway_20261122/results-001/15-243/result.json
- /home/lw/slam-research/results/diagnosis/corridor02-b-direction-20261117-001/diagnostics/direction/states.bin (in WSL)
"""
import csv
import json
import math
import os
import statistics
import struct
from pathlib import Path


def mat_to_rpy_deg(R):
    sy = math.hypot(R[0][0], R[1][0])
    if sy > 1e-6:
        roll = math.atan2(R[2][1], R[2][2])
        pitch = math.atan2(-R[2][0], sy)
        yaw = math.atan2(R[1][0], R[0][0])
    else:
        roll = math.atan2(-R[1][2], R[1][1])
        pitch = math.atan2(-R[2][0], sy)
        yaw = 0.0
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def quat_to_R(q):
    x, y, z, w = q
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def main():
    root = Path(__file__).resolve().parents[2]
    res_path = root / "tools/corridor02_avia_doorway_20261122/results-001/15-243/result.json"
    csv_path = root / "tools/b_direction_diagnosis_20261117/final/corridor02-frames-aligned.csv"
    states_path = Path("/home/lw/slam-research/results/diagnosis/corridor02-b-direction-20261117-001/diagnostics/direction/states.bin")

    res = json.loads(res_path.read_text(encoding="utf-8"))
    t_front = res["stages"]["front"]["matrix"]
    t_local = res["stages"]["local"]["matrix"]
    out = {
        "doorway_15_243_front_vs_local": {
            "front_t_m": [t_front[0][3], t_front[1][3], t_front[2][3]],
            "local_t_m": [t_local[0][3], t_local[1][3], t_local[2][3]],
            "delta_t_m": [t_front[i][3] - t_local[i][3] for i in range(3)],
            "front_rpy_deg": list(mat_to_rpy_deg(t_front)),
            "local_rpy_deg": list(mat_to_rpy_deg(t_local)),
        }
    }

    with csv_path.open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    t15, t243 = 1737472039.852944896, 1737472286.753546752
    idx15 = min(range(len(rows)), key=lambda i: abs(float(rows[i]["absolute_s"]) - t15))
    idx243 = min(range(len(rows)), key=lambda i: abs(float(rows[i]["absolute_s"]) - t243))
    out["kf_bounds"] = {
        "kf15_scan": int(float(rows[idx15]["scan_id"])),
        "kf15_rel_s": float(rows[idx15]["relative_s"]),
        "kf243_scan": int(float(rows[idx243]["scan_id"])),
        "kf243_rel_s": float(rows[idx243]["relative_s"]),
        "frame_count": idx243 - idx15 + 1,
    }

    if states_path.exists():
        data = states_path.read_bytes()
        row_size = 558 * 8
        sm = {}
        origin = None
        for i in range(len(data) // row_size):
            rec = struct.unpack_from("<29d", data, i * row_size)
            sc, st = int(rec[0]), int(rec[2])
            sm[(sc, st)] = rec
            if st == 2 and (origin is None or rec[1] < origin):
                origin = rec[1]
        scans = sorted(sc for (sc, st) in sm if st == 2)
        segs = [
            (17.2, 44.0, "Leg1"),
            (44.0, 50.0, "Turn1"),
            (50.0, 116.0, "Leg2"),
            (116.0, 122.0, "Turn2"),
            (122.0, 174.0, "Leg3"),
            (174.0, 180.0, "Turn3"),
            (180.0, 234.0, "Leg4"),
            (234.0, 244.0, "Turn4"),
            (244.0, 264.1, "Leg5"),
        ]
        seg_out = []
        for t0, t1, name in segs:
            ss = [s for s in scans if t0 <= (sm[(s, 2)][1] - origin) < t1]
            iy = oy = or_ = op = 0.0
            for s in ss:
                r0, p0, y0 = mat_to_rpy_deg(quat_to_R(sm[(s, 0)][6:10]))
                r1, p1, y1 = mat_to_rpy_deg(quat_to_R(sm[(s, 1)][6:10]))
                r2, p2, y2 = mat_to_rpy_deg(quat_to_R(sm[(s, 2)][6:10]))
                iy += wrap_deg(y1 - y0)
                oy += wrap_deg(y2 - y1)
                or_ += wrap_deg(r2 - r1)
                op += wrap_deg(p2 - p1)
            seg_out.append({
                "name": name, "t0": t0, "t1": t1, "frames": len(ss),
                "imu_dy_deg": round(iy, 3), "obs_dy_deg": round(oy, 3),
                "obs_dr_deg": round(or_, 3), "obs_dp_deg": round(op, 3),
            })
        out["rotation_segments"] = seg_out

    out_path = Path(__file__).resolve().parent / "summary.json"
    out_path.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Wrote {out_path}")


if __name__ == "__main__":
    main()
