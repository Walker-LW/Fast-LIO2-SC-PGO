"""Inspect 6-DoF Jacobian spectrum (rotation vs translation) and correspondence rejection breakdown
at peak yaw-pull frames in extrinsic_est_en=true run (Turn 1/2/3).
"""
import numpy as np, math

obs = np.fromfile("/home/lw/slam-research/results/diagnosis/corridor02-b-extrinsic-on-20261216-001/diagnostics/direction/observations.bin", dtype="<f8").reshape(-1, 198)
st = np.fromfile("/home/lw/slam-research/results/diagnosis/corridor02-b-extrinsic-on-20261216-001/diagnostics/direction/states.bin", dtype="<f8").reshape(-1, 558)
origin = float(st[st[:, 2] == 2, 1].min())

# Index last call per scan
last_obs = {}
for row in obs:
    last_obs[int(row[0])] = row

print("=== Peak Yaw-Pull Frames vs Healthy Turn Frames (extrinsic_est_en=true) ===")
print("scan | rel_s  | down | acc  | n_far | pl_fail | res_rej | p50_m | p95_m | G_rr_min | G_rr_max | G_rr_zz | S_t_ratio")
check_scans = [
    470, 474, 476,           # Turn 1
    1174, 1184, 1185, 1188, 1190,  # Turn 2 (1174/1190 healthy, 1184-1188 peak pull)
    1760, 1763, 1764, 1769, 1770, 1774, 1776  # Turn 3 (1763/1769 peak pull, 1774/1776 healthy)
]
for sc in check_scans:
    a = last_obs[sc]
    rel_s = a[2] - origin
    down = int(a[5:12].sum())
    n_far = int(a[7])
    pl_fail = int(a[9])
    res_rej = int(a[10])
    acc = int(a[11])
    p50, p95 = a[14], a[15]
    G = a[42:186].reshape(12, 12)
    T = G[:3, :3]; B = G[:3, 3:6]; A = G[3:6, 3:6]
    ev_r = np.linalg.eigvalsh((A + A.T) / 2)
    e, U = np.linalg.eigh((A + A.T) / 2)
    inv = np.where(e > max(e[-1], 0) * 1e-8, 1.0 / np.maximum(e, 1e-30), 0.0)
    S = T - B @ ((U * inv) @ U.T) @ B.T
    ev_t = np.linalg.eigvalsh((S + S.T) / 2)
    s_rat = ev_t[0] / max(ev_t[2], 1e-30)
    print(f"{sc:4d} | {rel_s:6.2f} | {down:4d} | {acc:4d} | {n_far:5d} | {pl_fail:7d} | {res_rej:7d} | {p50:.3f} | {p95:.3f} | {ev_r[0]:8.0f} | {ev_r[2]:8.0f} | {A[2,2]:7.0f} | {s_rat:.4f}")
