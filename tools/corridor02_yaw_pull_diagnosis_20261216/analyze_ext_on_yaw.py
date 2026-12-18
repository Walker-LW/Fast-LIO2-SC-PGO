"""Analyze Turn 1/2/3 yaw pull in the NEW extrinsic_est_en=true states.bin:
- Separate spin-up / steady / spin-down phases
- Zoom frame-by-frame into Turn 2 (116-122s) and Turn 3 (174-180s) alongside accepted points & S_ratio
"""
import math
import struct

st_path = "/home/lw/slam-research/results/diagnosis/corridor02-b-extrinsic-on-20261216-001/diagnostics/direction/states.bin"
obs_path = "/home/lw/slam-research/results/diagnosis/corridor02-b-extrinsic-on-20261216-001/diagnostics/direction/observations.bin"

with open(st_path, "rb") as f:
    sdata = f.read()
sm = {}
origin = None
for i in range(len(sdata) // (558 * 8)):
    rec = struct.unpack_from("<29d", sdata, i * 558 * 8)
    sc, st = int(rec[0]), int(rec[2])
    sm[(sc, st)] = rec
    if st == 2 and (origin is None or rec[1] < origin):
        origin = rec[1]

# Also load last observation record per scan (accepted count, p50, p95)
with open(obs_path, "rb") as f:
    odata = f.read()
om = {}
for i in range(len(odata) // (198 * 8)):
    rec = struct.unpack_from("<16d", odata, i * 198 * 8)
    sc = int(rec[0])
    om[sc] = rec  # keep last call per scan

scans = sorted(sc for (sc, st) in sm if st == 2)

def quat_to_R(q):
    x, y, z, w = q
    return [
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)],
    ]

def matT_mat(A, B):
    return [[sum(A[k][i] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]

def rot_to_rotvec_deg(R):
    tr = max(-1.0, min(3.0, R[0][0] + R[1][1] + R[2][2]))
    ang = math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0)))
    if ang < 1e-8:
        return (0.0, 0.0, 0.0)
    s = 2.0 * math.sin(ang)
    deg = math.degrees(ang)
    return ((R[2][1]-R[1][2])/s*deg, (R[0][2]-R[2][0])/s*deg, (R[1][0]-R[0][1])/s*deg)

recs = []
for s in scans:
    t = sm[(s, 2)][1] - origin
    R0, R1, R2 = quat_to_R(sm[(s, 0)][6:10]), quat_to_R(sm[(s, 1)][6:10]), quat_to_R(sm[(s, 2)][6:10])
    iw = rot_to_rotvec_deg(matT_mat(R0, R1))
    ow = rot_to_rotvec_deg(matT_mat(R1, R2))
    bgz = math.degrees(sm[(s, 2)][22])
    acc = int(om[s][11]) if s in om else 0
    recs.append((s, t, iw, ow, bgz, acc))

def corr_slope(x, y):
    n = len(x)
    mx, my = sum(x)/n, sum(y)/n
    sxx = sum((a-mx)**2 for a in x)
    syy = sum((b-my)**2 for b in y)
    sxy = sum((a-mx)*(b-my) for a, b in zip(x, y))
    return (sxy/math.sqrt(sxx*syy) if sxx>0 and syy>0 else 0.0), (sxy/sxx if sxx>0 else 0.0)

wz, dwz, oz = [], [], []
tframes = []
for i in range(1, len(recs)):
    s, t, iw, ow, bgz, acc = recs[i]
    if 15.0 <= t <= 270.0:
        d = iw[2] - recs[i-1][2][2]
        wz.append(iw[2]); dwz.append(d); oz.append(ow[2])
        if abs(iw[2]) > 1.0:
            tframes.append((s, t, iw[2], d, ow[2], acc))

rw, sw = corr_slope(wz, oz)
ra, sa = corr_slope(dwz, oz)
print(f"=== extrinsic_est_en=true: obs_dz regression (t in [15,270]s, N={len(wz)}) ===")
print(f"  vs imu_wz  (vel)  : r={rw:+.4f}, slope={sw:+.5f}")
print(f"  vs imu_dwz (accel): r={ra:+.4f}, slope={sa:+.5f} (equiv lag ~ {sa*100:+.2f} ms)")

print("\n=== Phase breakdown (|wz| > 1.0 deg/frame) ===")
for lbl, fn in [
    ("Right spin-up  (dwz<-0.15)", lambda r: r[2]<-1.0 and r[3]<-0.15),
    ("Right steady   (|dwz|<=0.15)", lambda r: r[2]<-1.0 and abs(r[3])<=0.15),
    ("Right spin-dn  (dwz>+0.15)", lambda r: r[2]<-1.0 and r[3]>0.15),
    ("Left turn      (wz>+1.0)", lambda r: r[2]>1.0),
]:
    g = [r for r in tframes if fn(r)]
    if not g: continue
    swz = sum(r[2] for r in g); soz = sum(r[4] for r in g)
    print(f"  {lbl:28s}: N={len(g):3d} | sum_wz={swz:+7.2f} | sum_oz={soz:+6.2f} | ratio={soz/swz:+.4f} | mean_acc={sum(r[5] for r in g)/len(g):.0f}")

for cname, t0, t1 in [("Turn 2 (116.5-121.0s)", 116.5, 121.0), ("Turn 3 (174.8-179.0s)", 174.8, 179.0)]:
    print(f"\n=== {cname} frame-by-frame ===")
    print("  rel_s  | scan | imu_wz | obs_dz | ratio   | bg_z(d/s) | accepted")
    for s, t, iw, ow, bgz, acc in recs:
        if t0 <= t <= t1 and (abs(iw[2]) > 0.8 or abs(ow[2]) > 0.15):
            rat = ow[2]/iw[2] if abs(iw[2]) > 0.5 else 0.0
            print(f"  {t:6.2f} | {s:4d} | {iw[2]:+6.2f} | {ow[2]:+6.3f} | {rat:+7.4f} | {bgz:+9.4f} | {acc:5d}")
