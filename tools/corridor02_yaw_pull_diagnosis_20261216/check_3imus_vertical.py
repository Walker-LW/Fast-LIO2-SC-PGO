"""Compare vertical-axis (gravity-aligned) gyro integral across all 3 IMUs in Corridor02.bag
AND extract front RGB images at Turn 1 (46.7s), Turn 2 (118.1s), Turn 3 (176.0s, 176.6s).
"""
import math
import rosbag

bag_path = "/datasets/Corridor02.bag"
t_s0, t_s1 = 1737472022.25, 1737472030.25
origin = 1737472022.6534624
t15, t243 = 1737472039.852944896, 1737472286.753546752
imu_topics = ["/livox/avia/imu", "/livox/mid360/imu", "/camera/imu"]

# Pass 1: static gravity unit vector & static gyro bias for each IMU
stat = {k: {"a": [0.0, 0.0, 0.0], "g": [0.0, 0.0, 0.0], "n": 0} for k in imu_topics}
with rosbag.Bag(bag_path, "r") as bag:
    for topic, msg, _ in bag.read_messages(topics=imu_topics):
        ts = msg.header.stamp.to_sec()
        if ts > t_s1:
            break
        if ts >= t_s0:
            s = stat[topic]
            s["a"][0] += msg.linear_acceleration.x
            s["a"][1] += msg.linear_acceleration.y
            s["a"][2] += msg.linear_acceleration.z
            s["g"][0] += msg.angular_velocity.x
            s["g"][1] += msg.angular_velocity.y
            s["g"][2] += msg.angular_velocity.z
            s["n"] += 1

up_vec = {}
bg_vec = {}
print("=== Static Gravity Axis (up) & Gyro Bias (first 8s) ===")
for k in imu_topics:
    n = stat[k]["n"]
    a = [x / n for x in stat[k]["a"]]
    g = [x / n for x in stat[k]["g"]]
    an = math.sqrt(sum(x * x for x in a))
    # Accelerometer measures specific force (+up when stationary)
    u = [x / an for x in a]
    up_vec[k] = u
    bg_vec[k] = g
    print(f"  {k:20s}: acc_norm={an:.4f}, up=({u[0]:+.4f},{u[1]:+.4f},{u[2]:+.4f}), bg=({math.degrees(g[0]):+.4f},{math.degrees(g[1]):+.4f},{math.degrees(g[2]):+.4f}) deg/s")

# Pass 2: integrate omega dot up_vec (and bias-subtracted) across [KF15, KF243] and 4 turns
acc_int = {k: {"prev_t": None, "tot": 0.0, "tot_nobg": 0.0, "T1": 0.0, "T2": 0.0, "T3": 0.0, "T4": 0.0} for k in imu_topics}
# Also check image topics available
img_targets = {"turn1_46.7s": origin + 46.7, "turn2_118.1s": origin + 118.1, "turn3_176.0s": origin + 176.0, "turn3_176.6s": origin + 176.6}
img_saved = {}

with rosbag.Bag(bag_path, "r") as bag:
    info = bag.get_type_and_topic_info().topics
    rgb_topics = [k for k, v in info.items() if "color/image_raw" in k or "front" in k or ("Image" in v.msg_type and "depth" not in k)]
    print("\nImage topics:", rgb_topics)
    pick_rgb = [k for k in rgb_topics if "color" in k and "compressed" in k] or [k for k in rgb_topics if "color" in k] or rgb_topics[:1]
    print("Using RGB topic:", pick_rgb)

    for topic, msg, _ in bag.read_messages(topics=imu_topics + pick_rgb):
        ts = msg.header.stamp.to_sec()
        if topic in imu_topics:
            st = acc_int[topic]
            if st["prev_t"] is not None:
                dt = ts - st["prev_t"]
                if 0.0 < dt < 0.1 and t15 <= ts <= t243:
                    w = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
                    u = up_vec[topic]
                    bg = bg_vec[topic]
                    wz_raw = sum(w[i] * u[i] for i in range(3))
                    wz_corr = sum((w[i] - bg[i]) * u[i] for i in range(3))
                    st["tot"] += wz_raw * dt
                    st["tot_nobg"] += wz_corr * dt
                    rel = ts - origin
                    if 44.0 <= rel < 50.0: st["T1"] += wz_corr * dt
                    elif 116.0 <= rel < 122.0: st["T2"] += wz_corr * dt
                    elif 174.0 <= rel < 180.0: st["T3"] += wz_corr * dt
                    elif 234.0 <= rel < 244.0: st["T4"] += wz_corr * dt
            st["prev_t"] = ts
        else:
            for name, tgt in img_targets.items():
                if name not in img_saved and abs(ts - tgt) < 0.08:
                    img_saved[name] = (ts - origin, msg)

print("\n=== Gravity-Aligned Vertical Yaw Integral [KF15..KF243] (deg) ===")
for k in imu_topics:
    st = acc_int[k]
    print(f"  {k:20s}: total_corr={math.degrees(st['tot_nobg']):+7.2f} deg (raw={math.degrees(st['tot']):+7.2f}) | T1={math.degrees(st['T1']):+6.2f}, T2={math.degrees(st['T2']):+6.2f}, T3={math.degrees(st['T3']):+6.2f}, T4={math.degrees(st['T4']):+6.2f}")

# Save extracted images if any
if img_saved:
    import cv2, numpy as np
    for name, (rel_s, msg) in img_saved.items():
        if hasattr(msg, "format"):
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        else:
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            if "rgb" in msg.encoding.lower():
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        cv2.imwrite(f"/out/{name}.jpg", img)
        print(f"Saved /out/{name}.jpg (rel_s={rel_s:.3f}s)")
