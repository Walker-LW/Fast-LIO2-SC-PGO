import cv2
import numpy as np
import rosbag

origin = 1737472022.6534624
targets = {
    "t1_46.7s": origin + 46.7,
    "t2_117.1s_ok": origin + 117.1,
    "t2_118.1s_pull": origin + 118.1,
    "t2_118.5s_pull": origin + 118.5,
    "t3_176.0s_pull": origin + 176.0,
    "t3_176.6s_pull": origin + 176.6,
    "t3_177.3s_ok": origin + 177.3,
}
saved = {}
with rosbag.Bag("/datasets/Corridor02.bag", "r") as bag:
    for _, msg, _ in bag.read_messages(topics=["/camera/color/image_raw/compressed"]):
        ts = msg.header.stamp.to_sec()
        for name, tgt in targets.items():
            if name not in saved and abs(ts - tgt) < 0.06:
                arr = np.frombuffer(msg.data, dtype=np.uint8)
                img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if img is not None:
                    cv2.imwrite(f"/out/{name}.jpg", img)
                    saved[name] = ts - origin
                    print(f"Saved {name}.jpg (rel_s={ts - origin:.3f}s, shape={img.shape})")
        if len(saved) == len(targets):
            break
