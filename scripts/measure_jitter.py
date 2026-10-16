#!/usr/bin/env python3
"""Frame-to-frame jitter (roll deg, translation px) of several image topics,
measured with the same LK + RANSAC similarity as FrameMotionEstimator.

  /usr/bin/python3 scripts/measure_jitter.py SECONDS TOPIC [TOPIC ...]

Run with /usr/bin/python3 (ROS Jazzy is built for numpy 1.x).

Only consecutive frames are compared: this meter drops frames under load,
and a pair that spans several frames shows several frames of motion. A pair
counts only when its header stamp gap is below 1.5x the frame period (median
stamp gap of the first topic), so all topics are measured on the same footing."""
import math, sys, time
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

TOPICS = sys.argv[2:]
DURATION = float(sys.argv[1])

def motion(prev, cur):
    pts = cv2.goodFeaturesToTrack(prev, 200, 0.01, 8)
    if pts is None or len(pts) < 12: return None
    nxt, st, _ = cv2.calcOpticalFlowPyrLK(prev, cur, pts, None)
    c = np.array([prev.shape[1] / 2, prev.shape[0] / 2], np.float32)
    good = st.ravel() == 1
    if good.sum() < 12: return None
    m, inl = cv2.estimateAffinePartial2D(pts[good] - c, nxt[good] - c, method=cv2.RANSAC)
    if m is None or inl.sum() < 12: return None
    return -math.degrees(math.atan2(m[1, 0], m[0, 0])), math.hypot(m[0, 2], m[1, 2]) * 2  # *2: full-res px

class M(Node):
    def __init__(self):
        super().__init__("jitter_meter")
        self.prev = {}; self.data = {t: [] for t in TOPICS}; self.fail = {t: 0 for t in TOPICS}
        for t in TOPICS:
            self.create_subscription(Image, t, lambda msg, t=t: self.cb(t, msg), qos_profile_sensor_data)
    def cb(self, t, msg):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        g = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY) if img.shape[2] == 3 else img[:, :, 0]
        g = cv2.resize(g, (msg.width // 2, msg.height // 2), interpolation=cv2.INTER_AREA)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t in self.prev:
            r = motion(self.prev[t][0], g)
            if r is None: self.fail[t] += 1
            else: self.data[t].append((*r, stamp - self.prev[t][1]))
        self.prev[t] = (g, stamp)

rclpy.init(); n = M(); t0 = time.time()
while time.time() - t0 < DURATION: rclpy.spin_once(n, timeout_sec=0.1)
gaps = np.array([d[2] for d in n.data[TOPICS[0]]])
period = np.median(gaps[gaps > 0]) if (gaps > 0).any() else float("inf")
print(f"frame period {period * 1000:.1f} ms (median stamp gap of {TOPICS[0]})")
for t in TOPICS:
    a = np.array(n.data[t]).reshape(-1, 3)
    total = len(a)
    a = a[(a[:, 2] > 0) & (a[:, 2] < 1.5 * period)]
    if len(a) == 0: print(t, "no data"); continue
    print(f"{t:50s} pairs={len(a):4d}/{total:4d} fail={n.fail[t]:3d} roll_rms={np.sqrt((a[:,0]**2).mean()):.3f} deg  trans_rms={np.sqrt((a[:,1]**2).mean()):.2f} px")
