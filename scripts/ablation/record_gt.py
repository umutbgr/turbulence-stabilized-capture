#!/usr/bin/env python3
"""Records the true orientation of one model from Gazebo
/world/<world>/dynamic_pose/info (gz.msgs.Pose_V) to a CSV that
export_bag.py copies to gt.csv (docs/ablation_plan.md, section 2).

  /usr/bin/python3 scripts/ablation/record_gt.py OUT_CSV \
      [--world turbulence_test] [--model x500_mono_cam_0]

Stops on SIGINT/SIGTERM. Columns: t (sim time, s), qw, qx, qy, qz
(model in the world frame, z up).
Not through ros_gz_bridge: its Pose_V -> TFMessage conversion leaves the
names and the stamps empty (LOG.md, 2026-11-28).
"""
import argparse
import csv
import signal
import sys
import threading

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out")
    p.add_argument("--world", default="turbulence_test")
    p.add_argument("--model", default="x500_mono_cam_0")
    args = p.parse_args()

    lock = threading.Lock()
    f = open(args.out, "w", newline="")
    w = csv.writer(f, lineterminator="\n")
    w.writerow(["t", "qw", "qx", "qy", "qz"])
    names = set()

    def on_pose(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for pose in msg.pose:
            names.add(pose.name)
            if pose.name == args.model:
                q = pose.orientation
                with lock:
                    w.writerow((t, q.w, q.x, q.y, q.z))
                break

    topic = f"/world/{args.world}/dynamic_pose/info"
    node = Node()
    if not node.subscribe(Pose_V, topic, on_pose):
        sys.exit(f"ERROR: cannot subscribe to {topic}")

    done = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: done.set())
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    done.wait()
    with lock:
        f.close()
    if args.model not in names:
        sys.exit(f"ERROR: no pose for '{args.model}' on {topic}; names seen: {sorted(names)[:20]}")


if __name__ == "__main__":
    main()
