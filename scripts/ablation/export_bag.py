#!/usr/bin/env python3
"""Exports one recorded flight (rosbag2) to the CSV files `ablation_replay`
reads (docs/ablation_plan.md, section 2).

  /usr/bin/python3 scripts/ablation/export_bag.py BAG_DIR OUT_DIR --gt GT_CSV \
      [--mount 0 0 0] [--min-span S] [--max-tilt DEG]

Topics: /imu (sensor_msgs/Imu), /camera/camera_info (one per frame, its
stamps are the frame stamps). GT_CSV: the true orientation written by
record_gt.py (t, qw, qx, qy, qz; sim time, same clock as the bag stamps).
Writes imu.csv, frames.csv, gt.csv, camera.csv into OUT_DIR.
Exit code 3 (REJECT) when the frames span less than --min-span s or the
drone tilts more than --max-tilt deg (it flipped or Gazebo stopped).
"""
import argparse
import csv
import math
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

IMU, INFO = "/imu", "/camera/camera_info"


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("bag")
    p.add_argument("out")
    p.add_argument("--gt", required=True, help="CSV from record_gt.py")
    p.add_argument("--min-span", type=float, default=0.0,
                   help="reject the run below this frame span (s, sim time)")
    p.add_argument("--max-tilt", type=float, default=180.0,
                   help="reject the run above this tilt from level (deg)")
    p.add_argument("--mount", nargs=3, type=float, default=[0.0, 0.0, 0.0],
                   metavar=("ROLL", "PITCH", "YAW"),
                   help="camera_mount_rpy of params.yaml (rad)")
    args = p.parse_args()

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id=""),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    missing = [t for t in (IMU, INFO) if t not in types]
    if missing:
        sys.exit(f"ERROR: topics missing in {args.bag}: {missing}; present: {sorted(types)}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[IMU, INFO]))
    msg_type = {t: get_message(types[t]) for t in (IMU, INFO)}

    imu, frames = [], []
    camera = None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, msg_type[topic])
        if topic == IMU:
            w, a = msg.angular_velocity, msg.linear_acceleration
            imu.append((stamp(msg.header), w.x, w.y, w.z, a.x, a.y, a.z))
        else:
            frames.append(stamp(msg.header))
            if camera is None:
                camera = (list(msg.k), msg.width, msg.height)

    with open(args.gt, newline="") as f:
        gt = [tuple(float(v) for v in row) for row in list(csv.reader(f))[1:]]
    if not gt:
        sys.exit(f"ERROR: no ground-truth rows in {args.gt} (see record_gt.py output)")
    if camera is None or not imu:
        sys.exit("ERROR: no camera_info or no IMU messages")

    os.makedirs(args.out, exist_ok=True)

    def write(name, header, rows):
        with open(os.path.join(args.out, name), "w", newline="") as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(header)
            w.writerows(rows)

    write("imu.csv", ["t", "gx", "gy", "gz", "ax", "ay", "az"], imu)
    write("frames.csv", ["t"], [(t,) for t in frames])
    write("gt.csv", ["t", "qw", "qx", "qy", "qz"], gt)
    k, width, height = camera
    write("camera.csv",
          [f"k{i}" for i in range(9)] + ["width", "height", "mount_roll", "mount_pitch", "mount_yaw"],
          [k + [width, height] + list(args.mount)])
    span = frames[-1] - frames[0] if len(frames) > 1 else 0.0

    def rate(stamps):
        gaps = [b - a for a, b in zip(stamps, stamps[1:]) if b > a]
        return 1.0 / sorted(gaps)[len(gaps) // 2] if gaps else 0.0

    gt_hz = rate([g[0] for g in gt])
    print(f"{args.out}: {len(imu)} IMU ({rate([s[0] for s in imu]):.0f} Hz), {len(frames)} frames "
          f"({span:.1f} s, {rate(frames):.1f} Hz), {len(gt)} poses ({gt_hz:.0f} Hz)")
    # A synthetic test (docs/ablation_plan.md section 11) showed the
    # ground-truth jitter metric is biased below ~100 Hz pose rate (31 Hz:
    # raw -16%, stabilized +25%). Gazebo's scene broadcaster may publish
    # dynamic_pose/info at 60 Hz by default.
    # record_run.sh records for a wall-clock time; with a real-time factor
    # below 1 the flight is shorter in sim time. The analysis trims a 5 s
    # warm-up and the plan evaluates 60 s.
    if span < 65.0:
        print(f"WARNING: only {span:.1f} s of frames (sim time); 60 s are evaluated after a "
              "5 s warm-up. Gazebo probably ran slower than real time: record longer "
              "(--duration) or reduce the load.", file=sys.stderr)
    # Tilt of body z from world z: cos = 1 - 2 (qx^2 + qy^2).
    max_tilt = max(math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (g[2] ** 2 + g[3] ** 2)))))
                   for g in gt)
    if span < args.min_span or max_tilt > args.max_tilt:
        print(f"REJECT: frame span {span:.1f} s (min {args.min_span:.1f}), max tilt "
              f"{max_tilt:.1f} deg (max {args.max_tilt:.1f}): the drone flipped or Gazebo "
              "stopped.", file=sys.stderr)
        sys.exit(3)
    if gt_hz < 100.0:
        print(f"WARNING: ground-truth pose rate {gt_hz:.0f} Hz < 100 Hz: the M1 jitter metric "
              "is biased. Raise the pose rate (see docs/ablation_plan.md section 11).",
              file=sys.stderr)


if __name__ == "__main__":
    main()
