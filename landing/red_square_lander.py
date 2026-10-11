#!/usr/bin/env python3
"""Finds a red square pad with the trained YOLO model and lands on it.

Inputs:  /camera/image_raw (downward camera of x500_mono_cam_down, ROS 2)
Control: PX4 over MAVLink (udp 14540), offboard velocity setpoints.

Phases:
  TAKEOFF  arm and climb to --search-alt (skipped if already in the air)
  SEARCH   if no pad is seen, fly an expanding square pattern
  CLIMB    pad lost below search altitude: climb straight up first
  ALIGN    move over the locked pad (visual servoing on the box center)
  DESCEND  go down while the pad stays centered
  LAND     PX4 LAND mode below --land-alt (or when the pad fills the
           image just after it was centered), then wait for touchdown

Run with the YOLO venv and ROS 2 sourced:
  source /opt/ros/jazzy/setup.bash
  .venv-yolo/bin/python landing/red_square_lander.py [--weights ...] [--no-display]
"""
import argparse
import csv
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

HFOV = 1.74  # rad, mono_cam
PX4_MODE_OFFBOARD = 6
HERE = os.path.dirname(os.path.abspath(__file__))


class Mav:
    """PX4 link: a receive thread keeps the latest state; the GCS heartbeat
    keeps PX4 from the "no GCS" failsafe when QGC is closed."""

    def __init__(self, url):
        self.m = mavutil.mavlink_connection(url)
        if self.m.wait_heartbeat(timeout=30) is None:
            raise SystemExit("ERROR: no PX4 heartbeat received.")
        self.lock = threading.Lock()
        self.alt = None      # m above home (up positive)
        self.yaw = 0.0       # rad
        self.landed = None   # MAV_LANDED_STATE
        self.armed = False
        self.acks = {}
        self.setpoint = (0.0, 0.0, 0.0)
        self.setpoint_time = 0.0
        self.streaming = False
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._heartbeat, daemon=True).start()
        for msg_id, hz in [(32, 20), (30, 20), (245, 5)]:  # LOCAL_POSITION_NED, ATTITUDE, EXT_SYS_STATE
            self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)

    def _heartbeat(self):
        while True:
            self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                      mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1)

    def _stream(self):
        # PX4 leaves offboard (failsafe) if setpoints stop for ~1 s. Image
        # processing can stall for seconds (shared GPU), so setpoints are
        # sent here at 20 Hz; a stale command becomes a hover.
        while self.streaming:
            vn, ve, vd = self.setpoint
            if time.time() - self.setpoint_time > 0.5:
                vn = ve = vd = 0.0
            self.velocity_ned(vn, ve, vd)
            time.sleep(0.05)

    def start_stream(self):
        self.streaming = True
        threading.Thread(target=self._stream, daemon=True).start()

    def set_velocity(self, vn, ve, vd):
        self.setpoint = (vn, ve, vd)
        self.setpoint_time = time.time()

    def _rx(self):
        while True:
            msg = self.m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            t = msg.get_type()
            with self.lock:
                if t == "LOCAL_POSITION_NED":
                    self.alt = -msg.z
                elif t == "ATTITUDE":
                    self.yaw = msg.yaw
                elif t == "EXTENDED_SYS_STATE":
                    self.landed = msg.landed_state
                elif t == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system:
                    self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                elif t == "COMMAND_ACK":
                    self.acks[msg.command] = msg.result

    def command(self, cmd, *params, wait=0.0):
        p = list(params) + [0] * (7 - len(params))
        self.acks.pop(cmd, None)
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)
        end = time.time() + wait
        while time.time() < end:
            if cmd in self.acks:
                return self.acks[cmd] == 0
            time.sleep(0.05)
        return self.acks.get(cmd) == 0

    def velocity_ned(self, vn, ve, vd, yaw_rate=0.0):
        # type_mask: use only velocity + yaw rate.
        mask = 0b0000_0101_1100_0111
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
            0, 0, 0, vn, ve, vd, 0, 0, 0, 0, yaw_rate)

    def set_offboard(self):
        return self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            PX4_MODE_OFFBOARD, wait=2)


class Camera(Node):
    def __init__(self, topic):
        super().__init__("red_square_lander")
        self.frame = None
        self.stamp = 0.0
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        self.frame = img
        self.stamp = time.time()


def pick_target(boxes, previous, acquire_conf):
    """Locks on one pad. A locked pad is kept with a low confidence (the box
    nearest to the previous target); a new pad needs acquire_conf. This
    hysteresis stops the lock from dropping when the confidence changes
    near one threshold."""
    if not boxes:
        return None
    if previous is not None:
        near = min(boxes, key=lambda b: math.dist(b[:2], previous[:2]))
        if math.dist(near[:2], previous[:2]) < 0.25 * 1280:
            return near
    strong = [b for b in boxes if b[4] >= acquire_conf]
    return max(strong, key=lambda b: b[4]) if strong else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default=os.path.join(HERE, "weights", "red_square.pt"))
    ap.add_argument("--connection", default="udpin:0.0.0.0:14540")
    ap.add_argument("--topic", default="/camera/image_raw")
    ap.add_argument("--search-alt", type=float, default=8.0)
    ap.add_argument("--land-alt", type=float, default=1.0)
    ap.add_argument("--conf", type=float, default=0.55, help="confidence to lock a new pad")
    ap.add_argument("--track-conf", type=float, default=0.3,
                    help="confidence to keep the locked pad")
    ap.add_argument("--gain", type=float, default=0.6, help="m/s per m of offset")
    ap.add_argument("--max-speed", type=float, default=2.0)
    ap.add_argument("--descent-speed", type=float, default=0.7)
    ap.add_argument("--no-display", action="store_true")
    ap.add_argument("--log", default=os.path.join(HERE, "..", "logs", "landing.csv"))
    args = ap.parse_args()

    model = YOLO(args.weights)
    # The first inference initializes CUDA and takes seconds: do it before
    # the drone is under control.
    model.predict(np.zeros((960, 1280, 3), np.uint8), imgsz=640, verbose=False)
    rclpy.init()
    cam = Camera(args.topic)
    threading.Thread(target=rclpy.spin, args=(cam,), daemon=True).start()
    mav = Mav(args.connection)
    print("PX4 connected.", flush=True)

    while cam.frame is None:
        print("Waiting for the camera...", flush=True)
        time.sleep(1)

    # ---- TAKEOFF ----
    if mav.landed != mavutil.mavlink.MAV_LANDED_STATE_IN_AIR or (mav.alt or 0) < 1.0:
        print("Arming...", flush=True)
        for _ in range(60):
            if mav.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, wait=1):
                break
            time.sleep(1)
        else:
            raise SystemExit("ERROR: arm not accepted (60 s).")
        mav.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"),
                    float("nan"), float("nan"), args.search_alt, wait=2)
        print(f"Takeoff to {args.search_alt} m.", flush=True)
        while (mav.alt or 0) < args.search_alt - 0.5:
            time.sleep(0.2)

    # Offboard needs a setpoint stream before the mode switch.
    mav.set_velocity(0, 0, 0)
    mav.start_stream()
    time.sleep(1)
    if not mav.set_offboard():
        raise SystemExit("ERROR: offboard mode not accepted.")
    print("Offboard. Searching for a red square...", flush=True)

    os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)
    log = csv.writer(open(args.log, "w", newline=""))
    log.writerow(["t", "phase", "alt_m", "n_boxes", "conf", "off_right_m", "off_fwd_m",
                  "vn", "ve", "vd"])

    phase = "SEARCH"
    target = None
    last_seen = 0.0
    last_centered = 0.0
    search_t0 = time.time()
    t0 = time.time()
    tan_h = math.tan(HFOV / 2)
    while True:
        frame = cam.frame
        h, w = frame.shape[:2]
        alt = mav.alt or 0.0
        res = model.predict(frame, imgsz=640, conf=args.track_conf, verbose=False)[0]
        boxes = [(float((b[0] + b[2]) / 2), float((b[1] + b[3]) / 2),
                  float(b[2] - b[0]), float(b[3] - b[1]), float(c))
                 for b, c in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.conf.cpu().numpy())]
        target = pick_target(boxes, target, args.conf)
        vn = ve = vd = 0.0
        off_r = off_f = float("nan")

        if target is not None:
            last_seen = time.time()
            # Image right = body right, image up = body forward (camera
            # pitched 90 deg down). Pixel offset -> ground offset in meters.
            off_r = (target[0] - w / 2) / (w / 2) * alt * tan_h
            off_f = -(target[1] - h / 2) / (w / 2) * alt * tan_h
            v_f = float(np.clip(args.gain * off_f, -args.max_speed, args.max_speed))
            v_r = float(np.clip(args.gain * off_r, -args.max_speed, args.max_speed))
            vn = v_f * math.cos(mav.yaw) - v_r * math.sin(mav.yaw)
            ve = v_f * math.sin(mav.yaw) + v_r * math.cos(mav.yaw)
            centered = math.hypot(off_r, off_f) < max(0.25, 0.08 * alt)
            phase = "DESCEND" if centered else "ALIGN"
            if centered:
                last_centered = time.time()
                vd = args.descent_speed if alt > 2.5 else 0.4
            if centered and alt < args.land_alt:
                phase = "LAND"
        elif alt < args.land_alt + 0.7 and time.time() - last_centered < 3.0:
            # Close to the pad it fills the image and is lost; it was
            # centered just before, so land here.
            phase = "LAND"
        elif time.time() - last_seen < 2.0:
            phase = "HOLD"  # short loss: wait in place
        elif alt < args.search_alt - 1.0:
            # Lost below search altitude: climb straight up (no sideways
            # motion near the ground) to see more of the area.
            phase = "CLIMB"
            target = None
            vd = -1.0
        else:
            # Lost or never seen: climb back to search altitude, then fly an
            # expanding square (legs of 4, 4, 8, 8, 12, 12 ... s at 1.5 m/s).
            phase = "SEARCH"
            target = None
            vd = float(np.clip(alt - args.search_alt, -1.0, 1.0))
            ts = time.time() - search_t0
            leg, elapsed = 0, 0.0
            while elapsed + 4 * (leg // 2 + 1) < ts:
                elapsed += 4 * (leg // 2 + 1)
                leg += 1
            heading = [(1, 0), (0, 1), (-1, 0), (0, -1)][leg % 4]
            vn, ve = 1.5 * heading[0], 1.5 * heading[1]
        if phase not in ("SEARCH", "CLIMB"):
            search_t0 = time.time()

        log.writerow([f"{time.time() - t0:.2f}", phase, f"{alt:.2f}", len(boxes),
                      f"{target[4]:.2f}" if target else "", f"{off_r:.3f}", f"{off_f:.3f}",
                      f"{vn:.2f}", f"{ve:.2f}", f"{vd:.2f}"])

        if not args.no_display:
            view = res.plot()
            if target is not None:
                cv2.circle(view, (int(target[0]), int(target[1])), 12, (0, 255, 0), 3)
            cv2.drawMarker(view, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 40, 2)
            cv2.putText(view, f"{phase}  alt={alt:.1f} m", (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.4, (255, 255, 255), 3)
            cv2.imshow("Red square landing", cv2.resize(view, (w // 2, h // 2)))
            cv2.waitKey(1)

        if phase == "LAND":
            mav.command(mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, float("nan"),
                        float("nan"), float("nan"), 0, wait=2)
            print(f"Centered at {alt:.2f} m: LAND.", flush=True)
            mav.streaming = False
            break
        mav.set_velocity(vn, ve, vd)

    while mav.landed != mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND:
        time.sleep(0.5)
    print("Landed.", flush=True)
    for _ in range(20):
        if not mav.armed:
            break
        time.sleep(0.5)
    print("Disarmed." if not mav.armed else "Still armed.", flush=True)
    # The rclpy spin thread and cv2 window keep the process alive; exit
    # hard so the MAVLink port is free for the next run.
    os._exit(0)


if __name__ == "__main__":
    main()
