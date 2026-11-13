#!/usr/bin/env python3
"""Finds a red square pad with the trained YOLO model and lands on it.

Inputs:  /camera/image_raw (downward camera of x500_mono_cam_down, ROS 2)
Control: PX4 over MAVLink (udp 14540), offboard velocity setpoints.

With --mission the drone flies its own PX4 mission (AUTO.MISSION) and the
lander only watches the camera (WATCH); after --confirm-frames frames in a
row with the pad it takes over in offboard and lands. A pad lost on the way
gives the drone back to its mission.

Phases:
  WATCH    --mission: PX4 flies the mission, the camera looks for the pad
  TAKEOFF  arm and climb to --search-alt (skipped if already in the air)
  SEARCH   if no pad is seen, fly an expanding square pattern
  CLIMB    pad lost below search altitude: climb straight up first
  DESCEND  go straight down to the next step height (10, 5, 2, 1 m, then
           --land-alt) while moving over the locked pad
  ALIGN    at a step: hold the height until centered (at most 8 s)
  RETRY    not centered at the last step: climb back to 2 m (max 3 times)
  LAND     PX4 LAND mode at the last step, then wait for touchdown

Run with the YOLO venv and ROS 2 sourced:
  source /opt/ros/jazzy/setup.bash
  .venv-yolo/bin/python landing/red_square_lander.py [--weights ...] [--no-display]
"""
import argparse
import collections
import csv
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
import torch
from pymavlink import mavutil
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO

HFOV = 1.74  # rad, mono_cam
PX4_MODE_OFFBOARD = 6
PX4_MODE_AUTO, PX4_SUB_MODE_MISSION = 4, 4
STEPS = (10.0, 5.0, 2.0, 1.0)  # m, step heights of the descent (then --land-alt)
STEP_TIMEOUT = 8.0  # s, at most this long at one step
FREEZE_ALT = 1.5  # m, below: the pad position is no longer updated from the image
RETRY_STEP = 2.0  # m, step to climb back to after a timeout at the last step
MAX_RETRIES = 3   # then LAND anyway (with a warning)
HERE = os.path.dirname(os.path.abspath(__file__))


class Mav:
    """PX4 link: a receive thread keeps the latest state; the GCS heartbeat
    keeps PX4 from the "no GCS" failsafe when QGC is closed."""

    def __init__(self, url):
        self.m = mavutil.mavlink_connection(url)
        if self.m.wait_heartbeat(timeout=30) is None:
            raise SystemExit("ERROR: no PX4 heartbeat received.")
        self.lock = threading.Lock()       # state read by the main loop
        self.send_lock = threading.Lock()  # pymavlink's sequence counter is not thread-safe
        self.alt = None      # m above home (up positive)
        self.pos = None      # (north, east) m, local frame
        self.pos_hist = collections.deque(maxlen=200)  # (wall time, north, east)
        self.yaw = 0.0       # rad
        self.att_hist = collections.deque(maxlen=200)  # (wall time, roll, pitch, yaw) rad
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
            with self.send_lock:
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
                    self.pos = (msg.x, msg.y)
                    self.pos_hist.append((time.time(), msg.x, msg.y))
                elif t == "ATTITUDE":
                    self.yaw = msg.yaw
                    self.att_hist.append((time.time(), msg.roll, msg.pitch, msg.yaw))
                elif t == "EXTENDED_SYS_STATE":
                    self.landed = msg.landed_state
                elif t == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system:
                    self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                elif t == "COMMAND_ACK":
                    self.acks[msg.command] = msg.result

    def pos_at(self, t):
        """(north, east) at wall time t, interpolated from the history; the
        newest/oldest sample if t is outside it."""
        with self.lock:
            hist = list(self.pos_hist)
        if not hist:
            return self.pos
        if t <= hist[0][0]:
            return hist[0][1:]
        for (t0, n0, e0), (t1, n1, e1) in zip(hist, hist[1:]):
            if t0 <= t <= t1:
                k = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
                return (n0 + k * (n1 - n0), e0 + k * (e1 - e0))
        return hist[-1][1:]

    def att_at(self, t):
        """(roll, pitch, yaw) of the sample nearest to wall time t (20 Hz, so
        at most 25 ms off; nearest avoids interpolating yaw across +-pi)."""
        with self.lock:
            hist = list(self.att_hist)
        if not hist:
            return (0.0, 0.0, self.yaw)
        return min(hist, key=lambda s: abs(s[0] - t))[1:]

    def command(self, cmd, *params, wait=0.0):
        p = list(params) + [0] * (7 - len(params))
        self.acks.pop(cmd, None)
        with self.send_lock:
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
        with self.send_lock:
            self.m.mav.set_position_target_local_ned_send(
                0, self.m.target_system, self.m.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                0, 0, 0, vn, ve, vd, 0, 0, 0, 0, yaw_rate)

    def set_offboard(self):
        return self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            PX4_MODE_OFFBOARD, wait=2)

    def set_mission(self):
        return self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                            PX4_MODE_AUTO, PX4_SUB_MODE_MISSION, wait=2)

    def take_control(self):
        """Offboard needs a setpoint stream before the mode switch."""
        self.set_velocity(0, 0, 0)
        self.start_stream()
        time.sleep(0.3)
        return self.set_offboard()


class Camera(Node):
    """Keeps the newest frame. The spin thread only stores a reference; the
    color conversion happens in get_frame(), once per frame that is used
    (the camera can be faster than the detector)."""

    def __init__(self, topic):
        super().__init__("red_square_lander")
        self._msg = None
        self._msg_time = 0.0
        self._new = threading.Event()
        self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        self._msg = msg
        self._msg_time = time.time()
        self._new.set()

    def get_frame(self, timeout=1.0):
        """Blocks until a frame newer than the last one is available.
        Returns (BGR image, arrival wall time), or (None, 0) on timeout."""
        if not self._new.wait(timeout):
            return None, 0.0
        self._new.clear()
        msg, stamp = self._msg, self._msg_time
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img, stamp


def pick_target(boxes, previous, acquire_conf, image_width):
    """Locks on one pad. A locked pad is kept with a low confidence (the box
    nearest to the previous target); a new pad needs acquire_conf. This
    hysteresis stops the lock from dropping when the confidence changes
    near one threshold."""
    if not boxes:
        return None
    if previous is not None:
        near = min(boxes, key=lambda b: math.dist(b[:2], previous[:2]))
        if math.dist(near[:2], previous[:2]) < 0.25 * image_width:
            return near
    strong = [b for b in boxes if b[4] >= acquire_conf]
    return max(strong, key=lambda b: b[4]) if strong else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default=os.path.join(HERE, "weights", "red_square.pt"))
    ap.add_argument("--connection", default="udpin:0.0.0.0:14540")
    ap.add_argument("--topic", default="/camera/image_raw")
    ap.add_argument("--search-alt", type=float, default=8.0)
    ap.add_argument("--land-alt", type=float, default=0.5)
    ap.add_argument("--conf", type=float, default=0.55, help="confidence to lock a new pad")
    ap.add_argument("--track-conf", type=float, default=0.3,
                    help="confidence to keep the locked pad")
    ap.add_argument("--gain", type=float, default=0.6, help="m/s per m of offset")
    ap.add_argument("--max-speed", type=float, default=2.0)
    ap.add_argument("--descent-speed", type=float, default=0.7)
    ap.add_argument("--no-display", action="store_true")
    ap.add_argument("--mission", action="store_true",
                    help="do not take off; watch while PX4 flies its mission, take over at the pad")
    ap.add_argument("--confirm-frames", type=int, default=5,
                    help="--mission: frames in a row with the pad before taking over")
    ap.add_argument("--log", default=os.path.join(HERE, "..", "logs", "landing.csv"))
    args = ap.parse_args()

    model = YOLO(args.weights)
    predict = dict(imgsz=640, conf=args.track_conf, verbose=False,
                   quantize=16 if torch.cuda.is_available() else None)  # FP16 on the GPU
    # The first inference initializes CUDA and takes seconds: do it before
    # the drone is under control.
    model.predict(np.zeros((960, 1280, 3), np.uint8), **predict)
    rclpy.init()
    cam = Camera(args.topic)
    threading.Thread(target=rclpy.spin, args=(cam,), daemon=True).start()
    mav = Mav(args.connection)
    print("PX4 connected.", flush=True)

    while cam.get_frame(timeout=1.0)[0] is None:
        print("Waiting for the camera...", flush=True)

    # ---- TAKEOFF ----
    if args.mission:
        print("Mission mode: watching the camera while PX4 flies the mission.", flush=True)
        while mav.landed != mavutil.mavlink.MAV_LANDED_STATE_IN_AIR or (mav.alt or 0) < 1.0:
            time.sleep(0.2)
    elif mav.landed != mavutil.mavlink.MAV_LANDED_STATE_IN_AIR or (mav.alt or 0) < 1.0:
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

    if not args.mission:
        if not mav.take_control():
            raise SystemExit("ERROR: offboard mode not accepted.")
        print("Offboard. Searching for a red square...", flush=True)

    os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)
    log_file = open(args.log, "w", newline="")
    log = csv.writer(log_file)
    last_flush = time.time()
    log.writerow(["t", "phase", "alt_m", "n_boxes", "conf", "off_right_m", "off_fwd_m",
                  "pad_dist_m", "vn", "ve", "vd"])

    watching = args.mission
    # Taking over at mission speed (5 m/s) the drone brakes ~5 m past the pad
    # and loses it from view; the pad is fixed, so fly back to it longer.
    lost_after = 6.0 if args.mission else 2.0  # s without the pad in view
    confirm = 0  # frames in a row with the pad while watching
    phase = "WATCH" if watching else "SEARCH"
    target = None
    pad_ned = None  # pad position in the local frame (north, east), m
    pad_dist = float("nan")
    last_seen = 0.0
    last_centered = 0.0
    steps = [s for s in STEPS if s > args.land_alt] + [args.land_alt]
    step = None  # current step height, m
    step_t0 = time.time()
    retries = 0
    last_display = 0.0
    search_t0 = time.time()
    t0 = time.time()
    tan_h = math.tan(HFOV / 2)
    while True:
        frame, frame_time = cam.get_frame(timeout=0.5)
        if frame is None:  # no new image: the setpoint thread keeps hovering
            continue
        h, w = frame.shape[:2]
        alt = mav.alt or 0.0
        res = model.predict(frame, **predict)[0]
        boxes = [(float((b[0] + b[2]) / 2), float((b[1] + b[3]) / 2),
                  float(b[2] - b[0]), float(b[3] - b[1]), float(c))
                 for b, c in zip(res.boxes.xyxy.cpu().numpy(), res.boxes.conf.cpu().numpy())]
        target = pick_target(boxes, target, args.conf, w)
        vn = ve = vd = 0.0
        off_r = off_f = pad_dist = float("nan")

        if target is not None:
            last_seen = time.time()
            # Image right = body right, image up = body forward (camera
            # pitched 90 deg down). Pixel offset -> ground offset in meters.
            off_r = (target[0] - w / 2) / (w / 2) * alt * tan_h
            off_f = -(target[1] - h / 2) / (w / 2) * alt * tan_h
            # The camera tilts with the body: in wind the drone leans 12-18
            # deg and a nadir-only model put the pad 0.4 m off at 1.2 m. The
            # ray (forward, right, down) is rotated to NED by the attitude
            # at the image time and intersected with the ground.
            roll, pitch, yaw = mav.att_at(frame_time)
            ray = np.array([off_f / alt, off_r / alt, 1.0]) if alt > 0 else np.array([0.0, 0.0, 1.0])
            cr, sr = math.cos(roll), math.sin(roll)
            cp, sp = math.cos(pitch), math.sin(pitch)
            cy, sy = math.cos(yaw), math.sin(yaw)
            body_to_ned = np.array([
                [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                [-sp, sr * cp, cr * cp]])
            ray_ned = body_to_ned @ ray
            off_n = alt * ray_ned[0] / ray_ned[2]
            off_e = alt * ray_ned[1] / ray_ned[2]
            # The pad is fixed on the ground, so it is stored in the local
            # frame: position at the time of the image + measured offset. The
            # control below uses the CURRENT position. A control on the raw
            # offset acts on old data (image + inference + PX4 delay) and
            # oscillated by +-3 m with a period of 5 s.
            # Below FREEZE_ALT the pad does not fit in the image, the clipped
            # box center moves toward the image center and the pad looked
            # 0.07 m away when it was 0.41 m away: keep the stored position.
            if alt >= FREEZE_ALT:
                p_img = mav.pos_at(frame_time)
                estimate = (p_img[0] + off_n, p_img[1] + off_e)
                if pad_ned is None or math.dist(estimate, pad_ned) > 1.5:
                    pad_ned = estimate
                else:
                    pad_ned = (0.5 * (pad_ned[0] + estimate[0]), 0.5 * (pad_ned[1] + estimate[1]))

        if watching:
            # PX4 flies the mission; take over only after the pad was seen in
            # several frames in a row (a red triangle once gave a false box).
            phase = "WATCH"
            confirm = confirm + 1 if target is not None else 0
            if target is None:
                pad_ned = None
            elif confirm >= args.confirm_frames:
                if mav.take_control():
                    print(f"Pad seen in {confirm} frames in a row at {alt:.1f} m: taking over.",
                          flush=True)
                    watching, step = False, None
                else:
                    mav.streaming = False
                    print("WARNING: offboard not accepted, still watching.", flush=True)
                    confirm = 0
        elif pad_ned is not None and mav.pos is not None and (
                alt < FREEZE_ALT or time.time() - last_seen < lost_after):
            err_n = pad_ned[0] - mav.pos[0]
            err_e = pad_ned[1] - mav.pos[1]
            pad_dist = math.hypot(err_n, err_e)
            scale = min(1.0, args.max_speed / (args.gain * pad_dist)) if pad_dist > 0 else 1.0
            vn, ve = args.gain * err_n * scale, args.gain * err_e * scale
            centered = pad_dist < max(0.1, 0.08 * alt)
            seen = target is not None or alt < FREEZE_ALT  # below: the stored pad is used
            # Step descent: straight down between the steps (the horizontal
            # correction continues), at each step hold the height until
            # centered (at most STEP_TIMEOUT), LAND at the last step. A timeout
            # at the last step landed 1.07 m off once: climb back to
            # RETRY_STEP (pad in view again) instead, at most MAX_RETRIES times.
            if step is None:
                step = next((s for s in steps if s < alt - 0.3), steps[-1])
            if alt > step + 0.15:
                phase = "DESCEND" if seen else "HOLD"
                vd = (args.descent_speed if alt > 2.5 else 0.4) if seen else 0.0
                step_t0 = time.time()
            elif alt < step - 0.15:
                phase = "RETRY"  # climbing back to RETRY_STEP
                vd = -0.5
                step_t0 = time.time()
            else:
                phase = "ALIGN"
                vd = float(np.clip(alt - step, -0.3, 0.3))  # hold the step height
                timed_out = time.time() - step_t0 > STEP_TIMEOUT
                if (centered and seen) or timed_out:
                    last_centered = time.time()
                    state = "not centered after %.0f s" % STEP_TIMEOUT if timed_out else "centered"
                    print(f"Step {step:g} m: {state} ({pad_dist:.2f} m).", flush=True)
                    if step == steps[-1] and timed_out and retries < MAX_RETRIES:
                        retries += 1
                        print(f"Retry {retries}/{MAX_RETRIES}: back to {RETRY_STEP:g} m.", flush=True)
                        step = RETRY_STEP
                    elif step == steps[-1]:
                        if timed_out:
                            print(f"WARNING: landing {pad_dist:.2f} m off after {MAX_RETRIES} retries.",
                                  flush=True)
                        phase = "LAND"
                    else:
                        step = steps[steps.index(step) + 1]
                    step_t0 = time.time()
        elif alt < args.land_alt + 0.7 and time.time() - last_centered < 3.0:
            # Close to the pad it fills the image and is lost; it was
            # centered just before, so land here.
            phase = "LAND"
        elif args.mission:
            # Lost: the drone goes back to its mission, the camera keeps watching.
            mav.streaming = False
            if not mav.set_mission():
                print("WARNING: mission mode not accepted.", flush=True)
            print("Pad lost: back to the mission.", flush=True)
            watching, confirm = True, 0
            target = pad_ned = step = None
            phase = "WATCH"
        elif alt < args.search_alt - 1.0:
            # Lost below search altitude: climb straight up (no sideways
            # motion near the ground) to see more of the area.
            phase = "CLIMB"
            target = pad_ned = step = None
            vd = -1.0
        else:
            # Lost or never seen: climb back to search altitude, then fly an
            # expanding square (legs of 4, 4, 8, 8, 12, 12 ... s at 1.5 m/s).
            phase = "SEARCH"
            target = pad_ned = step = None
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
                      f"{pad_dist:.3f}", f"{vn:.2f}", f"{ve:.2f}", f"{vd:.2f}"])
        if time.time() - last_flush > 1.0:
            log_file.flush()
            last_flush = time.time()

        if not args.no_display and time.time() - last_display > 0.1:
            last_display = time.time()
            view = cv2.resize(frame, (w // 2, h // 2), interpolation=cv2.INTER_AREA)
            for bx, by, bw, bh, bc in boxes:
                p1 = (int((bx - bw / 2) / 2), int((by - bh / 2) / 2))
                p2 = (int((bx + bw / 2) / 2), int((by + bh / 2) / 2))
                color = (0, 255, 0) if target is not None and (bx, by) == target[:2] else (255, 0, 0)
                cv2.rectangle(view, p1, p2, color, 2)
                cv2.putText(view, f"{bc:.2f}", (p1[0], max(p1[1] - 4, 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
            cv2.drawMarker(view, (w // 4, h // 4), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)
            cv2.putText(view, f"{phase}  alt={alt:.1f} m", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.imshow("Red square landing", view)
            cv2.waitKey(1)

        if phase == "LAND":
            mav.command(mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, float("nan"),
                        float("nan"), float("nan"), 0, wait=2)
            print(f"Centered at {alt:.2f} m: LAND.", flush=True)
            mav.streaming = False
            break
        mav.set_velocity(vn, ve, vd)

    log_file.flush()
    deadline = time.time() + 120
    while mav.landed != mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND and time.time() < deadline:
        time.sleep(0.5)
    if mav.landed != mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND:
        print("ERROR: touchdown not detected (120 s).", flush=True)
        log_file.close()
        os._exit(1)
    print("Landed.", flush=True)
    for _ in range(20):
        if not mav.armed:
            break
        time.sleep(0.5)
    print("Disarmed." if not mav.armed else "Still armed.", flush=True)
    # The rclpy spin thread and cv2 window keep the process alive; exit
    # hard so the MAVLink port is free for the next run.
    log_file.close()
    os._exit(0)


if __name__ == "__main__":
    main()
