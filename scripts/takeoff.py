#!/usr/bin/env python3
"""Arms the PX4 SITL drone over MAVLink and makes it take off (for testing).

Uses the PX4 offboard/API port (udp 14540); it does not conflict with the
QGroundControl port 14550.

Usage:
  python3 scripts/takeoff.py [--altitude 5] [--no-gcs]
"""
import argparse
import threading
import time

from pymavlink import mavutil


def command(m, cmd, *params):
    p = list(params) + [0] * (7 - len(params))
    m.mav.command_long_send(m.target_system, m.target_component, cmd, 0, *p)
    ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)
    return ack is not None and ack.command == cmd and ack.result == 0


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--altitude", type=float, default=5.0)
    parser.add_argument("--connection", default="udpin:0.0.0.0:14540")
    parser.add_argument("--no-gcs", action="store_true",
                        help="QGC is closed: keep sending GCS heartbeats after takeoff")
    args = parser.parse_args()

    m = mavutil.mavlink_connection(args.connection)
    if m.wait_heartbeat(timeout=20) is None:
        raise SystemExit("ERROR: no PX4 heartbeat received.")

    # PX4 does not arm without a GCS ("No connection to the GCS"). If QGC is
    # closed, this script sends heartbeats like a GCS.
    def heartbeat():
        while True:
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                 mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1)
    threading.Thread(target=heartbeat, daemon=True).start()

    # Wait until GPS/EKF is ready (so arming is not rejected).
    print("Waiting for EKF...", flush=True)
    ready = False
    for _ in range(60):
        if command(m, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1):
            ready = True
            break
        time.sleep(1)
    if not ready:
        raise SystemExit("ERROR: arm not accepted (60 s).")
    print("Armed.", flush=True)

    m.mav.param_set_send(m.target_system, m.target_component, b"MIS_TAKEOFF_ALT",
                         args.altitude, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.5)
    if not command(m, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"),
                   float("nan"), float("nan"), args.altitude):
        raise SystemExit("ERROR: takeoff command not accepted.")
    print(f"Takeoff started (target {args.altitude} m).", flush=True)

    if args.no_gcs:
        # Without QGC, PX4 does an RTL with the "GCS lost" failsafe when the
        # heartbeat stops. So the script stays open and keeps sending heartbeats.
        print("GCS heartbeat continues. Press Ctrl+C to stop.", flush=True)
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
