#!/usr/bin/env python3
"""Uploads a short survey mission to the PX4 SITL drone, arms it and starts
it (for testing `red_square_lander.py --mission`).

Uses the GCS port (udp 14550), so QGroundControl must be closed; the lander
uses the offboard/API port 14540. The script keeps sending GCS heartbeats
(without them PX4 starts the "GCS lost" failsafe).

Default route in the landing_test world (pads at north/east 3/5, 5/-6,
-5/6 m): takeoff, south-west and north along east = -12 m with no pad in
view, then east along north = 3 m over the pads, then back. At 3 m the
camera sees about +-3.6 x +-2.7 m, so no pad is in view from home (at 8 m
pad 3/5 is already in view during the takeoff).

Usage:
  python3 scripts/fly_mission.py [--alt 3]
"""
import argparse
import math
import threading
import time

from pymavlink import mavutil

# (north, east) m from home
ROUTE = [(-15.0, -12.0), (3.0, -12.0), (3.0, 15.0), (0.0, 0.0)]
EARTH_RADIUS = 6378137.0


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--alt", type=float, default=3.0, help="mission height, m")
    parser.add_argument("--connection", default="udpin:0.0.0.0:14550")
    args = parser.parse_args()

    m = mavutil.mavlink_connection(args.connection)
    if m.wait_heartbeat(timeout=30) is None:
        raise SystemExit("ERROR: no PX4 heartbeat received.")

    def heartbeat():
        while True:
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                 mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1)
    threading.Thread(target=heartbeat, daemon=True).start()

    print("Waiting for the home position...", flush=True)
    home = m.recv_match(type="HOME_POSITION", blocking=True, timeout=60)
    if home is None:
        raise SystemExit("ERROR: no HOME_POSITION (60 s).")
    lat0, lon0 = home.latitude / 1e7, home.longitude / 1e7

    def latlon(north, east):
        lat = lat0 + math.degrees(north / EARTH_RADIUS)
        lon = lon0 + math.degrees(east / (EARTH_RADIUS * math.cos(math.radians(lat0))))
        return int(lat * 1e7), int(lon * 1e7)

    items = [(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0.0, 0.0)]
    items += [(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, n, e) for n, e in ROUTE]
    m.mav.mission_count_send(m.target_system, m.target_component, len(items),
                             mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
    while True:
        msg = m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                           blocking=True, timeout=5)
        if msg is None:
            raise SystemExit("ERROR: mission upload timed out.")
        if msg.get_type() == "MISSION_ACK":
            if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                raise SystemExit(f"ERROR: mission rejected (type {msg.type}).")
            break
        cmd, n, e = items[msg.seq]
        lat, lon = latlon(n, e)
        m.mav.mission_item_int_send(
            m.target_system, m.target_component, msg.seq,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd,
            1 if msg.seq == 0 else 0, 1, 0, 0, 0, float("nan"), lat, lon, args.alt,
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
    print(f"Mission uploaded: takeoff + {len(ROUTE)} waypoints at {args.alt} m.", flush=True)

    for _ in range(60):
        m.mav.command_long_send(m.target_system, m.target_component,
                                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=2)
        if ack is not None and ack.result == 0:
            break
        time.sleep(1)
    else:
        raise SystemExit("ERROR: arm not accepted (60 s).")
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0, 0, 0, 0, 0, 0, 0)
    print("Armed, mission started. GCS heartbeat continues. Press Ctrl+C to stop.", flush=True)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
