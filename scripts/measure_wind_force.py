#!/usr/bin/env python3
"""Measures the force that the ApplyLinkWrench system really applies for a
given way of publishing (rate, mode), using a free probe body.

A 1 kg sphere without gravity is spawned far from the drone. A constant
force of --force N along +x is published, and the acceleration of the probe
is measured from the simulation poses. If the force is applied correctly,
the acceleration is force / 1 kg.

  python3 scripts/measure_wind_force.py [--world landing_test] [--rate-hz 50]
                                        [--mode wrench|persistent] [--seconds 8]

Modes: "wrench" (non-persistent: one physics step per message) and
"persistent" (applied every step until cleared).
"""
import argparse
import threading
import time

import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

PROBE_SDF = """<sdf version='1.9'><model name='{name}'>
  <pose>30 30 30 0 0 0</pose>
  <link name='body'>
    <gravity>false</gravity>
    <inertial><mass>1.0</mass>
      <inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    <collision name='c'><geometry><sphere><radius>0.2</radius></sphere></geometry></collision>
  </link></model></sdf>"""


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", default="landing_test")
    ap.add_argument("--force", type=float, default=1.0, help="N along +x")
    ap.add_argument("--rate-hz", type=float, default=50.0, help="publish rate (wall time)")
    ap.add_argument("--mode", choices=["wrench", "persistent"], default="wrench")
    ap.add_argument("--seconds", type=float, default=8.0, help="simulation seconds to measure")
    ap.add_argument("--second-force", type=float, default=None,
                    help="persistent mode: publish this force again after half of the time "
                         "to see whether it replaces or adds to the first one")
    ap.add_argument("--sync-clock", action="store_true",
                    help="publish once per received clock message instead of by wall time")
    args = ap.parse_args()

    node = Node()
    name = f"wind_probe_{int(time.time()) % 100000}"
    samples = []   # (sim time, x)
    clock = {"t": 0.0, "n": 0}
    tick = threading.Event()

    def on_pose(msg):
        for p in msg.pose:
            if p.name == name:
                samples.append((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, p.position.x))

    def on_clock(msg):
        clock["t"] = msg.sim.sec + msg.sim.nsec * 1e-9
        clock["n"] += 1
        tick.set()

    req = EntityFactory()
    req.sdf = PROBE_SDF.format(name=name)
    ok, rep = node.request(f"/world/{args.world}/create", req, EntityFactory, Boolean, 30000)
    if not ok or not rep.data:
        raise SystemExit(f"ERROR: cannot create the probe (is the world running?). ok={ok} reply={rep}")

    # Subscribe after the spawn request: with the subscriptions active first
    # the request was never answered.
    node.subscribe(Pose_V, f"/world/{args.world}/dynamic_pose/info", on_pose)
    node.subscribe(Clock, f"/world/{args.world}/clock", on_clock)

    topic = f"/world/{args.world}/wrench" + ("/persistent" if args.mode == "persistent" else "")
    pub = node.advertise(topic, EntityWrench)
    msg = EntityWrench()
    msg.entity.name = name
    msg.entity.type = Entity.MODEL
    msg.wrench.force.x = args.force

    while not samples:
        time.sleep(0.1)
    t_start_sim = samples[-1][0]
    n_start_clock = clock["n"]
    wall0 = time.monotonic()
    sent = 0
    t_second = None
    if args.mode == "persistent":
        pub.publish(msg)
        sent = 1
        while samples[-1][0] - t_start_sim < args.seconds:
            time.sleep(0.05)
            if (args.second_force is not None and t_second is None
                    and samples[-1][0] - t_start_sim >= args.seconds / 2):
                t_second = samples[-1][0] - t_start_sim
                msg.wrench.force.x = args.second_force
                pub.publish(msg)
                sent += 1
    else:
        period = 1.0 / args.rate_hz
        t_next = time.monotonic()
        while samples[-1][0] - t_start_sim < args.seconds:
            if args.sync_clock:
                tick.wait(1.0)
                tick.clear()
            else:
                t_next += period
                time.sleep(max(t_next - time.monotonic(), 0.0))
            pub.publish(msg)
            sent += 1
    wall = time.monotonic() - wall0

    if args.mode == "persistent":
        clear = EntityWrench()
        clear.entity.name = name
        clear.entity.type = Entity.MODEL
        node.advertise(f"/world/{args.world}/wrench/clear", EntityWrench).publish(clear)

    data = np.array([s for s in samples if s[0] >= t_start_sim])
    t = data[:, 0] - data[0, 0]
    # x = x0 + v0 t + a t^2 / 2 (the first message acts at t = 0)
    c2, _, _ = np.polyfit(t, data[:, 1], 2)
    accel = 2.0 * c2
    sim_s = t[-1]
    print(f"mode={args.mode} rate={args.rate_hz:g} Hz sync_clock={args.sync_clock}")
    print(f"sim time {sim_s:.1f} s, wall time {wall:.1f} s (real-time factor {sim_s / wall:.2f})")
    print(f"messages sent: {sent} ({sent / sim_s:.1f} per sim second), "
          f"clock messages: {clock['n'] - n_start_clock} ({(clock['n'] - n_start_clock) / sim_s:.1f} per sim second)")
    print(f"force {args.force:.2f} N on 1 kg -> expected acceleration {args.force:.3f} m/s^2, "
          f"measured {accel:.3f} m/s^2  (applied / intended = {accel / args.force:.2f})")

    if t_second is not None:
        # Acceleration of each half; the velocity at the switch is a free parameter.
        for label, sel in (("first half", t < t_second), ("second half", t >= t_second)):
            c2, _, _ = np.polyfit(t[sel], data[sel, 1], 2)
            print(f"  {label}: measured acceleration {2.0 * c2:.3f} m/s^2")

    rm = Entity()
    rm.name = name
    rm.type = Entity.MODEL
    node.request(f"/world/{args.world}/remove", rm, Entity, Boolean, 5000)


if __name__ == "__main__":
    main()
