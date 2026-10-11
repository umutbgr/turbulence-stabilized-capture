#!/usr/bin/env python3
"""Injects turbulent wind force and torque into a running PX4 SITL + Gazebo
simulation over gz-transport.

Why it is needed: no link of the PX4 x500 models has
<enable_wind>true</enable_wind>. So the <wind> value of the world is never
applied to the drone (see LOG.md). Without touching PX4-Autopilot, the force
is published directly on '/world/<world>/wrench' to the ApplyLinkWrench
system that is already loaded in PX4's server.config.

Wind model (per axis, 50 Hz):
  wind = mean_wind + turbulence + gust
  - turbulence: approximation of the Dryden model, 1st-order Gauss-Markov process.
    Intensity (sigma) = TURB_INTENSITY * mean_speed, correlation time = L / V.
  - gust: "1 - cos" shaped gust at random intervals.
  - force = 0.5 * rho * CdA * |v| * v  (aerodynamic drag)
  - torque: fast-changing rotational turbulence (main source of camera jitter).

Usage:
  python3 scripts/inject_wind.py low|medium|high      # preset level
  python3 scripts/inject_wind.py 10                    # mean wind, m/s
  python3 scripts/inject_wind.py 10 --dir 45 --world turbulence_test --model x500_mono_cam_0

Press Ctrl+C to stop. When publishing stops, the force also stops
(ApplyLinkWrench applies a non-PERSISTENT message only for that step).
"""
import argparse
import math
import random
import time

from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.transport13 import Node

# Mean wind speed (m/s).
PRESETS = {
    "low": 3.0,
    "medium": 8.0,
    "high": 14.0,
}

RHO = 1.225              # air density, kg/m^3
CDA = 0.08               # drag coefficient * area (approx. for x500), m^2
TURB_INTENSITY = 0.20    # sigma / mean speed (typical for low altitude)
L_HORIZONTAL = 30.0      # turbulence length scale, m
L_VERTICAL = 10.0
TORQUE_ARM = 0.25        # effective moment arm for rotational turbulence, m
TORQUE_TAU = 0.15        # rotational turbulence correlation time, s
GUST_INTERVAL_S = (3.0, 8.0)   # time between two gusts
GUST_DURATION_S = (0.6, 1.5)   # duration of one gust
GUST_AMPLITUDE = 0.5           # peak amplitude as a ratio of the mean speed


def parse_level(text: str) -> float:
    key = text.lower()
    if key in PRESETS:
        return PRESETS[key]
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(
            f"'{text}' is invalid. Enter low | medium | high or a number (m/s).")
    if not 0.0 <= value <= 40.0:
        raise argparse.ArgumentTypeError("Wind speed must be between 0 and 40 m/s.")
    return value


class GaussMarkov:
    """1st-order Gauss-Markov process: variance sigma^2, correlation time tau."""

    def __init__(self, sigma: float, tau: float, rng: random.Random):
        self.sigma = sigma
        self.tau = max(tau, 1e-3)
        self.rng = rng
        self.x = rng.gauss(0.0, sigma)

    def step(self, dt: float) -> float:
        a = math.exp(-dt / self.tau)
        self.x = a * self.x + self.sigma * math.sqrt(1.0 - a * a) * self.rng.gauss(0.0, 1.0)
        return self.x


class Gust:
    """'1 - cos' shaped gust that comes at random intervals."""

    def __init__(self, peak: float, rng: random.Random):
        self.peak = peak
        self.rng = rng
        self.t_next = rng.uniform(*GUST_INTERVAL_S)
        self.t_start = None
        self.duration = 0.0
        self.amp = 0.0
        self.dir = (0.0, 0.0)

    def value(self, t: float):
        if self.t_start is None and t >= self.t_next:
            self.t_start = t
            self.duration = self.rng.uniform(*GUST_DURATION_S)
            self.amp = self.peak * self.rng.uniform(0.5, 1.0)
            ang = self.rng.uniform(0.0, 2.0 * math.pi)
            self.dir = (math.cos(ang), math.sin(ang))
        if self.t_start is None:
            return 0.0, 0.0
        s = (t - self.t_start) / self.duration
        if s >= 1.0:
            self.t_start = None
            self.t_next = t + self.rng.uniform(*GUST_INTERVAL_S)
            return 0.0, 0.0
        g = 0.5 * self.amp * (1.0 - math.cos(2.0 * math.pi * s))
        return g * self.dir[0], g * self.dir[1]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("level", nargs="?", default="medium", type=parse_level,
                        help="low | medium | high or mean wind speed (m/s)")
    parser.add_argument("--dir", type=float, default=0.0,
                        help="direction the wind blows to, degrees (0 = +X, 90 = +Y)")
    parser.add_argument("--world", default="turbulence_test")
    parser.add_argument("--model", default="x500_mono_cam_0")
    parser.add_argument("--rate-hz", type=float, default=50.0)
    parser.add_argument("--seed", type=int, default=None,
                        help="fixed seed to reproduce the same turbulence")
    args = parser.parse_args()

    v_mean = args.level
    rng = random.Random(args.seed)
    direction = math.radians(args.dir)
    sigma = TURB_INTENSITY * v_mean
    v_ref = max(v_mean, 1.0)

    turb = [GaussMarkov(sigma, L_HORIZONTAL / v_ref, rng),
            GaussMarkov(sigma, L_HORIZONTAL / v_ref, rng),
            GaussMarkov(0.5 * sigma, L_VERTICAL / v_ref, rng)]
    # Rotational turbulence: fast, causes the camera jitter.
    torque_sigma = TORQUE_ARM * 0.5 * RHO * CDA * (v_mean + sigma) * sigma
    torque = [GaussMarkov(torque_sigma, TORQUE_TAU, rng),
              GaussMarkov(torque_sigma, TORQUE_TAU, rng),
              GaussMarkov(0.5 * torque_sigma, TORQUE_TAU, rng)]
    gust = Gust(GUST_AMPLITUDE * v_mean, rng)

    topic = f"/world/{args.world}/wrench"
    node = Node()
    publisher = node.advertise(topic, EntityWrench)
    if not publisher:
        raise RuntimeError(f"Cannot advertise topic: {topic} (check the world/model name)")

    print(f"Injecting turbulence: mean={v_mean:.1f} m/s, dir={args.dir:.0f} deg, "
          f"sigma={sigma:.2f} m/s, torque_sigma={torque_sigma:.3f} Nm, "
          f"target={args.model}, topic={topic}. Press Ctrl+C to stop.", flush=True)

    period = 1.0 / args.rate_hz
    t0 = time.monotonic()
    t_last = 0.0
    t_next = period
    t_print = 0.0
    try:
        while True:
            t = time.monotonic() - t0
            # Real elapsed time: time.sleep() returns late and the publish
            # takes time, so a fixed dt would run the processes (correlation
            # times, gust shape) slower than real time.
            dt = max(t - t_last, 1e-3)
            t_last = t
            gx, gy = gust.value(t)
            vx = v_mean * math.cos(direction) + turb[0].step(dt) + gx
            vy = v_mean * math.sin(direction) + turb[1].step(dt) + gy
            vz = turb[2].step(dt)
            speed = math.sqrt(vx * vx + vy * vy + vz * vz)
            k = 0.5 * RHO * CDA * speed

            msg = EntityWrench()
            msg.entity.name = args.model
            msg.entity.type = Entity.MODEL
            msg.wrench.force.x = k * vx
            msg.wrench.force.y = k * vy
            msg.wrench.force.z = k * vz
            msg.wrench.torque.x = torque[0].step(dt)
            msg.wrench.torque.y = torque[1].step(dt)
            msg.wrench.torque.z = torque[2].step(dt)
            publisher.publish(msg)

            if t - t_print >= 2.0:
                t_print = t
                print(f"t={t:6.1f}s  wind={speed:5.2f} m/s  "
                      f"F=({msg.wrench.force.x:+5.2f},{msg.wrench.force.y:+5.2f},"
                      f"{msg.wrench.force.z:+5.2f}) N  gust={'YES' if (gx or gy) else '-'}",
                      flush=True)
            # Fixed schedule: a late iteration does not delay the next ones.
            t_next += period
            time.sleep(max(t_next - (time.monotonic() - t0), 0.0))
    except KeyboardInterrupt:
        print("\nStopped, wind force removed.")


if __name__ == "__main__":
    main()
