#!/usr/bin/env python3
"""Calisan PX4 SITL + Gazebo simulasyonuna, gz-transport uzerinden
turbulansli ruzgar kuvveti ve torku enjekte eder.

Neden gerekli: PX4'un x500 modellerinin hicbir link'inde
<enable_wind>true</enable_wind> YOK. Bu yuzden dunyadaki <wind> degeri
drone'a hic uygulanmaz (bkz. LOG.md). PX4-Autopilot'a dokunmadan, PX4'un
server.config'inde zaten yuklu olan ApplyLinkWrench sistemine
'/world/<dunya>/wrench' uzerinden dogrudan kuvvet yayinlanir.

Ruzgar modeli (her eksen icin, 50 Hz):
  ruzgar = ortalama_ruzgar + turbulans + ani_esinti
  - turbulans: Dryden modeline yaklasik, 1. derece Gauss-Markov sureci.
    Siddet (sigma) = TURB_YOGUNLUK * ortalama_hiz, korelasyon suresi = L / V.
  - ani_esinti: rastgele araliklarla "1 - cos" bicimli esinti (gust).
  - kuvvet = 0.5 * rho * CdA * |v| * v  (aerodinamik surukleme)
  - tork: hizli degisen donme turbulansi (kameradaki titremenin ana kaynagi).

Kullanim:
  python3 scripts/ruzgar_enjekte.py low|medium|high      # hazir seviye
  python3 scripts/ruzgar_enjekte.py 10                    # ortalama ruzgar, m/s
  python3 scripts/ruzgar_enjekte.py 10 --yon 45 --world turbulans_test --model x500_mono_cam_0

Durdurmak icin Ctrl+C. Yayin durunca kuvvet de kesilir (ApplyLinkWrench
PERSISTENT olmayan mesaji sadece o adimda uygular).
"""
import argparse
import math
import random
import time

from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.transport13 import Node

# Ortalama ruzgar hizi (m/s). Eski Turkce adlar da gecerli.
PRESETS = {
    "low": 3.0, "hafif": 3.0,
    "medium": 8.0, "orta": 8.0,
    "high": 14.0, "siddetli": 14.0,
}

RHO = 1.225              # hava yogunlugu, kg/m^3
CDA = 0.08               # surukleme katsayisi * alan (x500 icin yaklasik), m^2
TURB_YOGUNLUK = 0.20     # sigma / ortalama hiz (alcak irtifa icin tipik)
L_YATAY = 30.0           # turbulans olcek uzunlugu, m
L_DIKEY = 10.0
TORK_KOL = 0.25          # donme turbulansi icin etkin moment kolu, m
TORK_TAU = 0.15          # donme turbulansi korelasyon suresi, s
ESINTI_ARALIK_S = (3.0, 8.0)   # iki ani esinti arasi sure
ESINTI_SURE_S = (0.6, 1.5)     # bir ani esintinin suresi
ESINTI_GENLIK = 0.5            # ortalama hizin orani olarak tepe genlik


def parse_level(text: str) -> float:
    key = text.lower()
    if key in PRESETS:
        return PRESETS[key]
    try:
        value = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(
            f"'{text}' gecersiz. low | medium | high veya sayi (m/s) gir.")
    if not 0.0 <= value <= 40.0:
        raise argparse.ArgumentTypeError("Ruzgar hizi 0 ile 40 m/s arasinda olmali.")
    return value


class GaussMarkov:
    """1. derece Gauss-Markov sureci: varyansi sigma^2, korelasyon suresi tau."""

    def __init__(self, sigma: float, tau: float, rng: random.Random):
        self.sigma = sigma
        self.tau = max(tau, 1e-3)
        self.rng = rng
        self.x = rng.gauss(0.0, sigma)

    def step(self, dt: float) -> float:
        a = math.exp(-dt / self.tau)
        self.x = a * self.x + self.sigma * math.sqrt(1.0 - a * a) * self.rng.gauss(0.0, 1.0)
        return self.x


class Esinti:
    """Rastgele araliklarla gelen '1 - cos' bicimli ani esinti."""

    def __init__(self, peak: float, rng: random.Random):
        self.peak = peak
        self.rng = rng
        self.t_next = rng.uniform(*ESINTI_ARALIK_S)
        self.t_start = None
        self.duration = 0.0
        self.amp = 0.0
        self.dir = (0.0, 0.0)

    def value(self, t: float):
        if self.t_start is None and t >= self.t_next:
            self.t_start = t
            self.duration = self.rng.uniform(*ESINTI_SURE_S)
            self.amp = self.peak * self.rng.uniform(0.5, 1.0)
            ang = self.rng.uniform(0.0, 2.0 * math.pi)
            self.dir = (math.cos(ang), math.sin(ang))
        if self.t_start is None:
            return 0.0, 0.0
        s = (t - self.t_start) / self.duration
        if s >= 1.0:
            self.t_start = None
            self.t_next = t + self.rng.uniform(*ESINTI_ARALIK_S)
            return 0.0, 0.0
        g = 0.5 * self.amp * (1.0 - math.cos(2.0 * math.pi * s))
        return g * self.dir[0], g * self.dir[1]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("level", nargs="?", default="medium", type=parse_level,
                        help="low | medium | high veya ortalama ruzgar hizi (m/s)")
    parser.add_argument("--yon", type=float, default=0.0,
                        help="ruzgarin estigi yon, derece (0 = +X, 90 = +Y)")
    parser.add_argument("--world", default="turbulans_test")
    parser.add_argument("--model", default="x500_mono_cam_0")
    parser.add_argument("--rate-hz", type=float, default=50.0)
    parser.add_argument("--seed", type=int, default=None,
                        help="ayni turbulansi tekrar uretmek icin sabit tohum")
    args = parser.parse_args()

    v_mean = args.level
    rng = random.Random(args.seed)
    yon = math.radians(args.yon)
    sigma = TURB_YOGUNLUK * v_mean
    v_ref = max(v_mean, 1.0)

    turb = [GaussMarkov(sigma, L_YATAY / v_ref, rng),
            GaussMarkov(sigma, L_YATAY / v_ref, rng),
            GaussMarkov(0.5 * sigma, L_DIKEY / v_ref, rng)]
    # Donme turbulansi: hizli, kameradaki titremeyi uretir.
    tork_sigma = TORK_KOL * 0.5 * RHO * CDA * (v_mean + sigma) * sigma
    tork = [GaussMarkov(tork_sigma, TORK_TAU, rng),
            GaussMarkov(tork_sigma, TORK_TAU, rng),
            GaussMarkov(0.5 * tork_sigma, TORK_TAU, rng)]
    esinti = Esinti(ESINTI_GENLIK * v_mean, rng)

    topic = f"/world/{args.world}/wrench"
    node = Node()
    publisher = node.advertise(topic, EntityWrench)
    if not publisher:
        raise RuntimeError(f"Topic yayinlanamadi: {topic} (dunya/model adini kontrol et)")

    print(f"Turbulans enjekte ediliyor: ortalama={v_mean:.1f} m/s, yon={args.yon:.0f} derece, "
          f"sigma={sigma:.2f} m/s, tork_sigma={tork_sigma:.3f} Nm, "
          f"hedef={args.model}, topic={topic}. Durdurmak icin Ctrl+C.", flush=True)

    dt = 1.0 / args.rate_hz
    t0 = time.monotonic()
    t_print = 0.0
    try:
        while True:
            t = time.monotonic() - t0
            gx, gy = esinti.value(t)
            vx = v_mean * math.cos(yon) + turb[0].step(dt) + gx
            vy = v_mean * math.sin(yon) + turb[1].step(dt) + gy
            vz = turb[2].step(dt)
            speed = math.sqrt(vx * vx + vy * vy + vz * vz)
            k = 0.5 * RHO * CDA * speed

            msg = EntityWrench()
            msg.entity.name = args.model
            msg.entity.type = Entity.MODEL
            msg.wrench.force.x = k * vx
            msg.wrench.force.y = k * vy
            msg.wrench.force.z = k * vz
            msg.wrench.torque.x = tork[0].step(dt)
            msg.wrench.torque.y = tork[1].step(dt)
            msg.wrench.torque.z = tork[2].step(dt)
            publisher.publish(msg)

            if t - t_print >= 2.0:
                t_print = t
                print(f"t={t:6.1f}s  ruzgar={speed:5.2f} m/s  "
                      f"F=({msg.wrench.force.x:+5.2f},{msg.wrench.force.y:+5.2f},"
                      f"{msg.wrench.force.z:+5.2f}) N  esinti={'VAR' if (gx or gy) else '-'}",
                      flush=True)
            time.sleep(dt)
    except KeyboardInterrupt:
        print("\nDurduruldu, ruzgar kuvveti kesildi.")


if __name__ == "__main__":
    main()
