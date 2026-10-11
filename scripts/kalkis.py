#!/usr/bin/env python3
"""PX4 SITL drone'unu MAVLink ile arm edip kalkis yaptirir (test icin).

PX4'un offboard/API portu (udp 14540) kullanilir; QGroundControl'un
14550 portu ile cakismaz.

Kullanim:
  python3 scripts/kalkis.py [--irtifa 5] [--gcs-yok]
"""
import argparse
import threading
import time

from pymavlink import mavutil


def komut(m, cmd, *params):
    p = list(params) + [0] * (7 - len(params))
    m.mav.command_long_send(m.target_system, m.target_component, cmd, 0, *p)
    ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=5)
    return ack is not None and ack.command == cmd and ack.result == 0


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--irtifa", type=float, default=5.0)
    parser.add_argument("--baglanti", default="udpin:0.0.0.0:14540")
    parser.add_argument("--gcs-yok", action="store_true",
                        help="QGC kapali: kalkistan sonra da GCS heartbeat gonder")
    args = parser.parse_args()

    m = mavutil.mavlink_connection(args.baglanti)
    if m.wait_heartbeat(timeout=20) is None:
        raise SystemExit("HATA: PX4 heartbeat gelmedi.")

    # PX4, GCS yoksa arm etmez ("No connection to the GCS"). QGC kapaliysa
    # bu script GCS gibi heartbeat gonderir.
    def heartbeat():
        while True:
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                 mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(1)
    threading.Thread(target=heartbeat, daemon=True).start()

    # GPS/EKF hazir olana kadar bekle (arm reddedilmesin).
    print("EKF hazirligi bekleniyor...", flush=True)
    hazir = False
    for _ in range(60):
        if komut(m, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1):
            hazir = True
            break
        time.sleep(1)
    if not hazir:
        raise SystemExit("HATA: arm kabul edilmedi (60 s).")
    print("Arm edildi.", flush=True)

    m.mav.param_set_send(m.target_system, m.target_component, b"MIS_TAKEOFF_ALT",
                         args.irtifa, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    time.sleep(0.5)
    if not komut(m, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"),
                 float("nan"), float("nan"), args.irtifa):
        raise SystemExit("HATA: kalkis komutu kabul edilmedi.")
    print(f"Kalkis basladi (hedef {args.irtifa} m).", flush=True)

    if args.gcs_yok:
        # QGC yoksa heartbeat kesilince PX4 "GCS kayip" failsafe ile RTL yapar.
        # Bu yuzden script acik kalir ve heartbeat gondermeye devam eder.
        print("GCS heartbeat devam ediyor. Durdurmak icin Ctrl+C.", flush=True)
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
