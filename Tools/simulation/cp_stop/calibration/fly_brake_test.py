#!/usr/bin/env python3
"""Calibration flight (CP disabled): accelerate along -East to a target speed, then command Hold
and let the vehicle stop. Measures what the airframe really does for a given MPC_ACC_HOR / speed.
Analyse the resulting ULog with analyze_brake.py."""
from __future__ import annotations
import argparse, math, sys, time
sys.path.insert(0, __import__("os").path.join(__import__("os").path.dirname(__file__), "..", "scenarios"))
from run_scenario import Vehicle, upload_mission, F32, I32, PX4_MAIN_AUTO, PX4_SUB_LOITER
from pymavlink import mavutil

p = argparse.ArgumentParser()
p.add_argument("--acc", type=float, required=True, help="MPC_ACC_HOR [m/s^2]")
p.add_argument("--speed", type=float, required=True, help="MPC_XY_CRUISE [m/s]")
p.add_argument("--jerk", type=float, default=4.0, help="MPC_JERK_AUTO")
p.add_argument("--alt", type=float, default=5.0)
p.add_argument("--url", default="udpin:0.0.0.0:14540")
a = p.parse_args()

v = Vehicle(a.url)
params = {"MPC_ACC_HOR": (a.acc, F32), "MPC_XY_CRUISE": (a.speed, F32), "CP_AUTO_EN": (0, I32),
          "CP_DIST": (-1.0, F32), "MPC_JERK_AUTO": (a.jerk, F32), "SIM_GZ_LIDAR_F": (0, I32)}
saved = {n: (v.get_param(n), k) for n, (_, k) in params.items()}
try:
    for n, (val, k) in params.items():
        v.set_param(n, val, k)
    home = None
    t0 = time.time()
    while home is None and time.time() - t0 < 60:
        v.command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 242); v.send_gcs()
        home = v.m.recv_match(type="HOME_POSITION", blocking=True, timeout=1)
    count = upload_mission(v, home.latitude / 1e7, home.longitude / 1e7, [(-100, 0)], a.alt)
    for _ in range(15):
        v.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1); v.pump(2.0)
        if v.armed: break
    v.command(mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0)
    print(f"mission started acc={a.acc} speed={a.speed} jerk={a.jerk}", flush=True)
    start = time.time(); prev = None; hold_sent = None; last = None
    while time.time() - start < 120:
        v.pump(0.05)
        e, n, up = v.pos
        t = time.time()
        if prev is not None and t - prev[0] > 0:
            spd = math.hypot(e - prev[1], n - prev[2]) / (t - prev[0])
            last = spd if last is None else 0.7 * last + 0.3 * spd
        prev = (t, e, n)
        if hold_sent is None and e < -20 and last is not None and last >= 0.97 * a.speed and up > a.alt - 1:
            v.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, 1, PX4_MAIN_AUTO, PX4_SUB_LOITER)
            hold_sent = t - start
            print(f"HOLD sent t={hold_sent:.1f} E={e:.1f} v~{last:.2f}", flush=True)
        if hold_sent is not None and t - start > hold_sent + 12:
            break
        if e < -90:  # safety: never reached cruise
            print("reached end without reaching speed", flush=True); break
    v.command(mavutil.mavlink.MAV_CMD_NAV_LAND)
    t1 = time.time()
    while time.time() - t1 < 30 and v.landed != 1:
        v.pump(0.5)
finally:
    for n, (val, k) in saved.items():
        v.set_param(n, val, k)
    print("params restored", flush=True)
