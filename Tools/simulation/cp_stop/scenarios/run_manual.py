#!/usr/bin/env python3
"""Manual (Position mode) collision-stop test against a running SITL, sticks sent as MAVLink MANUAL_CONTROL.

Takeoff (NAV_TAKEOFF), switch to POSCTL, then fly East (vehicle faces East after spawn) towards
single_block (front face at E = 23.5 m):

  MP  push: hold the pitch stick until the vehicle has stopped (CP Manual must stop it at ~CP_DIST)
  MR  release: release the stick when the clearance to the block reaches --release-dist
      (upstream CP does not brake on release, only the Position-mode drag does: bug M2)

Speed is set through the stick: shaped stick = speed / MPC_VEL_MANUAL, raw stick from inverting
PX4's expo (0.6) + MAN_DEADZONE shaping.
"""
from __future__ import annotations

import argparse
import math
import time

from pymavlink import mavutil

from run_scenario import F32, I32, Vehicle

BLOCK_FACE_E = 23.5
PX4_MAIN_POSCTL = 3
STICK_EXPO = 0.6  # Sticks::getPitchExpo() default, not a parameter


def raw_stick(target: float, deadzone: float) -> float:
    """Invert math::expo_deadzone(raw, STICK_EXPO, deadzone) so the shaped stick equals target (-1..1)."""
    if target < 0:
        return -raw_stick(-target, deadzone)
    if target < 1e-4:
        return 0.0
    lo, hi = 0.0, 1.0
    for _ in range(40):
        raw = 0.5 * (lo + hi)
        x = max(raw - deadzone, 0.0) / (1 - deadzone)
        shaped = (1 - STICK_EXPO) * x + STICK_EXPO * x ** 3
        lo, hi = (raw, hi) if shaped < target else (lo, raw)
    return 0.5 * (lo + hi)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["MP", "MR"])
    ap.add_argument("--alt", type=float, default=5.0)
    ap.add_argument("--speed", type=float, default=2.0, help="target speed via stick [m/s]")
    ap.add_argument("--release-dist", type=float, default=6.0, help="MR: clearance at release [m]")
    ap.add_argument("--cp-dist", type=float, default=2.0)
    ap.add_argument("--cp-range", type=float, default=10.0)
    ap.add_argument("--cp-guide-ang", type=float, default=None, help="CP_GUIDE_ANG [deg] (0 = no sliding around obstacles)")
    ap.add_argument("--url", default="udpin:0.0.0.0:14540")
    args = ap.parse_args()

    v = Vehicle(args.url)
    stick = {"x": 0, "y": 0}

    def send_gcs():
        v.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        v.m.mav.manual_control_send(v.m.target_system, int(stick["x"]), int(stick["y"]), 500, 0, 0)

    v.send_gcs = send_gcs

    vel_manual = v.get_param("MPC_VEL_MANUAL")
    deadzone = v.get_param("MAN_DEADZONE")
    target = min(1.0, args.speed / vel_manual)
    raw = raw_stick(target, deadzone)

    def steer():
        """Stick for args.speed towards +E along N = 0 (block centre line), cross-track corrected, in body frame."""
        v_e = args.speed
        v_n = max(-1.0, min(1.0, -0.5 * v.pos[1]))
        yaw = v.yaw if v.yaw is not None else math.pi / 2
        fwd = v_n * math.cos(yaw) + v_e * math.sin(yaw)
        right = -v_n * math.sin(yaw) + v_e * math.cos(yaw)
        stick["x"] = round(1000 * raw_stick(max(-1.0, min(1.0, fwd / vel_manual)), deadzone))
        stick["y"] = round(1000 * raw_stick(max(-1.0, min(1.0, right / vel_manual)), deadzone))
    params = {"CP_DIST": (args.cp_dist, F32), "CP_RANGE": (args.cp_range, F32), "MIS_TAKEOFF_ALT": (args.alt, F32),
              "SIM_GZ_LIDAR_F": (0, I32)}
    if args.cp_guide_ang is not None:
        params["CP_GUIDE_ANG"] = (args.cp_guide_ang, F32)
    saved = {n: (v.get_param(n), k) for n, (_, k) in params.items()}
    for n, (val, k) in params.items():
        v.set_param(n, val, k)

    try:
        for _ in range(15):
            v.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            v.pump(2.0)
            if v.armed:
                break
        if not v.armed:
            raise RuntimeError("arming failed: " + " | ".join(v.log[-3:]))
        v.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"), float("nan"), float("nan"), float("nan"))
        t0 = time.time()
        while time.time() - t0 < 40 and v.pos[2] < args.alt - 0.3:
            v.pump(0.2)
        v.pump(2.0)
        for attempt in range(10):
            v.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                      PX4_MAIN_POSCTL, 0)
            ack = v.m.recv_match(type="COMMAND_ACK", blocking=True, timeout=1)
            if ack is not None:
                print(f"  DO_SET_MODE ack cmd {ack.command} result {ack.result}", flush=True)
            v.pump(1.0)
            if v.mode[0] == PX4_MAIN_POSCTL:
                break
        v.pump(2.0)
        if v.mode[0] != PX4_MAIN_POSCTL:
            raise RuntimeError(f"not in POSCTL: mode {v.mode}")
        print(f"[{args.mode}] POSCTL at E={v.pos[0]:.1f} N={v.pos[1]:.1f} yaw={math.degrees(v.yaw or 0):.0f} up={v.pos[2]:.1f}, stick shaped {target:.2f} raw {raw:.3f} (MAN_DEADZONE {deadzone})", flush=True)

        steer()
        start = time.time()
        moving = False
        still_since = None
        released_at = None
        prev = (time.time(), v.pos[0], v.pos[1])
        spd = 0.0
        while time.time() - start < 60 and BLOCK_FACE_E - v.pos[0] > -5:  # stop if it flew past the block
            if released_at is None:
                steer()
            v.pump(0.1)
            now, e, n = time.time(), v.pos[0], v.pos[1]
            if now - prev[0] > 0:
                spd = 0.7 * spd + 0.3 * math.hypot(e - prev[1], n - prev[2]) / (now - prev[0])
            prev = (now, e, n)
            clearance = BLOCK_FACE_E - e
            moving = moving or spd > 0.5 * args.speed
            if args.mode == "MR" and released_at is None and clearance <= args.release_dist:
                stick["x"] = stick["y"] = 0
                released_at = (round(now - start, 1), round(e, 2), round(spd, 2))
                print(f"  released at t={released_at[0]} E={e:.2f} clearance={clearance:.2f} v~{spd:.2f}", flush=True)
            if moving and spd < 0.1:
                still_since = still_since or now
                if now - still_since > 3:
                    break
            else:
                still_since = None
        stick["x"] = stick["y"] = 0
        v.pump(1.0)
        e = v.pos[0]
        print(f"[{args.mode}] stopped at E={e:.2f} N={v.pos[1]:.2f} clearance={BLOCK_FACE_E - e:.2f} (centre to block face)", flush=True)
        v.command(mavutil.mavlink.MAV_CMD_NAV_LAND)
        t1 = time.time()
        while time.time() - t1 < 30 and v.landed != 1:
            v.pump(0.5)
    finally:
        stick["x"] = stick["y"] = 0
        for n, (val, k) in saved.items():
            v.set_param(n, val, k)
        print(f"[{args.mode}] parameters restored", flush=True)


if __name__ == "__main__":
    main()
