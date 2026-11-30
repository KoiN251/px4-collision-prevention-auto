#!/usr/bin/env python3
"""Manual (Position mode) collision-stop test against a running SITL, sticks sent as MAVLink MANUAL_CONTROL.

Takeoff (NAV_TAKEOFF), switch to POSCTL, then fly East (vehicle faces East after spawn) towards
single_block (front face at E = 23.5 m):

  MP  push: hold the pitch stick until the vehicle has stopped (CP Manual must stop it at ~CP_DIST)
  MR  release: release the stick when the clearance to the block reaches --release-dist
      (upstream CP does not brake on release, only the Position-mode drag does: bug M2)
  MS  sudden obstacle: single_block appears --appear-dist ahead while cruising, stick kept pushed
  MSR sudden obstacle and the stick released at the same moment (M2 worst case: only drag brakes)
  ML  LiDAR lost while cruising (SIM_GZ_LIDAR_F 1), stick kept pushed: no data -> no stick acceleration,
      Hold after 5 s
  MU  front +/-30 deg sectors unknown while cruising (SIM_GZ_LIDAR_F 2), stick kept pushed
  MC  = MP with a 3 m sensor minimum range (SIM_GZ_LIDAR_MIN > CP_DIST): every return closer than 3 m is 0
      (M1): must stop / back off. --approach: then single_block follows the stopped vehicle at 0.3 m/s
      (upstream Manual CP backs away from an obstacle inside CP_DIST, so the vehicle retreats)

Speed is set through the stick: shaped stick = speed / MPC_VEL_MANUAL, raw stick from inverting
PX4's expo (0.6) + MAN_DEADZONE shaping.
"""
from __future__ import annotations

import argparse
import math
import subprocess
import time

from pymavlink import mavutil

from run_scenario import BLOCK_HALF, BLOCK_HOME, F32, I32, Vehicle

PX4_MAIN_POSCTL = 3
PX4_MAIN_AUTO, PX4_SUB_LOITER = 4, 3


class AsyncMover:
    """Move single_block without blocking the stick stream (a gz service call takes ~0.3 s > RC loss time)."""

    def __init__(self, world: str = "cp_obstacle_course"):
        self.world = world
        self.proc = None

    def busy(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def move(self, x: float, y: float, z: float):
        req = f'name: "single_block", position: {{x: {x}, y: {y}, z: {z}}}'
        self.proc = subprocess.Popen(["gz", "service", "-s", f"/world/{self.world}/set_pose", "--reqtype", "gz.msgs.Pose",
                                      "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", req],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def wait(self):
        if self.proc is not None:
            self.proc.wait()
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
    ap.add_argument("mode", choices=["MP", "MR", "MS", "MSR", "ML", "MU", "MC"])
    ap.add_argument("--alt", type=float, default=5.0)
    ap.add_argument("--speed", type=float, default=2.0, help="target speed via stick [m/s]")
    ap.add_argument("--release-dist", type=float, default=6.0, help="MR: clearance at release [m]")
    ap.add_argument("--appear-dist", type=float, default=5.0, help="MS/MSR: block face distance ahead when it appears [m]")
    ap.add_argument("--lidar-min", type=float, default=3.0, help="MC: emulated sensor minimum range [m]")
    ap.add_argument("--approach", action="store_true", help="MC: move the block towards the stopped vehicle")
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
              "SIM_GZ_LIDAR_F": (0, I32), "SIM_GZ_LIDAR_MIN": (args.lidar_min if args.mode == "MC" else 0.0, F32)}
    if args.cp_guide_ang is not None:
        params["CP_GUIDE_ANG"] = (args.cp_guide_ang, F32)
    saved = {n: (v.get_param(n), k) for n, (_, k) in params.items()}
    for n, (val, k) in params.items():
        v.set_param(n, val, k)

    mover = AsyncMover()
    block_face = BLOCK_HOME[0] - BLOCK_HALF
    if args.mode in ("MS", "MSR"):
        mover.move(BLOCK_HOME[0], 200, BLOCK_HOME[2])
        mover.wait()
        block_face = math.inf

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
        event_at = None  # (t, E, speed) when the block appeared / the LiDAR fault started
        hold_at = None
        approach = None  # MC: {"start_e", "close_at"}
        min_clear = math.inf
        prev = (time.time(), v.pos[0], v.pos[1])
        spd = 0.0
        while time.time() - start < 120 and block_face - v.pos[0] > -5:  # stop if it flew past the block
            if released_at is None:
                steer()
            v.pump(0.1)
            now, e, n = time.time(), v.pos[0], v.pos[1]
            t = round(now - start, 1)
            if now - prev[0] > 0:
                spd = 0.7 * spd + 0.3 * math.hypot(e - prev[1], n - prev[2]) / (now - prev[0])
            prev = (now, e, n)
            clearance = block_face - e
            min_clear = min(min_clear, clearance)
            moving = moving or spd > 0.5 * args.speed
            cruising = e > 8 and spd > 0.9 * args.speed

            if args.mode == "MR" and released_at is None and clearance <= args.release_dist:
                stick["x"] = stick["y"] = 0
                released_at = (t, round(e, 2), round(spd, 2))
                print(f"  released at t={t} E={e:.2f} clearance={clearance:.2f} v~{spd:.2f}", flush=True)

            if args.mode in ("MS", "MSR") and event_at is None and cruising:
                block_face = e + args.appear_dist
                mover.move(block_face + BLOCK_HALF, 0, BLOCK_HOME[2])
                event_at = (t, round(e, 2), round(spd, 2))
                if args.mode == "MSR":
                    stick["x"] = stick["y"] = 0
                    released_at = event_at
                print(f"  single_block placed {args.appear_dist:.1f} m ahead at t={t} E={e:.2f} v~{spd:.2f}"
                      f"{' and stick released' if args.mode == 'MSR' else ''}", flush=True)

            if args.mode in ("ML", "MU") and event_at is None and cruising:
                v.set_param("SIM_GZ_LIDAR_F", 1 if args.mode == "ML" else 2, I32)
                event_at = (t, round(e, 2), round(spd, 2))
                print(f"  LiDAR {'lost' if args.mode == 'ML' else 'front unknown'} at t={t} E={e:.2f} v~{spd:.2f}", flush=True)

            if hold_at is None and v.is_mode(PX4_MAIN_AUTO, PX4_SUB_LOITER):
                hold_at = t
                print(f"  switched to Hold at t={t} E={e:.2f}"
                      f"{f' ({t - event_at[0]:.1f} s after the fault)' if event_at else ''}", flush=True)

            if args.mode == "MC" and args.approach and approach is None and still_since is not None and now - still_since > 3:
                approach = {"start_e": e, "close_at": None}
                print(f"  stopped at clearance {clearance:.2f}, single_block approaches at t={t}", flush=True)
            if approach is not None and approach["close_at"] is None and not mover.busy():
                if clearance > 1.2 + 0.07:
                    # 0.3 m/s: a gz service call takes 0.3-1 s, so the step follows the elapsed time
                    step = 0.3 * (now - approach.get("last", now - 0.2))
                    approach["last"] = now
                    block_face -= min(step, clearance - 1.2)
                    mover.move(block_face + BLOCK_HALF, 0, BLOCK_HOME[2])
                else:
                    approach["close_at"] = now
                    print(f"  single_block face at {clearance:.2f} m at t={t}, stick still pushed", flush=True)
            if approach is not None:  # MC: ends 6 s after the block is close, not on "still"
                if approach["close_at"] is not None and now - approach["close_at"] > 6:
                    print(f"  6 s with the block close: moved {e - approach['start_e']:+.2f} m E (towards the block > 0), "
                          f"clearance {clearance:.2f}", flush=True)
                    break
                continue

            if moving and spd < 0.1:
                still_since = still_since or now
                wait = 6 if args.mode in ("ML", "MU") else 3  # ML/MU: see the Hold after 5 s without data
                if args.mode == "MC" and args.approach and approach is None:
                    wait = math.inf
                if now - still_since > wait:
                    break
            else:
                still_since = None
        if event_at is not None:
            print(f"[{args.mode}] fault/obstacle at t={event_at[0]} E={event_at[1]} v~{event_at[2]}: "
                  f"travelled {v.pos[0] - event_at[1]:.2f} m after it", flush=True)
        if min_clear < math.inf:
            print(f"[{args.mode}] min clearance (live, centre to block face) {min_clear:.2f} m", flush=True)
        stick["x"] = stick["y"] = 0
        v.pump(1.0)
        e = v.pos[0]
        print(f"[{args.mode}] stopped at E={e:.2f} N={v.pos[1]:.2f} clearance={block_face - e:.2f} (centre to block face)", flush=True)
        v.command(mavutil.mavlink.MAV_CMD_NAV_LAND)
        t1 = time.time()
        while time.time() - t1 < 30 and v.landed != 1:
            v.pump(0.5)
    finally:
        stick["x"] = stick["y"] = 0
        mover.wait()
        if args.mode in ("MS", "MSR", "MC"):
            mover.move(*BLOCK_HOME)
            mover.wait()
        for n, (val, k) in saved.items():
            v.set_param(n, val, k)
        print(f"[{args.mode}] parameters restored", flush=True)


if __name__ == "__main__":
    main()
