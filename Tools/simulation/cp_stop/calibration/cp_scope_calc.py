#!/usr/bin/env python3
"""Collision-stop scope calculator: sensor + airframe profile -> maximum safe horizontal speed.

Method and measured values: docs/cp_scope_profiles.md. Keep both files in sync.

  python3 cp_scope_calc.py                          # built-in profile x500_sim_lidar2d360
  python3 cp_scope_calc.py --profile x500_sim_lidar2d360 --tilt 20
  python3 cp_scope_calc.py --range 12 --derate 0.8 --scan-hz 10 --tilt 15 --alt 5

Model (verified against SITL braking runs, 0.1-0.4 m error):
  budget  = R_eff - CP_DIST - k*sigma
  need(v) = v * t_delay + d_brake(v, a, jerk)        (jerk-limited S-curve)
  v_max   = largest v with need(v) <= budget; v_scope = v_max * safety
"""

from __future__ import annotations

import argparse
import math

G = 9.81

# Add new sensor / airframe combinations here (and a row in docs/cp_scope_profiles.md).
PROFILES = {
    "x500_sim_lidar2d360": {
        "range": 30.0,        # [m] datasheet / model max range
        "derate": 1.0,        # simulated returns are ideal; use 0.7-0.8 for a real sensor
        "cp_range": 10.0,     # [m] CP_RANGE
        "cp_dist": 2.0,       # [m] CP_DIST
        "sigma": 0.001,       # [m] range noise (1 sigma)
        "k_sigma": 3.0,
        "scan_hz": 30.0,      # full-scan rate
        "proc_delay": 0.0,    # [s] sensor -> obstacle_distance latency
        "vehicle_delay": 0.35,  # [s] measured: command -> braking (x500 SITL, worst run)
        "jerk": 4.0,          # MPC_JERK_AUTO
        "tilt": 15.0,         # [deg] max tilt the sensor tolerates (2D lidar: ground hits / beam rise)
        "vehicle_accel": 5.1,  # [m/s^2] highest braking accel the airframe really reached
        "angular_step": 0.25,  # [deg] between rays
        "min_obstacle_width": 0.1,  # [m] smallest obstacle that must be detected
        "alt": 5.0,           # [m] lowest flight altitude for the scope
        "safety": 0.8,
    },
}


def brake_distance(v: float, a: float, jerk: float) -> float:
    """Jerk-limited stop from v with peak decel a (S-curve)."""
    if v <= a * a / jerk:
        return v * math.sqrt(v / jerk)
    return v * v / (2 * a) + v * a / (2 * jerk)


def solve_vmax(budget: float, a: float, jerk: float, t_delay: float) -> float:
    lo, hi = 0.0, 50.0
    for _ in range(80):
        v = 0.5 * (lo + hi)
        if v * t_delay + brake_distance(v, a, jerk) <= budget:
            lo = v
        else:
            hi = v
    return lo


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", default="x500_sim_lidar2d360", choices=sorted(PROFILES))
    for key in PROFILES["x500_sim_lidar2d360"]:
        ap.add_argument("--" + key.replace("_", "-"), type=float, default=None)
    args = ap.parse_args()

    p = dict(PROFILES[args.profile])
    for key in p:
        val = getattr(args, key)
        if val is not None:
            p[key] = val

    r_sensor = p["range"] * p["derate"]
    step = math.radians(p["angular_step"])
    r_resolution = p["min_obstacle_width"] / (2 * step) if step > 0 else float("inf")
    r_eff = min(r_sensor, p["cp_range"], r_resolution)
    budget = r_eff - p["cp_dist"] - p["k_sigma"] * p["sigma"]
    t_delay = 1.0 / p["scan_hz"] + p["proc_delay"] + p["vehicle_delay"]
    a = min(G * math.tan(math.radians(p["tilt"])), p["vehicle_accel"])

    print(f"profile           {args.profile}")
    print(f"effective range   {r_eff:.2f} m  (sensor {r_sensor:.1f}, CP_RANGE {p['cp_range']:.1f}, resolution {r_resolution:.1f})")
    print(f"stopping budget   {budget:.2f} m  (CP_DIST {p['cp_dist']}, noise margin {p['k_sigma'] * p['sigma']:.3f})")
    print(f"total delay       {t_delay:.3f} s")
    print(f"braking accel     {a:.2f} m/s^2  (tilt {p['tilt']} deg, airframe {p['vehicle_accel']})")

    if budget <= 0:
        print("NO SCOPE: effective range does not exceed CP_DIST")
        return

    v_max = solve_vmax(budget, a, p["jerk"], t_delay)
    print(f"v_max (theory)    {v_max:.2f} m/s")
    print(f"v_scope (x{p['safety']})    {v_max * p['safety']:.2f} m/s   <- MPC_XY_CRUISE / MPC_XY_VEL_MAX limit")

    # 2D-lidar tilt geometry checks
    tilt = math.radians(p["tilt"])
    if tilt > 0:
        ground_hit = p["alt"] / math.tan(tilt)
        rise = r_eff * math.tan(tilt)
        flag = "OK (beyond range)" if ground_hit > r_eff else "FALSE OBSTACLES inside range"
        print(f"2D check: nose-down beam hits ground at {ground_hit:.1f} m -> {flag}")
        print(f"2D check: nose-up beam rises {rise:.1f} m at {r_eff:.1f} m -> obstacles must be taller than alt + this")


if __name__ == "__main__":
    main()
