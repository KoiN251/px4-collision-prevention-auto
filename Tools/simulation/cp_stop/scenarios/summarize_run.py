#!/usr/bin/env python3
"""One-line JSON summary of a collision-stop SITL run (Auto or Manual) from its ULog.

Clearance = horizontal distance from the vehicle centre to the nearest obstacle surface of
cp_obstacle_course.sdf (spawn at the world origin). Only obstacles taller than the vehicle
altitude count (low_block is ignored when flying above it).

  summarize_run.py LOG.ulg [--spawn E,N]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re

import numpy as np
from pyulog import ULog

WORLD = os.path.join(os.path.dirname(__file__), "..", "worlds", "cp_obstacle_course.sdf")


def load_obstacles():
    sdf = open(WORLD).read()
    obstacles = []
    for name, body in re.findall(r"<model name=['\"]([^'\"]+)['\"]>(.*?)</model>", sdf, re.S):
        pose = re.search(r"<pose>([^<]+)</pose>", body)
        if name == "ground_plane" or not pose:
            continue
        x, y, z = [float(v) for v in pose.group(1).split()[:3]]
        box = re.search(r"<box><size>([^<]+)</size>", body)
        cyl = re.search(r"<radius>([^<]+)</radius>\s*<length>([^<]+)</length>", body)
        if box:
            sx, sy, sz = [float(v) for v in box.group(1).split()]
            obstacles.append((name, "box", x, y, sx / 2, sy / 2, z + sz / 2))
        elif cyl:
            r, length = float(cyl.group(1)), float(cyl.group(2))
            obstacles.append((name, "cyl", x, y, r, r, z + length / 2))
    return obstacles


def clearance(obstacles, e, n, up):
    best, best_name = math.inf, ""
    for name, kind, x, y, hx, hy, top in obstacles:
        if top < up:  # flying above it
            continue
        if kind == "box":
            dx, dy = max(abs(e - x) - hx, 0.0), max(abs(n - y) - hy, 0.0)
            d = math.hypot(dx, dy)
        else:
            d = max(math.hypot(e - x, n - y) - hx, 0.0)
        if d < best:
            best, best_name = d, name
    return best, best_name


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--spawn", default="0,0")
    args = ap.parse_args()
    se, sn = [float(v) for v in args.spawn.split(",")]

    ulog = ULog(args.log)

    def topic(name):
        return next((d.data for d in ulog.data_list if d.name == name), None)

    lp, st, att, cs = topic("vehicle_local_position"), topic("vehicle_status"), topic("vehicle_attitude"), topic("collision_stop_status")
    land = topic("vehicle_land_detected")
    t = lp["timestamp"] * 1e-6
    e, n, up = lp["y"] + se, lp["x"] + sn, -lp["z"]
    spd = np.hypot(lp["vx"], lp["vy"])
    landed = np.interp(lp["timestamp"], land["timestamp"], land["landed"].astype(float)) > 0.5
    air = (~landed) & (up > 0.5)

    obstacles = load_obstacles()
    clear = np.array([clearance(obstacles, e[i], n[i], up[i])[0] if air[i] else np.inf for i in range(len(t))])
    i_min = int(np.argmin(clear))

    # first Hold (AUTO_LOITER = 4) after a Mission (3) or POSCTL (2) segment
    ns, ts = st["nav_state"], st["timestamp"] * 1e-6
    hold_t = next((ts[i] for i in range(1, len(ns)) if ns[i] == 4 and ns[i - 1] in (2, 3)), None)
    at_hold = None
    if hold_t is not None:
        i = int(np.searchsorted(t, hold_t))
        d, name = clearance(obstacles, e[i], n[i], up[i])
        at_hold = {"t": round(float(t[i] - t[0]), 1), "E": round(float(e[i]), 2), "N": round(float(n[i]), 2),
                   "clearance": round(d, 2), "obstacle": name}

    q = np.stack([att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"]], 1)
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2), -1, 1)))
    air_att = np.interp(att["timestamp"], lp["timestamp"], air.astype(float)) > 0.5

    out = {
        "log": os.path.basename(args.log),
        "max_speed": round(float(np.max(spd[air])), 2) if air.any() else None,
        "min_clearance": round(float(clear[i_min]), 2),
        "min_clearance_obstacle": clearance(obstacles, e[i_min], n[i_min], up[i_min])[1],
        "min_clearance_at": [round(float(e[i_min]), 1), round(float(n[i_min]), 1)],
        "hold": at_hold,
        "max_tilt_deg": round(float(np.max(tilt[air_att])), 1) if air_att.any() else None,
        "final": [round(float(e[-1]), 2), round(float(n[-1]), 2)],
    }
    if cs is not None:
        states = cs["state"]
        if "stop_count" in cs:
            names = ["INACTIVE", "NO_DATA", "NO_DIRECTION", "CLEAR", "STOPPED", "LIMITING", "BRAKING", "BLOCKED",
                     "UNKNOWN_AHEAD"]
        else:  # logs before 26/11/2026 (Hold based)
            names = ["INACTIVE", "NO_DATA", "NO_DIRECTION", "CLEAR", "CLEAR_LATCHED", "LIMITING", "BRAKING", "CRITICAL"]
        out["cp_states"] = {names[s]: int(np.sum(states == s)) for s in np.unique(states) if s < len(names)}
        if "hold_request_count" in cs:
            out["hold_requests"] = int(np.max(cs["hold_request_count"])) if len(states) else 0
        if "stop_count" in cs:
            out["stops"] = int(np.max(cs["stop_count"])) if len(states) else 0
            # first forced stop: where the vehicle came to rest and how far from the obstacle
            stopped = cs["stopped"].astype(bool)
            if stopped.any():
                i0 = int(np.argmax(stopped))
                t0 = cs["timestamp"][i0]
                i_rest = int(np.searchsorted(lp["timestamp"], t0))
                while i_rest < len(t) - 1 and spd[i_rest] > 0.1:
                    i_rest += 1
                d, name = clearance(obstacles, e[i_rest], n[i_rest], up[i_rest])
                out["stop"] = {"t": round(float(t[i_rest] - t[0]), 1), "E": round(float(e[i_rest]), 2),
                               "N": round(float(n[i_rest]), 2), "clearance": round(d, 2), "obstacle": name,
                               "reason": int(cs["stop_reason"][i0])}
                # drift while stopped (position hold in Mission)
                in_stop = np.interp(lp["timestamp"], cs["timestamp"], stopped.astype(float)) > 0.5
                i_end = i_rest
                while i_end < len(t) - 1 and in_stop[i_end + 1]:
                    i_end += 1  # first stop only
                seg = np.zeros(len(t), dtype=bool)
                seg[i_rest:i_end + 1] = True
                if seg.any():
                    out["stop"]["drift_m"] = round(float(np.max(np.hypot(e[seg] - e[i_rest], n[seg] - n[i_rest]))), 2)
            out["nav_states"] = sorted(int(x) for x in np.unique(ns))
    print(json.dumps(out))


if __name__ == "__main__":
    main()
