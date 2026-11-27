#!/usr/bin/env python3
"""Compare the SUMMARY lines of two run_scenarios.sh outputs (baseline vs new), one row per scenario.

  compare_runs.py auto_v4.out refactor_v4.out
"""
from __future__ import annotations

import json
import sys


def load(path):
    runs = {}
    for line in open(path):
        if line.startswith("SUMMARY "):
            _, name, payload = line.rstrip("\n").split(" ", 2)
            try:
                runs[name] = json.loads(payload)
            except json.JSONDecodeError:
                pass
    return runs


def cell(r):
    if r is None:
        return "—"
    hold = r.get("hold") or {}
    stop = r.get("stop") or {}
    states = r.get("cp_states", {})
    crit = states.get("CRITICAL", 0)
    if stop.get("clearance") is not None:
        stop_txt = f"stop@{stop['clearance']:.2f} x{r.get('stops', 0)} drift{stop.get('drift_m', 0)}"
    elif hold.get("clearance") is not None:
        stop_txt = f"Hold@{hold['clearance']:.2f} req{r.get('hold_requests', 0)}"
    else:
        stop_txt = "no stop"
    return (f"v{r['max_speed']:.2f} clr{r['min_clearance']:.2f}({r['min_clearance_obstacle']}) {stop_txt} "
            f"tilt{r['max_tilt_deg']} crit{crit}")


def main():
    base, new = load(sys.argv[1]), load(sys.argv[2])
    names = list(dict.fromkeys(list(new) + list(base)))
    for name in names:
        print(f"{name:14s} | base: {cell(base.get(name))}")
        print(f"{'':14s} | new : {cell(new.get(name))}")


if __name__ == "__main__":
    main()
