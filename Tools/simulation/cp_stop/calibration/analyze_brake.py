#!/usr/bin/env python3
"""Measure speed-up and braking from a calibration ULog (see fly_brake_test.py)."""
import sys, math, json
import numpy as np
from pyulog import ULog

log = ULog(sys.argv[1])
def ds(n): return next(d for d in log.data_list if d.name == n).data
lp = ds("vehicle_local_position"); st = ds("vehicle_status"); att = ds("vehicle_attitude")
t = lp["timestamp"] * 1e-6; vx, vy = lp["vx"], lp["vy"]; x, y = lp["x"], lp["y"]
spd = np.hypot(vx, vy)
# nav_state 4 = AUTO_LOITER; first loiter after the mission started at height
ts = st["timestamp"] * 1e-6; ns = st["nav_state"]
idx = [i for i in range(1, len(ns)) if ns[i] == 4 and ns[i-1] != 4]
th = ts[idx[0]] if idx else None
if th is None: print(json.dumps({"error": "no hold"})); sys.exit(1)
dt = np.median(np.diff(t)); w = max(1, int(round(0.3 / dt)))
def smooth(a): return np.convolve(a, np.ones(w) / w, mode="same")
acc = smooth(np.gradient(spd, t))
i_h = np.searchsorted(t, th)
# braking: after hold command
after = slice(i_h, len(t))
stopped = np.where(spd[after] < 0.15)[0]
i_s = i_h + (stopped[0] if len(stopped) else len(t) - i_h - 1)
v_at_hold = float(np.mean(spd[max(0, i_h - int(0.5 / dt)):i_h + 1]))
dist = float(math.hypot(x[i_s] - x[i_h], y[i_s] - y[i_h]))
brake_peak = float(-np.min(acc[i_h:i_s + 1]))
# delay: from hold command to decel reaching 20% of its peak
j = i_h + np.where(-acc[i_h:i_s + 1] > 0.2 * brake_peak)[0][0]
delay = float(t[j] - th)
# speed-up phase: before hold, while speed rising
rise = np.where((spd[:i_h] > 0.3) & (t[:i_h] > t[0]))[0]
i0 = rise[0] if len(rise) else 0
acc_peak = float(np.max(acc[i0:i_h]))
# tilt during braking
q = np.stack([att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"]], 1); ta = att["timestamp"] * 1e-6
sin_p = 2 * (q[:, 0] * q[:, 2] - q[:, 3] * q[:, 1]); pitch = np.degrees(np.arcsin(np.clip(sin_p, -1, 1)))
sel = (ta >= th) & (ta <= t[i_s]); tilt_brake = float(np.max(np.abs(pitch[sel]))) if sel.any() else float("nan")
hov = None
try:
    h = ds("hover_thrust_estimate"); ok = (h["valid"] == 1) & np.isfinite(h["hover_thrust"]); hov = float(np.median(h["hover_thrust"][ok])) if ok.any() else None
except StopIteration:
    pass
print(json.dumps({"v_at_hold": round(v_at_hold, 2), "stop_dist": round(dist, 2), "stop_time": round(float(t[i_s] - th), 2),
                  "brake_peak": round(brake_peak, 2), "brake_delay_s": round(delay, 2), "accel_peak": round(acc_peak, 2),
                  "tilt_brake_deg": round(tilt_brake, 1), "hover_thrust": hov}))
