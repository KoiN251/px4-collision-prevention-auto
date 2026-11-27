#!/usr/bin/env python3
"""Self-contained HTML debug report for one PX4 collision-stop flight (ULog).

Phases (same order as the data flow inside CP):
  P1 sensor raw   obstacle_distance                      (GZBridge / LiDAR driver)
  P2 fusion       obstacle_distance_fused, attitude       (CollisionPrevention map)
  P3 decision     collision_stop_status                   (FlightTaskAuto, Auto only)
  P3' manual      collision_constraints, manual sticks    (StickAccelerationXY)
  P4 control      setpoints vs. actual velocity / accel
  P5 modes        vehicle_status, vehicle_command(_ack)

The HTML embeds all data and draws with <canvas>; it needs no network.
Based on Tools/vfh_avoidance/report_cp_flight.py (branch cp-lidar-optimization),
with the VFH parts removed.

Usage:
  cp_flight_report.py LOG.ulg [--world WORLD.sdf] [--spawn X,Y] [-o OUT.html]
  cp_flight_report.py --latest 1            # newest log of build/px4_sitl_default
"""

from __future__ import annotations

import argparse
import html
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import numpy as np
from pyulog import ULog

REPO_ROOT = Path(__file__).resolve().parents[4]
DEFAULT_WORLD = REPO_ROOT / "Tools/simulation/cp_stop/worlds/cp_obstacle_course.sdf"
DEFAULT_LOG_DIR = REPO_ROOT / "build/px4_sitl_default/rootfs/log"

MAX_POINTS = 7000
MAX_HEATMAP_ROWS = 1000
MAX_CLOUD_SCANS = 500
GAP_TIMEOUT_S = 0.5  # RANGE_STREAM_TIMEOUT_US in CollisionPrevention
AIRBORNE_HEIGHT_M = 0.5  # report-only threshold: below this, LiDAR returns may be ground hits
PHASES = ["GROUND", "LOW", "AIR"]  # landed | not landed but < 0.5 m (takeoff / landing) | >= 0.5 m

PARAMETER_NAMES = (
    "CP_DIST", "CP_DELAY", "CP_GUIDE_ANG", "CP_GO_NO_DATA",
    "CP_AUTO_EN", "CP_PATH_W", "CP_MAX_ANGLE", "CP_BRAKE_ANGLE", "CP_STOP_VEL",
    "SIM_GZ_LIDAR_F",
    "MPC_XY_CRUISE", "MPC_XY_VEL_MAX", "MPC_ACC_HOR", "MPC_JERK_AUTO", "MPC_TILTMAX_AIR", "MPC_POS_MODE",
)

NAV_STATE_LABELS = {
    0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "AUTO_MISSION", 4: "AUTO_LOITER", 5: "AUTO_RTL",
    10: "ACRO", 14: "OFFBOARD", 15: "STAB", 17: "AUTO_TAKEOFF", 18: "AUTO_LAND",
}

# collision_stop_status.state (msg/CollisionStopStatus.msg)
# collision_stop_status STATE_*: logs from 26/11/2026 (stop in Mission, no Hold) carry stop_count
CP_STATES_STOP = ["INACTIVE", "NO_DATA", "NO_DIRECTION", "CLEAR", "STOPPED", "LIMITING", "BRAKING", "BLOCKED",
                  "UNKNOWN_AHEAD"]
CP_STATES_HOLD = ["INACTIVE", "NO_DATA", "NO_DIRECTION", "CLEAR", "CLEAR_LATCHED", "LIMITING", "BRAKING", "CRITICAL"]
CP_STATES = list(CP_STATES_STOP)
STOP_REASONS = ["NONE", "OBSTACLE", "NO_DATA", "UNKNOWN_AHEAD"]
CP_INACTIVE_REASONS = ["NONE", "PARAM", "WAYPOINT_TYPE", "NAV_STATE"]
HOLD_STATES = ["NONE", "PENDING", "ACCEPTED", "FAILED"]
ST_NO_DATA, ST_NO_DIRECTION, ST_CLEAR, ST_CLEAR_LATCHED, ST_LIMITING, ST_BRAKING, ST_CRITICAL = 1, 2, 3, 4, 5, 6, 7

VEHICLE_CMD_DO_SET_MODE = 176
ACK_RESULTS = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED", 3: "UNSUPPORTED", 4: "FAILED", 5: "IN_PROGRESS", 6: "CANCELLED"}


# ----------------------------------------------------------------------------- helpers

def dataset_for(ulog: ULog, topic: str, multi_id: int = 0) -> Any | None:
    for dataset in ulog.data_list:
        if dataset.name == topic and dataset.multi_id == multi_id:
            return dataset
    return None


def field_for(dataset: Any | None, field: str) -> np.ndarray | None:
    if dataset is None or field not in dataset.data:
        return None
    return np.asarray(dataset.data[field])


def timestamp_for(dataset: Any | None) -> np.ndarray | None:
    timestamp = field_for(dataset, "timestamp")
    # uint64 -> float before any subtraction (unsigned wraparound otherwise)
    return None if timestamp is None else timestamp.astype(np.float64)


def fin(value: Any, digits: int = 4) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return round(number, digits) if math.isfinite(number) else None


def sample_indices(length: int, limit: int) -> np.ndarray:
    if length <= 0:
        return np.asarray([], dtype=np.int64)
    return np.unique(np.linspace(0, length - 1, min(length, limit), dtype=np.int64))


def change_preserving_indices(values: np.ndarray, limit: int) -> np.ndarray:
    """Down-sample but keep every sample where the value changes (for step plots)."""
    base = sample_indices(len(values), limit)
    if len(values) < 2:
        return base
    changes = np.where(values[1:] != values[:-1])[0]
    keep = np.unique(np.concatenate([base, changes, changes + 1]))
    return keep[keep < len(values)]


def series(timestamp: np.ndarray, values: np.ndarray, start_us: float, indices: np.ndarray | None = None,
           scale: float = 1.0) -> dict[str, Any]:
    length = min(len(timestamp), len(values))
    if indices is None:
        indices = sample_indices(length, MAX_POINTS)
    time_s = (timestamp[:length] - start_us) * 1e-6
    values = values[:length].astype(np.float64) * scale
    return {"t": [fin(time_s[i], 3) for i in indices], "v": [fin(values[i]) for i in indices]}


def field_series(dataset: Any | None, field: str, start_us: float, scale: float = 1.0) -> dict[str, Any] | None:
    timestamp, values = timestamp_for(dataset), field_for(dataset, field)
    if timestamp is None or values is None:
        return None
    return series(timestamp, values, start_us, scale=scale)


def vector_series(dataset: Any | None, fields: tuple[str, ...], start_us: float) -> dict[str, Any] | None:
    timestamp = timestamp_for(dataset)
    values = tuple(field_for(dataset, field) for field in fields)
    if timestamp is None or any(value is None for value in values):
        return None
    length = min(len(timestamp), *(len(value) for value in values))
    indices = sample_indices(length, MAX_POINTS)
    time_s = (timestamp[:length] - start_us) * 1e-6
    arrays = tuple(value[:length].astype(np.float64) for value in values)
    return {"t": [fin(time_s[i], 3) for i in indices], "v": [[fin(a[i]) for a in arrays] for i in indices]}


def value_at(timestamp: np.ndarray, values: np.ndarray, t_us: float) -> float:
    index = int(np.clip(np.searchsorted(timestamp, t_us), 0, len(timestamp) - 1))
    return float(values[index])


# ----------------------------------------------------------------------------- parameters

def parameters_from_ulog(ulog: ULog, start_us: float) -> tuple[dict[str, Any], dict[str, list[dict[str, Any]]]]:
    initial = dict(getattr(ulog, "initial_parameters", {}) or {})
    changes: dict[str, list[dict[str, Any]]] = {}
    for record in getattr(ulog, "changed_parameters", []) or []:
        if isinstance(record, (list, tuple)) and len(record) >= 3 and record[1] in PARAMETER_NAMES:
            changes.setdefault(record[1], []).append({"time": fin((float(record[0]) - start_us) * 1e-6, 2),
                                                      "value": fin(record[2])})
    final = {name: fin(initial[name]) for name in PARAMETER_NAMES if name in initial}
    for name, records in changes.items():
        final[name] = records[-1]["value"]
    return final, changes


def parameter_at(ulog: ULog, name: str, timestamp_us: float) -> float | None:
    value = (getattr(ulog, "initial_parameters", {}) or {}).get(name)
    for record in getattr(ulog, "changed_parameters", []) or []:
        if isinstance(record, (list, tuple)) and len(record) >= 3 and record[1] == name and float(record[0]) <= timestamp_us:
            value = record[2]
    return fin(value)


# ----------------------------------------------------------------------------- world

def parse_pose(element: ET.Element | None) -> tuple[float, ...]:
    if element is None or element.text is None:
        return (0.0,) * 6
    values = [float(value) for value in element.text.split()] + [0.0] * 6
    return tuple(values[:6])


def compose_pose(parent: tuple[float, ...], child: tuple[float, ...]) -> tuple[float, ...]:
    px, py, pz, _, _, pyaw = parent
    cx, cy, cz, croll, cpitch, cyaw = child
    c, s = math.cos(pyaw), math.sin(pyaw)
    return (px + c * cx - s * cy, py + s * cx + c * cy, pz + cz, croll, cpitch, pyaw + cyaw)


def parse_world(world_path: Path | None) -> dict[str, Any]:
    """Extract static boxes and cylinders (Gazebo ENU) from an SDF world."""
    path = world_path or DEFAULT_WORLD
    result: dict[str, Any] = {"path": str(path), "obstacles": []}
    if not path.exists():
        result["error"] = "world file not found"
        return result
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError) as error:
        result["error"] = f"cannot parse SDF: {error}"
        return result

    for model in root.iter("model"):
        name = model.attrib.get("name", "model")
        if name == "ground_plane":
            continue
        model_pose = parse_pose(model.find("pose"))
        for link in model.findall("link"):
            link_pose = compose_pose(model_pose, parse_pose(link.find("pose")))
            for collision in link.findall("collision") or link.findall("visual"):
                geometry = collision.find("geometry")
                if geometry is None:
                    continue
                pose = compose_pose(link_pose, parse_pose(collision.find("pose")))
                box, cylinder = geometry.find("box"), geometry.find("cylinder")
                if box is not None and box.find("size") is not None:
                    size = [float(v) for v in box.find("size").text.split()]
                    result["obstacles"].append({"name": name, "type": "box", "center": list(pose[:3]),
                                                "size": size[:3], "yaw_rad": pose[5]})
                elif cylinder is not None and cylinder.find("radius") is not None:
                    result["obstacles"].append({"name": name, "type": "cylinder", "center": list(pose[:3]),
                                                "radius": float(cylinder.find("radius").text),
                                                "height": float(cylinder.find("length").text), "yaw_rad": pose[5]})
    result["obstacle_count"] = len(result["obstacles"])
    return result


# ----------------------------------------------------------------------------- vehicle state

def trajectory_data(position: Any | None, start_us: float) -> dict[str, Any] | None:
    fields = ("x", "y", "z", "vx", "vy", "vz", "ax", "ay")
    timestamp = timestamp_for(position)
    values = tuple(field_for(position, field) for field in fields)
    if timestamp is None or any(value is None for value in values):
        return None
    length = min(len(timestamp), *(len(v) for v in values))
    indices = sample_indices(length, MAX_POINTS)
    a = {f: v[:length].astype(np.float64) for f, v in zip(fields, values)}
    speed = np.hypot(a["vx"], a["vy"])
    accel = np.hypot(a["ax"], a["ay"])
    time_s = (timestamp[:length] - start_us) * 1e-6
    out = {"t": [fin(time_s[i], 3) for i in indices]}
    for f in fields:
        out[f] = [fin(a[f][i]) for i in indices]
    out["speed"] = [fin(speed[i]) for i in indices]
    out["accel_xy"] = [fin(accel[i]) for i in indices]
    return out


def yaw_from_quaternion(q: tuple[np.ndarray, ...]) -> np.ndarray:
    return np.arctan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] ** 2 + q[3] ** 2))


def attitude_data(attitude: Any | None, start_us: float) -> dict[str, Any] | None:
    timestamp = timestamp_for(attitude)
    q = tuple(field_for(attitude, f"q[{i}]") for i in range(4))
    if timestamp is None or any(v is None for v in q):
        return None
    length = min(len(timestamp), *(len(v) for v in q))
    q = tuple(v[:length].astype(np.float64) for v in q)
    roll = np.arctan2(2.0 * (q[0] * q[1] + q[2] * q[3]), 1.0 - 2.0 * (q[1] ** 2 + q[2] ** 2))
    pitch = np.arcsin(np.clip(2.0 * (q[0] * q[2] - q[3] * q[1]), -1.0, 1.0))
    yaw = yaw_from_quaternion(q)
    tilt = np.degrees(np.arccos(np.clip(np.cos(roll) * np.cos(pitch), -1.0, 1.0)))
    indices = sample_indices(length, MAX_POINTS)
    time_s = (timestamp[:length] - start_us) * 1e-6
    return {"t": [fin(time_s[i], 3) for i in indices],
            "roll_deg": [fin(math.degrees(roll[i])) for i in indices],
            "pitch_deg": [fin(math.degrees(pitch[i])) for i in indices],
            "yaw_deg": [fin(math.degrees(yaw[i])) for i in indices],
            "tilt_deg": [fin(tilt[i]) for i in indices]}


# ----------------------------------------------------------------------------- flight phase (report only)

def height_series(position: Any | None) -> tuple[np.ndarray, np.ndarray] | None:
    """Height above the take-off point: -(z - z at the first sample)."""
    timestamp, z = timestamp_for(position), field_for(position, "z")
    if timestamp is None or z is None or not len(z):
        return None
    z = z.astype(np.float64)
    first = z[np.isfinite(z)][0] if np.isfinite(z).any() else 0.0
    return timestamp, -(z - first)


def flight_phase(position: Any | None, land: Any | None, start_us: float) -> dict[str, Any] | None:
    hs = height_series(position)
    if hs is None:
        return None
    timestamp, height = hs
    landed = np.zeros(len(timestamp), dtype=bool)
    lt, lv = timestamp_for(land), field_for(land, "landed")
    if lt is not None and lv is not None and len(lt):
        landed = lv[np.clip(np.searchsorted(lt, timestamp, side="right") - 1, 0, len(lv) - 1)].astype(bool)
    phase = np.where(landed, 0, np.where(height < AIRBORNE_HEIGHT_M, 1, 2))
    intervals_out, events = [], []
    begin = 0
    for i in range(1, len(phase) + 1):
        if i == len(phase) or phase[i] != phase[begin]:
            intervals_out.append([fin((timestamp[begin] - start_us) * 1e-6, 3),
                                  fin((timestamp[i - 1] - start_us) * 1e-6, 3), int(phase[begin])])
            if i < len(phase):
                label = {0: "landed (land detector)", 1: f"low: not landed, height < {AIRBORNE_HEIGHT_M} m",
                         2: f"airborne: height >= {AIRBORNE_HEIGHT_M} m"}[int(phase[i])]
                events.append(event((timestamp[i] - start_us) * 1e-6, "info", "phase", "flight_phase",
                                    f"{PHASES[phase[i - 1]]} -> {PHASES[phase[i]]} ({label}, h={height[i]:.2f} m)"))
            begin = i
    air = np.where(phase == 2)[0]
    return {"intervals": intervals_out, "events": events, "threshold_m": AIRBORNE_HEIGHT_M,
            "first_airborne_s": fin((timestamp[air[0]] - start_us) * 1e-6, 2) if len(air) else None,
            "last_airborne_s": fin((timestamp[air[-1]] - start_us) * 1e-6, 2) if len(air) else None}


# ----------------------------------------------------------------------------- P1 / P2 obstacle data

def obstacle_arrays(dataset: Any | None) -> dict[str, np.ndarray] | None:
    timestamp = timestamp_for(dataset)
    distances = [field_for(dataset, f"distances[{i}]") for i in range(72)]
    if timestamp is None or any(d is None for d in distances):
        return None
    raw = np.column_stack(distances).astype(np.float64)
    keep = timestamp > 0  # the fused map can be published with timestamp 0 right after (re)init
    out = {"timestamp": timestamp[keep], "raw": raw[keep]}
    for name in ("max_distance", "min_distance", "increment", "angle_offset"):
        values = field_for(dataset, name)
        out[name] = values[keep].astype(np.float64) if values is not None else np.full(int(keep.sum()), np.nan)
    out["zero_timestamp_samples"] = int((~keep).sum())
    return out


def obstacle_data(dataset: Any | None, start_us: float) -> dict[str, Any] | None:
    arrays = obstacle_arrays(dataset)
    if arrays is None or not len(arrays["timestamp"]):
        return None
    timestamp, raw = arrays["timestamp"], arrays["raw"]
    max_d = arrays["max_distance"][:, None]
    known = raw < 65535.0
    obstacle = known & (raw <= max_d)          # a real return inside range (0 = too close)
    nearest = np.where(obstacle, raw, np.inf).min(axis=1) * 0.01
    nearest[~obstacle.any(axis=1)] = np.nan
    time_s = (timestamp - start_us) * 1e-6
    indices = sample_indices(len(timestamp), MAX_POINTS)
    heat = sample_indices(len(timestamp), MAX_HEATMAP_ROWS)
    gaps = np.diff(timestamp) * 1e-6 if len(timestamp) > 1 else np.zeros(0)
    return {
        "topic": dataset.name,
        "t": [fin(time_s[i], 3) for i in indices],
        "nearest": [fin(nearest[i]) for i in indices],
        "known_count": [int(known[i].sum()) for i in indices],
        "obstacle_count": [int(obstacle[i].sum()) for i in indices],
        "max_distance": [fin(arrays["max_distance"][i] * 0.01) for i in indices],
        "heatmap_t": [fin(time_s[i], 3) for i in heat],
        "heatmap": [[fin(raw[i, s] * 0.01, 2) if known[i, s] else None for s in range(72)] for i in heat],
        "angle_offset_deg": fin(arrays["angle_offset"][0]),
        "increment_deg": fin(arrays["increment"][0]),
        "rate_hz": fin(len(timestamp) / max(1e-6, (timestamp[-1] - timestamp[0]) * 1e-6), 1),
        "max_gap_s": fin(gaps.max() if len(gaps) else 0.0, 3),
        "zero_timestamp_samples": arrays["zero_timestamp_samples"],
        "min_nearest": fin(np.nanmin(nearest)) if np.isfinite(nearest).any() else None,
    }


def lidar_point_cloud(dataset: Any | None, position: Any | None, attitude: Any | None, start_us: float) -> dict[str, Any] | None:
    """Project raw scans to local NED using pose at scan time; same bin angle convention as CP
    (bin i direction = yaw + angle_offset + i * increment)."""
    arrays = obstacle_arrays(dataset)
    p_t = timestamp_for(position)
    a_t = timestamp_for(attitude)
    if arrays is None or p_t is None or a_t is None or not len(arrays["timestamp"]):
        return None
    px, py, pz = (field_for(position, f).astype(np.float64) for f in ("x", "y", "z"))
    hs = height_series(position)
    height = hs[1] if hs is not None else -pz
    q = tuple(field_for(attitude, f"q[{i}]").astype(np.float64) for i in range(4))
    yaw = yaw_from_quaternion(q)
    points = []
    for index in sample_indices(len(arrays["timestamp"]), MAX_CLOUD_SCANS):
        t = arrays["timestamp"][index]
        if t < p_t[0] or t < a_t[0]:
            continue
        ip = int(np.clip(np.searchsorted(p_t, t), 0, len(p_t) - 1))
        ia = int(np.clip(np.searchsorted(a_t, t), 0, len(a_t) - 1))
        if abs(p_t[ip] - t) > 200e3 or not np.isfinite(px[ip]):
            continue
        offset = arrays["angle_offset"][index]
        increment = arrays["increment"][index]
        max_cm = arrays["max_distance"][index]
        min_cm = arrays["min_distance"][index]
        for sector in range(72):
            d = arrays["raw"][index, sector]
            if not (min_cm <= d <= max_cm):
                continue
            heading = yaw[ia] + math.radians(offset + sector * increment)
            r = d * 0.01
            points.append([round(px[ip] + r * math.cos(heading), 2), round(py[ip] + r * math.sin(heading), 2),
                           round(pz[ip], 2), round(r, 2), round((t - start_us) * 1e-6, 2),
                           round(float(height[ip]), 2)])
    return {"points": points, "scans": int(min(len(arrays["timestamp"]), MAX_CLOUD_SCANS))}


# ----------------------------------------------------------------------------- P3 collision_stop_status

CP_FLOAT_FIELDS = ("safe_velocity", "obstacle_distance", "stopping_distance", "measured_velocity_parallel",
                   "closest_distance", "velocity_xy", "cruise_speed_limit", "max_velocity_limit",
                   "max_accel_xy", "normal_accel_xy", "brake_accel_xy", "no_data_duration", "clear_duration")
CP_FLAG_FIELDS = ("obstacle_data_present", "safe_velocity_valid", "braking_required", "critical",
                  "force_zero_velocity", "stop_confirmed", "braking_latched", "hold_requested",
                  "stopped", "unknown_ahead")


def cp_status_arrays(dataset: Any | None) -> dict[str, np.ndarray] | None:
    timestamp = timestamp_for(dataset)
    if timestamp is None:
        return None
    out = {"timestamp": timestamp}
    CP_STATES[:] = CP_STATES_STOP if field_for(dataset, "stop_count") is not None else CP_STATES_HOLD
    for name in ("stop_count", "stop_reason", "state", "inactive_reason", "nav_state", "posctl_request_count", "hold_request_count",
                 "hold_request_state", "hold_request_attempts", "hold_ack_result") + CP_FLAG_FIELDS:
        values = field_for(dataset, name)
        out[name] = values.astype(np.int64) if values is not None else np.zeros(len(timestamp), dtype=np.int64)
    for name in CP_FLOAT_FIELDS:
        values = field_for(dataset, name)
        out[name] = values.astype(np.float64) if values is not None else np.full(len(timestamp), np.nan)
    for name in ("obstacle_direction", "travel_direction"):
        out[name] = np.column_stack([field_for(dataset, f"{name}[{i}]").astype(np.float64) for i in range(2)])
    # closest_distance is 655.35 m when the map is empty (UINT16_MAX cm) -> NaN for plotting
    out["closest_distance"][out["closest_distance"] > 600] = np.nan
    return out


def cp_status_data(arrays: dict[str, np.ndarray] | None, start_us: float) -> dict[str, Any] | None:
    if arrays is None or not len(arrays["timestamp"]):
        return None
    timestamp = arrays["timestamp"]
    signature = arrays["state"] * 1000 + sum(arrays[f] << k for k, f in enumerate(CP_FLAG_FIELDS))
    indices = change_preserving_indices(signature, MAX_POINTS)
    time_s = (timestamp - start_us) * 1e-6
    out: dict[str, Any] = {"t": [fin(time_s[i], 3) for i in indices]}
    for name in ("state", "inactive_reason", "hold_request_state") + CP_FLAG_FIELDS:
        out[name] = [int(arrays[name][i]) for i in indices]
    for name in CP_FLOAT_FIELDS:
        out[name] = [fin(arrays[name][i]) for i in indices]
    out["state_time_s"] = {CP_STATES[s]: fin(np.sum(np.diff(timestamp)[arrays["state"][:-1] == s]) * 1e-6, 2)
                           for s in range(len(CP_STATES)) if np.any(arrays["state"] == s)}
    return out


def intervals(mask: np.ndarray) -> list[tuple[int, int]]:
    out, begin = [], None
    for index, value in enumerate(np.r_[mask.astype(bool), False]):
        if value and begin is None:
            begin = index
        elif not value and begin is not None:
            out.append((begin, index - 1))
            begin = None
    return out


def event(time_s: float, severity: str, phase: str, kind: str, message: str, duration_s: float = 0.0) -> dict[str, Any]:
    return {"time": fin(time_s, 3), "severity": severity, "phase": phase, "kind": kind,
            "message": message, "duration_s": fin(duration_s, 3)}


def cp_status_events(cp: dict[str, np.ndarray] | None, raw_gaps: list[tuple[float, float]], ulog: ULog,
                     start_us: float) -> list[dict[str, Any]]:
    if cp is None or not len(cp["timestamp"]):
        return []
    ts, state = cp["timestamp"], cp["state"]
    rel = lambda i: (ts[i] - start_us) * 1e-6
    events = []

    # One stop episode = BRAKING/CRITICAL intervals, merged when separated by < 3 s
    # (hovering at CP_DIST makes the state chatter between LIMITING/BRAKING/CRITICAL).
    merged: list[list[int]] = []
    for begin, end in intervals(np.isin(state, (ST_BRAKING, ST_CRITICAL))):
        if merged and (ts[begin] - ts[merged[-1][1]]) * 1e-6 < 3.0:
            merged[-1][1] = end
        else:
            merged.append([begin, end])
    for begin, end in merged:
        # extend to the moment speed falls below CP_STOP_VEL (or episode ends)
        stop_index = next((i for i in range(begin, len(ts)) if cp["stop_confirmed"][i] and cp["velocity_xy"][i] < cp["velocity_xy"][begin]), end)
        seg = slice(begin, max(stop_index, end) + 1)
        cp_dist = parameter_at(ulog, "CP_DIST", ts[begin]) or math.nan
        finite = cp["closest_distance"][begin:stop_index + 1]
        finite = finite[np.isfinite(finite)]
        closest_end = finite[-1] if len(finite) else math.nan  # CP stops computing once Hold is entered
        crit = bool(np.any(state[seg] == ST_CRITICAL))
        message = (f"stop episode: v={cp['velocity_xy'][begin]:.2f} m/s, obstacle {cp['obstacle_distance'][begin]:.2f} m "
                   f"at brake start, closest {np.nanmin(cp['closest_distance'][seg]):.2f} m (CP_DIST {cp_dist:.2f})"
                   f"{', CRITICAL reached' if crit else ''}; stopped after {rel(stop_index) - rel(begin):.2f} s"
                   f" at {closest_end:.2f} m")
        severity = "critical" if np.nanmin(cp["closest_distance"][seg]) < cp_dist * 0.5 else "warning"
        events.append(event(rel(begin), severity, "P3", "stop_episode", message, rel(stop_index) - rel(begin)))

    for begin, end in intervals(state == ST_NO_DATA):
        t0, t1 = rel(begin), rel(end)
        raw_gap = any(g0 <= t1 and g1 >= t0 for g0, g1 in raw_gaps)
        cause = "raw LiDAR also had a gap" if raw_gap else "raw LiDAR had NO gap -> map re-init after mode switch (known bug 13)"
        events.append(event(t0, "critical" if raw_gap else "warning", "P3", "no_data",
                            f"CP Auto: no obstacle data ({cause})", t1 - t0))

    # Latch held although nothing blocks the path (known bug A1 / 1)
    suspicious = cp["braking_latched"].astype(bool) & np.isin(state, (ST_CLEAR, ST_NO_DIRECTION))
    for begin, end in intervals(suspicious):
        if rel(end) - rel(begin) >= 0.5:
            events.append(event(rel(begin), "warning", "P3", "latch_stuck",
                                f"braking latch still set while state={CP_STATES[state[begin]]} (known bug A1)",
                                rel(end) - rel(begin)))

    hold = cp["hold_request_state"]
    for i in np.where(hold[1:] != hold[:-1])[0] + 1:
        if hold[i] == 0 and hold[i - 1] == 1 and cp["nav_state"][i] == 4:
            # commander switched to Hold before this task consumed the ack -> reset on mode change
            events.append(event(rel(i), "info", "P3", "hold_request",
                                f"Hold entered after {int(cp['hold_request_attempts'][i - 1])} attempt(s) "
                                "(mode changed before the ack was processed)"))
        if hold[i] in (2, 3):
            ack = int(cp["hold_ack_result"][i])
            events.append(event(rel(i), "info" if hold[i] == 2 else "critical", "P3", "hold_request",
                                f"Hold request {HOLD_STATES[hold[i]]} after {int(cp['hold_request_attempts'][i])} attempt(s), "
                                f"last ack {ACK_RESULTS.get(ack, 'none' if ack == 255 else ack)}"))

    stopped = cp["stopped"].astype(bool)
    for begin, end in intervals(stopped):
        reason = int(cp["stop_reason"][begin])
        resumed = end < len(ts) - 1 and cp["nav_state"][end + 1] == cp["nav_state"][begin]
        events.append(event(rel(begin), "warning", "P3", "cp_stop",
                            f"CP stop in Mission ({STOP_REASONS[reason] if reason < len(STOP_REASONS) else reason}), "
                            f"closest {cp['closest_distance'][begin]:.2f} m"
                            f"{'; mission continued' if resumed else ''}", rel(end) - rel(begin)))

    for name, label in (("posctl_request_count", "POSCTL"), ("hold_request_count", "Hold")):
        counts = cp[name]
        for i in np.where(np.diff(counts) > 0)[0] + 1:
            events.append(event(rel(i), "warning", "P3", "cp_mode_request",
                                f"CP requested {label} (state={CP_STATES[state[i]]}, v={cp['velocity_xy'][i]:.2f} m/s, "
                                f"closest {cp['closest_distance'][i]:.2f} m, data_present={bool(cp['obstacle_data_present'][i])})"))
    return events


# ----------------------------------------------------------------------------- P5 modes / commands

def mode_data(status: Any | None, start_us: float) -> dict[str, Any] | None:
    timestamp, nav_state = timestamp_for(status), field_for(status, "nav_state")
    if timestamp is None or nav_state is None:
        return None
    indices = change_preserving_indices(nav_state, MAX_POINTS)
    return {"t": [fin((timestamp[i] - start_us) * 1e-6, 3) for i in indices],
            "nav_state": [int(nav_state[i]) for i in indices]}


def mode_name(param2: float, param3: float) -> str:
    if math.isclose(param2, 3.0):
        return "POSCTL"
    if math.isclose(param2, 4.0):
        return {2: "AUTO_TAKEOFF", 3: "AUTO_LOITER", 4: "AUTO_MISSION", 5: "AUTO_RTL", 6: "AUTO_LAND"}.get(int(param3), f"AUTO sub {param3:g}")
    return f"main {param2:g} sub {param3:g}"


def command_events(command: Any | None, ack: Any | None, start_us: float) -> list[dict[str, Any]]:
    ts, cmd = timestamp_for(command), field_for(command, "command")
    if ts is None or cmd is None:
        return []
    p2, p3 = field_for(command, "param2"), field_for(command, "param3")
    src_sys, src_comp = field_for(command, "source_system"), field_for(command, "source_component")
    ack_ts, ack_cmd, ack_res = timestamp_for(ack), field_for(ack, "command"), field_for(ack, "result")
    events = []
    for i in np.where(cmd == VEHICLE_CMD_DO_SET_MODE)[0]:
        name = mode_name(float(p2[i]), float(p3[i]))
        internal = int(src_sys[i]) == 1 and int(src_comp[i]) == 1
        result = "no ack logged"
        severity = "info"
        if ack_ts is not None:
            match = np.where((ack_cmd == VEHICLE_CMD_DO_SET_MODE) & (ack_ts >= ts[i]) & (ack_ts <= ts[i] + 1e6))[0]
            if len(match):
                code = int(ack_res[match[0]])
                result = ACK_RESULTS.get(code, str(code))
                severity = "info" if code == 0 else "critical"
        origin = "autopilot (CP/internal)" if internal else "external (QGC/RC/script)"
        events.append(event((ts[i] - start_us) * 1e-6, severity if not internal or severity == "critical" else "warning",
                            "P5", "mode_command", f"{origin} requested {name} -> {result}"))
    return events


def status_transition_events(status: Any | None, start_us: float) -> list[dict[str, Any]]:
    ts, nav = timestamp_for(status), field_for(status, "nav_state")
    if ts is None or nav is None or not len(nav):
        return []
    return [event((ts[i] - start_us) * 1e-6, "info", "P5", "mode",
                  f"nav_state -> {NAV_STATE_LABELS.get(int(nav[i]), int(nav[i]))}")
            for i in np.where(nav[1:] != nav[:-1])[0] + 1]


def sensor_gap_list(dataset: Any | None, start_us: float) -> list[tuple[float, float]]:
    arrays = obstacle_arrays(dataset)
    if arrays is None or len(arrays["timestamp"]) < 2:
        return []
    ts = arrays["timestamp"]
    delta = np.diff(ts) * 1e-6
    return [((ts[i] - start_us) * 1e-6, (ts[i + 1] - start_us) * 1e-6) for i in np.where(delta > GAP_TIMEOUT_S)[0]]


def logged_message_events(ulog: ULog, start_us: float) -> list[dict[str, Any]]:
    events = []
    for message in ulog.logged_messages:
        text = message.message.strip()
        if any(key in text for key in ("Collision", "obstacle", "took over", "Failsafe", "failsafe")):
            severity = "warning" if message.log_level_str() in ("WARNING", "ERROR", "CRITICAL", "ALERT", "EMERGENCY") else "info"
            events.append(event((message.timestamp - start_us) * 1e-6, severity, "log", "px4_log", html.escape(text)))
    return events


# ----------------------------------------------------------------------------- report

def build_report(path: Path, world_path: Path | None, spawn_enu: tuple[float, float]) -> dict[str, Any]:
    ulog = ULog(str(path))
    topics = ("vehicle_local_position", "vehicle_local_position_setpoint", "vehicle_attitude",
              "obstacle_distance", "obstacle_distance_fused", "collision_stop_status", "collision_constraints",
              "manual_control_setpoint", "vehicle_status", "vehicle_command", "vehicle_command_ack")
    d = {topic: dataset_for(ulog, topic) for topic in topics}
    start_us = float(ulog.start_timestamp)

    raw_gaps = sensor_gap_list(d["obstacle_distance"], start_us)
    phase = flight_phase(d["vehicle_local_position"], dataset_for(ulog, "vehicle_land_detected"), start_us)
    cp = cp_status_arrays(d["collision_stop_status"])

    events = []
    events += status_transition_events(d["vehicle_status"], start_us)
    events += command_events(d["vehicle_command"], d["vehicle_command_ack"], start_us)
    events += [event(g0, "critical", "P1", "sensor_gap", f"obstacle_distance gap {g1 - g0:.2f} s (> {GAP_TIMEOUT_S} s timeout)", g1 - g0)
               for g0, g1 in raw_gaps]
    events += cp_status_events(cp, raw_gaps, ulog, start_us)
    events += logged_message_events(ulog, start_us)
    events += phase["events"] if phase else []
    events.sort(key=lambda e: e["time"] if e["time"] is not None else 0)

    raw = obstacle_data(d["obstacle_distance"], start_us)
    fused = obstacle_data(d["obstacle_distance_fused"], start_us)
    if fused and fused["zero_timestamp_samples"]:
        events.append(event(0, "warning", "P2", "fused_ts0",
                            f"obstacle_distance_fused published {fused['zero_timestamp_samples']} samples with timestamp 0 "
                            "(map re-init, known bug 13)"))

    params, param_changes = parameters_from_ulog(ulog, start_us)
    cp_data = cp_status_data(cp, start_us)
    trajectory = trajectory_data(d["vehicle_local_position"], start_us)

    stop_episodes = [e for e in events if e["kind"] == "stop_episode"]
    summary = {
        "duration_s": fin((ulog.last_timestamp - start_us) * 1e-6, 1),
        "max_speed": fin(max((v for v in (trajectory or {}).get("speed", []) if v is not None), default=None)),
        "min_raw_clearance": raw["min_nearest"] if raw else None,
        "lidar_rate_hz": raw["rate_hz"] if raw else None,
        "lidar_bins_known": max(raw["known_count"]) if raw else None,
        "raw_sensor_gaps": len(raw_gaps),
        "stop_episodes": len(stop_episodes),
        "cp_mode_requests": sum(e["kind"] == "cp_mode_request" for e in events),
        "rejected_mode_commands": sum(e["kind"] == "mode_command" and e["severity"] == "critical" for e in events),
        "no_data_events": sum(e["kind"] == "no_data" for e in events),
        "latch_stuck_events": sum(e["kind"] == "latch_stuck" for e in events),
        "first_airborne_s": phase["first_airborne_s"] if phase else None,
        "last_airborne_s": phase["last_airborne_s"] if phase else None,
    }

    return {
        "meta": {"ulog": str(path), "duration_s": summary["duration_s"],
                 "topics": {topic: d[topic] is not None for topic in topics},
                 "sys_autostart": fin((ulog.initial_parameters or {}).get("SYS_AUTOSTART"), 0),
                 "spawn_enu": list(spawn_enu), "cp_states": CP_STATES, "cp_inactive_reasons": CP_INACTIVE_REASONS, "hold_states": HOLD_STATES,
                 "nav_labels": {str(k): v for k, v in NAV_STATE_LABELS.items()}},
        "summary": summary,
        "params": params,
        "param_changes": param_changes,
        "world": parse_world(world_path),
        "trajectory": trajectory,
        "position_setpoint": vector_series(d["vehicle_local_position_setpoint"], ("x", "y", "z"), start_us),
        "velocity_setpoint": vector_series(d["vehicle_local_position_setpoint"], ("vx", "vy"), start_us),
        "accel_setpoint": vector_series(d["vehicle_local_position_setpoint"], ("acceleration[0]", "acceleration[1]"), start_us),
        "attitude": attitude_data(d["vehicle_attitude"], start_us),
        "raw": raw,
        "fused": fused,
        "cloud": lidar_point_cloud(d["obstacle_distance"], d["vehicle_local_position"], d["vehicle_attitude"], start_us),
        "cp": cp_data,
        "constraints": {"original": vector_series(d["collision_constraints"], ("original_setpoint[0]", "original_setpoint[1]"), start_us),
                        "adapted": vector_series(d["collision_constraints"], ("adapted_setpoint[0]", "adapted_setpoint[1]"), start_us)},
        "manual": vector_series(d["manual_control_setpoint"], ("roll", "pitch", "yaw", "throttle"), start_us),
        "modes": mode_data(d["vehicle_status"], start_us),
        "phase": phase,
        "events": events,
    }


HTML_TEMPLATE = r'''<!doctype html>
<html lang="vi">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>__TITLE__</title>
<style>
:root { color-scheme: dark; font-family: system-ui, sans-serif; --bg:#101418; --card:#192027; --line:#303b45; --muted:#aeb9c3; }
body { margin:0; background:var(--bg); color:#e8edf2; }
main { max-width:1500px; margin:auto; padding:18px; }
h1 { margin:0 0 4px; font-size:1.4rem; } h2 { margin:0 0 8px; font-size:1rem; }
h3 { margin:22px 0 8px; font-size:1.05rem; color:#9cdcfe; border-bottom:1px solid var(--line); padding-bottom:4px; }
.muted { color:var(--muted); font-size:.85rem; }
.summary { display:grid; grid-template-columns:repeat(auto-fit,minmax(150px,1fr)); gap:8px; margin:12px 0; }
.grid { display:grid; grid-template-columns:repeat(auto-fit,minmax(min(100%,680px),1fr)); gap:10px; }
.card { background:var(--card); border:1px solid var(--line); border-radius:6px; padding:10px; min-width:0; }
.wide { grid-column:1/-1; }
canvas { display:block; width:100%; height:280px; background:#12181d; border-radius:4px; touch-action:none; }
canvas.tall { height:440px; } canvas.scene { height:560px; cursor:grab; }
.head { display:flex; justify-content:space-between; align-items:center; gap:8px; flex-wrap:wrap; }
button, label.tog { border:1px solid #516170; border-radius:4px; background:#202a33; color:#e8edf2; padding:3px 8px; cursor:pointer; font-size:.8rem; }
button:hover { background:#2c3a46; }
.events { max-height:360px; overflow:auto; }
table { width:100%; border-collapse:collapse; font-size:.84rem; }
th, td { text-align:left; padding:5px 6px; border-bottom:1px solid var(--line); vertical-align:top; }
tbody.ev tr { cursor:pointer; } tbody.ev tr:hover { background:#24303a; } tbody.ev tr.sel { background:#2f3f4d; }
.critical { color:#ff7b72; } .warning { color:#f2cc60; } .info { color:#9cdcfe; }
.legend { display:flex; flex-wrap:wrap; gap:6px 18px; margin:8px 2px 2px; font-size:.84rem; }
.legend span { display:inline-flex; align-items:center; gap:6px; }
.sw { display:inline-block; width:12px; height:12px; border-radius:2px; }
.sw.dot { width:8px; height:8px; border-radius:50%; } .sw.ln { width:22px; height:3px; border-radius:0; }
.sw.dash { width:22px; height:0; border-top:3px dashed #f2cc60; background:none; }
.sw.ring { width:10px; height:10px; border-radius:50%; border:2px solid #fff; background:none; }
code { color:#9cdcfe; } .filters { display:flex; gap:6px; flex-wrap:wrap; margin-bottom:6px; }
</style>
</head>
<body>
<main>
<h1>__TITLE__</h1>
<div class="muted" id="meta"></div>
<div id="summary" class="summary"></div>
<div class="legend muted">Dải màu dưới mỗi đồ thị thời gian = pha bay:
  <span><i class="sw" style="background:rgba(150,150,150,0.8)"></i>GROUND: land detector báo đã đáp</span>
  <span><i class="sw" style="background:rgba(255,159,67,0.9)"></i>LOW: chưa đáp nhưng cao &lt; 0,5 m (đang cất / hạ cánh)</span>
  <span>không có dải = AIR (≥ 0,5 m)</span></div>

<section class="card">
  <div class="head"><h2>Sự kiện (bấm một dòng để nhảy mọi đồ thị tới thời điểm đó)</h2>
  <div><button id="clear-cursor">Bỏ con trỏ thời gian</button></div></div>
  <div class="filters" id="filters"></div>
  <div class="events"><table><thead><tr><th>t [s]</th><th>Mức</th><th>Pha</th><th>Loại</th><th>Chi tiết</th><th>Kéo dài</th></tr></thead><tbody class="ev" id="events"></tbody></table></div>
</section>

<h3>Bản đồ</h3>
<div class="grid">
  <section class="card wide"><div class="head"><h2>3D: world Gazebo + quỹ đạo + điểm LiDAR (P1)</h2>
    <div><label class="tog"><input type="checkbox" id="show-cloud" checked> điểm LiDAR</label>
    <label class="tog"><input type="checkbox" id="cloud-window"> chỉ ±2 s quanh con trỏ</label>
    <label class="tog"><input type="checkbox" id="hide-low" checked> ẩn điểm khi UAV &lt; 0,5 m</label>
    <label class="tog"><input type="checkbox" id="show-events" checked> mốc sự kiện</label>
    <button id="reset-3d">Reset 3D</button></div></div>
    <canvas id="scene3d" class="scene"></canvas>
    <div class="legend">
      <span><i class="sw" style="background:#8a6d5a;border:1px solid #c99a7a"></i>Vật cản trong world (SDF)</span>
      <span><i class="sw ln" style="background:#4fc3f7"></i>Quỹ đạo UAV thực tế</span>
      <span><i class="sw dash"></i>Position setpoint</span>
      <span><i class="sw ring"></i>UAV tại con trỏ thời gian</span>
    </div>
    <div class="legend">
      <strong>Điểm LiDAR:</strong><span class="muted">mỗi điểm = 1 bin, màu = khoảng cách từ UAV lúc quét</span>
      <span><i class="sw" style="background:#ff5c5c"></i>&lt; 1,5 m</span>
      <span><i class="sw" style="background:#f2cc60"></i>1,5–3 m</span>
      <span><i class="sw" style="background:#7ee0a8"></i>≥ 3 m</span>
      <span><i class="sw" style="background:#8a8f96"></i>quét khi UAV &lt; 0,5 m (cất/hạ cánh, dễ là mặt đất)</span>
      <span class="muted">Điểm nằm trên mặt vật cản = đo đúng; điểm lơ lửng chỗ trống = nghi tia chạm đất / nhiễu.</span>
    </div>
    <div class="legend">
      <strong>Mốc sự kiện CP:</strong>
      <span><i class="sw dot" style="background:#ff7b72"></i>critical</span>
      <span><i class="sw dot" style="background:#f2cc60"></i>warning (dừng, xin Hold, mất dữ liệu, latch kẹt)</span>
      <span class="muted">Trục: đỏ = Đông (E/x Gazebo), xanh lá = Bắc (N/y), xanh dương = Lên.</span>
    </div>
    <p class="muted" id="world-info"></p></section>
</div>

<h3>P1 — Cảm biến thô (<code>obstacle_distance</code>)</h3>
<div class="grid">
  <section class="card"><h2>Khoảng cách gần nhất / tầm cảm biến</h2><canvas id="p1_nearest"></canvas></section>
  <section class="card"><h2>Số bin có dữ liệu (known) / có vật cản</h2><canvas id="p1_bins"></canvas></section>
  <section class="card wide"><h2>Heatmap 72 bin thô (hàng = bin, cột = thời gian)</h2><canvas id="p1_heat" class="tall"></canvas></section>
</div>

<h3>P2 — Bản đồ đã gộp (<code>obstacle_distance_fused</code>) + tư thế</h3>
<div class="grid">
  <section class="card"><h2>Gần nhất: thô vs đã gộp</h2><canvas id="p2_nearest"></canvas></section>
  <section class="card"><h2>Góc nghiêng (tilt) / roll / pitch</h2><canvas id="p2_tilt"></canvas></section>
  <section class="card wide"><h2>Heatmap 72 bin đã gộp</h2><canvas id="p2_heat" class="tall"></canvas></section>
</div>

<h3>P3 — Quyết định CP Auto (<code>collision_stop_status</code>)</h3>
<div class="grid">
  <section class="card wide"><h2>Trạng thái CP</h2><canvas id="p3_state"></canvas></section>
  <section class="card"><h2>Vận tốc an toàn vs thực tế vs giới hạn đưa cho smoother</h2><canvas id="p3_vel"></canvas></section>
  <section class="card"><h2>Khoảng cách: vật cản giới hạn / còn để dừng / gần nhất</h2><canvas id="p3_dist"></canvas></section>
  <section class="card"><h2>Gia tốc: giới hạn CP vs gia tốc thực tế (XY)</h2><canvas id="p3_acc"></canvas></section>
  <section class="card"><h2>Cờ và latch (mỗi cờ một mức: sát vạch = tắt, nhô lên = bật; nền xám = CP không chạy, 4 cờ trên cùng không được tính)</h2><canvas id="p3_flags" class="tall"></canvas></section>
  <section class="card"><h2>Yêu cầu Hold (NONE → PENDING → ACCEPTED / FAILED)</h2><canvas id="p3_hold"></canvas></section>
</div>

<h3>P3' — CP Manual (<code>collision_constraints</code>)</h3>
<div class="grid">
  <section class="card"><h2>Setpoint gốc vs sau CP (XY)</h2><canvas id="p3m_sp"></canvas></section>
  <section class="card"><h2>Stick</h2><canvas id="p3m_stick"></canvas></section>
</div>

<h3>P4 — Bộ điều khiển</h3>
<div class="grid">
  <section class="card"><h2>Vận tốc XY: setpoint vs thực tế</h2><canvas id="p4_vel"></canvas></section>
  <section class="card"><h2>Gia tốc XY: setpoint vs thực tế</h2><canvas id="p4_acc"></canvas></section>
  <section class="card wide"><h2>Quỹ đạo 2D (NED)</h2><canvas id="p4_traj" class="tall"></canvas></section>
</div>

<h3>P5 — Mode</h3>
<div class="grid">
  <section class="card wide"><h2>nav_state</h2><canvas id="p5_mode"></canvas></section>
</div>

<h3>Thông tin log</h3>
<div class="grid">
  <section class="card"><h2>Topic</h2><table><tbody id="topics"></tbody></table></section>
  <section class="card"><h2>Tham số</h2><table><thead><tr><th>Tham số</th><th>Giá trị cuối</th><th>Thay đổi</th></tr></thead><tbody id="params"></tbody></table></section>
</div>
<p class="muted">Đồ thị: lăn chuột = zoom trục thời gian (mọi đồ thị cùng zoom), kéo = dời, nhấp đúp = reset. 3D: kéo = xoay, Shift+kéo = dời, lăn = zoom.
Điểm LiDAR được chiếu theo đúng quy ước góc bin của CP (hướng bin i = yaw + angle_offset + i·increment) và độ cao UAV; điểm lệch khỏi mặt vật cản cho thấy lệch góc/nghiêng.</p>
</main>
<script>
const R = __REPORT__;
const C = {blue:'#4fc3f7', lblue:'#9cdcfe', yellow:'#f2cc60', red:'#ff7b72', orange:'#ff9f43', green:'#52b788', purple:'#c792ea', gray:'#aeb9c3'};
const TIME = {cursor:null, view:null};          // shared time axis for every time chart
const CHARTS = {};

function col(arr, k) { return arr ? arr.map(v => v ? v[k] : null) : null; }
function line(name, color, t, v, opts={}) { return Object.assign({name, color, t, v}, opts); }

function timeBounds() {
  let lo = Infinity, hi = -Infinity;
  for (const c of Object.values(CHARTS)) for (const l of c.lines) if (l.t && l.t.length) { lo = Math.min(lo, l.t[0]); hi = Math.max(hi, l.t[l.t.length-1]); }
  return Number.isFinite(lo) ? [lo, hi] : [0, 1];
}

function setupCanvas(canvas, minW=600, minH=220) {
  const rect = canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  const w = Math.max(minW, rect.width), h = Math.max(minH, rect.height);
  canvas.width = w * dpr; canvas.height = h * dpr;
  const ctx = canvas.getContext('2d'); ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.fillStyle = '#12181d'; ctx.fillRect(0, 0, w, h); ctx.font = '11px system-ui';
  return {ctx, w, h};
}

function drawChart(id) {
  const c = CHARTS[id], canvas = document.getElementById(id); if (!canvas || !c) return;
  const {ctx, w, h} = setupCanvas(canvas);
  const pad = {l:62, r:14, t:24, b:30};
  const [t0, t1] = TIME.view || timeBounds();
  let ymin = Infinity, ymax = -Infinity;
  for (const l of c.lines) if (l.v) for (let i = 0; i < l.v.length; i++) {
    const t = l.t[i], v = l.v[i]; if (v === null || t < t0 || t > t1) continue; ymin = Math.min(ymin, v); ymax = Math.max(ymax, v); }
  for (const hl of c.hlines || []) if (Number.isFinite(hl.value)) { ymin = Math.min(ymin, hl.value); ymax = Math.max(ymax, hl.value); }
  if (c.yrange) { ymin = c.yrange[0]; ymax = c.yrange[1]; }
  if (!Number.isFinite(ymin)) { ctx.fillStyle = C.gray; ctx.fillText(c.empty || 'Không có dữ liệu cho đồ thị này (topic/field chưa được log)', 16, 30); return; }
  if (ymax - ymin < 1e-6) { ymin -= 1; ymax += 1; } const m = (ymax - ymin) * 0.06; if (!c.yrange) { ymin -= m; ymax += m; }
  const X = t => pad.l + (t - t0) / Math.max(1e-9, t1 - t0) * (w - pad.l - pad.r);
  const Y = v => h - pad.b - (v - ymin) / (ymax - ymin) * (h - pad.t - pad.b);
  ctx.strokeStyle = '#27323b'; ctx.fillStyle = C.gray; ctx.lineWidth = 1;
  if (c.ylabels) { c.ylabels.forEach((lab, k) => { const yy = Y(k); ctx.beginPath(); ctx.moveTo(pad.l, yy); ctx.lineTo(w - pad.r, yy); ctx.stroke(); ctx.fillText(lab, 4, yy + 4); }); }
  else for (let i = 0; i <= 5; i++) { const v = ymin + (ymax - ymin) * i / 5, yy = Y(v); ctx.beginPath(); ctx.moveTo(pad.l, yy); ctx.lineTo(w - pad.r, yy); ctx.stroke(); ctx.fillText(v.toFixed(2), 4, yy + 4); }
  for (let i = 0; i <= 8; i++) { const t = t0 + (t1 - t0) * i / 8; ctx.fillText(t.toFixed(1), X(t) - 10, h - 12); }
  ctx.fillText(c.ylabel || '', pad.l, h - 1); ctx.fillText('t [s]', w - 40, h - 1);
  for (const hl of c.hlines || []) if (Number.isFinite(hl.value)) { ctx.strokeStyle = hl.color; ctx.setLineDash([5, 4]); ctx.beginPath(); ctx.moveTo(pad.l, Y(hl.value)); ctx.lineTo(w - pad.r, Y(hl.value)); ctx.stroke(); ctx.setLineDash([]); ctx.fillStyle = hl.color; ctx.fillText(hl.label, w - pad.r - ctx.measureText(hl.label).width - 4, Y(hl.value) - 3); }
  ctx.save(); ctx.beginPath(); ctx.rect(pad.l, pad.t - 4, w - pad.l - pad.r, h - pad.t - pad.b + 8); ctx.clip();
  drawPhaseStrip(ctx, X, pad, h, t0, t1);
  if (c.shade) { ctx.fillStyle = 'rgba(120,130,140,0.16)'; for (const [a, b] of c.shade) if (b >= t0 && a <= t1) ctx.fillRect(X(a), pad.t, Math.max(1, X(b) - X(a)), h - pad.t - pad.b); }
  for (const l of c.lines) {
    if (!l.v) continue; ctx.strokeStyle = l.color; ctx.lineWidth = l.width || 1.6; ctx.setLineDash(l.dash || []); ctx.beginPath();
    let pen = false, prevY = null;
    for (let i = 0; i < l.v.length; i++) {
      const v = l.v[i], t = l.t[i];
      if (v === null || t === null) { pen = false; continue; }
      const x = X(t), y = Y(v);
      if (!pen) { ctx.moveTo(x, y); pen = true; } else { if (l.step) ctx.lineTo(x, prevY); ctx.lineTo(x, y); }
      prevY = y;
    }
    ctx.stroke(); ctx.setLineDash([]);
  }
  for (const e of (c.marks || [])) { if (e.time < t0 || e.time > t1) continue; ctx.fillStyle = e.color; ctx.fillRect(X(e.time) - 1, pad.t - 4, 2, 7); }
  if (TIME.cursor !== null) { ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(X(TIME.cursor), pad.t); ctx.lineTo(X(TIME.cursor), h - pad.b); ctx.stroke(); }
  ctx.restore();
  let lx = pad.l; for (const l of c.lines) { ctx.fillStyle = l.color; ctx.fillRect(lx, 8, 12, 3); ctx.fillText(l.name, lx + 15, 12); lx += ctx.measureText(l.name).width + 30; }
  c.geom = {pad, w, h, t0, t1};
}

const PHASE_COLORS = ['rgba(150,150,150,0.55)', 'rgba(255,159,67,0.75)', null];  // GROUND, LOW (<0.5 m), AIR
function drawPhaseStrip(ctx, X, pad, h, t0, t1) {
  const ph = R.phase; if (!ph) return;
  for (const [a, b, p] of ph.intervals) { const col = PHASE_COLORS[p]; if (!col || b < t0 || a > t1) continue;
    ctx.fillStyle = col; ctx.fillRect(X(Math.max(a, t0)), h - pad.b - 5, Math.max(1, X(Math.min(b, t1)) - X(Math.max(a, t0))), 5); }
}

function redrawTime() { for (const id of Object.keys(CHARTS)) drawChart(id); drawHeat('p1_heat', R.raw); drawHeat('p2_heat', R.fused); drawMode(); }

function bindTime(canvas) {
  if (canvas.dataset.bound) return; canvas.dataset.bound = 1;
  canvas.addEventListener('wheel', ev => {
    ev.preventDefault(); const [t0, t1] = TIME.view || timeBounds(), rect = canvas.getBoundingClientRect();
    const pad = 62, frac = Math.min(1, Math.max(0, (ev.clientX - rect.left - pad) / Math.max(1, rect.width - pad - 14)));
    const tc = t0 + frac * (t1 - t0), f = ev.deltaY < 0 ? 0.8 : 1.25;
    TIME.view = [tc - (tc - t0) * f, tc + (t1 - tc) * f]; redrawTime();
  }, {passive:false});
  canvas.addEventListener('pointerdown', ev => { canvas.setPointerCapture(ev.pointerId); canvas._drag = ev.clientX; });
  canvas.addEventListener('pointermove', ev => {
    if (canvas._drag === undefined || canvas._drag === null) return; const [t0, t1] = TIME.view || timeBounds(), rect = canvas.getBoundingClientRect();
    const dt = (ev.clientX - canvas._drag) / Math.max(1, rect.width - 76) * (t1 - t0); TIME.view = [t0 - dt, t1 - dt]; canvas._drag = ev.clientX; redrawTime();
  });
  const stop = () => { canvas._drag = null; }; canvas.addEventListener('pointerup', stop); canvas.addEventListener('pointercancel', stop);
  canvas.addEventListener('dblclick', () => { TIME.view = null; redrawTime(); });
}

function chart(id, lines, opts={}) { CHARTS[id] = Object.assign({lines: lines.filter(l => l && l.t && l.v)}, opts); bindTime(document.getElementById(id)); }

function drawHeat(id, o) {
  const canvas = document.getElementById(id); if (!canvas) return; bindTime(canvas);
  const {ctx, w, h} = setupCanvas(canvas, 600, 300);
  if (!o || !o.heatmap || !o.heatmap.length) { ctx.fillStyle = C.gray; ctx.fillText('Không có dữ liệu', 16, 30); return; }
  const pad = {l:62, r:14, t:24, b:30}, [t0, t1] = TIME.view || timeBounds(), ch = (h - pad.t - pad.b) / 72;
  const X = t => pad.l + (t - t0) / Math.max(1e-9, t1 - t0) * (w - pad.l - pad.r);
  for (let r = 0; r < o.heatmap.length; r++) {
    const ta = o.heatmap_t[r], tb = r + 1 < o.heatmap.length ? o.heatmap_t[r + 1] : ta + 0.05; if (tb < t0 || ta > t1) continue;
    const x0 = X(ta), cw = Math.max(1, X(tb) - x0 + 0.5);
    for (let s = 0; s < 72; s++) { const v = o.heatmap[r][s];
      ctx.fillStyle = v === null ? '#2a3138' : v <= 0.001 ? '#ff00aa' : v < 1.5 ? '#ff5c5c' : v < 3 ? '#f2cc60' : v < 10 ? '#3f9c6d' : '#1f4f3a';
      ctx.fillRect(x0, pad.t + s * ch, cw, Math.ceil(ch)); }
  }
  ctx.fillStyle = C.gray; for (const s of [0, 18, 36, 54, 71]) { const ang = (o.angle_offset_deg ?? 0) + s * (o.increment_deg ?? 5); ctx.fillText(`${s} (${ang.toFixed(0)}°)`, 2, pad.t + (s + .5) * ch + 4); }
  for (let i = 0; i <= 8; i++) { const t = t0 + (t1 - t0) * i / 8; ctx.fillText(t.toFixed(1), X(t) - 10, h - 12); }
  ctx.fillText('hồng = 0 (quá gần) | đỏ < 1,5 m | vàng < 3 m | xanh < 10 m | xanh đậm xa/trống | xám = unknown', pad.l, 14);
  drawPhaseStrip(ctx, X, pad, h, t0, t1);
  if (TIME.cursor !== null) { ctx.strokeStyle = '#fff'; ctx.beginPath(); ctx.moveTo(X(TIME.cursor), pad.t); ctx.lineTo(X(TIME.cursor), h - pad.b); ctx.stroke(); }
}

function drawMode() {
  const canvas = document.getElementById('p5_mode'); bindTime(canvas); const {ctx, w, h} = setupCanvas(canvas);
  const m = R.modes; if (!m) { ctx.fillStyle = C.gray; ctx.fillText('vehicle_status không có', 16, 30); return; }
  const pad = {l:110, r:14, t:20, b:30}, [t0, t1] = TIME.view || timeBounds(), states = [...new Set(m.nav_state)].sort((a, b) => a - b);
  const X = t => pad.l + (t - t0) / Math.max(1e-9, t1 - t0) * (w - pad.l - pad.r), rowH = (h - pad.t - pad.b) / Math.max(1, states.length);
  states.forEach((s, k) => { ctx.fillStyle = C.gray; ctx.fillText(R.meta.nav_labels[s] || String(s), 4, pad.t + (k + .6) * rowH); });
  for (let i = 0; i < m.t.length; i++) { const ta = m.t[i], tb = i + 1 < m.t.length ? m.t[i + 1] : t1; const k = states.indexOf(m.nav_state[i]);
    ctx.fillStyle = ['#4fc3f7', '#f2cc60', '#52b788', '#ff9f43', '#c792ea', '#ff7b72'][k % 6]; ctx.fillRect(X(Math.max(ta, t0)), pad.t + k * rowH + 3, Math.max(1, X(Math.min(tb, t1)) - X(Math.max(ta, t0))), rowH - 6); }
  for (let i = 0; i <= 8; i++) { const t = t0 + (t1 - t0) * i / 8; ctx.fillStyle = C.gray; ctx.fillText(t.toFixed(1), X(t) - 10, h - 12); }
  drawPhaseStrip(ctx, X, pad, h, t0, t1);
  if (TIME.cursor !== null) { ctx.strokeStyle = '#fff'; ctx.beginPath(); ctx.moveTo(X(TIME.cursor), pad.t); ctx.lineTo(X(TIME.cursor), h - pad.b); ctx.stroke(); }
}

/* ---------------- 3D scene ---------------- */
const S = {az:-0.9, el:0.6, dist:60, target:[0,0,0], drag:null, fit:true};
const SP = R.meta.spawn_enu || [0, 0];
function ned2enu(x, y, z) { return [y + SP[0], x + SP[1], -z]; }
function obstacleVertices(o) {
  const c = o.center, co = Math.cos(o.yaw_rad || 0), si = Math.sin(o.yaw_rad || 0), out = [];
  if (o.type === 'box') { const [sx, sy, sz] = o.size.map(v => v / 2); for (const z of [-sz, sz]) for (const y of [-sy, sy]) for (const x of [-sx, sx]) out.push([c[0] + co * x - si * y, c[1] + si * x + co * y, c[2] + z]); }
  else { for (const z of [-o.height / 2, o.height / 2]) for (let i = 0; i < 16; i++) { const a = 2 * Math.PI * i / 16; out.push([c[0] + o.radius * Math.cos(a), c[1] + o.radius * Math.sin(a), c[2] + z]); } }
  return out;
}
function obstacleFaces(o) {
  if (o.type === 'box') return [[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]];
  const f = []; for (let i = 0; i < 16; i++) f.push([i, (i + 1) % 16, 16 + (i + 1) % 16, 16 + i]); return f;
}
function project(p, w, h) {
  const dx = p[0] - S.target[0], dy = p[1] - S.target[1], dz = p[2] - S.target[2], ca = Math.cos(S.az), sa = Math.sin(S.az);
  const side = ca * dx - sa * dy, fwd = sa * dx + ca * dy, ce = Math.cos(S.el), se = Math.sin(S.el), up = ce * dz - se * fwd, depth = se * dz + ce * fwd;
  const scale = Math.min(w, h) * 0.75 / Math.max(1, S.dist), persp = 1 / (1 + depth / (S.dist * 2.2));
  return {x: w / 2 + side * scale * persp, y: h / 2 - up * scale * persp, depth};
}
function fit3D() {
  const pts = []; const tr = R.trajectory;
  if (tr) for (let i = 0; i < tr.x.length; i += 10) if (tr.x[i] !== null) pts.push(ned2enu(tr.x[i], tr.y[i], tr.z[i]));
  if (!pts.length) pts.push([0, 0, 0]);
  const lo = [...pts[0]], hi = [...pts[0]]; for (const p of pts) for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], p[k]); hi[k] = Math.max(hi[k], p[k]); }
  S.target = lo.map((v, k) => (v + hi[k]) / 2); S.dist = Math.max(25, Math.max(hi[0] - lo[0], hi[1] - lo[1]) * 1.4); S.fit = false;
}
function uavAt(t) {
  const tr = R.trajectory; if (!tr || t === null) return null; let best = 0;
  for (let i = 0; i < tr.t.length; i++) if (Math.abs(tr.t[i] - t) < Math.abs(tr.t[best] - t)) best = i;
  return tr.x[best] === null ? null : ned2enu(tr.x[best], tr.y[best], tr.z[best]);
}
function draw3D() {
  const canvas = document.getElementById('scene3d'); const {ctx, w, h} = setupCanvas(canvas, 700, 420); if (S.fit) fit3D();
  const P = p => project(p, w, h);
  const seg = (a, b, color) => { const pa = P(a), pb = P(b); ctx.strokeStyle = color; ctx.beginPath(); ctx.moveTo(pa.x, pa.y); ctx.lineTo(pb.x, pb.y); ctx.stroke(); };
  const g = 10, n = Math.ceil(S.dist / g) + 2, cx = Math.round(S.target[0] / g) * g, cy = Math.round(S.target[1] / g) * g;
  ctx.lineWidth = 1; for (let k = -n; k <= n; k++) { seg([cx + k * g, cy - n * g, 0], [cx + k * g, cy + n * g, 0], '#202b33'); seg([cx - n * g, cy + k * g, 0], [cx + n * g, cy + k * g, 0], '#202b33'); }
  seg([0, 0, 0], [5, 0, 0], C.red); seg([0, 0, 0], [0, 5, 0], C.green); seg([0, 0, 0], [0, 0, 5], C.blue);
  const faces = [];
  for (const o of (R.world.obstacles || [])) { const v = obstacleVertices(o); for (const f of obstacleFaces(o)) { const pr = f.map(i => P(v[i])); faces.push({pr, d: pr.reduce((s, p) => s + p.depth, 0) / pr.length}); } }
  faces.sort((a, b) => b.d - a.d); for (const f of faces) { ctx.fillStyle = '#8a6d5a55'; ctx.strokeStyle = '#c99a7a'; ctx.beginPath(); f.pr.forEach((p, i) => i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)); ctx.closePath(); ctx.fill(); ctx.stroke(); }
  if (document.getElementById('show-cloud').checked && R.cloud) {
    const win = document.getElementById('cloud-window').checked && TIME.cursor !== null;
    const hideLow = document.getElementById('hide-low').checked;
    for (const q of R.cloud.points) { if (win && Math.abs(q[4] - TIME.cursor) > 2) continue;
      const low = q[5] !== undefined && q[5] < (R.phase ? R.phase.threshold_m : 0.5); if (low && hideLow) continue; const p = P(ned2enu(q[0], q[1], q[2]));
      ctx.fillStyle = low ? '#8a8f96' : q[3] < 1.5 ? '#ff5c5c' : q[3] < 3 ? '#f2cc60' : '#7ee0a8'; ctx.fillRect(p.x - 1, p.y - 1, 2, 2); }
  }
  const path = (tr, color, dash) => { if (!tr) return; ctx.strokeStyle = color; ctx.lineWidth = 2.2; ctx.setLineDash(dash || []); ctx.beginPath(); let pen = false;
    for (let i = 0; i < tr.x.length; i++) { if (tr.x[i] === null) { pen = false; continue; } const p = P(ned2enu(tr.x[i], tr.y[i], tr.z[i])); pen ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y); pen = true; }
    ctx.stroke(); ctx.setLineDash([]); };
  path(R.trajectory, C.blue);
  if (R.position_setpoint) path({x: col(R.position_setpoint.v, 0), y: col(R.position_setpoint.v, 1), z: col(R.position_setpoint.v, 2)}, C.yellow, [6, 4]);
  if (document.getElementById('show-events').checked) for (const e of R.events) { if (!['stop_episode', 'cp_mode_request', 'no_data', 'latch_stuck', 'sensor_gap'].includes(e.kind)) continue;
    const u = uavAt(e.time); if (!u) continue; const p = P(u); ctx.fillStyle = e.severity === 'critical' ? C.red : C.yellow; ctx.beginPath(); ctx.arc(p.x, p.y, 4, 0, 7); ctx.fill(); }
  const u = uavAt(TIME.cursor); if (u) { const p = P(u); ctx.strokeStyle = '#fff'; ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(p.x, p.y, 8, 0, 7); ctx.stroke(); }
  ctx.fillStyle = C.gray; ctx.fillText('kéo = xoay | Shift+kéo = dời | lăn = zoom | nhấp đúp = vừa khung (chú thích bên dưới)', 12, 16);
  bind3D(canvas);
}
function bind3D(canvas) {
  if (canvas.dataset.bound) return; canvas.dataset.bound = 1;
  canvas.addEventListener('wheel', ev => { ev.preventDefault(); S.dist = Math.max(3, S.dist * (ev.deltaY < 0 ? 0.85 : 1.18)); draw3D(); }, {passive:false});
  canvas.addEventListener('pointerdown', ev => { canvas.setPointerCapture(ev.pointerId); S.drag = {x: ev.clientX, y: ev.clientY, pan: ev.shiftKey || ev.button === 2}; });
  canvas.addEventListener('pointermove', ev => { if (!S.drag) return; const dx = ev.clientX - S.drag.x, dy = ev.clientY - S.drag.y;
    if (S.drag.pan) { const k = S.dist / Math.min(canvas.clientWidth, canvas.clientHeight) * 1.5, ca = Math.cos(S.az), sa = Math.sin(S.az);
      S.target[0] -= (ca * dx + sa * dy) * k; S.target[1] -= (-sa * dx + ca * dy) * k; }
    else { S.az += dx * 0.008; S.el = Math.max(-1.4, Math.min(1.4, S.el + dy * 0.008)); }
    S.drag = {x: ev.clientX, y: ev.clientY, pan: S.drag.pan}; draw3D(); });
  const stop = () => { S.drag = null; }; canvas.addEventListener('pointerup', stop); canvas.addEventListener('pointercancel', stop);
  canvas.addEventListener('contextmenu', ev => ev.preventDefault()); canvas.addEventListener('dblclick', () => { S.fit = true; draw3D(); });
}
function draw2DTraj() {
  const canvas = document.getElementById('p4_traj'); const {ctx, w, h} = setupCanvas(canvas, 600, 300); const tr = R.trajectory;
  if (!tr) { ctx.fillStyle = C.gray; ctx.fillText('vehicle_local_position không có', 16, 30); return; }
  const xs = tr.x.filter(v => v !== null), ys = tr.y.filter(v => v !== null); if (!xs.length) return;
  let xmin = Math.min(...xs), xmax = Math.max(...xs), ymin = Math.min(...ys), ymax = Math.max(...ys); const span = Math.max(xmax - xmin, ymax - ymin, 4) * 0.55, cx = (xmin + xmax) / 2, cy = (ymin + ymax) / 2;
  const sc = Math.min(w, h) / (2 * span), X = y => w / 2 + (y - cy) * sc, Y = x => h / 2 - (x - cx) * sc;   // east to the right, north up
  for (const o of (R.world.obstacles || [])) { const v = obstacleVertices(o); ctx.strokeStyle = '#c99a7a'; ctx.beginPath();
    const ring = o.type === 'box' ? [0, 1, 3, 2] : [...Array(16).keys()]; ring.forEach((i, k) => { const e = v[i][0] - SP[0], n = v[i][1] - SP[1]; k ? ctx.lineTo(X(e), Y(n)) : ctx.moveTo(X(e), Y(n)); }); ctx.closePath(); ctx.stroke(); }
  ctx.strokeStyle = C.blue; ctx.lineWidth = 2; ctx.beginPath(); let pen = false;
  for (let i = 0; i < tr.x.length; i++) { if (tr.x[i] === null) { pen = false; continue; } pen ? ctx.lineTo(X(tr.y[i]), Y(tr.x[i])) : ctx.moveTo(X(tr.y[i]), Y(tr.x[i])); pen = true; } ctx.stroke();
  for (const e of R.events) if (e.kind === 'stop_episode' || e.kind === 'cp_mode_request') { let b = 0; for (let i = 0; i < tr.t.length; i++) if (Math.abs(tr.t[i] - e.time) < Math.abs(tr.t[b] - e.time)) b = i;
    ctx.fillStyle = e.severity === 'critical' ? C.red : C.yellow; ctx.beginPath(); ctx.arc(X(tr.y[b]), Y(tr.x[b]), 4, 0, 7); ctx.fill(); }
  ctx.fillStyle = C.gray; ctx.fillText('Bắc (NED x) hướng lên, Đông (NED y) sang phải; viền nâu = vật cản (đã trừ vị trí spawn)', 10, 14);
}

/* ---------------- tables, events ---------------- */
let PHASE_FILTER = new Set(['P1', 'P2', 'P3', 'P5', 'log', 'phase']);
function renderEvents() {
  const body = document.getElementById('events');
  const rows = R.events.filter(e => PHASE_FILTER.has(e.phase));
  body.innerHTML = rows.length ? rows.map((e, k) => `<tr data-t="${e.time}"><td>${(e.time ?? 0).toFixed(2)}</td><td class="${e.severity}">${e.severity}</td><td>${e.phase}</td><td>${e.kind}</td><td>${e.message}</td><td>${e.duration_s ? e.duration_s.toFixed(2) + ' s' : ''}</td></tr>`).join('') : '<tr><td colspan="6">Không có sự kiện</td></tr>';
  body.querySelectorAll('tr[data-t]').forEach(tr => tr.addEventListener('click', () => {
    body.querySelectorAll('tr.sel').forEach(x => x.classList.remove('sel')); tr.classList.add('sel');
    const t = Number(tr.dataset.t); TIME.cursor = t; TIME.view = [t - 6, t + 6]; redrawTime(); draw3D();
  }));
}
function renderStatic() {
  const s = R.summary, f = v => v === null || v === undefined ? 'n/a' : v;
  document.getElementById('meta').textContent = `${R.meta.ulog} | SYS_AUTOSTART ${f(R.meta.sys_autostart)} | spawn ENU (${SP.join(', ')})`;
  const cards = [['Thời lượng', `${f(s.duration_s)} s`], ['Tốc độ max', `${f(s.max_speed)} m/s`], ['Gần vật cản nhất (thô)', `${f(s.min_raw_clearance)} m`],
    ['LiDAR', `${f(s.lidar_rate_hz)} Hz, ${f(s.lidar_bins_known)}/72 bin`], ['Gap LiDAR thô', f(s.raw_sensor_gaps)], ['Lần dừng (P3)', f(s.stop_episodes)],
    ['Lên ≥ 0,5 m / xuống', `${f(s.first_airborne_s)} s / ${f(s.last_airborne_s)} s`], ['CP xin đổi mode', f(s.cp_mode_requests)], ['Lệnh mode bị từ chối', f(s.rejected_mode_commands)], ['CP mất dữ liệu', f(s.no_data_events)], ['Latch kẹt (A1)', f(s.latch_stuck_events)]];
  document.getElementById('summary').innerHTML = cards.map(c => `<div class="card"><div class="muted">${c[0]}</div><strong>${c[1]}</strong></div>`).join('');
  document.getElementById('topics').innerHTML = Object.entries(R.meta.topics).map(([n, v]) => `<tr><td><code>${n}</code></td><td class="${v ? 'info' : 'critical'}">${v ? 'có' : 'THIẾU'}</td></tr>`).join('');
  document.getElementById('params').innerHTML = Object.entries(R.params).map(([n, v]) => `<tr><td><code>${n}</code></td><td>${v}</td><td>${(R.param_changes[n] || []).map(c => `${c.time}s → ${c.value}`).join('<br>') || ''}</td></tr>`).join('');
  const wi = R.world; document.getElementById('world-info').textContent = wi.error ? `World: ${wi.error} (${wi.path})` : `World: ${wi.path} | ${wi.obstacle_count} vật cản | ${R.cloud ? R.cloud.points.length + ' điểm LiDAR từ ' + R.cloud.scans + ' scan' : 'không có điểm LiDAR'}`;
  const phases = ['phase', 'P1', 'P2', 'P3', 'P5', 'log'];
  document.getElementById('filters').innerHTML = phases.map(p => `<label class="tog"><input type="checkbox" data-p="${p}" checked> ${p}</label>`).join('');
  document.querySelectorAll('#filters input').forEach(cb => cb.addEventListener('change', () => { cb.checked ? PHASE_FILTER.add(cb.dataset.p) : PHASE_FILTER.delete(cb.dataset.p); renderEvents(); }));
  document.getElementById('clear-cursor').addEventListener('click', () => { TIME.cursor = null; TIME.view = null; document.querySelectorAll('tr.sel').forEach(x => x.classList.remove('sel')); redrawTime(); draw3D(); });
  ['show-cloud', 'cloud-window', 'show-events', 'hide-low'].forEach(id => document.getElementById(id).addEventListener('change', draw3D));
  document.getElementById('reset-3d').addEventListener('click', () => { S.fit = true; draw3D(); });
}

function defineCharts() {
  const p = R.params, raw = R.raw, fu = R.fused, cp = R.cp, tr = R.trajectory, a = R.attitude;
  const marks = R.events.filter(e => e.severity !== 'info').map(e => ({time: e.time, color: e.severity === 'critical' ? C.red : C.yellow}));
  const cpd = Number(p.CP_DIST);
  const distLines = cpd > 0 ? [{value: cpd, color: C.yellow, label: 'CP_DIST'}] : [];
  chart('p1_nearest', [raw && line('gần nhất (thô)', C.red, raw.t, raw.nearest), raw && line('tầm max', C.gray, raw.t, raw.max_distance, {dash: [3, 3]})], {ylabel: 'm', hlines: distLines, marks});
  chart('p1_bins', [raw && line('known', C.blue, raw.t, raw.known_count, {step: true}), raw && line('có vật cản', C.orange, raw.t, raw.obstacle_count, {step: true}),
    fu && line('known (gộp)', C.purple, fu.t, fu.known_count, {step: true, dash: [4, 3]})], {ylabel: 'bin', hlines: [{value: 72, color: C.gray, label: '72'}], marks});
  chart('p2_nearest', [raw && line('thô', C.red, raw.t, raw.nearest), fu && line('đã gộp', C.lblue, fu.t, fu.nearest)], {ylabel: 'm', hlines: distLines, marks});
  chart('p2_tilt', [a && line('tilt', C.yellow, a.t, a.tilt_deg), a && line('roll', C.red, a.t, a.roll_deg), a && line('pitch', C.blue, a.t, a.pitch_deg)],
    {ylabel: 'độ', hlines: [Number(p.CP_MAX_ANGLE) > 0 && {value: Number(p.CP_MAX_ANGLE), color: C.green, label: 'CP_MAX_ANGLE'}, Number(p.CP_BRAKE_ANGLE) > 0 && {value: Number(p.CP_BRAKE_ANGLE), color: C.orange, label: 'CP_BRAKE_ANGLE'}].filter(Boolean), marks});
  const empty = 'collision_stop_status không có trong log (firmware cũ, hoặc chưa bay Auto với CP_AUTO_EN=1)';
  // grey bands = CP INACTIVE (not in Mission / takeoff-land item / disabled): fields below are "not computed", not "off"
  const shade = []; if (cp) { let a = null; for (let i = 0; i < cp.t.length; i++) { const ina = cp.state[i] === 0;
    if (ina && a === null) a = cp.t[i]; if (!ina && a !== null) { shade.push([a, cp.t[i]]); a = null; } } if (a !== null) shade.push([a, cp.t[cp.t.length - 1]]); }
  chart('p3_state', [cp && line('state', C.blue, cp.t, cp.state, {step: true, width: 2.4})], {ylabels: R.meta.cp_states, yrange: [-0.5, 7.5], empty, marks, shade});
  chart('p3_vel', [cp && line('safe_velocity', C.green, cp.t, cp.safe_velocity.map(v => v === null ? null : Math.min(v, 20))), cp && line('|v| thực tế', C.blue, cp.t, cp.velocity_xy),
    cp && line('max_velocity_limit', C.orange, cp.t, cp.max_velocity_limit, {step: true, dash: [5, 3]}), cp && line('v về phía vật cản', C.purple, cp.t, cp.measured_velocity_parallel)],
    {ylabel: 'm/s', hlines: Number(p.CP_STOP_VEL) > 0 ? [{value: Number(p.CP_STOP_VEL), color: C.gray, label: 'CP_STOP_VEL'}] : [], empty, marks});
  chart('p3_dist', [cp && line('vật cản giới hạn', C.red, cp.t, cp.obstacle_distance), cp && line('còn để dừng', C.yellow, cp.t, cp.stopping_distance),
    cp && line('gần nhất (mọi hướng)', C.lblue, cp.t, cp.closest_distance)], {ylabel: 'm', hlines: distLines, empty, marks});
  chart('p3_acc', [cp && line('max_accel_xy (CP)', C.orange, cp.t, cp.max_accel_xy, {step: true}), tr && line('|a_xy| thực tế', C.blue, tr.t, tr.accel_xy)],
    {ylabel: 'm/s²', hlines: cp ? [{value: cp.normal_accel_xy.find(v => v !== null), color: C.green, label: 'normal'}, {value: cp.brake_accel_xy.find(v => v !== null), color: C.red, label: 'brake'}] : [], empty, marks});
  const flags = ['obstacle_data_present', 'safe_velocity_valid', 'braking_required', 'critical', 'force_zero_velocity', 'stop_confirmed', 'braking_latched', 'hold_requested'];
  const computedOnlyWhenActive = new Set(['obstacle_data_present', 'safe_velocity_valid', 'braking_required', 'critical']);
  const fc = [C.blue, C.lblue, C.yellow, C.red, C.orange, C.green, C.purple, '#ffd166'];
  chart('p3_flags', cp ? flags.map((f, k) => line(f, fc[k], cp.t, cp[f].map((v, i) => computedOnlyWhenActive.has(f) && cp.state[i] === 0 ? null : v * 0.7 + k), {step: true, width: 2})) : [],
    {ylabels: flags, yrange: [-0.4, flags.length - 0.2], empty, marks, shade});
  chart('p3_hold', cp ? [line('hold_request_state', '#ffd166', cp.t, cp.hold_request_state, {step: true, width: 2.2})] : [], {ylabels: R.meta.hold_states, yrange: [-0.4, 3.4], empty, marks, shade});
  const cc = R.constraints;
  chart('p3m_sp', [cc.original && line('gốc X', C.gray, cc.original.t, col(cc.original.v, 0)), cc.adapted && line('sau CP X', C.red, cc.adapted.t, col(cc.adapted.v, 0)),
    cc.original && line('gốc Y', C.lblue, cc.original.t, col(cc.original.v, 1)), cc.adapted && line('sau CP Y', C.yellow, cc.adapted.t, col(cc.adapted.v, 1))], {ylabel: 'accel sp (Manual)', marks});
  const mn = R.manual; chart('p3m_stick', mn ? [line('roll', C.red, mn.t, col(mn.v, 0)), line('pitch', C.blue, mn.t, col(mn.v, 1)), line('yaw', C.yellow, mn.t, col(mn.v, 2))] : [], {ylabel: '-1..1', marks});
  const vs = R.velocity_setpoint, as = R.accel_setpoint;
  chart('p4_vel', [tr && line('vx', C.blue, tr.t, tr.vx), tr && line('vy', C.lblue, tr.t, tr.vy), vs && line('vx sp', C.orange, vs.t, col(vs.v, 0), {dash: [5, 3]}), vs && line('vy sp', C.yellow, vs.t, col(vs.v, 1), {dash: [5, 3]})], {ylabel: 'm/s', marks});
  chart('p4_acc', [tr && line('ax', C.blue, tr.t, tr.ax), tr && line('ay', C.lblue, tr.t, tr.ay), as && line('ax sp', C.orange, as.t, col(as.v, 0), {dash: [5, 3]}), as && line('ay sp', C.yellow, as.t, col(as.v, 1), {dash: [5, 3]})], {ylabel: 'm/s²', marks});
}

function renderAll() { redrawTime(); draw3D(); draw2DTraj(); }
renderStatic(); defineCharts(); renderEvents(); renderAll();
window.addEventListener('resize', renderAll);
</script>
</body>
</html>
'''


def html_report(report: dict[str, Any], title: str) -> str:
    payload = json.dumps(report, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    return HTML_TEMPLATE.replace("__TITLE__", html.escape(title)).replace("__REPORT__", payload)


def parse_spawn(text: str | None) -> tuple[float, float]:
    if not text:
        return (0.0, 0.0)
    values = [float(v) for v in text.replace(" ", "").split(",")]
    return (values[0], values[1])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("ulog", type=Path, nargs="*", help="PX4 .ulg file(s)")
    parser.add_argument("--latest", type=int, default=0, help="report the N newest logs in --log-dir")
    parser.add_argument("--log-dir", type=Path, default=DEFAULT_LOG_DIR)
    parser.add_argument("-o", "--output", type=Path, help="output HTML (single log only)")
    parser.add_argument("--out-dir", type=Path, help="directory for reports (default: next to each log)")
    parser.add_argument("--world", type=Path, help=f"Gazebo world SDF (default {DEFAULT_WORLD.name})")
    parser.add_argument("--spawn", default=None, help="Gazebo spawn position 'x,y' (ENU) = PX4_GZ_MODEL_POSE; default 0,0")
    parser.add_argument("--title", default=None)
    args = parser.parse_args()

    logs = list(args.ulog)
    if args.latest:
        logs += sorted(args.log_dir.rglob("*.ulg"), key=lambda p: p.stat().st_mtime)[-args.latest:]
    if not logs:
        parser.error("no log given (pass a .ulg or --latest N)")

    for log in logs:
        report = build_report(log, args.world, parse_spawn(args.spawn))
        if args.output and len(logs) == 1:
            output = args.output
        else:
            folder = args.out_dir or log.parent
            folder.mkdir(parents=True, exist_ok=True)
            output = folder / f"{log.parent.name}_{log.stem}.cp-report.html"
        title = args.title or f"CP flight report — {log.parent.name} {log.stem}"
        output.write_text(html_report(report, title), encoding="utf-8")
        s = report["summary"]
        print(f"{output}\n  {s['duration_s']} s | stop episodes {s['stop_episodes']} | CP mode requests {s['cp_mode_requests']}"
              f" | no-data {s['no_data_events']} | latch-stuck {s['latch_stuck_events']} | raw gaps {s['raw_sensor_gaps']}"
              f" | topics missing: {[t for t, ok in report['meta']['topics'].items() if not ok]}")


if __name__ == "__main__":
    main()
