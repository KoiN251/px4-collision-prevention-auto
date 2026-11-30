#!/usr/bin/env python3
"""Fly one collision-stop test mission against a running SITL (pymavlink, UDP 14540).

World: Tools/simulation/cp_stop/worlds/cp_obstacle_course.sdf (spawn at the origin).
Coordinates below are Gazebo ENU metres (x = East, y = North) relative to the spawn.

  M1  lane A, straight into single_block                 -> stop ~CP_DIST before it, stays in Mission
  M2  = M1 (use --alt 10 to compare ground-hit influence)
  M3  lane A, run-up 20 m then into wide_wall (speed sweep with --speed)
  M4  lane C, 45 deg approach into wide_wall
  M5  lane B, along side_wall at 1.5 m                    -> must NOT stop (known bug A3: it will)
  M6  lane B, over low_block (3 m tall) at 5 m            -> must NOT stop
  M7  = M1 with a 3 s LiDAR dropout (SIM_GZ_LIDAR_F) while cruising -> NO_DATA stop, continues
      CP_RESUME_T after the data is back, then stops at the block
  M8  = M1, then stay 10 s in front of the block           -> stays stopped in Mission, no drift
  M9  path 0.6 m beside single_block                       -> stop
  M10 path 1.1 m beside single_block                       -> pass or stop (A16: corridor edge +/-0.1-0.3 m)
  M11 = M1, single_block removed 5 s after the stop        -> mission continues CP_RESUME_T later
  M12 waypoint 2.6 m before single_block, then sideways   -> no stop, mission completes
  M13 = M1, front +/-30 deg sectors unknown for 3 s (SIM_GZ_LIDAR_F 2) -> "blind ahead" stop (A13),
      continues CP_RESUME_T later, then stops at the block
  M14 = M1 with a 1.5 m sensor minimum range (SIM_GZ_LIDAR_MIN), then single_block approaches the
      stopped vehicle at ~0.3 m/s to 1.2 m (inside the minimum range: bins = 0) -> stays, no move towards it
  M15 single_block appears --appear-dist ahead while cruising (sudden obstacle) -> emergency stop, no contact
  M16 = M1 with a constant crosswind force (--wind-force N towards north, ApplyLinkWrench) -> A12
  M17 = M5 (along side_wall at 1.5 m) with the crosswind pushing towards the wall -> no stop, no contact

A stop is detected from the CP STATUSTEXT ("Collision Prevention: stopped, ..."), a resume from "path clear".

The script sets CP_DIST, CP_AUTO_EN, CP_RANGE, MPC_XY_CRUISE for the test and restores the
previous values at the end (SITL keeps parameters in parameters.bson).
"""

from __future__ import annotations

import argparse
import math
import struct
import subprocess
import time

from pymavlink import mavutil

MISSIONS = {
    "M1": [(45, 0)],
    "M2": [(45, 0)],
    "M3": [(40, -15), (40, 0), (80, 0)],
    "M4": [(40, -20), (70, 10)],
    "M5": [(40, 30), (85, 30)],
    "M6": [(0, 30), (38, 30)],  # ends > 10 m before side_wall (x = 50)
    "M7": [(45, 0)],
    "M8": [(45, 0)],
    # CP_PATH_W corridor edge (single_block face at N = 1.5): path 0.6 m beside it must stop,
    # path 1.1 m beside it must pass (CP_PATH_W 0.8 m)
    "M9": [(0, 2.1), (45, 2.1)],
    "M11": [(45, 0)],
    # waypoint 2.6 m in front of single_block (CP_DIST 2), then sideways: slowing down at the waypoint
    # near an obstacle must not stop the mission
    "M12": [(20.9, 0), (20.9, -12)],
    "M10": [(0, 2.6), (45, 2.6)],
    "M13": [(45, 0)],
    "M14": [(45, 0)],
    "M15": [(45, 0)],
    "M16": [(45, 0)],
    "M17": [(40, 30), (85, 30)],
}

F32 = mavutil.mavlink.MAV_PARAM_TYPE_REAL32
I32 = mavutil.mavlink.MAV_PARAM_TYPE_INT32
PX4_MAIN_AUTO, PX4_SUB_LOITER, PX4_SUB_MISSION = 4, 3, 4


class Vehicle:
    def __init__(self, url: str):
        self.m = mavutil.mavlink_connection(url)
        self.m.wait_heartbeat(timeout=60)
        self.mode = (0, 0)
        self.pos = (0.0, 0.0, 0.0)
        self.yaw = None  # [rad] NED heading, from ATTITUDE
        self.landed = None
        self.armed = False
        self.reached = -1
        self.log = []

    def send_gcs(self):
        self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        self.m.mav.manual_control_send(self.m.target_system, 0, 0, 500, 0, 0)  # centered sticks, no takeover

    def pump(self, seconds: float):
        end = time.time() + seconds
        while time.time() < end:
            self.send_gcs()
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            while msg is not None:
                self._handle(msg)
                msg = self.m.recv_match(blocking=False)

    def _handle(self, msg):
        kind = msg.get_type()
        if kind == "HEARTBEAT" and msg.get_srcSystem() == self.m.target_system and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            self.mode = ((msg.custom_mode >> 16) & 0xFF, (msg.custom_mode >> 24) & 0xFF)
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif kind == "LOCAL_POSITION_NED":
            self.pos = (msg.y, msg.x, -msg.z)  # ENU
        elif kind == "ATTITUDE":
            self.yaw = msg.yaw
        elif kind == "EXTENDED_SYS_STATE":
            self.landed = msg.landed_state
        elif kind == "MISSION_ITEM_REACHED":
            self.reached = msg.seq
        elif kind == "STATUSTEXT":
            text = msg.text.strip()
            self.log.append(text)
            print(f"  PX4: {text}", flush=True)

    def get_param(self, name: str):
        for _ in range(5):
            self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, name.encode(), -1)
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if msg and msg.param_id.rstrip("\x00") == name:
                if msg.param_type == I32:  # PX4 sends integer params bytewise inside the float field
                    return struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
                return msg.param_value
        raise RuntimeError(f"cannot read {name}")

    def set_param(self, name: str, value: float, kind: int):
        if kind == I32:  # bytewise encoding, otherwise 1 arrives as 1065353216
            value = struct.unpack("<f", struct.pack("<i", int(value)))[0]
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(), value, kind)
        self.pump(0.3)

    def command(self, cmd: int, *params: float):
        p = list(params) + [0.0] * (7 - len(params))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)

    def is_mode(self, main: int, sub: int) -> bool:
        return self.mode == (main, sub)


def move_model(name: str, x: float, y: float, z: float, world: str = "cp_obstacle_course"):
    """Move a (static) Gazebo model, e.g. to clear the path while the vehicle is stopped."""
    req = f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}'
    subprocess.run(["gz", "service", "-s", f"/world/{world}/set_pose", "--reqtype", "gz.msgs.Pose",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "2000", "--req", req],
                   check=False, capture_output=True)


BLOCK_HALF = 1.5  # single_block is 3 x 3 m
BLOCK_HOME = (25, 0, 10)
VEHICLE_LINK = "x500_lidar_2d_360_0::base_link"


def set_wind(force_n: float, world: str = "cp_obstacle_course"):
    """Constant force on the vehicle base link towards north (+y ENU) to emulate a crosswind; 0 clears it."""
    if force_n == 0:
        subprocess.run(["gz", "topic", "-t", f"/world/{world}/wrench/clear", "-m", "gz.msgs.Entity",
                        "-p", f'name: "{VEHICLE_LINK}", type: LINK'], check=False, capture_output=True)
        return
    subprocess.run(["gz", "topic", "-t", f"/world/{world}/wrench/persistent", "-m", "gz.msgs.EntityWrench",
                    "-p", f'entity: {{name: "{VEHICLE_LINK}", type: LINK}}, wrench: {{force: {{x: 0, y: {force_n}, z: 0}}}}'],
                   check=False, capture_output=True)


def upload_mission(v: Vehicle, home_lat: float, home_lon: float, waypoints_enu, alt: float):
    def to_geo(e, n):
        lat = home_lat + n / 111320.0
        lon = home_lon + e / (111320.0 * math.cos(math.radians(home_lat)))
        return int(lat * 1e7), int(lon * 1e7)

    items = [(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, *to_geo(0, 0))]
    items += [(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, *to_geo(e, n)) for e, n in waypoints_enu]
    v.m.mav.mission_count_send(v.m.target_system, v.m.target_component, len(items), 0)
    sent = set()
    deadline = time.time() + 15
    while time.time() < deadline:
        v.send_gcs()
        msg = v.m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "MISSION_ACK":
            if msg.type != 0:
                raise RuntimeError(f"mission rejected: {msg.type}")
            return len(items)
        cmd, lat, lon = items[msg.seq]
        v.m.mav.mission_item_int_send(v.m.target_system, v.m.target_component, msg.seq,
                                      mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd, 0, 1,
                                      0, 1.0, 0, float("nan"), lat, lon, alt, 0)
        sent.add(msg.seq)
    raise RuntimeError("mission upload timed out")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mission", choices=sorted(MISSIONS))
    parser.add_argument("--alt", type=float, default=5.0, help="flight altitude [m] (default 5)")
    parser.add_argument("--speed", type=float, default=2.0, help="MPC_XY_CRUISE for the test [m/s] (default 2)")
    parser.add_argument("--cp-dist", type=float, default=2.0)
    parser.add_argument("--cp-range", type=float, default=10.0)
    parser.add_argument("--cp-brake-angle", type=float, default=None, help="CP_BRAKE_ANGLE for the test [deg]")
    parser.add_argument("--appear-dist", type=float, default=6.0, help="M15: block face distance ahead when it appears [m]")
    parser.add_argument("--wind-force", type=float, default=2.0, help="M16/M17: crosswind force [N]")
    parser.add_argument("--lidar-min", type=float, default=1.5, help="M14: emulated sensor minimum range [m]")
    parser.add_argument("--timeout", type=float, default=90.0)
    parser.add_argument("--url", default="udpin:0.0.0.0:14540")
    args = parser.parse_args()

    v = Vehicle(args.url)
    print(f"[{args.mission}] connected, alt {args.alt} m, speed {args.speed} m/s", flush=True)

    test_params = {"CP_DIST": (args.cp_dist, F32), "CP_RANGE": (args.cp_range, F32), "MPC_XY_CRUISE": (args.speed, F32),
                   "CP_AUTO_EN": (1, I32), "SIM_GZ_LIDAR_F": (0, I32),
                   "SIM_GZ_LIDAR_MIN": (args.lidar_min if args.mission == "M14" else 0.0, F32)}
    if args.cp_brake_angle is not None:
        test_params["CP_BRAKE_ANGLE"] = (args.cp_brake_angle, F32)
    saved = {name: (v.get_param(name), kind) for name, (_, kind) in test_params.items()}
    for name, (value, kind) in test_params.items():
        v.set_param(name, value, kind)

    try:
        home = None
        deadline = time.time() + 60
        while home is None and time.time() < deadline:
            v.command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 242)
            v.send_gcs()
            home = v.m.recv_match(type="HOME_POSITION", blocking=True, timeout=1)
        if home is None:
            raise RuntimeError("no home position")
        count = upload_mission(v, home.latitude / 1e7, home.longitude / 1e7, MISSIONS[args.mission], args.alt)
        block_face = BLOCK_HOME[0] - BLOCK_HALF  # E of the single_block face (lane A)
        if args.mission == "M15":
            move_model("single_block", 25, 200, 10)
            block_face = math.inf

        for _ in range(15):
            v.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            v.pump(2.0)
            if v.armed:
                break
        if not v.armed:
            raise RuntimeError("arming failed: " + " | ".join(v.log[-3:]))
        v.command(mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0)
        print(f"[{args.mission}] mission started ({count} items)", flush=True)

        start = time.time()
        stop_seen_at = None
        stops = 0
        resumes = 0
        last_stop_text = ""
        block_removed = False
        lidar_off_at = None
        approach = None  # M14: block approach state
        wind_on = False
        min_clear = math.inf
        last_print = 0.0
        log_seen = len(v.log)
        while time.time() - start < args.timeout:
            v.pump(0.2)
            t = time.time() - start
            e, n, up = v.pos
            if t - last_print > 2:
                last_print = t
                print(f"  t={t:5.1f} E={e:6.1f} N={n:6.1f} up={up:4.1f} mode={v.mode}", flush=True)

            if args.mission in ("M1", "M2", "M7", "M8", "M13", "M14", "M15", "M16"):
                min_clear = min(min_clear, block_face - e)

            if args.mission in ("M16", "M17") and not wind_on and up > args.alt - 1:
                set_wind(args.wind_force)
                wind_on = True
                print(f"  wind {args.wind_force} N towards north ON at t={t:.1f}", flush=True)

            if args.mission == "M15" and block_face == math.inf and e > 10 and up > args.alt - 1:
                block_face = e + args.appear_dist
                move_model("single_block", block_face + BLOCK_HALF, 0, 10)
                v.pump(0.05)
                print(f"  single_block appears at t={t:.1f}: face {block_face - v.pos[0]:.2f} m ahead after the move "
                      f"(requested {args.appear_dist:.1f} m at E={e:.2f})", flush=True)

            for text in v.log[log_seen:]:
                if "Collision Prevention: stopped" in text:
                    stops += 1
                    stop_seen_at = t
                    last_stop_text = text
                    print(f"  CP stop at t={t:.1f}, E={e:.2f} N={n:.2f}: {text}", flush=True)
                elif "Collision Prevention: path clear" in text:
                    resumes += 1
                    stop_seen_at = None
                    print(f"  CP resume at t={t:.1f}, E={e:.2f} N={n:.2f}", flush=True)
            log_seen = len(v.log)

            if v.is_mode(PX4_MAIN_AUTO, PX4_SUB_LOITER) and up > 1:
                print(f"  unexpected Hold at t={t:.1f}", flush=True)
                break

            if args.mission in ("M7", "M13") and lidar_off_at is None and e > 8 and up > args.alt - 1:
                v.set_param("SIM_GZ_LIDAR_F", 1 if args.mission == "M7" else 2, I32)
                lidar_off_at = t
                print(f"  LiDAR {'OFF' if args.mission == 'M7' else 'front unknown'} at t={t:.1f}", flush=True)
            if lidar_off_at is not None and t - lidar_off_at > 3 and lidar_off_at > 0:
                v.set_param("SIM_GZ_LIDAR_F", 0, I32)
                lidar_off_at = -1
                print("  LiDAR ON", flush=True)

            if args.mission == "M11" and stop_seen_at is not None and not block_removed and t - stop_seen_at > 5:
                move_model("single_block", 25, 200, 10)
                block_removed = True
                print(f"  single_block removed at t={t:.1f}", flush=True)

            if args.mission == "M14" and stop_seen_at is not None and "obstacle" in last_stop_text:
                if approach is None and t - stop_seen_at > 3:
                    approach = {"next": t, "start_e": e, "close_at": None}
                    print(f"  single_block approaches from face {block_face - e:.2f} m at t={t:.1f}", flush=True)
                if approach is not None and approach["close_at"] is None and t >= approach["next"]:
                    if block_face - e > 1.2 + 0.07:
                        block_face -= 0.06  # 0.06 m per 0.2 s step = 0.3 m/s
                        move_model("single_block", block_face + BLOCK_HALF, 0, 10)
                        approach["next"] = t + 0.2
                    else:
                        approach["close_at"] = t
                        print(f"  single_block face at {block_face - e:.2f} m from the vehicle at t={t:.1f}", flush=True)
                if approach is not None and approach["close_at"] is not None and t - approach["close_at"] > 6:
                    print(f"  6 s with the block close: vehicle moved {e - approach['start_e']:+.2f} m E "
                          f"(towards the block > 0), face {block_face - e:.2f} m", flush=True)
                    break

            if stop_seen_at is not None:
                if args.mission == "M14":
                    wait = math.inf  # ends 6 s after the block is close (above)
                elif args.mission == "M11":
                    wait = math.inf  # block removed after 5 s: expect the resume and the end of the mission
                elif args.mission in ("M7", "M13"):
                    wait = 4 if "obstacle" in last_stop_text else math.inf  # NO_DATA stop must resume
                else:
                    wait = 10 if args.mission == "M8" else 4
                if t - stop_seen_at > wait:
                    print(f"  stopped {wait:.0f} s at E={e:.2f} N={n:.2f}, mode={v.mode}", flush=True)
                    break
            if v.reached == count - 1:
                print(f"  last waypoint reached at t={t:.1f} (stops {stops}, resumes {resumes})", flush=True)
                v.pump(2)
                break
        else:
            print("  timeout", flush=True)

        e, n, up = v.pos
        print(f"[{args.mission}] end position E={e:.2f} N={n:.2f} up={up:.1f} stops {stops} resumes {resumes}",
              flush=True)
        if min_clear < math.inf:
            print(f"[{args.mission}] min clearance to single_block face (live, vehicle centre) {min_clear:.2f} m", flush=True)
        v.command(mavutil.mavlink.MAV_CMD_NAV_LAND)
        deadline = time.time() + 30
        while time.time() < deadline and v.landed != 1:
            v.pump(0.5)
    finally:
        if args.mission in ("M11", "M14", "M15"):
            move_model("single_block", *BLOCK_HOME)
        if args.mission in ("M16", "M17"):
            set_wind(0)
        for name, (value, kind) in saved.items():
            v.set_param(name, value, kind)
        print(f"[{args.mission}] parameters restored", flush=True)


if __name__ == "__main__":
    main()
