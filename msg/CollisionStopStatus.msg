# Collision-stop (Auto) debug status, published by FlightTaskAuto every update.
# Phase P3 of the collision-stop debug pipeline: what CP decided and why.
# Directions are unit vectors in the local NED XY plane. NaN = not computed this cycle.

uint64 timestamp # [us] Time since system start

uint8 STATE_INACTIVE = 0      # CP Auto not applied this cycle (see inactive_reason)
uint8 STATE_NO_DATA = 1       # no fresh obstacle data -> forced stop
uint8 STATE_NO_DIRECTION = 2  # no travel direction (hovering at setpoint)
uint8 STATE_CLEAR = 3         # no relevant obstacle (safe velocity result not valid)
uint8 STATE_STOPPED = 4       # stop cause gone, waiting CP_RESUME_T of clear path before continuing
uint8 STATE_LIMITING = 5      # obstacle ahead, speed limited, no braking yet
uint8 STATE_BRAKING = 6       # braking_required
uint8 STATE_BLOCKED = 7       # obstacle within the stop margin / critical -> forced stop
uint8 STATE_UNKNOWN_AHEAD = 8 # unknown bin in the travel direction -> forced stop
uint8 state

uint8 INACTIVE_NONE = 0
uint8 INACTIVE_PARAM = 1         # CP_AUTO_EN <= 0 or CP_DIST <= 0
uint8 INACTIVE_WAYPOINT_TYPE = 2 # takeoff / land / idle waypoint
uint8 INACTIVE_NAV_STATE = 3     # not in AUTO_MISSION (Hold, RTL, Takeoff, Land, ...)
uint8 inactive_reason

uint8 nav_state      # vehicle_status.nav_state seen by the task
uint8 waypoint_type  # position_setpoint type of the current target

bool obstacle_data_present
bool safe_velocity_valid
bool braking_required
bool critical
bool unknown_ahead
bool force_zero_velocity # final value passed to PositionSmoothing (includes yaw-align / emergency braking)

# Stop (the vehicle stays in Mission, no mode change)
bool stopped             # forced stop active (Blocked / NoData / UnknownAhead / Stopped)

uint8 STOP_REASON_NONE = 0
uint8 STOP_REASON_OBSTACLE = 1
uint8 STOP_REASON_NO_DATA = 2
uint8 STOP_REASON_UNKNOWN_AHEAD = 3
uint8 stop_reason        # cause of the current stop
uint16 stop_count        # total stops of this task instance

# Safe velocity result
float32 safe_velocity              # [m/s]
float32 obstacle_distance          # [m] distance of the limiting bin
float32 stopping_distance          # [m] distance available for stopping
float32 measured_velocity_parallel # [m/s] measured velocity towards the limiting obstacle
float32[2] obstacle_direction      # limiting obstacle direction (NED)
float32[2] travel_direction        # travel direction used by CP (NED)
float32 closest_distance           # [m] closest obstacle in any direction

# Limits handed to PositionSmoothing (NaN = left unchanged)
float32 velocity_xy        # [m/s] measured horizontal speed
float32 cruise_speed_limit # [m/s]
float32 max_velocity_limit # [m/s]
float32 max_accel_xy       # [m/s^2]
float32 normal_accel_xy    # [m/s^2] from CP_MAX_ANGLE
float32 brake_accel_xy     # [m/s^2] from CP_BRAKE_ANGLE

# Timers
float32 no_data_duration # [s] since obstacle data was lost (0 if present)
float32 clear_duration   # [s] since the path became clear while stopped (0 otherwise)
