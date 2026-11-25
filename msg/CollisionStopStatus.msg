# Collision-stop (Auto) debug status, published by FlightTaskAuto every update.
# Phase P3 of the collision-stop debug pipeline: what CP decided and why.
# Directions are unit vectors in the local NED XY plane. NaN = not computed this cycle.

uint64 timestamp # [us] Time since system start

uint8 STATE_INACTIVE = 0      # CP Auto not applied this cycle (see inactive_reason)
uint8 STATE_NO_DATA = 1       # no fresh obstacle data -> forced stop
uint8 STATE_NO_DIRECTION = 2  # no travel direction (hovering at setpoint)
uint8 STATE_CLEAR = 3         # no relevant obstacle (safe velocity result not valid)
uint8 STATE_CLEAR_LATCHED = 4 # no relevant obstacle, but braking latch still holds the vehicle
uint8 STATE_LIMITING = 5      # obstacle ahead, speed limited, no braking yet
uint8 STATE_BRAKING = 6       # braking_required
uint8 STATE_CRITICAL = 7      # critical -> forced zero velocity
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
bool force_zero_velocity # final value passed to PositionSmoothing (includes yaw-align / emergency braking)
bool stop_confirmed      # |v_xy| <= CP_STOP_VEL

# Latches inside FlightTaskAuto
bool braking_latched     # _collision_braking_active
bool hold_requested      # a Hold request is pending / accepted / failed

uint8 HOLD_NONE = 0
uint8 HOLD_PENDING = 1  # DO_SET_MODE AUTO_LOITER sent, waiting for vehicle_command_ack
uint8 HOLD_ACCEPTED = 2
uint8 HOLD_FAILED = 3   # rejected / no ack after all attempts -> vehicle kept stopped in Mission
uint8 hold_request_state
uint8 hold_request_attempts
uint8 hold_ack_result       # last DO_SET_MODE ack result (vehicle_command_ack), 255 = none
uint16 hold_request_count   # total Hold commands sent by this task instance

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
float32 clear_duration   # [s] since the path became clear while latched (0 otherwise)
