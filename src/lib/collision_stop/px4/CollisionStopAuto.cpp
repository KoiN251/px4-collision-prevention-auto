/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file CollisionStopAuto.cpp
 */

#include "CollisionStopAuto.hpp"

#include <lib/geo/geo.h>
#include <systemlib/mavlink_log.h>
#include <uORB/topics/vehicle_status.h>

using namespace matrix;
using namespace collision_stop;
using namespace time_literals;

namespace
{
// Shorter travel / setpoint vectors carry no direction [m] or [m/s]
static constexpr float kMinTravelDirection = 0.1f;
// Above this measured speed the corridor along the actual motion is checked too (A12) [m/s]
static constexpr float kMinDriftCheckSpeed = 0.5f;
// Upper bound of the CP tilt angles, as in the parameter definitions [deg]
static constexpr float kMaxCpTiltDeg = 45.f;
} // namespace

CollisionStopAuto::CollisionStopAuto(ModuleParams *parent) :
	ModuleParams(parent)
{
}

void CollisionStopAuto::reset()
{
	_state_machine.reset();
}

void CollisionStopAuto::update(const Input &in, PositionSmoothing &smoothing, bool &force_zero_velocity)
{
	// Mission, Hold and RTL share FlightTaskAuto, so activate() does not run between them:
	// clear latches and pending requests on every mode change.
	if (in.nav_state != _last_nav_state) {
		_state_machine.reset();
		_last_nav_state = in.nav_state;
	}

	BrakeStateMachine::Config config{};
	config.resume_delay = static_cast<uint64_t>(math::max(_param_cp_resume_t.get(), 0.f) * 1e6f);
	_state_machine.setConfig(config);

	const hrt_abstime now = hrt_absolute_time();
	const bool is_mission = in.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	const bool enabled = _param_cp_auto_en.get() > 0 && _collision_prevention.is_active();

	_status = collision_stop_status_s{};
	_status.inactive_reason = !enabled ? collision_stop_status_s::INACTIVE_PARAM
				  : (!is_mission ? collision_stop_status_s::INACTIVE_NAV_STATE
				     : (!in.applicable_waypoint_type ? collision_stop_status_s::INACTIVE_WAYPOINT_TYPE
					: collision_stop_status_s::INACTIVE_NONE));

	BrakeStateMachine::Input sm_in{};
	sm_in.now = now;
	sm_in.active = enabled && is_mission && in.applicable_waypoint_type;

	// Acceleration limits from the CP tilt angles, never above the vehicle tilt limit (A11)
	const float max_tilt_deg = math::constrain(_param_mpc_tiltmax_air.get(), 0.f, kMaxCpTiltDeg);
	const float cp_normal_tilt = math::radians(math::constrain(_param_cp_max_angle.get(), 0.f, max_tilt_deg));
	const float cp_brake_tilt = math::radians(math::constrain(_param_cp_brake_angle.get(), 0.f, max_tilt_deg));
	const float normal_accel_xy = math::min(in.acc_hor, tanf(cp_normal_tilt) * CONSTANTS_ONE_G);
	const float brake_accel_xy = math::max(normal_accel_xy, tanf(cp_brake_tilt) * CONSTANTS_ONE_G);

	Vector2f travel_direction{};

	if (sm_in.active) {
		_collision_prevention.update();
		sm_in.data_present = _collision_prevention.obstacleDataPresent();

		if (in.velocity_setpoint.isAllFinite() && in.velocity_setpoint.longerThan(kMinTravelDirection)) {
			travel_direction = in.velocity_setpoint;

		} else if (in.position_setpoint.isAllFinite()) {
			travel_direction = in.position_setpoint - in.position;
		}

		sm_in.has_direction = travel_direction.isAllFinite() && travel_direction.longerThan(kMinTravelDirection);

		if (sm_in.data_present && sm_in.has_direction) {
			StopLimiterInput sl{};
			sl.travel_direction = travel_direction;
			sl.measured_velocity = in.velocity;
			sl.max_jerk = in.jerk;
			sl.max_braking_accel = brake_accel_xy;
			sl.min_distance_to_keep = _param_cp_dist.get();
			sl.sensor_delay = _collision_prevention.getSensorDelay();
			sl.path_half_width = math::max(_param_cp_path_w.get(), 0.f);
			sl.vehicle_yaw = _collision_prevention.vehicleYaw();
			sl.now = now;
			sl.data_present = true;
			sm_in.safe_velocity = stop_limiter::calculateSafeVelocity(_collision_prevention.obstacleMap(), sl);

			// A12: also check the corridor along the measured motion (drift, wind, corner cutting)
			// and keep the more restrictive result.
			if (in.velocity.longerThan(kMinDriftCheckSpeed)) {
				sl.travel_direction = in.velocity;
				const SafeVelocityResult drift = stop_limiter::calculateSafeVelocity(_collision_prevention.obstacleMap(), sl);

				const bool unknown_ahead = drift.unknown_ahead || sm_in.safe_velocity.unknown_ahead;

				if (drift.valid && (!sm_in.safe_velocity.valid || drift.critical
						    || drift.safe_velocity < sm_in.safe_velocity.safe_velocity)) {
					const bool critical = drift.critical || sm_in.safe_velocity.critical;
					sm_in.safe_velocity = drift;
					sm_in.safe_velocity.critical = critical;
				}

				sm_in.safe_velocity.unknown_ahead = unknown_ahead;
			}
		}
	}

	const BrakeStateMachine::Output out = _state_machine.step(sm_in);

	if (sm_in.active) {
		// A9: PX4 emergency braking (1 g) has priority over the CP acceleration limit.
		if (!in.emergency_braking) {
			smoothing.setMaxAccelerationXY(out.use_brake_accel ? brake_accel_xy : normal_accel_xy);
		}

		if (PX4_ISFINITE(out.velocity_limit)) {
			smoothing.setCruiseSpeed(math::min(in.mc_cruise_speed, out.velocity_limit));
			smoothing.setMaxVelocityXY(math::min(in.xy_vel_max, out.velocity_limit));
		}
	}

	_reportEvents(out);

	force_zero_velocity = force_zero_velocity || out.force_zero_velocity;

	// Debug status (P3): copies the decisions, never feeds back into control.
	_status.normal_accel_xy = sm_in.active ? normal_accel_xy : NAN;
	_status.brake_accel_xy = sm_in.active ? brake_accel_xy : NAN;
	_status.max_accel_xy = sm_in.active ? (out.use_brake_accel ? brake_accel_xy : normal_accel_xy) : NAN;
	_status.cruise_speed_limit = (sm_in.active && PX4_ISFINITE(out.velocity_limit))
				     ? math::min(in.mc_cruise_speed, out.velocity_limit) : NAN;
	_status.max_velocity_limit = (sm_in.active && PX4_ISFINITE(out.velocity_limit))
				     ? math::min(in.xy_vel_max, out.velocity_limit) : NAN;

	const SafeVelocityResult &sv = sm_in.safe_velocity;
	const Vector2f travel_unit = travel_direction.unit_or_zero();
	const bool sv_computed = sm_in.data_present && sm_in.has_direction;
	_status.obstacle_data_present = sm_in.data_present;
	_status.closest_distance = sm_in.active ? _collision_prevention.getClosestDistance() : NAN;
	_status.safe_velocity_valid = sv.valid;
	_status.braking_required = sv.braking_required;
	_status.critical = sv.critical;
	_status.unknown_ahead = sv_computed && sv.unknown_ahead;
	_status.safe_velocity = sv_computed ? sv.safe_velocity : NAN;
	_status.obstacle_distance = sv_computed ? sv.obstacle_distance : NAN;
	_status.stopping_distance = sv_computed ? sv.stopping_distance : NAN;
	_status.measured_velocity_parallel = sv_computed ? sv.measured_velocity_parallel : NAN;
	_status.obstacle_direction[0] = sv_computed ? sv.obstacle_direction(0) : NAN;
	_status.obstacle_direction[1] = sv_computed ? sv.obstacle_direction(1) : NAN;
	_status.travel_direction[0] = sv_computed ? travel_unit(0) : NAN;
	_status.travel_direction[1] = sv_computed ? travel_unit(1) : NAN;
	_publishStatus(in, out, force_zero_velocity);
}

void CollisionStopAuto::_publishStatus(const Input &in, const BrakeStateMachine::Output &out, bool force_zero_velocity)
{
	_status.state = static_cast<uint8_t>(out.state);
	_status.nav_state = in.nav_state;
	_status.waypoint_type = in.waypoint_type;
	_status.force_zero_velocity = force_zero_velocity;
	_status.velocity_xy = in.velocity.norm();
	_status.stopped = _state_machine.stopped();
	_status.stop_reason = static_cast<uint8_t>(_state_machine.stopReason());
	_status.stop_count = _state_machine.stopCount();
	_status.no_data_duration = out.no_data_duration;
	_status.clear_duration = out.clear_duration;
	_status.timestamp = hrt_absolute_time();
	_status_pub.publish(_status);
}

void CollisionStopAuto::_reportEvents(const BrakeStateMachine::Output &out)
{
	// Texts stay within one MAVLink STATUSTEXT (50 characters).
	if (out.stop_event) {
		switch (_state_machine.stopReason()) {
		case BrakeStateMachine::StopReason::NoData:
			mavlink_log_critical(&_mavlink_log_pub, "Collision Prevention: stopped, sensor data lost\t");
			break;

		case BrakeStateMachine::StopReason::UnknownAhead:
			mavlink_log_critical(&_mavlink_log_pub, "Collision Prevention: stopped, blind ahead\t");
			break;

		default:
			mavlink_log_critical(&_mavlink_log_pub, "Collision Prevention: stopped, obstacle ahead\t");
			break;
		}
	}

	if (out.resume_event) {
		mavlink_log_info(&_mavlink_log_pub, "Collision Prevention: path clear, resuming\t");
	}
}
