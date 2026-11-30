/****************************************************************************
 *
 *   Copyright (c) 2018-2024 PX4 Development Team. All rights reserved.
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
 * @file CollisionPrevention.cpp
 * CollisionPrevention controller.
 *
 */

#include "CollisionPrevention.hpp"
#include <lib/collision_stop/core/ObstacleMath.hpp>
#include <px4_platform_common/events.h>

using namespace matrix;
using namespace collision_stop;

CollisionPrevention::CollisionPrevention(ModuleParams *parent) :
	ModuleParams(parent)
{
	// internal obstacle map: BODY_FRD, 72 bins of 5 deg, all unknown (see collision_stop::ObstacleMap)
}

hrt_abstime CollisionPrevention::getTime()
{
	return hrt_absolute_time();
}

hrt_abstime CollisionPrevention::getElapsedTime(const hrt_abstime *ptr)
{
	return hrt_absolute_time() - *ptr;
}

bool CollisionPrevention::is_active()
{
	bool activated = _param_cp_dist.get() > 0;

	if (activated && !_was_active) {
		_time_activated = getTime();
	}

	_was_active = activated;
	return activated;
}

void CollisionPrevention::modifySetpoint(Vector2f &setpoint_accel, const Vector2f &setpoint_vel)
{
	//calculate movement constraints based on range data
	const Vector2f original_setpoint = setpoint_accel;

	update();

	_calculateConstrainedSetpoint(setpoint_accel, setpoint_vel);

	// publish constraints
	collision_constraints_s	constraints{};
	original_setpoint.copyTo(constraints.original_setpoint);
	setpoint_accel.copyTo(constraints.adapted_setpoint);
	constraints.timestamp = getTime();
	_constraints_pub.publish(constraints);
}

void CollisionPrevention::update()
{
	// Cache the latest attitude so BODY_FRD obstacle rays can be projected onto
	// the horizontal plane using a time-aligned vehicle orientation.
	if (_vehicle_attitude_sub.updated()) {
		vehicle_attitude_s vehicle_attitude;

		if (_vehicle_attitude_sub.copy(&vehicle_attitude)) {
			_vehicle_attitude = Quatf(vehicle_attitude.q);
			_vehicle_attitude_timestamp = vehicle_attitude.timestamp;
			_vehicle_yaw = Eulerf(_vehicle_attitude).psi();
		}
	}

	_updateObstacleMap();
	_updateObstacleData();
}

float CollisionPrevention::getDistanceInDirection(const Vector2f &direction)
{
	return _getObstacleDistance(direction);
}

CollisionPrevention::SafeVelocityResult CollisionPrevention::calculateSafeVelocity(
	const Vector2f &travel_direction, const Vector2f &measured_velocity, float max_jerk, float max_braking_accel)
{
	return calculateSafeVelocity(travel_direction, measured_velocity, max_jerk, max_braking_accel, _param_cp_dist.get());
}

CollisionPrevention::SafeVelocityResult CollisionPrevention::calculateSafeVelocity(
	const Vector2f &travel_direction, const Vector2f &measured_velocity, float max_jerk, float max_braking_accel,
	float min_distance_to_keep, float path_half_width)
{
	StopLimiterInput in{};
	in.travel_direction = travel_direction;
	in.measured_velocity = measured_velocity;
	in.max_jerk = max_jerk;
	in.max_braking_accel = max_braking_accel;
	in.min_distance_to_keep = min_distance_to_keep;
	in.sensor_delay = _param_cp_delay.get();
	in.path_half_width = path_half_width;
	in.vehicle_yaw = _vehicle_yaw;
	in.now = getTime();
	in.data_present = _obstacle_data_present;
	return stop_limiter::calculateSafeVelocity(_obstacle_map_body_frame, in);
}

void CollisionPrevention::_updateObstacleMap()
{
	// add distance sensor data
	for (auto &dist_sens_sub : _distance_sensor_subs) {
		distance_sensor_s distance_sensor;

		if (dist_sens_sub.update(&distance_sensor)) {
			// consider only instances with valid data and orientations useful for collision prevention
			if ((getElapsedTime(&distance_sensor.timestamp) < RANGE_STREAM_TIMEOUT_US) &&
			    (distance_sensor.orientation != distance_sensor_s::ROTATION_DOWNWARD_FACING) &&
			    (distance_sensor.orientation != distance_sensor_s::ROTATION_UPWARD_FACING)) {

				// update message description
				sensor_fusion::mergeHeader(_obstacle_map_body_frame, distance_sensor.timestamp,
							   (uint16_t)(distance_sensor.min_distance * 100.0f), (uint16_t)(distance_sensor.max_distance * 100.0f));

				_addDistanceSensorData(distance_sensor, _vehicle_attitude);
			}
		}
	}

	// add obstacle distance data
	// #13: a CollisionPrevention created on a task / mode switch starts with an empty map, and
	// SubscriptionData already copied the last scan in its constructor, so update() stays false
	// until the next scan. Use that last scan right away (freshness is checked below).
	const bool first_update = !_initial_scan_checked;
	_initial_scan_checked = true;

	if (_sub_obstacle_distance.update() || (first_update && _sub_obstacle_distance.get().timestamp != 0)) {
		const obstacle_distance_s &obstacle_distance = _sub_obstacle_distance.get();

		// Merge obstacle data only while the message is fresh and has a valid resolution.
		if (getElapsedTime(&obstacle_distance.timestamp) < RANGE_STREAM_TIMEOUT_US && obstacle_distance.increment > 0.f) {
			//update message description
			sensor_fusion::mergeHeader(_obstacle_map_body_frame, obstacle_distance.timestamp,
						   obstacle_distance.min_distance, obstacle_distance.max_distance);
			// Do not use an old attitude to rotate a current scan. An invalid or
			// unaligned attitude is passed as a zero quaternion and handled below.
			const hrt_abstime attitude_timestamp_delta =
				_vehicle_attitude_timestamp > obstacle_distance.timestamp
				? _vehicle_attitude_timestamp - obstacle_distance.timestamp
				: obstacle_distance.timestamp - _vehicle_attitude_timestamp;
			const bool attitude_time_aligned = _vehicle_attitude_timestamp != 0
							   && attitude_timestamp_delta <= 100_ms;
			const Quatf attitude_for_projection = attitude_time_aligned ? _vehicle_attitude : Quatf(0.f, 0.f, 0.f, 0.f);
			_addObstacleSensorData(obstacle_distance, _vehicle_yaw, attitude_for_projection);
		}
	}

	// Publish the fused map after all sensor sources have been merged (nothing merged yet: skip).
	if (_obstacle_map_body_frame.timestamp == 0) {
		return;
	}

	obstacle_distance_s fused{};
	fused.timestamp = _obstacle_map_body_frame.timestamp;
	fused.frame = _obstacle_map_body_frame.frame;
	fused.increment = _obstacle_map_body_frame.increment;
	fused.angle_offset = _obstacle_map_body_frame.angle_offset;
	fused.min_distance = _obstacle_map_body_frame.min_distance;
	fused.max_distance = _obstacle_map_body_frame.max_distance;
	memcpy(fused.distances, _obstacle_map_body_frame.distances, sizeof(fused.distances));
	_obstacle_distance_fused_pub.publish(fused);
}

void CollisionPrevention::_updateObstacleData()
{
	const ObstacleSummary summary = sensor_fusion::refresh(_obstacle_map_body_frame, getTime(), _param_cp_range.get(),
					_vehicle_yaw);
	_obstacle_data_present = summary.data_present;
	_closest_dist = summary.closest_distance;
	_closest_dist_dir = summary.closest_direction;
}

void CollisionPrevention::_calculateConstrainedSetpoint(Vector2f &setpoint_accel, const Vector2f &setpoint_vel)
{
	const float setpoint_length = setpoint_accel.norm();
	_min_dist_to_keep = math::max(_obstacle_map_body_frame.min_distance / 100.0f, _param_cp_dist.get());

	const hrt_abstime now = getTime();
// check if the stick is deflected, if not, we don't need to constrain the setpoint
	const bool is_stick_deflected = setpoint_length > 0.001f;

	if (_obstacle_data_present && is_stick_deflected) {

		_transformSetpoint(setpoint_accel);

		float vel_comp_accel = INFINITY;
		Vector2f vel_comp_accel_dir{};

		_getVelocityCompensationAcceleration(_vehicle_yaw, setpoint_vel, now,
						     vel_comp_accel, vel_comp_accel_dir);

		Vector2f constr_accel_setpoint{};

		if (_checkSetpointDirectionFeasability()) {
			constr_accel_setpoint = _constrainAccelerationSetpoint(setpoint_length);
		}

		// #9 / M3: no usable bin leaves vel_comp_accel at INFINITY with a zero direction (inf * 0 = NaN)
		if (!PX4_ISFINITE(vel_comp_accel)) {
			vel_comp_accel = 0.f;
		}

		setpoint_accel = constr_accel_setpoint + vel_comp_accel * vel_comp_accel_dir;

	} else if (!_obstacle_data_present) {
		// allow no movement
		setpoint_accel.setZero();

		// if distance data is stale, switch to Loiter
		if (getElapsedTime(&_last_timeout_warning) > 1_s && getElapsedTime(&_time_activated) > 1_s) {
			if ((now - _obstacle_map_body_frame.timestamp) > TIMEOUT_HOLD_US &&
			    getElapsedTime(&_time_activated) > TIMEOUT_HOLD_US) {
				_publishVehicleCmdDoLoiter();
			}

// add a warning to the log and event system, but only once per second
			PX4_WARN("No obstacle data, not moving...");
			mavlink_log_critical(&_mavlink_log_pub, "Collision Prevention: no distance sensor data!\t");
			_last_timeout_warning = now;
		}
	}
}

void CollisionPrevention::_addObstacleSensorData(const obstacle_distance_s &obstacle, const float vehicle_yaw,
		const Quatf &vehicle_attitude)
{
	ObstacleScan scan{};
	scan.timestamp = obstacle.timestamp;
	scan.frame = obstacle.frame;
	scan.increment = obstacle.increment;
	scan.angle_offset = obstacle.angle_offset;
	scan.min_distance = obstacle.min_distance;
	scan.max_distance = obstacle.max_distance;
	memcpy(scan.distances, obstacle.distances, sizeof(scan.distances));

	_reportScanResult(sensor_fusion::addObstacleScan(_obstacle_map_body_frame, scan, vehicle_yaw, vehicle_attitude),
			  obstacle.frame);
}

void CollisionPrevention::_reportScanResult(ScanResult result, uint8_t frame)
{
	switch (result) {
	case ScanResult::Ok:
		break;

	case ScanResult::InvalidResolution:
		mavlink_log_critical(&_mavlink_log_pub, "Obstacle BODY_FRD resolution invalid\t");
		break;

	case ScanResult::UnsupportedResolution:
		mavlink_log_critical(&_mavlink_log_pub, "Obstacle BODY_FRD resolution unsupported\t");
		break;

	case ScanResult::UnsupportedFrame:
		mavlink_log_critical(&_mavlink_log_pub, "Obstacle message received in unsupported frame %i\t", frame);
		events::send<uint8_t>(events::ID("col_prev_unsup_frame"), events::Log::Error,
				      "Obstacle message received in unsupported frame {1}", frame);
		break;
	}
}

bool
CollisionPrevention::_enterData(int map_index, float sensor_range, float sensor_reading)
{
	return sensor_fusion::enterData(_obstacle_map_body_frame, map_index, sensor_range, sensor_reading);
}

bool
CollisionPrevention::_checkSetpointDirectionFeasability()
{
	bool setpoint_feasible = true;

	for (int i = 0; i < BIN_COUNT; i++) {
		// check if our setpoint is either pointing in a direction where data exists, or if not, wether we are allowed to go where there is no data
		if ((_obstacle_map_body_frame.distances[i] == UINT16_MAX && i == _setpoint_index) && (!_param_cp_go_no_data.get()
				|| (_param_cp_go_no_data.get() && _obstacle_map_body_frame.data_fov[i]))) {
			setpoint_feasible =  false;

		}
	}

	return setpoint_feasible;
}

void
CollisionPrevention::_transformSetpoint(const Vector2f &setpoint)
{
	const float sp_angle_body_frame = atan2f(setpoint(1), setpoint(0)) - _vehicle_yaw;
	const float sp_angle_with_offset_deg = ObstacleMath::wrap_360(math::degrees(sp_angle_body_frame) -
					       _obstacle_map_body_frame.angle_offset);
	_setpoint_index = floor(sp_angle_with_offset_deg / BIN_SIZE);
	// change setpoint direction slightly (max by _param_cp_guide_ang degrees) to help guide through narrow gaps
	_setpoint_dir = setpoint.unit_or_zero();
	_adaptSetpointDirection(_setpoint_dir, _setpoint_index, _vehicle_yaw);
}

void
CollisionPrevention::_addDistanceSensorData(distance_sensor_s &distance_sensor, const Quatf &vehicle_attitude)
{
	RangeReading reading{};
	reading.timestamp = distance_sensor.timestamp;
	reading.current_distance = distance_sensor.current_distance;
	reading.min_distance = distance_sensor.min_distance;
	reading.max_distance = distance_sensor.max_distance;
	reading.h_fov = distance_sensor.h_fov;
	memcpy(reading.q, distance_sensor.q, sizeof(reading.q));
	reading.orientation = distance_sensor.orientation;
	reading.signal_quality = distance_sensor.signal_quality;
	sensor_fusion::addRangeReading(_obstacle_map_body_frame, reading, vehicle_attitude);
}

void
CollisionPrevention::_adaptSetpointDirection(Vector2f &setpoint_dir, int &setpoint_index, float vehicle_yaw_angle_rad)
{
	const int guidance_bins = floor(_param_cp_guide_ang.get() / BIN_SIZE);
	const int sp_index_original = setpoint_index;
	float best_cost = 9999.f;
	int new_sp_index = setpoint_index;

	for (int i = sp_index_original - guidance_bins; i <= sp_index_original + guidance_bins; i++) {

		// apply moving average filter to the distance array to be able to center in larger gaps
		const int filter_size = 1;
		float mean_dist = 0;

		for (int j = i - filter_size; j <= i + filter_size; j++) {
			int bin = ObstacleMath::wrap_bin(j, BIN_COUNT);

			if (_obstacle_map_body_frame.distances[bin] == UINT16_MAX) {
				mean_dist += _param_cp_dist.get() * 100.f;

			} else {
				mean_dist += _obstacle_map_body_frame.distances[bin];
			}
		}

		const int bin = ObstacleMath::wrap_bin(i, BIN_COUNT);
		mean_dist = mean_dist / (2.f * filter_size + 1.f);
		const float deviation_cost = _param_cp_dist.get() * 50.f * abs(i - sp_index_original);
		const float bin_cost = deviation_cost - mean_dist - _obstacle_map_body_frame.distances[bin];

		if (bin_cost < best_cost && _obstacle_map_body_frame.distances[bin] != UINT16_MAX) {
			best_cost = bin_cost;
			new_sp_index = bin;
		}
	}

	//only change setpoint direction if it was moved to a different bin
	if (new_sp_index != setpoint_index) {
		float angle = math::radians((float)new_sp_index * BIN_SIZE + _obstacle_map_body_frame.angle_offset);
		angle = wrap_2pi(vehicle_yaw_angle_rad + angle);
		setpoint_dir = {cosf(angle), sinf(angle)};
		setpoint_index = new_sp_index;
	}
}

float CollisionPrevention::_getObstacleDistance(const Vector2f &direction)
{
	float obstacle_distance = 0.f;
	const float direction_norm = direction.norm();

	if (direction_norm > FLT_EPSILON) {
		Vector2f dir = direction / direction_norm;
		const float sp_angle_body_frame = atan2f(dir(1), dir(0)) - _vehicle_yaw;
		const float sp_angle_with_offset_deg =
			ObstacleMath::wrap_360(math::degrees(sp_angle_body_frame) - _obstacle_map_body_frame.angle_offset);

		const int dir_index = ObstacleMath::get_bin_at_angle(BIN_SIZE, sp_angle_with_offset_deg);
		obstacle_distance   = _obstacle_map_body_frame.distances[dir_index] * 0.01f;
	}

	return obstacle_distance;
}

Vector2f
CollisionPrevention::_constrainAccelerationSetpoint(const float &setpoint_length)
{
	Vector2f new_setpoint{};
	const Vector2f normal_component = _closest_dist_dir * (_setpoint_dir.dot(_closest_dist_dir));
	const Vector2f tangential_component = _setpoint_dir - normal_component;

	const float normal_scale = _getScale(_closest_dist);


	const float closest_dist_tangential = _getObstacleDistance(tangential_component);
	const float tangential_scale = _getScale(closest_dist_tangential);


	// only scale accelerations towards the obstacle
	if (_closest_dist_dir.dot(_setpoint_dir) > 0) {
		new_setpoint = (tangential_component * tangential_scale + normal_component * normal_scale) * setpoint_length;

	} else {
		new_setpoint = _setpoint_dir * setpoint_length;
	}

	return new_setpoint;
}

float
CollisionPrevention::_getScale(const float &reference_distance)
{
	float scale = (reference_distance - _min_dist_to_keep);
	const float scale_distance = math::max(_min_dist_to_keep, _param_mpc_vel_manual.get() / _param_mpc_xy_p.get());

	// if scale is positive, square it and scale it with the scale_distance
	scale = scale > 0 ? powf(scale / scale_distance, 2) : scale;
	scale = math::min(scale, 1.0f);
	return scale;
}

void CollisionPrevention::_getVelocityCompensationAcceleration(const float vehicle_yaw_angle_rad,
		const Vector2f &setpoint_vel,
		const hrt_abstime now, float &vel_comp_accel, Vector2f &vel_comp_accel_dir)
{
	for (int i = 0; i < BIN_COUNT; i++) {
		const float max_range = _obstacle_map_body_frame.data_maxranges[i] * 0.01f;

		// get the vector pointing into the direction of current bin
		float bin_angle = wrap_2pi(vehicle_yaw_angle_rad
					   + math::radians((float)i * BIN_SIZE + _obstacle_map_body_frame.angle_offset));

		const Vector2f bin_direction = { cosf(bin_angle), sinf(bin_angle) };
		float bin_distance = _obstacle_map_body_frame.distances[i];

		// M1: a return at or below the sensor minimum range (encoded as 0) is an obstacle already inside the
		// minimum range, so it is braked on like an obstacle at 0 m. Bins without a return (unknown) are skipped.
		if (bin_distance < UINT16_MAX) {
			const bool too_close = _obstacle_map_body_frame.min_distance != UINT16_MAX
					       && bin_distance <= _obstacle_map_body_frame.min_distance;
			const float distance = too_close ? 0.f : bin_distance * 0.01f;

			// Assume current velocity is sufficiently close to the setpoint velocity, this breaks down if flying high
			// acceleration maneuvers
			const float curr_vel_parallel = math::max(0.f, setpoint_vel.dot(bin_direction));
			float delay_distance = curr_vel_parallel * _param_cp_delay.get();

			const hrt_abstime data_age = now - _obstacle_map_body_frame.data_timestamps[i];

			if (distance < max_range) {
				delay_distance += curr_vel_parallel * (data_age * 1e-6f);
			}

			const float stop_distance = distance - _min_dist_to_keep - delay_distance;

			float curr_acc_vel_constraint;

			if (stop_distance >= 0.f) {
				const float max_vel = math::trajectory::computeMaxSpeedFromDistance(_param_mpc_jerk_max.get(),
						      _param_mpc_acc_hor.get(), stop_distance, 0.f);
				curr_acc_vel_constraint = _param_mpc_xy_vel_p_acc.get() * math::min(max_vel - curr_vel_parallel, 0.f);

			} else {
				curr_acc_vel_constraint = -1.f * _param_mpc_xy_vel_p_acc.get() * curr_vel_parallel;
			}

			if (curr_acc_vel_constraint < vel_comp_accel) {
				vel_comp_accel = curr_acc_vel_constraint;
				vel_comp_accel_dir = bin_direction;
			}
		}
	}
}

void CollisionPrevention::_publishVehicleCmdDoLoiter()
{
	vehicle_command_s command{};
	command.command = vehicle_command_s::VEHICLE_CMD_DO_SET_MODE;
	command.param1 = 1.f; // base mode VEHICLE_MODE_FLAG_CUSTOM_MODE_ENABLED
	command.param2 = (float)PX4_CUSTOM_MAIN_MODE_AUTO;
	command.param3 = (float)PX4_CUSTOM_SUB_MODE_AUTO_LOITER;
	command.target_system = 1;
	command.target_component = 1;
	command.source_system = 1;
	command.source_component = 1;
	command.confirmation = false;
	command.from_external = false;
	command.timestamp = getTime();
	_vehicle_command_pub.publish(command);
}
