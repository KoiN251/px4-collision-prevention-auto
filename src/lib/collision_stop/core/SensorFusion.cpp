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
 * @file SensorFusion.cpp
 */

#include "SensorFusion.hpp"
#include "ObstacleMath.hpp"

#include <float.h>
#include <px4_platform_common/defines.h>
#include <mathlib/math/Functions.hpp>
#include <mathlib/math/Limits.hpp>

using namespace matrix;

namespace collision_stop
{
namespace sensor_fusion
{

void mergeHeader(ObstacleMap &map, uint64_t timestamp, uint16_t min_distance_cm, uint16_t max_distance_cm)
{
	map.timestamp = math::max(map.timestamp, timestamp);
	map.max_distance = math::max(map.max_distance, max_distance_cm);
	map.min_distance = math::min(map.min_distance, min_distance_cm);
}

bool enterData(const ObstacleMap &map, int map_index, float sensor_range, float sensor_reading)
{
	// Use data from this sensor if:
	// 1. in range, the bin already holds a real return from a sensor with the same or a longer range
	// 2. in range, and the last reading was out of range
	// 3. out of range, the last reading was too, and this sensor has the longest range
	// 4. out of range, the last reading was a real return from the same sensor

	const uint16_t sensor_range_cm = static_cast<uint16_t>(100.0f * sensor_range + 0.5f);
	const uint16_t bin = map.distances[map_index];
	const uint16_t bin_range = map.data_maxranges[map_index];

	if (sensor_reading < sensor_range) {
		if ((bin < bin_range && sensor_range_cm <= bin_range) || bin >= bin_range) {
			return true;
		}

	} else {
		if ((bin >= bin_range && sensor_range_cm >= bin_range)
		    || (bin < bin_range && sensor_range_cm == bin_range)) {
			return true;
		}
	}

	return false;
}

static void writeBin(ObstacleMap &map, int i, uint16_t distance_cm, uint16_t max_range_cm)
{
	map.distances[i] = distance_cm;
	map.data_timestamps[i] = map.timestamp;
	map.data_maxranges[i] = max_range_cm;
	map.data_fov[i] = true;
}

static bool intervalsOverlap(float first_lower, float first_upper, float second_lower, float second_upper)
{
	auto linear_overlap = [](float lower_a, float upper_a, float lower_b, float upper_b) {
		constexpr float angle_overlap_epsilon = 1e-3f;
		return lower_a < upper_b - angle_overlap_epsilon && upper_a > lower_b + angle_overlap_epsilon;
	};

	if (first_lower <= first_upper) {
		if (second_lower <= second_upper) {
			return linear_overlap(first_lower, first_upper, second_lower, second_upper);
		}

		return linear_overlap(first_lower, first_upper, second_lower, 360.f)
		       || linear_overlap(first_lower, first_upper, 0.f, second_upper);
	}

	if (second_lower <= second_upper) {
		return linear_overlap(first_lower, 360.f, second_lower, second_upper)
		       || linear_overlap(0.f, first_upper, second_lower, second_upper);
	}

	return linear_overlap(first_lower, 360.f, second_lower, 360.f)
	       || linear_overlap(first_lower, 360.f, 0.f, second_upper)
	       || linear_overlap(0.f, first_upper, second_lower, 360.f)
	       || linear_overlap(0.f, first_upper, 0.f, second_upper);
}

static void addWorldFrameScan(ObstacleMap &map, const ObstacleScan &obstacle, float vehicle_yaw)
{
	// Obstacle message in local_origin frame (north aligned): last ray wins (D4, unused frame).
	const float vehicle_orientation_deg = math::degrees(vehicle_yaw);

	for (int i = 0; i < kBinCount; i++) {
		for (int j = 0; (j < 360 / obstacle.increment) && (j < kBinCount); j++) {
			float bin_lower_angle = ObstacleMath::get_lower_bound_angle(i, map.increment, map.angle_offset);
			float bin_upper_angle = ObstacleMath::get_lower_bound_angle(i + 1, map.increment, map.angle_offset);
			float msg_lower_angle = ObstacleMath::get_lower_bound_angle(j, obstacle.increment,
						obstacle.angle_offset - vehicle_orientation_deg);
			float msg_upper_angle = ObstacleMath::get_lower_bound_angle(j + 1, obstacle.increment,
						obstacle.angle_offset - vehicle_orientation_deg);

			// if a bin stretches over the 0/360 degree line, adjust the angles
			if (bin_lower_angle > bin_upper_angle) {
				bin_lower_angle -= 360;
			}

			if (msg_lower_angle > msg_upper_angle) {
				msg_lower_angle -= 360;
			}

			const bool overlap = (msg_lower_angle > bin_lower_angle && msg_lower_angle < bin_upper_angle)
					     || (msg_upper_angle > bin_lower_angle && msg_upper_angle < bin_upper_angle)
					     || (msg_lower_angle <= bin_lower_angle && msg_upper_angle >= bin_upper_angle)
					     || (msg_lower_angle >= bin_lower_angle && msg_upper_angle <= bin_upper_angle);

			if (overlap && obstacle.distances[j] != UINT16_MAX
			    && enterData(map, i, obstacle.max_distance * 0.01f, obstacle.distances[j] * 0.01f)) {
				writeBin(map, i, obstacle.distances[j], obstacle.max_distance);
			}
		}
	}
}

static ScanResult addBodyFrameScan(ObstacleMap &map, const ObstacleScan &obstacle, float vehicle_yaw,
				   const Quatf &vehicle_attitude)
{
	// Project each sector boundary with the full attitude, then keep every overlapping map sector.
	if (!PX4_ISFINITE(obstacle.increment) || obstacle.increment <= FLT_EPSILON) {
		return ScanResult::InvalidResolution;
	}

	const float source_bin_count_float = 360.f / obstacle.increment;
	const int source_bin_count = static_cast<int>(roundf(source_bin_count_float));

	if (source_bin_count < 1 || source_bin_count > kBinCount
	    || fabsf(source_bin_count_float - static_cast<float>(source_bin_count)) > 1e-3f) {
		return ScanResult::UnsupportedResolution;
	}

	uint16_t projected_distances[kBinCount] {};
	bool projected_data[kBinCount] {};

	// Several rays can overlap one map bin after tilt projection: keep the closest reading
	// of this scan before applying the cross-sensor priority of enterData().
	auto add_projected_candidate = [&](int map_index, uint16_t distance) {
		if (!projected_data[map_index]) {
			projected_distances[map_index] = distance;
			projected_data[map_index] = true;
			return;
		}

		const bool current_is_clear = projected_distances[map_index] >= obstacle.max_distance;
		const bool candidate_is_clear = distance >= obstacle.max_distance;

		if (!candidate_is_clear || current_is_clear) {
			projected_distances[map_index] = math::min(projected_distances[map_index], distance);
		}
	};

	for (int j = 0; j < source_bin_count; j++) {
		if (obstacle.distances[j] == UINT16_MAX) {
			continue;
		}

		const float ray_center_angle_body = math::radians(obstacle.angle_offset + j * obstacle.increment);
		const float ray_lower_angle_body = math::radians(obstacle.angle_offset + j * obstacle.increment
						   - obstacle.increment * 0.5f);
		const float ray_upper_angle_body = math::radians(obstacle.angle_offset + j * obstacle.increment
						   + obstacle.increment * 0.5f);
		float horizontal_center_angle_body = 0.f;
		float horizontal_lower_angle_body = 0.f;
		float horizontal_upper_angle_body = 0.f;
		float horizontal_scale = 1.f;
		float horizontal_lower_scale = 1.f;
		float horizontal_upper_scale = 1.f;

		const bool projection_valid =
			ObstacleMath::project_ray_on_horizontal_plane(ray_center_angle_body, vehicle_attitude, vehicle_yaw,
					horizontal_center_angle_body, horizontal_scale)
			&& ObstacleMath::project_ray_on_horizontal_plane(ray_lower_angle_body, vehicle_attitude, vehicle_yaw,
					horizontal_lower_angle_body, horizontal_lower_scale)
			&& ObstacleMath::project_ray_on_horizontal_plane(ray_upper_angle_body, vehicle_attitude, vehicle_yaw,
					horizontal_upper_angle_body, horizontal_upper_scale);

		const bool in_range_reading = obstacle.distances[j] > obstacle.min_distance
					      && obstacle.distances[j] < obstacle.max_distance;

		if (!projection_valid) {
			// Keep zero and out-of-range sentinels; drop in-range data (horizontal distance unknown).
			if (in_range_reading) {
				continue;
			}

			horizontal_lower_angle_body = matrix::wrap_pi(ray_lower_angle_body);
			horizontal_upper_angle_body = matrix::wrap_pi(ray_upper_angle_body);
			horizontal_scale = 1.f;
		}

		const float msg_lower_angle = ObstacleMath::wrap_360(math::degrees(horizontal_lower_angle_body) - map.angle_offset);
		const float msg_upper_angle = ObstacleMath::wrap_360(math::degrees(horizontal_upper_angle_body) - map.angle_offset);
		uint16_t corrected_distance = obstacle.distances[j];

		// Only finite in-range returns are slant ranges that need projection.
		if (in_range_reading) {
			const float conservative_horizontal_scale = math::min(horizontal_scale,
					math::min(horizontal_lower_scale, horizontal_upper_scale));
			corrected_distance = static_cast<uint16_t>(roundf(obstacle.distances[j] * conservative_horizontal_scale));
		}

		for (int i = 0; i < kBinCount; i++) {
			const float bin_lower_angle = ObstacleMath::get_lower_bound_angle(i, map.increment, map.angle_offset);
			const float bin_upper_angle = ObstacleMath::get_lower_bound_angle(i + 1, map.increment, map.angle_offset);

			if (intervalsOverlap(msg_lower_angle, msg_upper_angle, bin_lower_angle, bin_upper_angle)) {
				add_projected_candidate(i, corrected_distance);
			}
		}
	}

	for (int i = 0; i < kBinCount; i++) {
		if (projected_data[i] && enterData(map, i, obstacle.max_distance * 0.01f, projected_distances[i] * 0.01f)) {
			writeBin(map, i, projected_distances[i], obstacle.max_distance);
		}
	}

	return ScanResult::Ok;
}

ScanResult addObstacleScan(ObstacleMap &map, const ObstacleScan &scan, float vehicle_yaw, const Quatf &vehicle_attitude)
{
	if (scan.frame == kFrameGlobal || scan.frame == kFrameLocalNed) {
		addWorldFrameScan(map, scan, vehicle_yaw);
		return ScanResult::Ok;
	}

	if (scan.frame == kFrameBodyFrd) {
		return addBodyFrameScan(map, scan, vehicle_yaw, vehicle_attitude);
	}

	return ScanResult::UnsupportedFrame;
}

void addRangeReading(ObstacleMap &map, const RangeReading &reading, const Quatf &vehicle_attitude)
{
	// clamp at maximum sensor range
	float distance_reading = math::min(reading.current_distance, reading.max_distance);

	// negative values indicate out of range but valid measurements.
	if (fabsf(reading.current_distance - -1.f) < FLT_EPSILON && reading.signal_quality == 0) {
		distance_reading = reading.max_distance;
	}

	// discard values below min range
	if (distance_reading > reading.min_distance) {
		const float sensor_yaw_body_rad = ObstacleMath::sensor_orientation_to_yaw_offset(
				static_cast<ObstacleMath::SensorOrientation>(reading.orientation), reading.q);
		const float sensor_yaw_body_deg = math::degrees(wrap_2pi(sensor_yaw_body_rad));

		// field of view boundary bin indices
		const int lower_bound = (int)round((sensor_yaw_body_deg - math::degrees(reading.h_fov / 2.0f)) / kBinSize);
		const int upper_bound = (int)round((sensor_yaw_body_deg + math::degrees(reading.h_fov / 2.0f)) / kBinSize);

		if (distance_reading < reading.max_distance) {
			ObstacleMath::project_distance_on_horizontal_plane(distance_reading, sensor_yaw_body_rad, vehicle_attitude);
		}

		const uint16_t sensor_range = static_cast<uint16_t>(100.0f * reading.max_distance + 0.5f);

		for (int bin = lower_bound; bin <= upper_bound; ++bin) {
			const int wrapped_bin = ObstacleMath::wrap_bin(bin, kBinCount);

			if (enterData(map, wrapped_bin, reading.max_distance, distance_reading)) {
				writeBin(map, wrapped_bin, static_cast<uint16_t>(100.0f * distance_reading + 0.5f), sensor_range);
			}
		}
	}
}

ObstacleSummary refresh(ObstacleMap &map, uint64_t now, float cp_range_m, float vehicle_yaw)
{
	ObstacleSummary summary{};
	summary.closest_direction.setZero();

	const float cp_range_cm = math::constrain(cp_range_m, 3.f, 30.f) * 100.f;

	for (int i = 0; i < kBinCount; i++) {
		// expire the bin (a timestamp slightly ahead of now is not stale)
		if (now > map.data_timestamps[i] && now - map.data_timestamps[i] > kRangeStreamTimeoutUs) {
			map.distances[i] = kDistanceUnknown;
		}

		// CP_RANGE: a real return beyond the considered range is treated as free space
		// (same encoding as "no return": distance >= the sensor max range of the bin).
		if (map.distances[i] != kDistanceUnknown && map.distances[i] > cp_range_cm
		    && map.distances[i] < map.data_maxranges[i]) {
			map.distances[i] = map.data_maxranges[i];
		}

		const uint16_t bin_distance = map.distances[i];

		const bool map_fresh = now <= map.timestamp || now - map.timestamp < kRangeStreamTimeoutUs;

		if (bin_distance < kDistanceUnknown && map_fresh) {
			summary.data_present = true;
		}

		if (bin_distance * 0.01f < summary.closest_distance) {
			summary.closest_distance = bin_distance * 0.01f;
			summary.closest_direction = map.binDirection(i, vehicle_yaw);
		}
	}

	return summary;
}

} // namespace sensor_fusion
} // namespace collision_stop
