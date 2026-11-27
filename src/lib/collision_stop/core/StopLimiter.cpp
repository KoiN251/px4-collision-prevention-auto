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
 * @file StopLimiter.cpp
 */

#include "StopLimiter.hpp"

#include <float.h>
#include <mathlib/math/Limits.hpp>
#include <mathlib/math/TrajMath.hpp>

using namespace matrix;

namespace collision_stop
{
namespace stop_limiter
{

// Stopping distance reported for a return below the sensor minimum (any value <= 0 is critical) [m]
static constexpr float kTooCloseStoppingDistance = -1.f;
// Lower bound of the distance the unknown cone is computed from (keep distance 0 would give 90 deg) [m]
static constexpr float kMinUnknownConeDistance = 0.5f;

SafeVelocityResult calculateSafeVelocity(const ObstacleMap &map, const StopLimiterInput &in)
{
	SafeVelocityResult result{};

	const Vector2f travel_dir = in.travel_direction.unit_or_zero();

	// Reject invalid motion limits instead of producing an unsafe estimate.
	if (!in.data_present || !travel_dir.isAllFinite() || !travel_dir.longerThan(FLT_EPSILON)
	    || !in.measured_velocity.isAllFinite() || in.max_jerk <= FLT_EPSILON || in.max_braking_accel <= FLT_EPSILON) {
		return result;
	}

	// The clearance cannot be lower than the sensor minimum or the caller's minimum distance.
	// min_distance stays UINT16_MAX until a sensor header was merged: no sensor minimum known yet.
	const bool sensor_minimum_known = map.min_distance != UINT16_MAX;
	const float min_distance_m = sensor_minimum_known ? map.min_distance * 0.01f : 0.f;
	const float effective_min_distance_to_keep = math::max(min_distance_m, in.min_distance_to_keep);

	// Speed along the path: what has to be braked.
	const float velocity_along = math::max(0.f, in.measured_velocity.dot(travel_dir));

	// Cone in front of the vehicle in which an unknown bin hides the corridor: the corridor half width
	// seen from the keep distance, widened by half a bin. path_half_width = INFINITY gives the forward half.
	const float unknown_half_angle = atan2f(math::max(in.path_half_width, 0.f),
						math::max(effective_min_distance_to_keep, kMinUnknownConeDistance))
					 + math::radians(kBinSize * 0.5f);
	const float unknown_min_cos = cosf(math::min(unknown_half_angle, math::radians(90.f)));

	for (int i = 0; i < kBinCount; i++) {
		const uint16_t bin_distance_cm = map.distances[i];

		// Unknown bins carry no distance: they only flag the blind direction (A13).
		if (bin_distance_cm == kDistanceUnknown) {
			const float cos_unknown = travel_dir.dot(map.binDirection(i, in.vehicle_yaw));

			if (cos_unknown > FLT_EPSILON && cos_unknown >= unknown_min_cos) {
				result.unknown_ahead = true;
			}

			continue;
		}

		// Free bins (no return within the sensor range, incl. returns beyond CP_RANGE): no obstacle.
		if (map.data_maxranges[i] > 0 && bin_distance_cm >= map.data_maxranges[i]) {
			continue;
		}

		const Vector2f bin_direction = map.binDirection(i, in.vehicle_yaw);
		const float cos_angle = travel_dir.dot(bin_direction);

		// Anything below the sensor minimum in the forward half is critical (A4).
		const bool too_close = sensor_minimum_known && bin_distance_cm <= map.min_distance;
		float obstacle_distance = bin_distance_cm * 0.01f;
		float distance_along = 0.f;

		if (too_close) {
			if (cos_angle <= FLT_EPSILON) {
				continue;
			}

			obstacle_distance = math::min(obstacle_distance, min_distance_m);

		} else {
			// Only obstacles inside the swept corridor of the path matter (A3).
			distance_along = obstacle_distance * cos_angle;
			const float distance_lateral = obstacle_distance * sqrtf(math::max(0.f, 1.f - cos_angle * cos_angle));

			if (distance_along <= FLT_EPSILON || distance_lateral > in.path_half_width) {
				continue;
			}
		}

		// Distance travelled during the sensor / controller delay and the age of this bin.
		const uint64_t data_age = in.now > map.data_timestamps[i] ? in.now - map.data_timestamps[i] : 0;
		const float delay_distance = velocity_along * (in.sensor_delay + data_age * 1e-6f);

		const float stopping_distance = too_close ? kTooCloseStoppingDistance
						: distance_along - effective_min_distance_to_keep - delay_distance;

		const float max_velocity = stopping_distance > 0.f
					   ? math::trajectory::computeMaxSpeedFromDistance(in.max_jerk, in.max_braking_accel, stopping_distance, 0.f)
					   : 0.f;

		// Keep the most restrictive obstacle constraint.
		if (!result.valid || max_velocity < result.safe_velocity
		    || (max_velocity <= result.safe_velocity && stopping_distance < result.stopping_distance)) {
			result.valid = true;
			result.critical = stopping_distance <= 0.f;
			result.safe_velocity = max_velocity;
			result.obstacle_distance = obstacle_distance;
			result.stopping_distance = stopping_distance;
			result.measured_velocity_parallel = velocity_along;
			result.obstacle_direction = bin_direction;
			result.braking_required = velocity_along > max_velocity;
		}
	}

	return result;
}

} // namespace stop_limiter
} // namespace collision_stop
