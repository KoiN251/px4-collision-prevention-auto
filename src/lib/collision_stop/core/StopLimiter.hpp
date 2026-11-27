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
 * @file StopLimiter.hpp
 *
 * Obstacle map + travel direction + measured velocity -> highest speed along the travel
 * direction that still stops CP_DIST in front of every relevant obstacle.
 * Pure function, no uORB, time passed in.
 *
 * Relevant obstacle = a real return (not free, not unknown) inside the corridor swept by the
 * vehicle: ahead of it (along > 0) and at most path_half_width from the travel line (CP_PATH_W).
 * Its distance is measured along the path, so the vehicle stops when CP_DIST remains along
 * the path. A return below the sensor minimum in the forward half is critical.
 *
 * Unknown bins (no data, expired or outside the sensor field of view) carry no distance, so they
 * do not limit the speed; instead unknown_ahead reports an unknown bin inside the cone the corridor
 * covers in front of the vehicle (half angle atan(path_half_width / keep distance) + half a bin).
 */

#pragma once

#include "ObstacleMap.hpp"

namespace collision_stop
{

struct SafeVelocityResult {
	bool valid{false};            ///< at least one relevant obstacle in the corridor
	bool braking_required{false}; ///< measured speed towards the limiting bin exceeds what it allows
	bool critical{false};         ///< no stopping distance left (inside CP_DIST + delay margin)
	bool unknown_ahead{false};    ///< an unknown bin lies in the travel direction (blind there)
	float safe_velocity{INFINITY};      ///< [m/s] along the travel direction
	float obstacle_distance{INFINITY};  ///< [m] limiting bin
	float stopping_distance{INFINITY};  ///< [m] distance left for braking
	float measured_velocity_parallel{0.f}; ///< [m/s] measured speed along the travel direction
	matrix::Vector2f obstacle_direction{}; ///< NED, limiting bin
};

struct StopLimiterInput {
	matrix::Vector2f travel_direction{};  ///< NED, any length
	matrix::Vector2f measured_velocity{}; ///< NED [m/s]
	float max_jerk{0.f};                  ///< [m/s^3]
	float max_braking_accel{0.f};         ///< [m/s^2]
	float min_distance_to_keep{0.f};      ///< [m] CP_DIST
	float sensor_delay{0.f};              ///< [s] CP_DELAY
	float path_half_width{INFINITY};      ///< [m] CP_PATH_W, lateral half width of the checked corridor
	float vehicle_yaw{0.f};               ///< [rad]
	uint64_t now{0};                      ///< [us]
	bool data_present{false};
};

namespace stop_limiter
{

SafeVelocityResult calculateSafeVelocity(const ObstacleMap &map, const StopLimiterInput &in);

} // namespace stop_limiter
} // namespace collision_stop
