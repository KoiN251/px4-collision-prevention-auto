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
 * @file ObstacleMap.hpp
 *
 * Horizontal obstacle map in body frame, shared by Manual and Auto collision stop.
 * Plain data: no uORB, no time source. Same encoding as obstacle_distance (cm):
 *   0                   obstacle closer than the sensor minimum
 *   >= data_maxranges[i] free (no return within the sensor range)
 *   UINT16_MAX          unknown (no data, or expired)
 */

#pragma once

#include <stdint.h>
#include <matrix/math.hpp>

namespace collision_stop
{

static constexpr int kBinCount = 72;
static constexpr int kBinSize = 360 / kBinCount; // [deg]
static constexpr uint16_t kDistanceUnknown = UINT16_MAX;
// A bin becomes unknown, and the map stale, 250 ms after its last update: 5 scans of a 20 Hz LiDAR.
// Shorter than the upstream 500 ms so a sensor loss is braked earlier (needs a LiDAR of >= ~10 Hz).
static constexpr uint64_t kRangeStreamTimeoutUs = 250000;

// Frame ids (values of obstacle_distance_s::MAV_FRAME_*)
static constexpr uint8_t kFrameGlobal = 0;
static constexpr uint8_t kFrameLocalNed = 1;
static constexpr uint8_t kFrameBodyFrd = 12;

struct ObstacleMap {
	uint64_t timestamp{0};          ///< newest sensor timestamp merged into the map [us]
	uint8_t frame{kFrameBodyFrd};
	float increment{kBinSize};      ///< [deg]
	float angle_offset{0.f};        ///< [deg] body angle of bin 0 centre
	uint16_t min_distance{UINT16_MAX}; ///< smallest sensor minimum range seen [cm]
	uint16_t max_distance{0};       ///< largest sensor maximum range seen [cm]

	uint16_t distances[kBinCount];         ///< [cm], see encoding above
	uint64_t data_timestamps[kBinCount] {}; ///< map timestamp when the bin was last written [us]
	uint16_t data_maxranges[kBinCount] {};  ///< max range of the sensor that wrote the bin [cm]
	bool data_fov[kBinCount] {};            ///< bin is inside the field of view of some sensor

	ObstacleMap()
	{
		for (int i = 0; i < kBinCount; i++) {
			distances[i] = kDistanceUnknown;
		}
	}

	/** Bin centre direction in local NED for a vehicle heading (yaw) [rad] */
	matrix::Vector2f binDirection(int i, float vehicle_yaw) const
	{
		const float angle = matrix::wrap_2pi(vehicle_yaw + degToRad(static_cast<float>(i) * kBinSize + angle_offset));
		return {cosf(angle), sinf(angle)};
	}

private:
	static float degToRad(float deg) { return deg * static_cast<float>(M_PI) / 180.f; }
};

/** Values derived from the map once per update */
struct ObstacleSummary {
	bool data_present{false};       ///< at least one known bin and the map is not stale
	float closest_distance{UINT16_MAX}; ///< [m] smallest bin distance (any direction, incl. free bins)
	matrix::Vector2f closest_direction{}; ///< NED
};

} // namespace collision_stop
