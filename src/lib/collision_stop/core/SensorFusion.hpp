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
 * @file SensorFusion.hpp
 *
 * Range sensors -> ObstacleMap. Pure functions, no uORB: the PX4 adapter copies
 * obstacle_distance / distance_sensor into the plain structs below.
 * Moved unchanged from CollisionPrevention (min-pooling, tilt projection, CP_RANGE).
 */

#pragma once

#include "ObstacleMap.hpp"

namespace collision_stop
{

/** Copy of obstacle_distance_s (scanning sensor, e.g. 2D LiDAR) */
struct ObstacleScan {
	uint64_t timestamp{0};
	uint8_t frame{kFrameBodyFrd};
	float increment{0.f};     ///< [deg]
	float angle_offset{0.f};  ///< [deg]
	uint16_t min_distance{0}; ///< [cm]
	uint16_t max_distance{0}; ///< [cm]
	uint16_t distances[kBinCount] {}; ///< [cm]
};

/** Copy of distance_sensor_s (single beam) */
struct RangeReading {
	uint64_t timestamp{0};
	float current_distance{0.f}; ///< [m]
	float min_distance{0.f};     ///< [m]
	float max_distance{0.f};     ///< [m]
	float h_fov{0.f};            ///< [rad]
	float q[4] {};               ///< sensor orientation for ROTATION_CUSTOM
	uint8_t orientation{0};
	int8_t signal_quality{-1};
};

enum class ScanResult : uint8_t {
	Ok = 0,
	InvalidResolution,     ///< increment not finite / <= 0
	UnsupportedResolution, ///< 360 / increment not an integer <= 72
	UnsupportedFrame,
};

namespace sensor_fusion
{

/** Merge the header of a fresh sensor message (timestamp, min / max range) into the map */
void mergeHeader(ObstacleMap &map, uint64_t timestamp, uint16_t min_distance_cm, uint16_t max_distance_cm);

/**
 * Decide whether a new reading may overwrite bin map_index (priority between sensors).
 * @param sensor_range   [m]
 * @param sensor_reading [m]
 */
bool enterData(const ObstacleMap &map, int map_index, float sensor_range, float sensor_reading);

/**
 * Add a scan. BODY_FRD rays are projected to the horizontal plane with the full attitude;
 * a zero quaternion means "attitude not time-aligned": in-range rays are then dropped.
 */
ScanResult addObstacleScan(ObstacleMap &map, const ObstacleScan &scan, float vehicle_yaw,
			   const matrix::Quatf &vehicle_attitude);

/** Add a single-beam reading (readings <= min_distance are discarded, see D1) */
void addRangeReading(ObstacleMap &map, const RangeReading &reading, const matrix::Quatf &vehicle_attitude);

/**
 * Expire stale bins, apply CP_RANGE (real returns beyond it become free) and summarise.
 * @param cp_range_m CP_RANGE, constrained to [3, 30] m
 */
ObstacleSummary refresh(ObstacleMap &map, uint64_t now, float cp_range_m, float vehicle_yaw);

} // namespace sensor_fusion
} // namespace collision_stop
