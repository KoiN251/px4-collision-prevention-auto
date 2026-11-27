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
 * @file StopLimiterTest.cpp
 * Run: make tests TESTFILTER=StopLimiter
 */

#include <gtest/gtest.h>

#include "core/StopLimiter.hpp"

#include <mathlib/math/Functions.hpp>
#include <mathlib/math/Limits.hpp>
#include <mathlib/math/TrajMath.hpp>

using namespace collision_stop;
using namespace matrix;

namespace
{
constexpr uint64_t kNow = 1000000;

ObstacleMap emptyMap(uint16_t max_range_cm = 3000)
{
	ObstacleMap map{};
	map.timestamp = kNow;
	map.min_distance = 20;
	map.max_distance = max_range_cm;

	for (int i = 0; i < kBinCount; i++) {
		map.distances[i] = max_range_cm; // free
		map.data_timestamps[i] = kNow;
		map.data_maxranges[i] = max_range_cm;
		map.data_fov[i] = true;
	}

	return map;
}

/** Obstacle at body angle deg (0 = front, 90 = right), map with angle_offset 0 */
void setObstacle(ObstacleMap &map, float deg, float distance_m)
{
	const int bin = static_cast<int>(roundf(deg / kBinSize + kBinCount)) % kBinCount;
	map.distances[bin] = static_cast<uint16_t>(distance_m * 100.f);
}

StopLimiterInput input(Vector2f travel, Vector2f velocity)
{
	StopLimiterInput in{};
	in.travel_direction = travel;
	in.measured_velocity = velocity;
	in.max_jerk = 4.f;
	in.max_braking_accel = 2.f;
	in.min_distance_to_keep = 2.f;
	in.sensor_delay = 0.f;
	in.path_half_width = 0.8f; // CP_PATH_W default
	in.vehicle_yaw = 0.f; // facing north
	in.now = kNow;
	in.data_present = true;
	return in;
}
} // namespace

TEST(StopLimiterTest, noDataGivesInvalid)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 5.f);
	StopLimiterInput in = input({1.f, 0.f}, {1.f, 0.f});
	in.data_present = false;
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, in).valid);
}

TEST(StopLimiterTest, obstacleAheadLimitsSpeed)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 6.f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_FALSE(r.critical);
	EXPECT_FLOAT_EQ(r.obstacle_distance, 6.f);
	EXPECT_FLOAT_EQ(r.stopping_distance, 4.f);
	EXPECT_FLOAT_EQ(r.safe_velocity, math::trajectory::computeMaxSpeedFromDistance(4.f, 2.f, 4.f, 0.f));
}

TEST(StopLimiterTest, obstacleInsideKeepDistanceIsCritical)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 1.9f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_TRUE(r.critical);
	EXPECT_FLOAT_EQ(r.safe_velocity, 0.f);
}

TEST(StopLimiterTest, obstacleBehindIgnored)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 180.f, 2.5f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f}));
	EXPECT_FALSE(r.valid);
}

TEST(StopLimiterTest, freeBinsAreNoObstacle)
{
	// free = no return within the sensor range (also returns beyond CP_RANGE, stored as max range)
	ObstacleMap map = emptyMap();
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {4.f, 0.f})).valid);
}

// --- A3: corridor (CP_PATH_W) ---

TEST(StopLimiterTest, parallelWallBesidePathIgnored)
{
	// wall parallel to the path, 1.5 m to the right (M5 side_wall)
	ObstacleMap map = emptyMap();

	for (int deg = 10; deg <= 170; deg += kBinSize) {
		setObstacle(map, static_cast<float>(deg), math::min(1.5f / sinf(math::radians(static_cast<float>(deg))), 29.f));
	}

	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {4.f, 0.f}));
	EXPECT_FALSE(r.valid);
	EXPECT_FALSE(r.critical);
}

TEST(StopLimiterTest, obstacleAheadAtOneAndHalfMeterCritical)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 1.5f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_TRUE(r.critical);
}

TEST(StopLimiterTest, closeObstacleAt45DegInsideCorridorCritical)
{
	// 1.0 m at 45 deg: 0.71 m from the path line, inside the 0.8 m corridor
	ObstacleMap map = emptyMap();
	setObstacle(map, 45.f, 1.f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_TRUE(r.critical);
}

TEST(StopLimiterTest, obstacleAt50DegThreeMetersIgnored)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 50.f, 3.f); // 2.3 m beside the path
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f})).valid);
}

TEST(StopLimiterTest, obstacleOffsetEightMetersIgnored)
{
	// M3: single_block 8 m beside the path must not slow the vehicle
	ObstacleMap map = emptyMap();

	for (int deg = 55; deg <= 125; deg += kBinSize) {
		setObstacle(map, -static_cast<float>(deg), 8.f / sinf(math::radians(static_cast<float>(deg))));
	}

	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {4.f, 0.f})).valid);
}

TEST(StopLimiterTest, obstacleInCorridorUsesDistanceAlongPath)
{
	// 6 m at 5 deg: 0.52 m beside the path, 5.98 m along it
	ObstacleMap map = emptyMap();
	setObstacle(map, 5.f, 6.f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_NEAR(r.stopping_distance, 6.f * cosf(math::radians(5.f)) - 2.f, 1e-4f);
}

TEST(StopLimiterTest, sidewaysFlightIndependentOfHeading)
{
	// flying east; obstacle 4 m east is in the path, obstacle 4 m north is not
	ObstacleMap map = emptyMap();
	setObstacle(map, 90.f, 4.f); // body right = east when facing north
	setObstacle(map, 0.f, 4.f);  // body front = north
	auto r = stop_limiter::calculateSafeVelocity(map, input({0.f, 1.f}, {0.f, 2.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_NEAR(r.obstacle_direction(1), 1.f, 1e-5f);
	EXPECT_FLOAT_EQ(r.obstacle_distance, 4.f);

	// same world geometry, vehicle now facing east: east obstacle is in the front bin
	ObstacleMap map2 = emptyMap();
	setObstacle(map2, 0.f, 4.f);
	setObstacle(map2, -90.f, 4.f);
	StopLimiterInput in = input({0.f, 1.f}, {0.f, 2.f});
	in.vehicle_yaw = static_cast<float>(M_PI_2);
	const auto r2 = stop_limiter::calculateSafeVelocity(map2, in);
	ASSERT_TRUE(r2.valid);
	EXPECT_FLOAT_EQ(r2.safe_velocity, r.safe_velocity);
}

// --- A4: returns below the sensor minimum ---

TEST(StopLimiterTest, tooCloseAheadIsCritical)
{
	ObstacleMap map = emptyMap();
	map.distances[3] = 0; // 15 deg, closer than the sensor minimum
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {0.5f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_TRUE(r.critical);
	EXPECT_FLOAT_EQ(r.safe_velocity, 0.f);
}

TEST(StopLimiterTest, tooCloseBehindIgnored)
{
	ObstacleMap map = emptyMap();
	map.distances[36] = 0; // 180 deg
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {0.5f, 0.f})).valid);
}

TEST(StopLimiterTest, delayAndSpeedReduceStoppingDistance)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 8.f);
	StopLimiterInput in = input({1.f, 0.f}, {3.f, 0.f});
	in.sensor_delay = 0.5f;
	const auto r = stop_limiter::calculateSafeVelocity(map, in);
	ASSERT_TRUE(r.valid);
	EXPECT_FLOAT_EQ(r.stopping_distance, 8.f - 2.f - 3.f * 0.5f);
}

TEST(StopLimiterTest, headingRotatesMap)
{
	// vehicle faces east (yaw 90 deg), obstacle in the front bin -> east in NED
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 4.f);
	StopLimiterInput in = input({0.f, 1.f}, {0.f, 1.f});
	in.vehicle_yaw = static_cast<float>(M_PI_2);
	const auto r = stop_limiter::calculateSafeVelocity(map, in);
	ASSERT_TRUE(r.valid);
	EXPECT_FLOAT_EQ(r.obstacle_distance, 4.f);
	EXPECT_NEAR(r.obstacle_direction(1), 1.f, 1e-5f);
}

// --- edge cases ---

TEST(StopLimiterTest, invalidInputsGiveInvalid)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 4.f);

	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({0.f, 0.f}, {1.f, 0.f})).valid);   // no direction
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({NAN, 0.f}, {1.f, 0.f})).valid);   // NaN direction
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {NAN, 0.f})).valid);   // NaN velocity

	StopLimiterInput in = input({1.f, 0.f}, {1.f, 0.f});
	in.max_jerk = 0.f;
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, in).valid);
	in = input({1.f, 0.f}, {1.f, 0.f});
	in.max_braking_accel = 0.f;
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, in).valid);
}

TEST(StopLimiterTest, unknownBinAheadFlagged)
{
	// A13: an unknown bin straight ahead has no distance to limit with, but is reported as blind
	ObstacleMap map = emptyMap();
	map.distances[0] = kDistanceUnknown;
	const SafeVelocityResult r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {2.f, 0.f}));
	EXPECT_FALSE(r.valid);
	EXPECT_TRUE(r.unknown_ahead);
}

TEST(StopLimiterTest, unknownConeFollowsCorridor)
{
	// CP_PATH_W 0.8, CP_DIST 2: half angle atan(0.8 / 2) + 2.5 = 24.3 deg
	for (const float deg : {-20.f, 20.f}) {
		ObstacleMap map = emptyMap();
		map.distances[static_cast<int>(roundf(deg / kBinSize + kBinCount)) % kBinCount] = kDistanceUnknown;
		EXPECT_TRUE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {2.f, 0.f})).unknown_ahead) << deg;
	}

	for (const float deg : {-25.f, 25.f, 45.f, 90.f, 180.f}) {
		ObstacleMap map = emptyMap();
		map.distances[static_cast<int>(roundf(deg / kBinSize + kBinCount)) % kBinCount] = kDistanceUnknown;
		EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {2.f, 0.f})).unknown_ahead) << deg;
	}
}

TEST(StopLimiterTest, blindRearOnlyMattersWhenFlyingBackwards)
{
	// 270 deg scanner: 90 deg behind never measured
	ObstacleMap map = emptyMap();

	for (int deg = 140; deg <= 220; deg += kBinSize) {
		map.distances[deg / kBinSize] = kDistanceUnknown;
	}

	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {2.f, 0.f})).unknown_ahead);
	EXPECT_TRUE(stop_limiter::calculateSafeVelocity(map, input({-1.f, 0.f}, {-2.f, 0.f})).unknown_ahead);
}

TEST(StopLimiterTest, unknownConeWithoutCorridorIsForwardHalf)
{
	// legacy callers (no corridor): any unknown bin in the forward half
	ObstacleMap map = emptyMap();
	map.distances[80 / kBinSize] = kDistanceUnknown;
	StopLimiterInput in = input({1.f, 0.f}, {2.f, 0.f});
	in.path_half_width = INFINITY;
	EXPECT_TRUE(stop_limiter::calculateSafeVelocity(map, in).unknown_ahead);

	map = emptyMap();
	map.distances[100 / kBinSize] = kDistanceUnknown;
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, in).unknown_ahead);
}

TEST(StopLimiterTest, unknownConeRotatesWithHeading)
{
	// vehicle facing east, flying north: the unknown bin at body -90 deg (left) is ahead
	ObstacleMap map = emptyMap();
	map.distances[(kBinCount - 90 / kBinSize) % kBinCount] = kDistanceUnknown;
	StopLimiterInput in = input({1.f, 0.f}, {2.f, 0.f});
	in.vehicle_yaw = static_cast<float>(M_PI_2);
	EXPECT_TRUE(stop_limiter::calculateSafeVelocity(map, in).unknown_ahead);
}

TEST(StopLimiterTest, uninitialisedMinimumIsNotTooClose)
{
	// no sensor header merged yet (min_distance = UINT16_MAX): a 4 m bin is a normal obstacle
	ObstacleMap map = emptyMap();
	map.min_distance = UINT16_MAX;
	setObstacle(map, 0.f, 4.f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_FALSE(r.critical);
	EXPECT_FLOAT_EQ(r.stopping_distance, 2.f);
}

TEST(StopLimiterTest, corridorEdgeInclusive)
{
	// lateral offset exactly CP_PATH_W counts, slightly more does not
	ObstacleMap map = emptyMap();
	const float angle = 20.f;
	const float on_edge = 0.8f / sinf(math::radians(angle));
	setObstacle(map, angle, on_edge * 0.999f);
	EXPECT_TRUE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f})).valid);

	setObstacle(map, angle, on_edge * 1.02f);
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f})).valid);
}

TEST(StopLimiterTest, besideButBehindIgnored)
{
	// 0.5 m beside the path but behind the vehicle
	ObstacleMap map = emptyMap();
	setObstacle(map, 175.f, 3.f);
	EXPECT_FALSE(stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f})).valid);
}

TEST(StopLimiterTest, mostRestrictiveObstacleWins)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 9.f);
	setObstacle(map, 5.f, 5.f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {1.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_FLOAT_EQ(r.obstacle_distance, 5.f);
}

TEST(StopLimiterTest, brakingRequiredWhenFasterThanSafe)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 4.f); // 2 m stopping distance
	const auto slow = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {0.5f, 0.f}));
	const auto fast = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {4.f, 0.f}));
	EXPECT_FALSE(slow.braking_required);
	EXPECT_TRUE(fast.braking_required);
	EXPECT_FALSE(fast.critical);
	EXPECT_FLOAT_EQ(fast.measured_velocity_parallel, 4.f);
}

TEST(StopLimiterTest, dataAgeAddsDelayDistance)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 8.f);
	map.data_timestamps[0] = kNow - 200000; // 0.2 s old
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {2.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_NEAR(r.stopping_distance, 8.f - 2.f - 2.f * 0.2f, 1e-5f);
}

TEST(StopLimiterTest, futureTimestampAddsNoDelay)
{
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 8.f);
	map.data_timestamps[0] = kNow + 50000;
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {2.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_FLOAT_EQ(r.stopping_distance, 6.f);
}

TEST(StopLimiterTest, movingAwayNeedsNoBraking)
{
	// travel direction towards the obstacle but the vehicle still drifts backwards
	ObstacleMap map = emptyMap();
	setObstacle(map, 0.f, 3.f);
	const auto r = stop_limiter::calculateSafeVelocity(map, input({1.f, 0.f}, {-1.f, 0.f}));
	ASSERT_TRUE(r.valid);
	EXPECT_FALSE(r.braking_required);
	EXPECT_FLOAT_EQ(r.measured_velocity_parallel, 0.f);
}
