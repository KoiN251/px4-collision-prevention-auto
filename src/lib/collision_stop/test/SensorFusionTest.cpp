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
 * @file SensorFusionTest.cpp
 * Run: make tests TESTFILTER=SensorFusion
 */

#include <gtest/gtest.h>

#include "core/SensorFusion.hpp"

#include <mathlib/math/Functions.hpp>

using namespace collision_stop;
using namespace matrix;

namespace
{
constexpr uint64_t kNow = 10000000; // [us]
constexpr uint64_t kMs = 1000;      // [us]

ObstacleScan levelScan(uint16_t distance_cm, uint16_t max_cm = 3000)
{
	ObstacleScan scan{};
	scan.timestamp = kNow;
	scan.frame = kFrameBodyFrd;
	scan.increment = kBinSize;
	scan.angle_offset = 0.f;
	scan.min_distance = 10;
	scan.max_distance = max_cm;

	for (int i = 0; i < kBinCount; i++) {
		scan.distances[i] = distance_cm;
	}

	return scan;
}

void addScan(ObstacleMap &map, const ObstacleScan &scan, const Quatf &attitude = Quatf())
{
	sensor_fusion::mergeHeader(map, scan.timestamp, scan.min_distance, scan.max_distance);
	ASSERT_EQ(sensor_fusion::addObstacleScan(map, scan, 0.f, attitude), ScanResult::Ok);
}
} // namespace

TEST(SensorFusionTest, mergeHeaderKeepsExtremes)
{
	ObstacleMap map{};
	sensor_fusion::mergeHeader(map, 100, 20, 1000);
	sensor_fusion::mergeHeader(map, 50, 10, 500);
	EXPECT_EQ(map.timestamp, 100u);
	EXPECT_EQ(map.min_distance, 10);
	EXPECT_EQ(map.max_distance, 1000);
}

TEST(SensorFusionTest, levelScanFillsEveryBin)
{
	ObstacleMap map{};
	addScan(map, levelScan(500));

	for (int i = 0; i < kBinCount; i++) {
		EXPECT_EQ(map.distances[i], 500) << i;
		EXPECT_EQ(map.data_maxranges[i], 3000) << i;
		EXPECT_TRUE(map.data_fov[i]) << i;
	}
}

TEST(SensorFusionTest, closestRayWinsWhenRaysStraddleBins)
{
	// rays offset by half a bin: each ray overlaps two map bins, each bin keeps the closer ray
	ObstacleMap map{};
	ObstacleScan scan = levelScan(800);
	scan.angle_offset = 2.5f;
	scan.distances[4] = 300; // ray 4 covers [20, 25] deg -> bins 4 and 5
	addScan(map, scan);
	EXPECT_EQ(map.distances[3], 800);
	EXPECT_EQ(map.distances[4], 300);
	EXPECT_EQ(map.distances[5], 300);
	EXPECT_EQ(map.distances[6], 800);
}

TEST(SensorFusionTest, tooCloseAndFreeSentinelsKept)
{
	ObstacleMap map{};
	ObstacleScan scan = levelScan(3000); // free (= max range)
	scan.distances[0] = 0;               // closer than the minimum
	addScan(map, scan);
	EXPECT_EQ(map.distances[0], 0);
	EXPECT_EQ(map.distances[1], 3000);
}

TEST(SensorFusionTest, unknownRaysLeaveBinsUnknown)
{
	ObstacleMap map{};
	ObstacleScan scan = levelScan(500);
	scan.distances[10] = UINT16_MAX;
	addScan(map, scan);
	EXPECT_EQ(map.distances[10], kDistanceUnknown);
	EXPECT_FALSE(map.data_fov[10]);
}

TEST(SensorFusionTest, invalidResolutionsRejected)
{
	ObstacleMap map{};
	ObstacleScan scan = levelScan(500);
	scan.increment = 0.f;
	EXPECT_EQ(sensor_fusion::addObstacleScan(map, scan, 0.f, Quatf()), ScanResult::InvalidResolution);
	scan.increment = 7.f; // 360 / 7 is not an integer
	EXPECT_EQ(sensor_fusion::addObstacleScan(map, scan, 0.f, Quatf()), ScanResult::UnsupportedResolution);
	scan.increment = 2.f; // 180 rays do not fit into 72 distances
	EXPECT_EQ(sensor_fusion::addObstacleScan(map, scan, 0.f, Quatf()), ScanResult::UnsupportedResolution);
	scan.increment = kBinSize;
	scan.frame = 99;
	EXPECT_EQ(sensor_fusion::addObstacleScan(map, scan, 0.f, Quatf()), ScanResult::UnsupportedFrame);

	for (int i = 0; i < kBinCount; i++) {
		EXPECT_EQ(map.distances[i], kDistanceUnknown);
	}
}

TEST(SensorFusionTest, unalignedAttitudeDropsInRangeRays)
{
	// zero quaternion = attitude not time-aligned: in-range data unusable, sentinels kept
	ObstacleMap map{};
	ObstacleScan scan = levelScan(500);
	scan.distances[1] = 3000;
	scan.distances[2] = 0;
	sensor_fusion::mergeHeader(map, scan.timestamp, scan.min_distance, scan.max_distance);
	EXPECT_EQ(sensor_fusion::addObstacleScan(map, scan, 0.f, Quatf(0.f, 0.f, 0.f, 0.f)), ScanResult::Ok);
	EXPECT_EQ(map.distances[0], kDistanceUnknown);
	EXPECT_EQ(map.distances[1], 3000);
	EXPECT_EQ(map.distances[2], 0);
}

TEST(SensorFusionTest, pitchedScanIsShortenedToHorizontal)
{
	// 10 deg nose up: a 10 m slant return in front is 10 * cos(10 deg) horizontally
	ObstacleMap map{};
	ObstacleScan scan = levelScan(1000);
	addScan(map, scan, Quatf(Eulerf(0.f, math::radians(10.f), 0.f)));
	EXPECT_NEAR(map.distances[0], 1000.f * cosf(math::radians(10.f)), 5.f);
}

TEST(SensorFusionTest, refreshExpiresOldBins)
{
	ObstacleMap map{};
	addScan(map, levelScan(500));
	// 250 ms timeout: still valid 4 scans of a 20 Hz LiDAR later, unknown after 5
	ObstacleSummary summary = sensor_fusion::refresh(map, kNow + 200 * kMs, 10.f, 0.f);
	EXPECT_TRUE(summary.data_present);
	EXPECT_EQ(map.distances[0], 500);

	summary = sensor_fusion::refresh(map, kNow + 260 * kMs, 10.f, 0.f);
	EXPECT_FALSE(summary.data_present);
	EXPECT_EQ(map.distances[0], kDistanceUnknown);
}

TEST(SensorFusionTest, refreshFutureTimestampNotStale)
{
	// sensor clock slightly ahead of the flight controller clock must not expire the data
	ObstacleMap map{};
	addScan(map, levelScan(500));
	const ObstacleSummary summary = sensor_fusion::refresh(map, kNow - 5 * kMs, 10.f, 0.f);
	EXPECT_TRUE(summary.data_present);
	EXPECT_EQ(map.distances[0], 500);
}

TEST(SensorFusionTest, refreshAppliesCpRange)
{
	ObstacleMap map{};
	ObstacleScan scan = levelScan(1500); // 15 m returns, 30 m sensor
	scan.distances[3] = 800;
	addScan(map, scan);
	const ObstacleSummary summary = sensor_fusion::refresh(map, kNow, 10.f, 0.f);
	EXPECT_EQ(map.distances[0], 3000); // beyond CP_RANGE -> free
	EXPECT_EQ(map.distances[3], 800);
	EXPECT_FLOAT_EQ(summary.closest_distance, 8.f);
}

TEST(SensorFusionTest, refreshClosestDirectionUsesYaw)
{
	ObstacleMap map{};
	ObstacleScan scan = levelScan(3000);
	scan.distances[0] = 400; // front
	addScan(map, scan);
	const ObstacleSummary summary = sensor_fusion::refresh(map, kNow, 10.f, static_cast<float>(M_PI_2));
	EXPECT_FLOAT_EQ(summary.closest_distance, 4.f);
	EXPECT_NEAR(summary.closest_direction(1), 1.f, 1e-5f); // facing east
}

TEST(SensorFusionTest, rangeReadingBelowMinimumDiscarded)
{
	// D1 (documented, not fixed): a single-beam reading below its minimum is dropped
	ObstacleMap map{};
	RangeReading reading{};
	reading.timestamp = kNow;
	reading.current_distance = 0.1f;
	reading.min_distance = 0.2f;
	reading.max_distance = 10.f;
	reading.h_fov = math::radians(10.f);
	reading.orientation = 0;
	sensor_fusion::mergeHeader(map, reading.timestamp, 20, 1000);
	sensor_fusion::addRangeReading(map, reading, Quatf());
	EXPECT_EQ(map.distances[0], kDistanceUnknown);

	reading.current_distance = 3.f;
	sensor_fusion::addRangeReading(map, reading, Quatf());
	EXPECT_EQ(map.distances[0], 300);
	EXPECT_EQ(map.distances[1], 300); // 10 deg FOV covers the neighbours
	EXPECT_EQ(map.distances[71], 300);
}

TEST(SensorFusionTest, enterDataPrefersShortRangeSensorInRange)
{
	ObstacleMap map{};
	map.distances[0] = 500;
	map.data_maxranges[0] = 1000; // short range sensor holds the bin with a real return
	EXPECT_FALSE(sensor_fusion::enterData(map, 0, 30.f, 6.f)); // long range sensor may not overwrite
	EXPECT_TRUE(sensor_fusion::enterData(map, 0, 10.f, 4.f));  // same sensor updates
	map.distances[0] = 1000;                                    // short sensor now sees nothing
	EXPECT_TRUE(sensor_fusion::enterData(map, 0, 30.f, 12.f));  // long range return may fill it
}
