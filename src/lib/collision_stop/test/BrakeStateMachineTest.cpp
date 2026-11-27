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
 * @file BrakeStateMachineTest.cpp
 * Run: make tests TESTFILTER=BrakeStateMachine
 */

#include <gtest/gtest.h>

#include "core/BrakeStateMachine.hpp"

using namespace collision_stop;
using State = BrakeStateMachine::State;
using Reason = BrakeStateMachine::StopReason;

namespace
{
constexpr uint64_t kMs = 1000;
constexpr uint64_t kStart = 10000 * kMs;

BrakeStateMachine::Input base(uint64_t now)
{
	BrakeStateMachine::Input in{};
	in.now = now;
	in.active = true;
	in.data_present = true;
	in.has_direction = true;
	return in;
}

/** Obstacle in the corridor with the given stopping distance */
SafeVelocityResult obstacle(float stopping_distance, float safe_velocity = 1.f, bool braking = false,
			    float velocity_along = 0.f)
{
	SafeVelocityResult r{};
	r.valid = true;
	r.safe_velocity = safe_velocity;
	r.measured_velocity_parallel = velocity_along;
	r.stopping_distance = stopping_distance;
	r.critical = stopping_distance <= 0.f;
	r.braking_required = braking;
	return r;
}

/** Clear path for duration_ms from start_ms (20 ms cycles), returns the last output */
BrakeStateMachine::Output runClear(BrakeStateMachine &sm, uint64_t start, uint64_t duration_ms)
{
	BrakeStateMachine::Output out{};

	for (uint64_t t = 0; t <= duration_ms; t += 20) {
		out = sm.step(base(start + t * kMs));
	}

	return out;
}
} // namespace

TEST(BrakeStateMachineTest, inactiveDoesNothing)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.active = false;
	in.data_present = false;
	const auto out = sm.step(in);
	EXPECT_EQ(out.state, State::Inactive);
	EXPECT_FALSE(out.force_zero_velocity);
	EXPECT_FALSE(PX4_ISFINITE(out.velocity_limit));
}

TEST(BrakeStateMachineTest, obstacleFarAheadOnlyLimitsSpeed)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(3.f, 2.5f);
	const auto out = sm.step(in);
	EXPECT_EQ(out.state, State::Limiting);
	EXPECT_FLOAT_EQ(out.velocity_limit, 2.5f);
	EXPECT_FALSE(out.use_brake_accel); // well below the limit: no reason to tilt to CP_BRAKE_ANGLE
	EXPECT_FALSE(out.force_zero_velocity);
	EXPECT_FALSE(sm.stopped());
}

TEST(BrakeStateMachineTest, fasterThanSafeIsBraking)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(1.f, 1.f, true, 1.5f);
	const auto out = sm.step(in);
	EXPECT_EQ(out.state, State::Braking);
	EXPECT_TRUE(out.use_brake_accel);
	EXPECT_FALSE(sm.stopped());
}

TEST(BrakeStateMachineTest, obstacleWithinStopMarginStops)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.15f, 0.2f);
	const auto out = sm.step(in);
	EXPECT_EQ(out.state, State::Blocked);
	EXPECT_TRUE(out.force_zero_velocity);
	EXPECT_FLOAT_EQ(out.velocity_limit, 0.f);
	EXPECT_TRUE(out.stop_event);
	EXPECT_TRUE(sm.stopped());
	EXPECT_EQ(sm.stopReason(), Reason::Obstacle);
}

TEST(BrakeStateMachineTest, suddenObstacleCriticalStops)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(-0.5f, 0.f, true);
	const auto out = sm.step(in);
	EXPECT_EQ(out.state, State::Blocked);
	EXPECT_TRUE(out.force_zero_velocity);
}

TEST(BrakeStateMachineTest, slowingAtWaypointNeverStops)
{
	// Waypoint 2.6 m in front of a wall (CP_DIST 2): the vehicle slows down to reach it with the
	// obstacle still beyond the stop margin. No speed based stop detection, so no stop.
	BrakeStateMachine sm;

	for (int i = 0; i < 200; i++) {
		BrakeStateMachine::Input in = base(kStart + i * 20 * kMs);
		in.safe_velocity = obstacle(0.6f, 0.8f);
		EXPECT_FALSE(sm.step(in).force_zero_velocity);
	}

	// reached: no travel direction any more
	BrakeStateMachine::Input in = base(kStart + 5000 * kMs);
	in.has_direction = false;
	EXPECT_EQ(sm.step(in).state, State::NoDirection);
	EXPECT_FALSE(sm.stopped());
	EXPECT_EQ(sm.stopCount(), 0);
}

TEST(BrakeStateMachineTest, resumesAfterTwoSecondsOfClearPath)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f);
	sm.step(in);

	// obstacle moved away: still stopped until 2 s
	auto out = runClear(sm, kStart + 20 * kMs, 1960);
	EXPECT_EQ(out.state, State::Stopped);
	EXPECT_TRUE(out.force_zero_velocity);
	EXPECT_FALSE(out.resume_event);
	EXPECT_NEAR(out.clear_duration, 1.96f, 0.01f);

	out = sm.step(base(kStart + 2020 * kMs));
	EXPECT_TRUE(out.resume_event);
	EXPECT_EQ(out.state, State::Clear);
	EXPECT_FALSE(out.force_zero_velocity);
	EXPECT_FALSE(sm.stopped());
	EXPECT_EQ(sm.stopReason(), Reason::None);
}

TEST(BrakeStateMachineTest, staticObstacleKeepsVehicleStopped)
{
	// Stopped in front of a wall: the stopping distance grows a bit once the speed is zero (no
	// delay distance) but stays below the resume margin -> stay stopped in Mission.
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.1f, 0.f);
	sm.step(in);

	BrakeStateMachine::Output out{};

	for (int i = 1; i < 1000; i++) {
		in.now = kStart + i * 20 * kMs;
		in.safe_velocity = obstacle(0.35f, 0.3f);
		out = sm.step(in);
		EXPECT_FALSE(out.resume_event);
	}

	EXPECT_EQ(out.state, State::Stopped);
	EXPECT_TRUE(out.force_zero_velocity);
	EXPECT_FLOAT_EQ(out.clear_duration, 0.f);
}

TEST(BrakeStateMachineTest, obstacleBackDuringWaitRestartsTimer)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f);
	sm.step(in);

	runClear(sm, kStart + 20 * kMs, 1500);

	in.now = kStart + 1600 * kMs;
	in.safe_velocity = obstacle(0.1f, 0.f);
	auto out = sm.step(in);
	EXPECT_EQ(out.state, State::Blocked);
	EXPECT_FALSE(out.stop_event); // same stop, same cause: no second message

	out = runClear(sm, kStart + 1620 * kMs, 1900);
	EXPECT_EQ(out.state, State::Stopped);
	out = runClear(sm, kStart + 3540 * kMs, 200);
	EXPECT_FALSE(sm.stopped());
}

TEST(BrakeStateMachineTest, noStopEventSpamAroundMargin)
{
	BrakeStateMachine sm;
	int events = 0;

	for (int i = 0; i < 500; i++) {
		BrakeStateMachine::Input in = base(kStart + i * 20 * kMs);
		in.safe_velocity = obstacle((i % 2) ? 0.15f : 0.3f, 0.1f);
		events += sm.step(in).stop_event ? 1 : 0;
	}

	EXPECT_EQ(events, 1);
	EXPECT_EQ(sm.stopCount(), 1);
}

TEST(BrakeStateMachineTest, noDataStopsImmediatelyAndResumesAfterDataIsBack)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(5.f, 4.f);
	sm.step(in);

	in.now = kStart + 20 * kMs;
	in.data_present = false;
	auto out = sm.step(in);
	EXPECT_EQ(out.state, State::NoData);
	EXPECT_TRUE(out.force_zero_velocity);
	EXPECT_TRUE(out.stop_event);
	EXPECT_EQ(sm.stopReason(), Reason::NoData);

	// 3 s without data: stays stopped, in Mission (no mode change)
	in.now = kStart + 3020 * kMs;
	out = sm.step(in);
	EXPECT_EQ(out.state, State::NoData);
	EXPECT_FALSE(out.stop_event);
	EXPECT_NEAR(out.no_data_duration, 3.f, 0.01f);

	// data back
	out = runClear(sm, kStart + 3040 * kMs, 1980);
	EXPECT_EQ(out.state, State::Stopped);
	out = sm.step(base(kStart + 5040 * kMs));
	EXPECT_TRUE(out.resume_event);
}

TEST(BrakeStateMachineTest, unknownAheadStops)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity.unknown_ahead = true;
	const auto out = sm.step(in);
	EXPECT_EQ(out.state, State::UnknownAhead);
	EXPECT_TRUE(out.force_zero_velocity);
	EXPECT_EQ(sm.stopReason(), Reason::UnknownAhead);
}

TEST(BrakeStateMachineTest, obstacleBeatsUnknownAhead)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f);
	in.safe_velocity.unknown_ahead = true;
	EXPECT_EQ(sm.step(in).state, State::Blocked);
}

TEST(BrakeStateMachineTest, newCauseWhileStoppedIsReported)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f);
	EXPECT_TRUE(sm.step(in).stop_event);

	in.now += 20 * kMs;
	in.data_present = false;
	EXPECT_TRUE(sm.step(in).stop_event);
	EXPECT_EQ(sm.stopCount(), 1);
}

TEST(BrakeStateMachineTest, noDirectionWhileStoppedCountsAsClear)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f);
	sm.step(in);

	BrakeStateMachine::Output out{};

	for (uint64_t t = 20; t <= 2100; t += 20) {
		in = base(kStart + t * kMs);
		in.has_direction = false;
		out = sm.step(in);
	}

	EXPECT_FALSE(sm.stopped());
	EXPECT_EQ(out.state, State::NoDirection);
}

TEST(BrakeStateMachineTest, resumeDelayFromConfig)
{
	BrakeStateMachine::Config config{};
	config.resume_delay = 5000 * kMs;
	BrakeStateMachine sm(config);
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f);
	sm.step(in);

	runClear(sm, kStart + 20 * kMs, 4000);
	EXPECT_TRUE(sm.stopped());
	runClear(sm, kStart + 4040 * kMs, 1000);
	EXPECT_FALSE(sm.stopped());
}

TEST(BrakeStateMachineTest, resetClearsStop)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f);
	sm.step(in);
	ASSERT_TRUE(sm.stopped());

	sm.reset();
	EXPECT_FALSE(sm.stopped());
	EXPECT_EQ(sm.stopReason(), Reason::None);
	EXPECT_EQ(sm.step(base(kStart + 20 * kMs)).state, State::Clear);
}

TEST(BrakeStateMachineTest, inactiveClearsStop)
{
	// e.g. the next mission item is a landing: CP stops applying
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f);
	sm.step(in);

	in.now += 20 * kMs;
	in.active = false;
	EXPECT_EQ(sm.step(in).state, State::Inactive);
	EXPECT_FALSE(sm.stopped());
}

TEST(BrakeStateMachineTest, everyStopCounted)
{
	BrakeStateMachine sm;
	uint64_t now = kStart;

	for (int stop = 0; stop < 3; stop++) {
		BrakeStateMachine::Input in = base(now);
		in.safe_velocity = obstacle(0.f, 0.f);
		sm.step(in);
		runClear(sm, now + 20 * kMs, 2100);
		now += 3000 * kMs;
	}

	EXPECT_EQ(sm.stopCount(), 3);
	EXPECT_FALSE(sm.stopped());
}

TEST(BrakeStateMachineTest, brakeAccelOnlyWhileSlowingDown)
{
	// A15: speeding up towards the limit uses the normal acceleration, reaching it switches to the
	// braking acceleration (the limit falls as the obstacle gets closer), with hysteresis.
	BrakeStateMachine sm;
	const float v_along[] = {0.f, 1.f, 2.f, 2.85f, 2.95f, 2.8f, 2.75f, 2.65f, 2.f};
	const bool expected[] = {false, false, false, false, true, true, true, false, false};

	for (int i = 0; i < 9; i++) {
		BrakeStateMachine::Input in = base(kStart + i * 20 * kMs);
		in.safe_velocity = obstacle(3.f, 3.f, v_along[i] > 3.f, v_along[i]);
		EXPECT_EQ(sm.step(in).use_brake_accel, expected[i]) << "v_along " << v_along[i];
	}
}

TEST(BrakeStateMachineTest, resumeSpeedsUpAtNormalAccel)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(0.f, 0.f, true, 0.5f);
	EXPECT_TRUE(sm.step(in).use_brake_accel); // stopping

	// obstacle moved further: limiting state after the resume, vehicle at rest
	BrakeStateMachine::Output out{};

	for (uint64_t t = 20; t <= 2100; t += 20) {
		in = base(kStart + t * kMs);
		in.safe_velocity = obstacle(5.f, 3.f, false, 0.f);
		out = sm.step(in);
	}

	EXPECT_FALSE(sm.stopped());
	EXPECT_EQ(out.state, State::Limiting);
	EXPECT_FALSE(out.use_brake_accel);
}

TEST(BrakeStateMachineTest, clearPathUsesNormalAccel)
{
	BrakeStateMachine sm;
	BrakeStateMachine::Input in = base(kStart);
	in.safe_velocity = obstacle(1.f, 1.f, true, 1.5f);
	EXPECT_TRUE(sm.step(in).use_brake_accel);

	in.now += 20 * kMs;
	in.safe_velocity = SafeVelocityResult{};
	EXPECT_FALSE(sm.step(in).use_brake_accel);
}

