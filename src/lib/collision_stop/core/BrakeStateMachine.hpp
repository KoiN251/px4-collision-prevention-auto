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
 * @file BrakeStateMachine.hpp
 *
 * Auto collision-stop decisions over time. Stop-only, the vehicle stays in Mission:
 *  - obstacle inside the stop margin (or critical), obstacle data lost, or an unknown bin in the
 *    travel direction -> forced stop (zero velocity, position held by the smoother);
 *  - once stopped, the mission continues by itself after the path stayed clear for resume_delay.
 * No mode change is requested (no Hold), so slowing down at a waypoint can never trigger a stop.
 * Time is passed in, no uORB.
 *
 * Values of State match collision_stop_status STATE_*.
 */

#pragma once

#include "StopLimiter.hpp"

namespace collision_stop
{

class BrakeStateMachine
{
public:
	enum class State : uint8_t {
		Inactive = 0,
		NoData = 1,      ///< no fresh obstacle data -> stop
		NoDirection = 2, ///< no travel direction, limits untouched
		Clear = 3,       ///< no relevant obstacle
		Stopped = 4,     ///< stop cause gone, waiting for the path to stay clear
		Limiting = 5,    ///< obstacle in the corridor, speed limited
		Braking = 6,     ///< limiting and faster than the safe velocity
		Blocked = 7,     ///< obstacle within the stop margin / critical -> stop
		UnknownAhead = 8, ///< unknown bin in the travel direction -> stop
	};

	enum class StopReason : uint8_t { None = 0, Obstacle = 1, NoData = 2, UnknownAhead = 3 };

	struct Config {
		float stop_margin{0.2f};          ///< [m] stopping distance at or below which the path is blocked
		float resume_margin{0.5f};        ///< [m] stopping distance needed for the path to count as clear again
		uint64_t resume_delay{2000000};   ///< [us] CP_RESUME_T: clear for this long before the mission continues
		float brake_accel_enter_margin{0.1f}; ///< [m/s] use the braking acceleration from v_along >= v_safe - this
		float brake_accel_exit_margin{0.3f};  ///< [m/s] back to the normal acceleration below v_safe - this
	};

	struct Input {
		uint64_t now{0};
		bool active{false};        ///< CP enabled, Mission, applicable waypoint type
		bool data_present{false};
		bool has_direction{false}; ///< a travel direction is known
		SafeVelocityResult safe_velocity{};
	};

	struct Output {
		State state{State::Inactive};
		bool force_zero_velocity{false};
		bool use_brake_accel{false};     ///< smoother may use the braking acceleration (only while slowing down)
		float velocity_limit{INFINITY};  ///< [m/s] cruise / max velocity cap, INFINITY = no cap
		bool stop_event{false};          ///< a new stop reason started this cycle (report it)
		bool resume_event{false};        ///< the mission continues this cycle (report it)
		float no_data_duration{0.f};     ///< [s]
		float clear_duration{0.f};       ///< [s] path clear while stopped
	};

	BrakeStateMachine() = default;
	explicit BrakeStateMachine(const Config &config) : _config(config) {}

	void setConfig(const Config &config) { _config = config; }

	/** Clear the stop and the timers (mode change, task activation) */
	void reset();

	/** Main decision for this cycle */
	Output step(const Input &in);

	bool stopped() const { return _stopped; }
	StopReason stopReason() const { return _stop_reason; }
	uint16_t stopCount() const { return _stop_count; }

private:
	StopReason _evaluateStopReason(const Input &in) const;

	Config _config{};

	bool _stopped{false};
	bool _brake_accel_active{false}; ///< A15: braking acceleration only while slowing down, hysteresis
	StopReason _stop_reason{StopReason::None}; ///< cause of the current stop (last one seen), None when not stopped
	uint64_t _no_data_start{0};
	uint64_t _clear_start{0};
	uint16_t _stop_count{0}; ///< total stops, never reset (debug)
};

} // namespace collision_stop
