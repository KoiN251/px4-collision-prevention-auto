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
 * @file BrakeStateMachine.cpp
 */

#include "BrakeStateMachine.hpp"

namespace collision_stop
{

void BrakeStateMachine::reset()
{
	_stopped = false;
	_brake_accel_active = false;
	_stop_reason = StopReason::None;
	_no_data_start = 0;
	_clear_start = 0;
}

BrakeStateMachine::StopReason BrakeStateMachine::_evaluateStopReason(const Input &in) const
{
	if (!in.data_present) {
		return StopReason::NoData;
	}

	if (!in.has_direction) {
		return StopReason::None;
	}

	const SafeVelocityResult &sv = in.safe_velocity;

	if (sv.valid && (sv.critical || sv.stopping_distance <= _config.stop_margin)) {
		return StopReason::Obstacle;
	}

	// Blind in the travel direction: same as losing the sensor there.
	if (sv.unknown_ahead) {
		return StopReason::UnknownAhead;
	}

	return StopReason::None;
}

BrakeStateMachine::Output BrakeStateMachine::step(const Input &in)
{
	Output out{};

	if (!in.active) {
		reset();
		out.state = State::Inactive;
		return out;
	}

	if (in.data_present) {
		_no_data_start = 0;

	} else {
		if (_no_data_start == 0) {
			_no_data_start = in.now;
		}

		out.no_data_duration = (in.now - _no_data_start) * 1e-6f;
	}

	const StopReason reason = _evaluateStopReason(in);
	const SafeVelocityResult &sv = in.safe_velocity;

	if (reason != StopReason::None) {
		if (!_stopped) {
			_stop_count++;
		}

		// Report a new stop or a new cause, not every return from Stopped to Blocked near the margin.
		out.stop_event = !_stopped || reason != _stop_reason;
		_stopped = true;
		_stop_reason = reason;
		_clear_start = 0;

		out.state = reason == StopReason::NoData ? State::NoData
			    : (reason == StopReason::UnknownAhead ? State::UnknownAhead : State::Blocked);
		out.force_zero_velocity = true;
		out.use_brake_accel = true;
		out.velocity_limit = 0.f;
		return out;
	}

	if (_stopped) {
		// Resume only once the obstacle (if any) left more than resume_margin, so sensor noise around
		// the stop margin cannot make the vehicle stop and go.
		const bool path_clear = !in.has_direction || !sv.valid || sv.stopping_distance > _config.resume_margin;

		if (path_clear) {
			if (_clear_start == 0) {
				_clear_start = in.now;
			}

			out.clear_duration = (in.now - _clear_start) * 1e-6f;

			if (in.now - _clear_start >= _config.resume_delay) {
				_stopped = false;
				_stop_reason = StopReason::None;
				_clear_start = 0;
				_brake_accel_active = false; // speed up again at the normal acceleration (A15)
				out.resume_event = true;
			}

		} else {
			_clear_start = 0;
		}

		if (_stopped) {
			out.state = State::Stopped;
			out.force_zero_velocity = true;
			out.use_brake_accel = true;
			out.velocity_limit = 0.f;
			return out;
		}
	}

	if (!in.has_direction) {
		_brake_accel_active = false;
		out.state = State::NoDirection;
		return out;
	}

	if (!sv.valid) {
		_brake_accel_active = false;
		out.state = State::Clear;
		return out;
	}

	out.state = sv.braking_required ? State::Braking : State::Limiting;
	out.velocity_limit = sv.safe_velocity > 0.f ? sv.safe_velocity : 0.f;

	// A8 / A15: the safe velocity assumes the braking acceleration, so the smoother gets it as soon as
	// the vehicle reaches the speed limit (it has to slow down along it), but never to speed up:
	// PositionSmoothing has one acceleration limit for both, and speeding up at the braking tilt plus
	// the velocity controller feedback overshot CP_BRAKE_ANGLE by ~3 deg after a resume.
	const float speed_margin = sv.safe_velocity - sv.measured_velocity_parallel;

	if (speed_margin <= _config.brake_accel_enter_margin) {
		_brake_accel_active = true;

	} else if (speed_margin > _config.brake_accel_exit_margin) {
		_brake_accel_active = false;
	}

	out.use_brake_accel = _brake_accel_active;
	return out;
}

} // namespace collision_stop
