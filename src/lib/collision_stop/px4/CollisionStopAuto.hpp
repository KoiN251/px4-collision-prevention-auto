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
 * @file CollisionStopAuto.hpp
 *
 * PX4 adapter of collision stop for FlightTaskAuto (Mission only).
 * Owns the sensor input (CollisionPrevention -> collision_stop::SensorFusion), runs
 * StopLimiter + BrakeStateMachine, applies the result to PositionSmoothing (speed limit or
 * forced stop, the vehicle stays in Mission), reports stop / resume and publishes collision_stop_status.
 *
 * Hook in FlightTaskAuto: one member, reset() in activate(), update() after _updateTrajConstraints().
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <lib/collision_prevention/CollisionPrevention.hpp>
#include <lib/collision_stop/core/BrakeStateMachine.hpp>
#include <lib/motion_planning/PositionSmoothing.hpp>
#include <px4_platform_common/module_params.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/collision_stop_status.h>

class CollisionStopAuto : public ModuleParams
{
public:
	explicit CollisionStopAuto(ModuleParams *parent);
	~CollisionStopAuto() override = default;

	struct Input {
		uint8_t nav_state{0};
		uint8_t waypoint_type{0};          ///< for the status message only
		bool applicable_waypoint_type{false}; ///< position / velocity / loiter (not takeoff / land / idle)
		matrix::Vector2f position{};
		matrix::Vector2f velocity{};
		matrix::Vector2f position_setpoint{}; ///< current target
		matrix::Vector2f velocity_setpoint{}; ///< last velocity setpoint
		float mc_cruise_speed{NAN};        ///< cruise speed requested by the mission
		float xy_vel_max{NAN};             ///< MPC_XY_VEL_MAX
		float acc_hor{NAN};                ///< MPC_ACC_HOR
		float jerk{NAN};                   ///< MPC_JERK_AUTO
		bool emergency_braking{false};     ///< PX4 emergency braking active: keep its acceleration limit
	};

	/** Clear the stop and the timers (task activation) */
	void reset();

	/**
	 * Limit the smoother or force a stop for the current cycle.
	 * @param force_zero_velocity in: stop requested by the task (yaw align, emergency braking), out: OR'ed with CP
	 */
	void update(const Input &in, PositionSmoothing &smoothing, bool &force_zero_velocity);

private:
	void _publishStatus(const Input &in, const collision_stop::BrakeStateMachine::Output &out,
			    bool force_zero_velocity);
	void _reportEvents(const collision_stop::BrakeStateMachine::Output &out);

	CollisionPrevention _collision_prevention{this}; ///< sensor input (shared with Manual)
	collision_stop::BrakeStateMachine _state_machine{};
	uint8_t _last_nav_state{UINT8_MAX};

	collision_stop_status_s _status{};
	uORB::Publication<collision_stop_status_s> _status_pub{ORB_ID(collision_stop_status)};
	orb_advert_t _mavlink_log_pub{nullptr};

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::CP_AUTO_EN>) _param_cp_auto_en,
		(ParamFloat<px4::params::CP_DIST>) _param_cp_dist,
		(ParamFloat<px4::params::CP_MAX_ANGLE>) _param_cp_max_angle,
		(ParamFloat<px4::params::CP_BRAKE_ANGLE>) _param_cp_brake_angle,
		(ParamFloat<px4::params::CP_RESUME_T>) _param_cp_resume_t,
		(ParamFloat<px4::params::CP_PATH_W>) _param_cp_path_w,
		(ParamFloat<px4::params::MPC_TILTMAX_AIR>) _param_mpc_tiltmax_air
	)
};
