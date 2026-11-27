############################################################################
#
#   Copyright (c) 2026 PX4 Development Team. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in
#    the documentation and/or other materials provided with the
#    distribution.
# 3. Neither the name PX4 nor the names of its contributors may be
#    used to endorse or promote products derived from this software
#    without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
# OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
# AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
############################################################################


# Collision stop (stop-only collision prevention).
#   core/  pure C++ (no uORB, no time source): obstacle map, sensor fusion, stop limiter, brake state machine
#   px4/   PX4 adapters (uORB, parameters, commands)

px4_add_library(collision_stop
	core/BrakeStateMachine.cpp
	core/ObstacleMath.cpp
	core/SensorFusion.cpp
	core/StopLimiter.cpp
)
target_compile_options(collision_stop PRIVATE -Wno-cast-align)
target_include_directories(collision_stop PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(collision_stop PUBLIC mathlib)

px4_add_library(collision_stop_auto
	px4/CollisionStopAuto.cpp
)
target_link_libraries(collision_stop_auto PUBLIC CollisionPrevention collision_stop motion_planning)

px4_add_unit_gtest(SRC test/ObstacleMathTest.cpp LINKLIBS collision_stop)
px4_add_unit_gtest(SRC test/SensorFusionTest.cpp LINKLIBS collision_stop)
px4_add_unit_gtest(SRC test/StopLimiterTest.cpp LINKLIBS collision_stop)
px4_add_unit_gtest(SRC test/BrakeStateMachineTest.cpp LINKLIBS collision_stop)
