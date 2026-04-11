############################################################################
#
#   Copyright (c) 2026 Tera AI. All rights reserved.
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
# 3. Neither the name Tera AI nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
#############################################################################

# ──────────────────────────────────────────────────────────────────────────
# ekf_tera — GPS-denied estimation lane
#
# BUILD STRATEGY:
#   The ecl EKF library lives in src/modules/ekf2/EKF/ and is compiled
#   directly into EKF2's module binary. Since PX4 doesn't expose it as a
#   shared library target, we compile the same sources into our module
#   independently. This gives us:
#     - A completely independent Ekf instance (separate state, covariance)
#     - No link-time dependency on the ekf2 module
#     - Freedom to configure the ecl parameters differently
#
#   The tradeoff is duplicate compilation (~30 source files), which adds
#   ~5s to a clean build. For a cleaner long-term solution, the ecl EKF
#   could be extracted into src/lib/ecl_ekf/ as a static library.
#
# KCONFIG FLAGS:
#   This module reuses the EKF2 Kconfig flags (CONFIG_EKF2_*) for
#   conditional compilation of aid sources. This means:
#     - CONFIG_EKF2_EXTERNAL_VISION must be enabled (it is by default)
#     - CONFIG_EKF2_BAROMETER must be enabled (it is by default)
#     - CONFIG_EKF2_MAGNETOMETER must be enabled (it is by default)
#     - CONFIG_EKF2_GNSS should remain enabled (ekf2 needs it; we just
#       don't call UpdateGpsSample, but the compiled code is harmless)
# ──────────────────────────────────────────────────────────────────────────

# Path to the ecl EKF sources inside the ekf2 module
set(EKF2_SRC_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../ekf2)
set(EKF_DIR ${EKF2_SRC_DIR}/EKF)

# The symforce-generated derivation headers live alongside the EKF sources
set(EKF_DERIVATION_INCLUDE_PATH "${EKF_DIR}/python/ekf_derivation/..")

# ── Core EKF sources (always needed) ───────────────────────────────────
set(EKF_SRCS
	${EKF_DIR}/control.cpp
	${EKF_DIR}/covariance.cpp
	${EKF_DIR}/ekf.cpp
	${EKF_DIR}/ekf_helper.cpp
	${EKF_DIR}/estimator_interface.cpp
	${EKF_DIR}/height_control.cpp
	${EKF_DIR}/velocity_fusion.cpp
	${EKF_DIR}/position_fusion.cpp
	${EKF_DIR}/yaw_fusion.cpp

	${EKF_DIR}/imu_down_sampler/imu_down_sampler.cpp

	${EKF_DIR}/aid_sources/fake_height_control.cpp
	${EKF_DIR}/aid_sources/fake_pos_control.cpp
	${EKF_DIR}/aid_sources/ZeroGyroUpdate.cpp
	${EKF_DIR}/aid_sources/ZeroVelocityUpdate.cpp
	${EKF_DIR}/aid_sources/zero_innovation_heading_update.cpp
)

# ── External Vision (required for ekf_tera) ────────────────────────────
if(CONFIG_EKF2_EXTERNAL_VISION)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/external_vision/ev_control.cpp
		${EKF_DIR}/aid_sources/external_vision/ev_height_control.cpp
		${EKF_DIR}/aid_sources/external_vision/ev_pos_control.cpp
		${EKF_DIR}/aid_sources/external_vision/ev_vel_control.cpp
		${EKF_DIR}/aid_sources/external_vision/ev_yaw_control.cpp
	)
endif()

# ── Barometer (height reference) ───────────────────────────────────────
if(CONFIG_EKF2_BAROMETER)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/barometer/baro_height_control.cpp
	)
endif()

# ── Magnetometer (heading reference) ───────────────────────────────────
if(CONFIG_EKF2_MAGNETOMETER)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/magnetometer/mag_control.cpp
		${EKF_DIR}/aid_sources/magnetometer/mag_fusion.cpp
	)
endif()

# ── GNSS (compiled but never called — needed for the ecl library to
#    link cleanly since the Kconfig flag is shared with ekf2) ───────────
if(CONFIG_EKF2_GNSS)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/gnss/gnss_checks.cpp
		${EKF_DIR}/aid_sources/gnss/gnss_height_control.cpp
		${EKF_DIR}/aid_sources/gnss/gps_control.cpp
	)

	if(CONFIG_EKF2_GNSS_YAW)
		list(APPEND EKF_SRCS
			${EKF_DIR}/aid_sources/gnss/gnss_yaw_control.cpp
		)
	endif()
endif()

# ── Gravity fusion (helps with tilt alignment) ─────────────────────────
if(CONFIG_EKF2_GRAVITY_FUSION)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/gravity/gravity_fusion.cpp
	)
endif()

# ── Terrain (optional, for future range finder integration) ────────────
if(CONFIG_EKF2_TERRAIN)
	list(APPEND EKF_SRCS ${EKF_DIR}/terrain_control.cpp)
endif()

# ── Wind estimation (needed if airspeed/drag compiled in) ──────────────
if(CONFIG_EKF2_WIND)
	list(APPEND EKF_SRCS ${EKF_DIR}/wind.cpp)
endif()

# ── Optical flow (future) ──────────────────────────────────────────────
if(CONFIG_EKF2_OPTICAL_FLOW)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/optical_flow/optical_flow_control.cpp
		${EKF_DIR}/aid_sources/optical_flow/optical_flow_fusion.cpp
	)
endif()

# ── Range finder (future) ──────────────────────────────────────────────
if(CONFIG_EKF2_RANGE_FINDER)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/range_finder/range_finder_consistency_check.cpp
		${EKF_DIR}/aid_sources/range_finder/range_height_control.cpp
		${EKF_DIR}/aid_sources/range_finder/range_height_fusion.cpp
		${EKF_DIR}/aid_sources/range_finder/sensor_range_finder.cpp
	)
endif()

# ── Sideslip / Drag / Airspeed (probably not needed, but included for
#    link compatibility with the ecl library) ───────────────────────────
if(CONFIG_EKF2_SIDESLIP)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/sideslip/sideslip_fusion.cpp
	)
endif()

if(CONFIG_EKF2_DRAG_FUSION)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/drag/drag_fusion.cpp
	)
endif()

if(CONFIG_EKF2_AIRSPEED)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/airspeed/airspeed_fusion.cpp
	)
endif()

if(CONFIG_EKF2_AUXVEL)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/auxvel/auxvel_fusion.cpp
	)
endif()

if(CONFIG_EKF2_AUX_GLOBAL_POSITION)
	list(APPEND EKF_SRCS
		${EKF_DIR}/aid_sources/aux_global_position/aux_global_position.cpp
		${EKF_DIR}/aid_sources/aux_global_position/aux_global_position_control.cpp
	)
endif()

# ── Symforce generated files ───────────────────────────────────────────
set(EKF_GENERATED_FILES
	${EKF_DIR}/python/ekf_derivation/generated/state.h
)

# ── Conditional library dependencies ────────────────────────────────────
set(EKF_TERA_LIBS)
if(CONFIG_EKF2_GNSS)
	list(APPEND EKF_TERA_LIBS yaw_estimator)
endif()

# ═══════════════════════════════════════════════════════════════════════════
# Module definition
# ═══════════════════════════════════════════════════════════════════════════

px4_add_module(
	MODULE modules__ekf_tera
	MAIN ekf_tera
	COMPILE_FLAGS
		${MAX_CUSTOM_OPT_LEVEL}
		-fno-associative-math
	INCLUDES
		${EKF_DIR}
		${EKF_DIR}/aid_sources
		${EKF_DERIVATION_INCLUDE_PATH}
	PRIORITY
		"SCHED_PRIORITY_MAX - 20"    # slightly lower than EKF2 (-18)
	STACK_MAX
		3600
	SRCS
		${EKF_SRCS}

		EkfTera.cpp
		EkfTera.hpp

		${EKF_GENERATED_FILES}

	MODULE_CONFIG
		module.yaml

	DEPENDS
		geo
		hysteresis
		perf
		px4_work_queue
		world_magnetic_model
		lat_lon_alt
		bias_estimator
		output_predictor
		${EKF_TERA_LIBS}

	UNITY_BUILD
)
