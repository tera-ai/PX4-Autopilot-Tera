/****************************************************************************
 *
 *   Copyright (c) 2025 Tera AI. All rights reserved.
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
 * 3. Neither the name Tera AI nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file EkfTera.hpp
 *
 * GPS-denied estimation lane for the Tera platform.
 *
 * Architecture:
 *   This module runs a standalone Ekf instance (from the ecl library) configured
 *   for GPS-denied operation. It fuses:
 *     - IMU data         (via sensor_combined)
 *     - External vision  (via vehicle_visual_odometry — from Jetson map-matching)
 *     - Magnetometer     (via vehicle_magnetometer — heading reference)
 *     - Barometer        (via vehicle_air_data — height reference)
 *
 *   It does NOT subscribe to vehicle_gps_position. GPS is disabled at the
 *   parameter level (ekf2_gps_ctrl = 0) so the ecl EKF never attempts GNSS fusion.
 *
 *   EKF2 (Lane 1) continues running unmodified with GPS enabled, publishing to
 *   vehicle_attitude / vehicle_local_position / vehicle_global_position.
 *
 *   EkfTera (Lane 2) publishes to the estimator_* topic variants, which EKF2
 *   leaves unused in single-instance mode (SENS_IMU_MODE=1). This means:
 *     - Zero topic conflict between the two lanes
 *     - Both lanes are logged independently in .ulg files
 *     - A future lane-switching mechanism can promote Lane 2 to primary
 *
 * @author Tirth Patel (Tera AI)
 */

#ifndef EKF_TERA_HPP
#define EKF_TERA_HPP

// ── ecl EKF library ────────────────────────────────────────────────────
#include "ekf.h"

// ── PX4 platform ───────────────────────────────────────────────────────
#include <float.h>
#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <px4_platform_common/time.h>

// ── uORB publications ──────────────────────────────────────────────────
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>

// ── uORB subscriptions ─────────────────────────────────────────────────
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>

// ── uORB topic definitions ─────────────────────────────────────────────
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/sensor_combined.h>
#include <uORB/topics/sensor_selection.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/estimator_status.h>
#include <uORB/topics/estimator_status_flags.h>
#include <uORB/topics/estimator_sensor_bias.h>
#include <uORB/topics/estimator_event_flags.h>

// ── Sensor-specific topic headers ──────────────────────────────────────
#include <uORB/topics/vehicle_air_data.h>          // Barometer
#include <uORB/topics/vehicle_magnetometer.h>       // Magnetometer
#include <uORB/topics/vehicle_optical_flow.h>       // Optical flow (future)

// ── External vision ────────────────────────────────────────────────────
// vehicle_visual_odometry carries the EV pose from the Jetson's map-matching
// pipeline via MAVROS /mavros/vision_pose/pose → MAVLink VISION_POSITION_ESTIMATE
#include <uORB/topics/vehicle_odometry.h>

using namespace time_literals;

class EkfTera final : public ModuleParams, public px4::ScheduledWorkItem
{
public:
	EkfTera() = delete;
	EkfTera(const px4::wq_config_t &config);
	~EkfTera() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	int print_status();

	bool should_exit() const { return _task_should_exit.load(); }
	void request_stop() { _task_should_exit.store(true); }

private:

	// ── Main work loop ─────────────────────────────────────────────────
	void Run() override;

	// ── Sensor update methods ──────────────────────────────────────────
	// Each of these reads the latest sample from the corresponding uORB
	// topic and pushes it into the ecl Ekf instance's ring buffer.
	void UpdateBaroSample(const hrt_abstime &now);
	void UpdateMagSample(const hrt_abstime &now);
	bool UpdateExtVisionSample(const hrt_abstime &now);
	void UpdateSystemFlags(const hrt_abstime &now);

	// ── Parameter configuration ────────────────────────────────────────
	// Called once at init and whenever PX4 parameters change. This is
	// where we enforce GPS-denied configuration on the ecl Ekf instance.
	void ConfigureEkfParams();

	// ── Publishers ─────────────────────────────────────────────────────
	// We publish to estimator_* topics so the data is logged without
	// conflicting with EKF2's vehicle_* publications.
	void PublishAttitude(const hrt_abstime &timestamp);
	void PublishLocalPosition(const hrt_abstime &timestamp);
	void PublishStatus(const hrt_abstime &timestamp);

	// ── Helper ─────────────────────────────────────────────────────────
	static constexpr float sq(float x) { return x * x; }

	// ── ecl EKF instance ───────────────────────────────────────────────
	// This is the same Ekf class used by EKF2, but configured differently.
	// It maintains its own state vector, covariance matrix, and ring buffers.
	Ekf _ekf;

	// Pointer to the ecl parameter struct inside _ekf. We write directly
	// to this struct to configure fusion modes, noise values, etc.
	parameters *_params{nullptr};

	// ── Module state ───────────────────────────────────────────────────
	px4::atomic_bool _task_should_exit{false};
	bool _callback_registered{false};
	bool _initialized{false};

	// ── Perf counters ──────────────────────────────────────────────────
	perf_counter_t _ekf_update_perf{perf_alloc(PC_ELAPSED, "ekf_tera: update")};
	perf_counter_t _msg_missed_imu_perf{perf_alloc(PC_COUNT, "ekf_tera: IMU missed")};

	// ── IMU state tracking ─────────────────────────────────────────────
	uint64_t _integrated_time_us{0};
	uint64_t _start_time_us{0};
	int64_t _last_time_slip_us{0};

	uint32_t _device_id_accel{0};
	uint32_t _device_id_gyro{0};
	uint8_t _accel_calibration_count{0};
	uint8_t _gyro_calibration_count{0};

	// ── Magnetometer state ─────────────────────────────────────────────
	uint32_t _device_id_mag{0};
	uint8_t _mag_calibration_count{0};

	// ── Barometer state ────────────────────────────────────────────────
	uint32_t _device_id_baro{0};
	uint8_t _baro_calibration_count{0};

	// ── Subscriptions ──────────────────────────────────────────────────
	// sensor_combined is the IMU data source in single-instance mode.
	// It fires the callback that drives the Run() loop.
	uORB::SubscriptionCallbackWorkItem _sensor_combined_sub{this, ORB_ID(sensor_combined)};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _sensor_selection_sub{ORB_ID(sensor_selection)};
	uORB::Subscription _status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};

	// Sensor subscriptions
	uORB::Subscription _airdata_sub{ORB_ID(vehicle_air_data)};
	uORB::Subscription _magnetometer_sub{ORB_ID(vehicle_magnetometer)};
	uORB::Subscription _ev_odom_sub{ORB_ID(vehicle_visual_odometry)};

	// ── Publications ───────────────────────────────────────────────────
	// estimator_* topics: these are the multi-instance variants that EKF2
	// does NOT use in single-instance mode. ekf_tera owns instance 0 of
	// these topics, giving us clean separation for logging and comparison.
	uORB::PublicationMulti<vehicle_attitude_s>        _attitude_pub{ORB_ID(estimator_attitude)};
	uORB::PublicationMulti<vehicle_local_position_s>  _local_position_pub{ORB_ID(estimator_local_position)};
	uORB::PublicationMulti<vehicle_global_position_s> _global_position_pub{ORB_ID(estimator_global_position)};
	uORB::PublicationMulti<vehicle_odometry_s>        _odometry_pub{ORB_ID(estimator_odometry)};
	uORB::PublicationMulti<estimator_status_s>        _estimator_status_pub{ORB_ID(estimator_status)};
	uORB::PublicationMulti<estimator_sensor_bias_s>   _estimator_sensor_bias_pub{ORB_ID(estimator_sensor_bias)};

	// ── PX4 parameters (EKFT_ prefix) ──────────────────────────────────
	// We define a minimal set of our own parameters. Most ecl EKF tuning
	// values are hardcoded in ConfigureEkfParams() for the GPS-denied case.
	//
	// TODO(tirth): Expand this parameter set as tuning needs emerge.
	//              For now, EV noise and delay are the critical ones.
	DEFINE_PARAMETERS(
		// External vision noise and delay
		(ParamFloat<px4::params::EKFT_EVP_NOISE>)  _param_ekft_evp_noise,   ///< EV position noise (m)
		(ParamFloat<px4::params::EKFT_EVA_NOISE>)  _param_ekft_eva_noise,   ///< EV attitude noise (rad)
		(ParamFloat<px4::params::EKFT_EV_DELAY>)   _param_ekft_ev_delay,    ///< EV measurement delay (ms)

		// Magnetometer
		(ParamFloat<px4::params::EKFT_MAG_NOISE>)  _param_ekft_mag_noise,   ///< Mag heading noise (rad)

		// Barometer
		(ParamFloat<px4::params::EKFT_BARO_NOISE>) _param_ekft_baro_noise   ///< Baro height noise (m)
	)
};

#endif // !EKF_TERA_HPP
