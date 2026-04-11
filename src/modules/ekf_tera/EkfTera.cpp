/****************************************************************************
 *
 *   Copyright (c) 2026 Tera AI. All rights reserved.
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
 * @file EkfTera.cpp
 *
 * GPS-denied estimation lane for Tera.
 *
 * This module instantiates the ecl EKF library independently from EKF2,
 * configures it for GPS-denied operation with external vision fusion,
 * and publishes estimates to estimator_* topics for logging and comparison.
 *
 * @author Tirth Patel (Tera AI)
 */

#include "EkfTera.hpp"

using namespace time_literals;
using matrix::Eulerf;
using matrix::Quatf;
using matrix::Vector3f;

// ═══════════════════════════════════════════════════════════════════════════
// Module instance — single static pointer (no multi-instance for this module)
// ═══════════════════════════════════════════════════════════════════════════
static px4::atomic<EkfTera *> _object{nullptr};

// ═══════════════════════════════════════════════════════════════════════════
// Constructor / Destructor
// ═══════════════════════════════════════════════════════════════════════════

EkfTera::EkfTera(const px4::wq_config_t &config) :
	ModuleParams(nullptr),
	ScheduledWorkItem("ekf_tera", config),
	_params(_ekf.getParamHandle())
{
	// Advertise publications immediately so uORB instance numbers are stable
	// and logging can begin as soon as the module starts.

	_attitude_pub.advertise();
	_local_position_pub.advertise();
	_global_position_pub.advertise();
	_odometry_pub.advertise();
	_estimator_status_pub.advertise();
	_estimator_sensor_bias_pub.advertise();

	// Apply GPS-denied configuration to the ecl EKF parameter struct.
	// This MUST happen before the first call to _ekf.update().
	ConfigureEkfParams();
}

EkfTera::~EkfTera()
{
	perf_free(_ekf_update_perf);
	perf_free(_msg_missed_imu_perf);
}

// ═══════════════════════════════════════════════════════════════════════════
// ConfigureEkfParams — enforce GPS-denied + EV-enabled configuration
// ═══════════════════════════════════════════════════════════════════════════
//
// This is the heart of the Lane 2 design. We write directly to the ecl
// parameter struct to ensure:
//   - GPS is completely disabled (ekf2_gps_ctrl = 0)
//   - External vision position + yaw are enabled
//   - Baro is the height reference (until EV height is trusted)
//   - Mag is used for heading initialization
//
// These values override whatever PX4 global EKF2_* parameters are set,
// because this is a separate Ekf instance with its own parameter struct.
//
void EkfTera::ConfigureEkfParams()
{
	// ── GPS: completely disabled ────────────────────────────────────────
	// The ecl EKF will never attempt GNSS fusion on this instance.
	// No GPS subscription exists in this module, but we also zero the
	// control param as a belt-and-suspenders measure.
	_params->ekf2_gps_ctrl = 0;

	// ── External Vision: enable horizontal position + yaw ──────────────
	// Bit field: bit 0 = HPOS, bit 1 = VPOS, bit 2 = VEL, bit 3 = YAW
	// We start with HPOS + YAW (0b1001 = 9). Add VPOS (bit 1) or VEL
	// (bit 2) as the map-matching pipeline matures.
	_params->ekf2_ev_ctrl = 1;   // HPOS | YAW

	// EV measurement delay — how far behind real-time the Jetson's
	// vision corrections arrive (milliseconds). This accounts for
	// image capture → map-matching → MAVROS → PX4 pipeline latency.
	_params->ekf2_ev_delay = _param_ekft_ev_delay.get();

	// EV noise floors — the ecl EKF uses these as minimum observation
	// noise. The actual noise can come from the EV message if
	// EKF2_EV_NOISE_MD=0, but we set sane defaults here.
	_params->ekf2_evp_noise = _param_ekft_evp_noise.get();
	_params->ekf2_eva_noise = _param_ekft_eva_noise.get();

	// ── Barometer: enabled as height reference ─────────────────────────
	_params->ekf2_baro_ctrl = 1;
	_params->ekf2_baro_noise = _param_ekft_baro_noise.get();
	_params->ekf2_hgt_ref = 0;   // 0 = baro (default)

	// ── Magnetometer: heading-only fusion ──────────────────────────────
	// MagFuseType::HEADING = 1 — fuse mag heading, not full 3D field.
	// This is appropriate for urban environments where field distortion
	// makes 3D mag fusion unreliable.
	_params->ekf2_mag_type = 1;  // heading only
	_params->ekf2_mag_noise = _param_ekft_mag_noise.get();

	// ── IMU ────────────────────────────────────────────────────────────
	// Use the same defaults as stock EKF2. These can be tuned later
	// via dedicated EKFT_ parameters if needed.
	// (The ecl library initializes these to sane defaults already.)

	// Push parameters into the ecl EKF's internal structures
	_ekf.updateParameters();
}

// ═══════════════════════════════════════════════════════════════════════════
// Run — main work loop, driven by sensor_combined callback
// ═══════════════════════════════════════════════════════════════════════════
//
// This mirrors the structure of EKF2::Run() but is dramatically simplified:
//   1. Read IMU from sensor_combined
//   2. Feed baro, mag, EV samples
//   3. Call _ekf.update()
//   4. Publish estimates
//
// GPS subscription is completely absent — not gated, not conditionally
// compiled, just not here.
//
void EkfTera::Run()
{
	if (should_exit()) {
		_sensor_combined_sub.unregisterCallback();
		return;
	}

	// ── Parameter updates ──────────────────────────────────────────────
	if (_parameter_update_sub.updated() || !_callback_registered) {
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);

		updateParams();
		ConfigureEkfParams();
	}

	// ── Register callback on first run ─────────────────────────────────
	if (!_callback_registered) {
		_callback_registered = _sensor_combined_sub.registerCallback();

		if (!_callback_registered) {
			PX4_WARN("ekf_tera: sensor_combined callback registration failed, retrying...");
			ScheduleDelayed(10_ms);
			return;
		}

		PX4_INFO("ekf_tera: started — GPS-denied lane active");
	}

	// ── Read IMU data from sensor_combined ─────────────────────────────
	bool imu_updated = false;
	imuSample imu_sample_new{};
	hrt_abstime imu_dt = 0;

	{
		const unsigned last_generation = _sensor_combined_sub.get_last_generation();
		sensor_combined_s sensor_combined;
		imu_updated = _sensor_combined_sub.update(&sensor_combined);

		if (imu_updated && (_sensor_combined_sub.get_last_generation() != last_generation + 1)) {
			perf_count(_msg_missed_imu_perf);
		}

		if (imu_updated) {
			// Convert sensor_combined's raw rates/accels into the ecl
			// imuSample format (delta angles and delta velocities).
			imu_sample_new.time_us = sensor_combined.timestamp;
			imu_sample_new.delta_ang_dt = sensor_combined.gyro_integral_dt * 1.e-6f;
			imu_sample_new.delta_ang = Vector3f{sensor_combined.gyro_rad} * imu_sample_new.delta_ang_dt;
			imu_sample_new.delta_vel_dt = sensor_combined.accelerometer_integral_dt * 1.e-6f;
			imu_sample_new.delta_vel = Vector3f{sensor_combined.accelerometer_m_s2} * imu_sample_new.delta_vel_dt;

			if (sensor_combined.accelerometer_clipping > 0) {
				imu_sample_new.delta_vel_clipping[0] = sensor_combined.accelerometer_clipping & sensor_combined_s::CLIPPING_X;
				imu_sample_new.delta_vel_clipping[1] = sensor_combined.accelerometer_clipping & sensor_combined_s::CLIPPING_Y;
				imu_sample_new.delta_vel_clipping[2] = sensor_combined.accelerometer_clipping & sensor_combined_s::CLIPPING_Z;
			}

			imu_dt = sensor_combined.gyro_integral_dt;

			// Handle calibration changes
			if (sensor_combined.accel_calibration_count != _accel_calibration_count) {
				_ekf.resetAccelBias();
				_accel_calibration_count = sensor_combined.accel_calibration_count;
			}

			if (sensor_combined.gyro_calibration_count != _gyro_calibration_count) {
				_ekf.resetGyroBias();
				_gyro_calibration_count = sensor_combined.gyro_calibration_count;
			}
		}

		// Track device IDs from sensor_selection
		if (_sensor_selection_sub.updated() || (_device_id_accel == 0 || _device_id_gyro == 0)) {
			sensor_selection_s sensor_selection;

			if (_sensor_selection_sub.copy(&sensor_selection)) {
				if (_device_id_accel != sensor_selection.accel_device_id) {
					_device_id_accel = sensor_selection.accel_device_id;
					_ekf.resetAccelBias();
				}

				if (_device_id_gyro != sensor_selection.gyro_device_id) {
					_device_id_gyro = sensor_selection.gyro_device_id;
					_ekf.resetGyroBias();
				}
			}
		}
	}

	// ── Main update: only when IMU data arrives ────────────────────────
	if (imu_updated) {
		const hrt_abstime now = imu_sample_new.time_us;

		// Push IMU data into the ecl EKF's ring buffer
		_ekf.setIMUData(imu_sample_new);

		// Track time slippage
		if (_start_time_us > 0) {
			_integrated_time_us += imu_dt;
			_last_time_slip_us = (imu_sample_new.time_us - _start_time_us) - _integrated_time_us;
		} else {
			_start_time_us = imu_sample_new.time_us;
			_last_time_slip_us = 0;
		}

		// ── Feed sensor samples ────────────────────────────────────
		// Order matters: baro and mag first (fast, low-latency),
		// then EV (higher latency from the Jetson pipeline).
		UpdateBaroSample(now);
		UpdateMagSample(now);
		UpdateExtVisionSample(now);
		UpdateSystemFlags(now);

		// ── Note: GPS is intentionally absent here ─────────────────
		// No UpdateGpsSample(). No vehicle_gps_position subscription.
		// This is the whole point of Lane 2.

		// ── Run the EKF prediction + update cycle ──────────────────
		const hrt_abstime ekf_update_start = hrt_absolute_time();

		if (_ekf.update()) {
			perf_set_elapsed(_ekf_update_perf, hrt_elapsed_time(&ekf_update_start));

			// Publish estimates to estimator_* topics
			PublishLocalPosition(now);
			PublishStatus(now);
		}

		// Attitude is published from the output predictor every cycle,
		// even when the EKF delayed-state update doesn't fire.
		PublishAttitude(now);
	}

	// Backup timeout — ensure we keep running even if sensor_combined
	// stops publishing temporarily
	ScheduleDelayed(100_ms);
}

// ═══════════════════════════════════════════════════════════════════════════
// Sensor update methods
// ═══════════════════════════════════════════════════════════════════════════

void EkfTera::UpdateBaroSample(const hrt_abstime &now)
{
	vehicle_air_data_s airdata;

	if (_airdata_sub.update(&airdata)) {
		bool reset = false;

		if (airdata.baro_device_id != _device_id_baro) {
			reset = true;
		} else if (airdata.calibration_count != _baro_calibration_count) {
			reset = true;
		}

		if (reset) {
			_device_id_baro = airdata.baro_device_id;
			_baro_calibration_count = airdata.calibration_count;
		}

		_ekf.set_air_density(airdata.rho);
		_ekf.setBaroData(baroSample{airdata.timestamp_sample, airdata.baro_alt_meter, reset});
	}
}

void EkfTera::UpdateMagSample(const hrt_abstime &now)
{
	vehicle_magnetometer_s magnetometer;

	if (_magnetometer_sub.update(&magnetometer)) {
		bool reset = false;

		if (magnetometer.device_id != _device_id_mag) {
			reset = true;
		} else if (magnetometer.calibration_count != _mag_calibration_count) {
			reset = true;
		}

		if (reset) {
			_device_id_mag = magnetometer.device_id;
			_mag_calibration_count = magnetometer.calibration_count;
		}

		_ekf.setMagData(magSample{magnetometer.timestamp_sample, Vector3f{magnetometer.magnetometer_ga}, reset});
	}
}

bool EkfTera::UpdateExtVisionSample(const hrt_abstime &now)
{
	// ── External vision from the Jetson map-matching pipeline ───────
	//
	// The data flow is:
	//   Jetson (map-matching) → ROS2 /mavros/vision_pose/pose
	//     → MAVLink VISION_POSITION_ESTIMATE → PX4 vehicle_visual_odometry
	//
	// This is the same topic that EKF2 reads from. Both modules can
	// safely subscribe to the same topic — uORB supports multiple readers.
	//
	bool new_ev_odom = false;
	vehicle_odometry_s ev_odom;

	if (_ev_odom_sub.update(&ev_odom)) {

		extVisionSample ev_data{};
		ev_data.pos.setNaN();
		ev_data.vel.setNaN();
		ev_data.quat.setNaN();

		// ── Position ───────────────────────────────────────────────
		const Vector3f ev_odom_pos(ev_odom.position);

		if (ev_odom_pos.isAllFinite()) {
			bool position_frame_valid = false;

			switch (ev_odom.pose_frame) {
			case vehicle_odometry_s::POSE_FRAME_NED:
				ev_data.pos_frame = PositionFrame::LOCAL_FRAME_NED;
				position_frame_valid = true;
				break;

			case vehicle_odometry_s::POSE_FRAME_FRD:
				ev_data.pos_frame = PositionFrame::LOCAL_FRAME_FRD;
				position_frame_valid = true;
				break;
			}

			if (position_frame_valid) {
				ev_data.pos = ev_odom_pos;

				const float evp_noise_var = sq(_params->ekf2_evp_noise);
				const Vector3f ev_odom_pos_var(ev_odom.position_variance);

				if (ev_odom_pos_var.isAllFinite()) {
					ev_data.position_var(0) = fmaxf(evp_noise_var, ev_odom_pos_var(0));
					ev_data.position_var(1) = fmaxf(evp_noise_var, ev_odom_pos_var(1));
					ev_data.position_var(2) = fmaxf(evp_noise_var, ev_odom_pos_var(2));
				} else {
					ev_data.position_var.setAll(evp_noise_var);
				}

				new_ev_odom = true;
			}
		}

		// ── Orientation (quaternion) ───────────────────────────────
		const Quatf ev_odom_q(ev_odom.q);
		const bool non_zero = (fabsf(ev_odom_q(0)) > 0.f) || (fabsf(ev_odom_q(1)) > 0.f)
				      || (fabsf(ev_odom_q(2)) > 0.f) || (fabsf(ev_odom_q(3)) > 0.f);
		const float eps = 1e-5f;
		const bool no_element_larger_than_one = (fabsf(ev_odom_q(0)) <= 1.f + eps)
						       && (fabsf(ev_odom_q(1)) <= 1.f + eps)
						       && (fabsf(ev_odom_q(2)) <= 1.f + eps)
						       && (fabsf(ev_odom_q(3)) <= 1.f + eps);
		const bool norm_in_tolerance = fabsf(1.f - ev_odom_q.norm()) <= eps;
		const bool orientation_valid = ev_odom_q.isAllFinite() && non_zero
					       && no_element_larger_than_one && norm_in_tolerance;

		if (orientation_valid) {
			ev_data.quat = ev_odom_q;
			ev_data.quat.normalize();

			const float eva_noise_var = sq(_params->ekf2_eva_noise);
			const Vector3f ev_odom_q_var(ev_odom.orientation_variance);

			if (ev_odom_q_var.isAllFinite()) {
				ev_data.orientation_var(0) = fmaxf(eva_noise_var, ev_odom_q_var(0));
				ev_data.orientation_var(1) = fmaxf(eva_noise_var, ev_odom_q_var(1));
				ev_data.orientation_var(2) = fmaxf(eva_noise_var, ev_odom_q_var(2));
			} else {
				ev_data.orientation_var.setAll(eva_noise_var);
			}

			new_ev_odom = true;
		}

		// ── Velocity (future — not used yet) ──────────────────────
		// TODO(tirth): Enable velocity fusion once the map-matching
		// pipeline outputs velocity estimates.

		// ── Push into ecl EKF ──────────────────────────────────────
		ev_data.time_us = ev_odom.timestamp_sample;
		ev_data.reset_counter = ev_odom.reset_counter;
		ev_data.quality = ev_odom.quality;

		if (new_ev_odom) {
			_ekf.setExtVisionData(ev_data);
		}
	}

	return new_ev_odom;
}

void EkfTera::UpdateSystemFlags(const hrt_abstime &now)
{
	if (_status_sub.updated() || _vehicle_land_detected_sub.updated()) {

		systemFlagUpdate flags{};
		flags.time_us = now;

		vehicle_status_s vehicle_status;

		if (_status_sub.copy(&vehicle_status) && (now < vehicle_status.timestamp + 3_s)) {
			flags.in_air = (vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED);
			flags.is_fixed_wing = (vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
		}

		vehicle_land_detected_s vehicle_land_detected;

		if (_vehicle_land_detected_sub.copy(&vehicle_land_detected)
		    && (now < vehicle_land_detected.timestamp + 3_s)) {
			flags.at_rest = vehicle_land_detected.at_rest;
			flags.in_air = !vehicle_land_detected.landed;
			flags.gnd_effect = vehicle_land_detected.in_ground_effect;
		}

		_ekf.setSystemFlagData(flags);
	}
}

// ═══════════════════════════════════════════════════════════════════════════
// Publishers
// ═══════════════════════════════════════════════════════════════════════════

void EkfTera::PublishAttitude(const hrt_abstime &timestamp)
{
	if (_ekf.attitude_valid()) {
		vehicle_attitude_s att;
		att.timestamp_sample = timestamp;
		_ekf.getQuaternion().copyTo(att.q);
		_ekf.get_quat_reset(&att.delta_q_reset[0], &att.quat_reset_counter);
		att.timestamp = hrt_absolute_time();
		_attitude_pub.publish(att);
	}
}

void EkfTera::PublishLocalPosition(const hrt_abstime &timestamp)
{
	vehicle_local_position_s lpos{};
	lpos.timestamp_sample = timestamp;

	// Position in local NED frame
	const Vector3f position{_ekf.getPosition()};
	lpos.x = position(0);
	lpos.y = position(1);
	lpos.z = position(2);

	// Velocity in local NED frame
	const Vector3f velocity{_ekf.getVelocity()};
	lpos.vx = velocity(0);
	lpos.vy = velocity(1);
	lpos.vz = velocity(2);

	// Vertical derivatives
	lpos.z_deriv = _ekf.getVerticalPositionDerivative();

	const Vector3f vel_deriv{_ekf.getVelocityDerivative()};
	_ekf.resetVelocityDerivativeAccumulation();
	lpos.ax = vel_deriv(0);
	lpos.ay = vel_deriv(1);
	lpos.az = vel_deriv(2);

	// Validity flags
	lpos.xy_valid = _ekf.isLocalHorizontalPositionValid();
	lpos.v_xy_valid = _ekf.isLocalHorizontalPositionValid();
	lpos.z_valid = _ekf.isLocalVerticalPositionValid() || _ekf.isLocalVerticalVelocityValid();
	lpos.v_z_valid = _ekf.isLocalVerticalVelocityValid() || _ekf.isLocalVerticalPositionValid();

	// Heading
	lpos.heading = Eulerf(_ekf.getQuaternion()).psi();
	lpos.heading_var = _ekf.getYawVar();
	lpos.heading_good_for_control = _ekf.isYawFinalAlignComplete();

	// Accuracy
	_ekf.get_ekf_lpos_accuracy(&lpos.eph, &lpos.epv);
	_ekf.get_ekf_vel_accuracy(&lpos.evh, &lpos.evv);

	// Reset counters
	_ekf.get_posD_reset(&lpos.delta_z, &lpos.z_reset_counter);
	_ekf.get_velD_reset(&lpos.delta_vz, &lpos.vz_reset_counter);
	_ekf.get_posNE_reset(&lpos.delta_xy[0], &lpos.xy_reset_counter);
	_ekf.get_velNE_reset(&lpos.delta_vxy[0], &lpos.vxy_reset_counter);

	lpos.dead_reckoning = _ekf.control_status_flags().inertial_dead_reckoning
			      || _ekf.control_status_flags().wind_dead_reckoning;

	lpos.timestamp = hrt_absolute_time();
	_local_position_pub.publish(lpos);
}

void EkfTera::PublishStatus(const hrt_abstime &timestamp)
{
	estimator_status_s status{};
	status.timestamp_sample = _ekf.time_delayed_us();

	_ekf.getOutputTrackingError().copyTo(status.output_tracking_error);

	status.control_mode_flags = _ekf.control_status().value;
	status.filter_fault_flags = _ekf.fault_status().value;

	// Test ratios
	float vel_xy = _ekf.getHorizontalVelocityInnovationTestRatio();
	float vel_z  = _ekf.getVerticalVelocityInnovationTestRatio();

	if (PX4_ISFINITE(vel_xy) && PX4_ISFINITE(vel_z)) {
		status.vel_test_ratio = math::max(vel_xy, vel_z);
	} else if (PX4_ISFINITE(vel_xy)) {
		status.vel_test_ratio = vel_xy;
	} else if (PX4_ISFINITE(vel_z)) {
		status.vel_test_ratio = vel_z;
	} else {
		status.vel_test_ratio = NAN;
	}

	status.hdg_test_ratio = _ekf.getHeadingInnovationTestRatio();
	status.pos_test_ratio = _ekf.getHorizontalPositionInnovationTestRatio();
	status.hgt_test_ratio = _ekf.getVerticalPositionInnovationTestRatio();

	_ekf.get_ekf_lpos_accuracy(&status.pos_horiz_accuracy, &status.pos_vert_accuracy);
	status.solution_status_flags = _ekf.get_ekf_soln_status();

	status.time_slip = _last_time_slip_us * 1e-6f;

	status.accel_device_id = _device_id_accel;
	status.gyro_device_id = _device_id_gyro;

	status.timestamp = hrt_absolute_time();
	_estimator_status_pub.publish(status);
}

// ═══════════════════════════════════════════════════════════════════════════
// print_status — console diagnostic output
// ═══════════════════════════════════════════════════════════════════════════

int EkfTera::print_status()
{
	PX4_INFO_RAW("ekf_tera: GPS-denied estimation lane\n");
	PX4_INFO_RAW("  EKF dt: %.4fs, attitude: %d, local position: %d\n",
		     (double)_ekf.get_dt_ekf_avg(),
		     _ekf.attitude_valid(),
		     _ekf.isLocalHorizontalPositionValid());
	PX4_INFO_RAW("  EV ctrl: %d, GPS ctrl: %d (should be 0)\n",
		     _params->ekf2_ev_ctrl,
		     _params->ekf2_gps_ctrl);
	PX4_INFO_RAW("  control_status: 0x%08" PRIx64 "\n",
		     (uint64_t)_ekf.control_status().value);
	PX4_INFO_RAW("  fault_status:   0x%08" PRIx32 "\n",
		     (uint32_t)_ekf.fault_status().value);

	perf_print_counter(_ekf_update_perf);
	perf_print_counter(_msg_missed_imu_perf);

	return 0;
}

// ═══════════════════════════════════════════════════════════════════════════
// Module lifecycle: task_spawn, custom_command, print_usage
// ═══════════════════════════════════════════════════════════════════════════

int EkfTera::task_spawn(int argc, char *argv[])
{
	EkfTera *instance = new EkfTera(px4::wq_configurations::INS0);

	if (instance) {
		_object.store(instance);
		instance->ScheduleNow();
		return PX4_OK;
	}

	PX4_ERR("ekf_tera: alloc failed");
	return PX4_ERROR;
}

int EkfTera::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int EkfTera::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
GPS-denied estimation lane for the Tera.

Runs an independent EKF instance configured for external vision fusion without GPS.
Publishes to estimator_* topics for logging and comparison with the primary EKF2 lane.

### Usage
  ekf_tera start    Start the GPS-denied estimation lane
  ekf_tera stop     Stop the module
  ekf_tera status   Print diagnostic information
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("ekf_tera", "estimator");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND("stop");
	PRINT_MODULE_USAGE_COMMAND_DESCR("status", "print status info");

	return 0;
}

// ═══════════════════════════════════════════════════════════════════════════
// Module entry point — called by NuttX/POSIX task framework
// ═══════════════════════════════════════════════════════════════════════════

extern "C" __EXPORT int ekf_tera_main(int argc, char *argv[])
{
	if (argc <= 1 || strcmp(argv[1], "-h") == 0) {
		return EkfTera::print_usage();
	}

	if (strcmp(argv[1], "start") == 0) {
		if (_object.load() != nullptr) {
			PX4_WARN("ekf_tera: already running");
			return 0;
		}

		return EkfTera::task_spawn(argc - 1, argv + 1);
	}

	if (strcmp(argv[1], "stop") == 0) {
		EkfTera *inst = _object.load();

		if (inst) {
			inst->request_stop();
			px4_usleep(20000);
			delete inst;
			_object.store(nullptr);
			PX4_INFO("ekf_tera: stopped");
		} else {
			PX4_WARN("ekf_tera: not running");
		}

		return PX4_OK;
	}

	if (strcmp(argv[1], "status") == 0) {
		EkfTera *inst = _object.load();

		if (inst) {
			return inst->print_status();
		}

		PX4_WARN("ekf_tera: not running");
		return PX4_ERROR;
	}

	return EkfTera::print_usage("unknown command");
}
