/****************************************************************************
 *
 *   Copyright (c) 2016-2019 PX4 Development Team. All rights reserved.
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

#pragma once

#include "Replay.hpp"

#include <uORB/topics/ekf2_timestamps.h>
#include <uORB/topics/sensor_combined.h>

namespace px4
{

/**
 * @class ReplayEkf2
 * replay specialization for Ekf2 replay
 *
 * Step-by-step external control
 * ==============================
 * Set the environment variable EKF2_REPLAY_SYNC_PORT (e.g. to "4242") before
 * starting the replay.  The module will open a TCP server on that port, wait
 * for exactly one client to connect, and then pause before every EKF2 update
 * cycle until the client sends a step command.
 *
 * Wire protocol (client → server, little-endian unless noted):
 *   0x01              CMD_STEP     – advance one EKF2 cycle
 *   0x02 <u32 BE>     CMD_STEP_N   – advance N cycles (count in big-endian uint32)
 *   0x03 <VioMsg>     CMD_VIO_INJECT – inject a VIO observation (Mode B);
 *                                    server publishes to uORB and keeps blocking,
 *                                    no state reply is sent
 *   0xFF              CMD_ABORT    – stop replay immediately
 *
 * After the last authorised cycle the server sends one SyncStateMsg (72 bytes,
 * little-endian) containing the current EKF2 output.  When the log is
 * exhausted the server sends a final SyncStateMsg with flags = 0xFE (DONE).
 *
 * SyncStateMsg layout (matches Python struct "<Qdd11fB3x"):
 *   u64  timestamp_us
 *   f64  lat, lon
 *   f32  alt, x, y, z, vx, vy, vz, qw, qx, qy, qz
 *   u8   flags   (0x01=local_valid, 0x02=global_valid, 0x04=attitude_valid,
 *                 0xFE=replay done)
 *   u8[3] padding
 *
 * VioMsg layout (follows CMD_VIO_INJECT byte, matches Python struct "<QfffffffBxxxf"):
 *   u64  timestamp_us
 *   f32  x, y, z          – NED position (m)
 *   f32  qw, qx, qy, qz   – attitude quaternion (NaN in qw = orientation not provided)
 *   u8   quality          – 0–100
 *   u8[3] padding
 *   f32  pos_var          – position variance (m²), applied to all three axes
 */
class ReplayEkf2 : public Replay
{
public:
protected:

	void onEnterMainLoop() override;
	void onExitMainLoop() override;

	/**
	 * handle ekf2 topic publication in ekf2 replay mode
	 * @param sub
	 * @param data
	 * @param replay_file file currently replayed (file seek position should be considered arbitrary after this call)
	 * @return true if published, false otherwise
	 */
	bool handleTopicUpdate(Subscription &sub, void *data, std::ifstream &replay_file) override;

	void onSubscriptionAdded(Subscription &sub, uint16_t msg_id) override;

	uint64_t getTimestampOffset() override
	{
		// avoid offsetting timestamps as we use them to compare against the log
		return 0;
	}
private:

	bool publishEkf2Topics(const ekf2_timestamps_s &ekf2_timestamps, std::ifstream &replay_file);

	bool publishEkf2Topics(sensor_combined_s &sensors_combined, std::ifstream &replay_file);

	/**
	 * find the next message for a subscription that matches a given timestamp and publish it
	 * @param timestamp in microseconds
	 * @param msg_id
	 * @param replay_file file currently replayed (file seek position should be considered arbitrary after this call)
	 * @return true if timestamp found and published
	 */
	bool findTimestampAndPublish(uint64_t timestamp, uint16_t msg_id, std::ifstream &replay_file);

	// -----------------------------------------------------------------------
	// Step-sync socket helpers
	// -----------------------------------------------------------------------

	/** Open TCP server on @p port and block until one client connects. */
	bool openSyncSocket(int port);

	/** Close both the client and server file descriptors. */
	void closeSyncSocket();

	/**
	 * Block until the client sends a step command.
	 * Sets _step_credits and returns true, or returns false on abort/error.
	 */
	bool waitForStepCommand();

	/**
	 * Read the latest EKF2 outputs from uORB and send a SyncStateMsg to the
	 * client.  Returns false if the send failed.
	 */
	bool sendSyncState();

	/** Send the terminal SyncStateMsg (flags = 0xFE) to signal end-of-log. */
	void sendDoneMsg();

	// -----------------------------------------------------------------------

	static constexpr uint16_t msg_id_invalid = 0xffff;

	uint16_t _airspeed_msg_id = msg_id_invalid;
	uint16_t _airspeed_validated_msg_id = msg_id_invalid;
	uint16_t _distance_sensor_msg_id = msg_id_invalid;
	uint16_t _optical_flow_msg_id = msg_id_invalid;
	uint16_t _sensor_combined_msg_id = msg_id_invalid;
	uint16_t _vehicle_air_data_msg_id = msg_id_invalid;
	uint16_t _vehicle_magnetometer_msg_id = msg_id_invalid;
	uint16_t _vehicle_visual_odometry_msg_id = msg_id_invalid;
	uint16_t _aux_global_position_msg_id = msg_id_invalid;
	uint16_t _vehicle_local_position_groundtruth_msg_id = msg_id_invalid;
	uint16_t _vehicle_global_position_groundtruth_msg_id = msg_id_invalid;
	uint16_t _vehicle_attitude_groundtruth_msg_id = msg_id_invalid;

	bool _ekf2_timestamps_exists{false};
	uint64_t _last_sensor_combined_timestamp{0};

	// sync-socket state (-1 = not open / sync mode disabled)
	int _sync_server_fd{-1};
	int _sync_client_fd{-1};
	uint32_t _step_credits{0}; ///< remaining steps before blocking for next command

	// uORB subscriptions for EKF2 output topics (opened only in sync mode)
	int _sub_local_pos{-1};
	int _sub_global_pos{-1};
	int _sub_attitude{-1};

	// Fallback advertiser for CMD_VIO_INJECT when the log has no VIO topic
	// (if the log does have VIO, the existing replay advertiser is reused instead)
	orb_advert_t _vio_inject_pub{nullptr};
};

} //namespace px4
