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

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <drivers/drv_hrt.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/posix.h>

#include <lib/parameters/param.h>
#include <uORB/uORB.h>

// for ekf2 replay
#include <uORB/topics/airspeed.h>
#include <uORB/topics/airspeed_validated.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/landing_target_pose.h>
#include <uORB/topics/sensor_combined.h>
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_magnetometer.h>
#include <uORB/topics/vehicle_optical_flow.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_odometry.h>
#include <uORB/topics/aux_global_position.h>

#include "ReplayEkf2.hpp"

namespace
{

// Wire protocol constants (must match the Python client)
constexpr uint8_t CMD_STEP       = 0x01;
constexpr uint8_t CMD_STEP_N     = 0x02;
constexpr uint8_t CMD_VIO_INJECT = 0x03; // Mode B: inject a VIO observation without advancing
constexpr uint8_t CMD_ABORT      = 0xFF;
constexpr uint8_t FLAG_DONE      = 0xFE;

// State message sent to the Python client after each authorised EKF2 cycle.
// Layout matches Python struct.unpack("<Qdd11fB3x", buf) – little-endian.
struct __attribute__((packed)) SyncStateMsg {
	uint64_t timestamp_us;
	double   lat;
	double   lon;
	float    alt;
	float    x, y, z;
	float    vx, vy, vz;
	float    qw, qx, qy, qz;
	uint8_t  flags;
	uint8_t  _pad[3];
};
static_assert(sizeof(SyncStateMsg) == 72, "SyncStateMsg wire size mismatch");

// VIO inject payload (follows CMD_VIO_INJECT byte, client → server).
// Layout matches Python struct.pack("<QfffffffBxxxf", ...) – little-endian.
//   timestamp_us, x,y,z (NED m), qw,qx,qy,qz (NaN = not provided),
//   quality (0-100), 3-pad, pos_var (m²)
struct __attribute__((packed)) VioInjectMsg {
	uint64_t timestamp_us;
	float    x, y, z;         // NED position (m)
	float    qw, qx, qy, qz;  // attitude quaternion; NaN in qw → orientation not provided
	uint8_t  quality;          // 0–100
	uint8_t  _pad[3];
	float    pos_var;          // position variance (m²), applied to all three axes
};
static_assert(sizeof(VioInjectMsg) == 44, "VioInjectMsg wire size mismatch");

} // anonymous namespace

namespace px4
{

bool
ReplayEkf2::handleTopicUpdate(Subscription &sub, void *data, std::ifstream &replay_file)
{
	if (sub.orb_meta == ORB_ID(ekf2_timestamps)) {
		ekf2_timestamps_s ekf2_timestamps;
		memcpy(&ekf2_timestamps, data, sub.orb_meta->o_size);

		// Sync mode: block before consuming this cycle until the client grants a step
		if (_sync_client_fd >= 0 && _step_credits == 0) {
			if (!waitForStepCommand()) {
				return false;
			}
		}

		if (!publishEkf2Topics(ekf2_timestamps, replay_file)) {
			return false;
		}

		// Wait for modules to process the data
		px4_lockstep_wait_for_components();

		// Sync mode: decrement credit; when exhausted send state and block next time
		if (_sync_client_fd >= 0) {
			--_step_credits;

			if (_step_credits == 0) {
				sendSyncState(); // ignore return – degraded to free-run on error
			}
		}

		return true;

	} else if (sub.orb_meta == ORB_ID(sensor_combined) && !_ekf2_timestamps_exists) {
		// No ekf2_timestamps topic, publish with approximate timestamps
		sensor_combined_s sensor_combined;
		memcpy(&sensor_combined, data, sub.orb_meta->o_size);

		// Sync mode: block before consuming this cycle until the client grants a step
		if (_sync_client_fd >= 0 && _step_credits == 0) {
			if (!waitForStepCommand()) {
				return false;
			}
		}

		if (!publishEkf2Topics(sensor_combined, replay_file)) {
			return false;
		}

		// Wait for modules to process the data
		px4_lockstep_wait_for_components();

		// Sync mode: decrement credit; when exhausted send state and block next time
		if (_sync_client_fd >= 0) {
			--_step_credits;

			if (_step_credits == 0) {
				sendSyncState();
			}
		}

		return true;

	} else if (sub.orb_meta == ORB_ID(vehicle_status) || sub.orb_meta == ORB_ID(vehicle_land_detected)
		   || sub.orb_meta == ORB_ID(vehicle_gps_position)) {
		return publishTopic(sub, data);
	} // else: do not publish

	return false;
}

void
ReplayEkf2::onSubscriptionAdded(Subscription &sub, uint16_t msg_id)
{
	if (sub.orb_meta == ORB_ID(sensor_combined)) {
		_sensor_combined_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(airspeed)) {
		_airspeed_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(airspeed_validated)) {
		_airspeed_validated_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(distance_sensor)) {
		_distance_sensor_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_optical_flow)) {
		_optical_flow_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_air_data)) {
		_vehicle_air_data_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_magnetometer)) {
		_vehicle_magnetometer_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_visual_odometry)) {
		_vehicle_visual_odometry_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(aux_global_position)) {
		_aux_global_position_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_local_position_groundtruth)) {
		_vehicle_local_position_groundtruth_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_attitude_groundtruth)) {
		_vehicle_attitude_groundtruth_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(vehicle_global_position_groundtruth)) {
		_vehicle_global_position_groundtruth_msg_id = msg_id;

	} else if (sub.orb_meta == ORB_ID(ekf2_timestamps)) {
		_ekf2_timestamps_exists = true;
	}

	// the main loop should only handle publication of the following topics, the sensor topics are
	// handled separately in publishEkf2Topics()
	// Note: the GPS is not treated here since not missing data is more important than the accuracy of the timestamp
	sub.ignored = sub.orb_meta != ORB_ID(ekf2_timestamps) && sub.orb_meta != ORB_ID(vehicle_status)
		      && sub.orb_meta != ORB_ID(vehicle_land_detected) && sub.orb_meta != ORB_ID(vehicle_gps_position)
		      && sub.orb_meta != ORB_ID(sensor_combined);
}

bool
ReplayEkf2::publishEkf2Topics(sensor_combined_s &sensor_combined, std::ifstream &replay_file)
{
	findTimestampAndPublish(sensor_combined.timestamp, _airspeed_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _distance_sensor_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _optical_flow_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_air_data_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_magnetometer_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _vehicle_visual_odometry_msg_id, replay_file);
	findTimestampAndPublish(sensor_combined.timestamp, _aux_global_position_msg_id, replay_file);

	// sensor_combined: publish last because ekf2 is polling on this
	if (_last_sensor_combined_timestamp > 0) {
		// Some samples might be missing so compensate for this by holding the last value
		const uint32_t true_dt = static_cast<uint32_t>(sensor_combined.timestamp - _last_sensor_combined_timestamp);
		sensor_combined.gyro_integral_dt = true_dt;
		sensor_combined.accelerometer_integral_dt = true_dt;
	}

	_last_sensor_combined_timestamp = sensor_combined.timestamp;

	publishTopic(*_subscriptions[_sensor_combined_msg_id], &sensor_combined);

	return true;
}

bool
ReplayEkf2::publishEkf2Topics(const ekf2_timestamps_s &ekf2_timestamps, std::ifstream &replay_file)
{
	auto handle_sensor_publication = [&](int16_t timestamp_relative, uint16_t msg_id) {
		if (timestamp_relative != ekf2_timestamps_s::RELATIVE_TIMESTAMP_INVALID) {
			// timestamp_relative is given in 0.1 ms
			uint64_t t = timestamp_relative * 100 + ekf2_timestamps.timestamp;
			findTimestampAndPublish(t, msg_id, replay_file);
		}
	};

	handle_sensor_publication(ekf2_timestamps.airspeed_timestamp_rel, _airspeed_msg_id);
	handle_sensor_publication(ekf2_timestamps.airspeed_validated_timestamp_rel, _airspeed_validated_msg_id);
	handle_sensor_publication(ekf2_timestamps.distance_sensor_timestamp_rel, _distance_sensor_msg_id);
	handle_sensor_publication(ekf2_timestamps.optical_flow_timestamp_rel, _optical_flow_msg_id);
	handle_sensor_publication(ekf2_timestamps.vehicle_air_data_timestamp_rel, _vehicle_air_data_msg_id);
	handle_sensor_publication(ekf2_timestamps.vehicle_magnetometer_timestamp_rel, _vehicle_magnetometer_msg_id);
	handle_sensor_publication(ekf2_timestamps.visual_odometry_timestamp_rel, _vehicle_visual_odometry_msg_id);
	handle_sensor_publication(0, _aux_global_position_msg_id);
	handle_sensor_publication(0, _vehicle_local_position_groundtruth_msg_id);
	handle_sensor_publication(0, _vehicle_global_position_groundtruth_msg_id);
	handle_sensor_publication(0, _vehicle_attitude_groundtruth_msg_id);

	// sensor_combined: publish last because ekf2 is polling on this
	if (!findTimestampAndPublish(ekf2_timestamps.timestamp, _sensor_combined_msg_id, replay_file)) {
		if (_sensor_combined_msg_id == msg_id_invalid) {
			// subscription not found yet or sensor_combined not contained in log
			return false;

		} else if (!_subscriptions[_sensor_combined_msg_id]->orb_meta) {
			return false; // read past end of file

		} else {
			// we should publish a topic, just publish the same again
			readTopicDataToBuffer(*_subscriptions[_sensor_combined_msg_id], replay_file);
			publishTopic(*_subscriptions[_sensor_combined_msg_id], _read_buffer.data());
		}
	}

	return true;
}

bool
ReplayEkf2::findTimestampAndPublish(uint64_t timestamp, uint16_t msg_id, std::ifstream &replay_file)
{
	if (msg_id == msg_id_invalid) {
		// could happen if a topic is not logged
		return false;
	}

	Subscription &sub = *_subscriptions[msg_id];

	bool topic_published = false;

	while (sub.next_timestamp <= timestamp && sub.orb_meta) {
		if (!sub.published) {
			if (sub.next_timestamp != timestamp) {
				// Not the exact sample, publish but notify error
				PX4_DEBUG("No timestamp match found for topic %s (%" PRIu64 ", %" PRIu64 ")\n", sub.orb_meta->o_name,
					  sub.next_timestamp,
					  timestamp);
				++sub.approx_timestamp_counter;
			}

			readTopicDataToBuffer(sub, replay_file);
			publishTopic(sub, _read_buffer.data());
			topic_published = true;
		}

		nextDataMessage(replay_file, sub, msg_id);
	}

	return topic_published;
}

// ---------------------------------------------------------------------------
// Step-sync socket implementation
// ---------------------------------------------------------------------------

bool
ReplayEkf2::openSyncSocket(int port)
{
	_sync_server_fd = socket(AF_INET, SOCK_STREAM, 0);

	if (_sync_server_fd < 0) {
		PX4_ERR("EKF2 sync: socket() failed: %s", strerror(errno));
		return false;
	}

	int opt = 1;
	setsockopt(_sync_server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

	sockaddr_in addr{};
	addr.sin_family      = AF_INET;
	addr.sin_addr.s_addr = INADDR_ANY;
	addr.sin_port        = htons(static_cast<uint16_t>(port));

	if (bind(_sync_server_fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
		PX4_ERR("EKF2 sync: bind() failed: %s", strerror(errno));
		close(_sync_server_fd);
		_sync_server_fd = -1;
		return false;
	}

	if (listen(_sync_server_fd, 1) < 0) {
		PX4_ERR("EKF2 sync: listen() failed: %s", strerror(errno));
		close(_sync_server_fd);
		_sync_server_fd = -1;
		return false;
	}

	PX4_INFO("EKF2 sync: listening on port %d, waiting for client...", port);

	_sync_client_fd = accept(_sync_server_fd, nullptr, nullptr);

	if (_sync_client_fd < 0) {
		PX4_ERR("EKF2 sync: accept() failed: %s", strerror(errno));
		close(_sync_server_fd);
		_sync_server_fd = -1;
		return false;
	}

	PX4_INFO("EKF2 sync: client connected");
	return true;
}

void
ReplayEkf2::closeSyncSocket()
{
	if (_sync_client_fd >= 0) {
		close(_sync_client_fd);
		_sync_client_fd = -1;
	}

	if (_sync_server_fd >= 0) {
		close(_sync_server_fd);
		_sync_server_fd = -1;
	}
}

bool
ReplayEkf2::waitForStepCommand()
{
	// Loop: CMD_VIO_INJECT injects data but does NOT consume a step credit, so
	// we keep reading until a step or abort command is received.
	while (true) {
		uint8_t cmd = 0;
		ssize_t n = recv(_sync_client_fd, &cmd, 1, MSG_WAITALL);

		if (n <= 0) {
			PX4_WARN("EKF2 sync: client disconnected (recv=%zd)", n);
			close(_sync_client_fd);
			_sync_client_fd = -1;
			return false;
		}

		if (cmd == CMD_ABORT) {
			PX4_INFO("EKF2 sync: received ABORT");
			close(_sync_client_fd);
			_sync_client_fd = -1;
			request_stop();
			return false;

		} else if (cmd == CMD_STEP) {
			_step_credits = 1;
			return true;

		} else if (cmd == CMD_STEP_N) {
			uint32_t count_be = 0;
			n = recv(_sync_client_fd, &count_be, sizeof(count_be), MSG_WAITALL);

			if (n != static_cast<ssize_t>(sizeof(count_be))) {
				PX4_WARN("EKF2 sync: short read for STEP_N count (%zd)", n);
				close(_sync_client_fd);
				_sync_client_fd = -1;
				return false;
			}

			uint32_t count = ntohl(count_be);
			_step_credits = (count > 0) ? count : 1;
			return true;

		} else if (cmd == CMD_VIO_INJECT) {
			// Read the VIO payload and publish to uORB; do NOT advance the sim.
			VioInjectMsg vio{};
			n = recv(_sync_client_fd, &vio, sizeof(vio), MSG_WAITALL);

			if (n != static_cast<ssize_t>(sizeof(vio))) {
				PX4_WARN("EKF2 sync: short read for VIO payload (%zd)", n);
				close(_sync_client_fd);
				_sync_client_fd = -1;
				return false;
			}

			vehicle_odometry_s odo{};
			odo.timestamp        = vio.timestamp_us;
			odo.timestamp_sample = vio.timestamp_us;
			odo.pose_frame       = vehicle_odometry_s::POSE_FRAME_NED;
			odo.position[0]      = vio.x;
			odo.position[1]      = vio.y;
			odo.position[2]      = vio.z;
			odo.q[0]             = vio.qw;
			odo.q[1]             = vio.qx;
			odo.q[2]             = vio.qy;
			odo.q[3]             = vio.qz;
			odo.position_variance[0] = vio.pos_var;
			odo.position_variance[1] = vio.pos_var;
			odo.position_variance[2] = vio.pos_var;
			odo.quality          = static_cast<int8_t>(vio.quality);

			// Prefer the existing replay advertiser (same multi-instance that EKF2
			// already subscribed to from the log).  Fall back to our own if the
			// log has no VIO topic.
			if (_vehicle_visual_odometry_msg_id != msg_id_invalid
			    && _subscriptions[_vehicle_visual_odometry_msg_id]
			    && _subscriptions[_vehicle_visual_odometry_msg_id]->orb_advert) {
				orb_publish(ORB_ID(vehicle_visual_odometry),
					    _subscriptions[_vehicle_visual_odometry_msg_id]->orb_advert,
					    &odo);

			} else {
				if (_vio_inject_pub == nullptr) {
					_vio_inject_pub = orb_advertise(ORB_ID(vehicle_visual_odometry), &odo);

				} else {
					orb_publish(ORB_ID(vehicle_visual_odometry), _vio_inject_pub, &odo);
				}
			}

			// Continue looping – no state reply, no step credit consumed.

		} else {
			PX4_WARN("EKF2 sync: unknown command 0x%02x – treating as STEP", cmd);
			_step_credits = 1;
			return true;
		}
	}
}

bool
ReplayEkf2::sendSyncState()
{
	vehicle_local_position_s  lp{};
	vehicle_global_position_s gp{};
	vehicle_attitude_s        att{};

	const bool lp_ok  = (_sub_local_pos  >= 0) && (orb_copy(ORB_ID(vehicle_local_position),  _sub_local_pos,  &lp)  == 0);
	const bool gp_ok  = (_sub_global_pos >= 0) && (orb_copy(ORB_ID(vehicle_global_position), _sub_global_pos, &gp)  == 0);
	const bool att_ok = (_sub_attitude   >= 0) && (orb_copy(ORB_ID(vehicle_attitude),         _sub_attitude,   &att) == 0);

	SyncStateMsg msg{};
	msg.timestamp_us = lp.timestamp ? lp.timestamp : (gp.timestamp ? gp.timestamp : att.timestamp);
	msg.lat  = gp.lat;
	msg.lon  = gp.lon;
	msg.alt  = gp.alt;
	msg.x    = lp.x;
	msg.y    = lp.y;
	msg.z    = lp.z;
	msg.vx   = lp.vx;
	msg.vy   = lp.vy;
	msg.vz   = lp.vz;
	msg.qw   = att.q[0];
	msg.qx   = att.q[1];
	msg.qy   = att.q[2];
	msg.qz   = att.q[3];

	uint8_t flags = 0;

	if (lp_ok  && lp.xy_valid)          { flags |= 0x01; }

	if (gp_ok  && gp.lat_lon_valid)     { flags |= 0x02; }

	if (att_ok)                          { flags |= 0x04; }

	msg.flags = flags;

	const ssize_t sent = send(_sync_client_fd, &msg, sizeof(msg), MSG_NOSIGNAL);

	if (sent != static_cast<ssize_t>(sizeof(msg))) {
		PX4_WARN("EKF2 sync: send() failed (sent=%zd): %s", sent, strerror(errno));
		close(_sync_client_fd);
		_sync_client_fd = -1;
		return false;
	}

	return true;
}

void
ReplayEkf2::sendDoneMsg()
{
	if (_sync_client_fd < 0) { return; }

	SyncStateMsg msg{};
	msg.flags = FLAG_DONE;
	send(_sync_client_fd, &msg, sizeof(msg), MSG_NOSIGNAL);
}

// ---------------------------------------------------------------------------

void
ReplayEkf2::onEnterMainLoop()
{
	_speed_factor = 0.f; // iterate as fast as possible

	// disable parameter auto save
	param_control_autosave(false);

	// Step-sync mode: enabled by EKF2_REPLAY_SYNC_PORT environment variable
	const char *port_env = getenv("EKF2_REPLAY_SYNC_PORT");

	if (!port_env) {
		return;
	}

	const int port = atoi(port_env);

	if (port <= 0 || port > 65535) {
		PX4_ERR("EKF2 sync: invalid port '%s' in EKF2_REPLAY_SYNC_PORT", port_env);
		return;
	}

	if (openSyncSocket(port)) {
		// Subscribe to EKF2 output topics so we can read them after each step
		_sub_local_pos  = orb_subscribe(ORB_ID(vehicle_local_position));
		_sub_global_pos = orb_subscribe(ORB_ID(vehicle_global_position));
		_sub_attitude   = orb_subscribe(ORB_ID(vehicle_attitude));
		PX4_INFO("EKF2 sync: step-by-step mode active");

	} else {
		PX4_ERR("EKF2 sync: failed to open socket – running without sync");
	}

}

void
ReplayEkf2::onExitMainLoop()
{
	// Notify a waiting Python client that the log is exhausted
	sendDoneMsg();
	closeSyncSocket();

	if (_sub_local_pos  >= 0) { orb_unsubscribe(_sub_local_pos);  _sub_local_pos  = -1; }

	if (_sub_global_pos >= 0) { orb_unsubscribe(_sub_global_pos); _sub_global_pos = -1; }

	if (_sub_attitude   >= 0) { orb_unsubscribe(_sub_attitude);   _sub_attitude   = -1; }

	if (_vio_inject_pub != nullptr) { orb_unadvertise(_vio_inject_pub); _vio_inject_pub = nullptr; }

	// print statistics
	auto print_sensor_statistics = [this](uint16_t msg_id, const char *name) {
		if (msg_id != msg_id_invalid) {
			Subscription &sub = *_subscriptions[msg_id];

			if (sub.publication_counter > 0 || sub.approx_timestamp_counter > 0) {
				PX4_INFO("%s: %i (%i)", name, sub.publication_counter, sub.approx_timestamp_counter);
			}
		}
	};

	PX4_INFO("");

	if (!_ekf2_timestamps_exists) {
		PX4_INFO("/!\\ Approximate replay (ekf2_timestamps not found)\n");
	}

	PX4_INFO("Topic, Num Published (Num approximate timestamp found):");

	print_sensor_statistics(_airspeed_msg_id, "airspeed");
	print_sensor_statistics(_airspeed_validated_msg_id, "airspeed_validated");
	print_sensor_statistics(_distance_sensor_msg_id, "distance_sensor");
	print_sensor_statistics(_optical_flow_msg_id, "vehicle_optical_flow");
	print_sensor_statistics(_sensor_combined_msg_id, "sensor_combined");
	print_sensor_statistics(_vehicle_air_data_msg_id, "vehicle_air_data");
	print_sensor_statistics(_vehicle_magnetometer_msg_id, "vehicle_magnetometer");
	print_sensor_statistics(_vehicle_visual_odometry_msg_id, "vehicle_visual_odometry");
	print_sensor_statistics(_aux_global_position_msg_id, "aux_global_position");
}

} // namespace px4
