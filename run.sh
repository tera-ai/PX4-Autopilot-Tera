export replay=/root/tera-system1/px4-logs/log_207_2026-3-10-11-37-10.ulg
export replay_mode=ekf2
export EKF2_REPLAY_SYNC_PORT=4242

make px4_sitl none 2>&1 | tee loquera-vio.log
