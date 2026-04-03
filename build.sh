export replay=/root/tera-system1/px4-logs/log_207_2026-3-10-11-37-10.ulg
export replay_mode=ekf2

make px4_sitl_default 2>&1 | tee build.log || exit 1

cp ./replay_params_hardcoded.txt ./build/px4_sitl_default_replay/rootfs/replay_params.txt || exit 1
