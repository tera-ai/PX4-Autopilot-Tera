# ekf_tera — GPS-Denied Estimation Lane for close-loop

## Architecture Overview

```
┌─────────────────────────────────────────────────────────────────┐
│                        Sensor Bus                               │
│   sensor_combined  vehicle_magnetometer  vehicle_air_data       │
│   vehicle_visual_odometry  vehicle_gps_position                 │
└──────┬──────────────────┬──────────────────┬────────────────────┘
       │                  │                  │
       ▼                  ▼                  ▼
┌──────────────┐   ┌──────────────┐   (GPS only goes to Lane 1)
│  EKF2        │   │  ekf_tera    │
│  (Lane 1)    │   │  (Lane 2)    │
│              │   │              │
│  GPS ✓       │   │  GPS ✗       │
│  Baro ✓      │   │  Baro ✓      │
│  Mag ✓       │   │  Mag ✓       │
│  EV ✓        │   │  EV ✓        │ ← Jetson map-matching
│              │   │              │
│ publishes:   │   │ publishes:   │
│ vehicle_*    │   │ estimator_*  │
└──────────────┘   └──────────────┘
       │                  │
       ▼                  ▼
  Flight stack         .ulg log
  (primary)         (comparison)
```

Both lanes share the same sensor bus via uORB. Lane 1 (EKF2) publishes to
`vehicle_attitude`, `vehicle_local_position`, etc. — these drive the flight
controller. Lane 2 (ekf_tera) publishes to `estimator_attitude`,
`estimator_local_position`, etc. — these are logged for offline comparison.

There is zero topic conflict and zero source-code patching of EKF2.

## Files

```
src/modules/ekf_tera/
├── CMakeLists.txt     Build config — compiles ecl EKF sources independently
├── Kconfig            Build menu entry
├── EkfTera.hpp        Class declaration
├── EkfTera.cpp        Implementation
└── module.yaml        EKFT_* parameter definitions
```

## Integration Steps

### 1. Copy into PX4 source tree

```bash
cp -r ekf_tera/ ~/PX4-Autopilot/src/modules/ekf_tera/
```

### 2. Enable in board config

For SITL, edit `boards/px4/sitl/default.px4board` and add `ekf_tera` to the
module list. Look for the `MODULES` section and add:

```
CONFIG_MODULES_EKF_TERA=y
```

Or if using the `default.px4board` format with the MODULES list:

```
MODULES
    ...
    ekf2
    ekf_tera
    ...
```

For the Cube Orange+ (HITL/real hardware), edit
`boards/cubepilot/cubeorangeplus/default.px4board` similarly.

### 3. Verify Kconfig dependencies

The Kconfig dependencies (`EKF2_EXTERNAL_VISION`, `EKF2_BAROMETER`,
`EKF2_MAGNETOMETER`) are all enabled by default in standard PX4 builds. Verify
with:

```bash
grep -E "EKF2_EXTERNAL_VISION|EKF2_BAROMETER|EKF2_MAGNETOMETER|EKF2_GNSS" \
    build/px4_sitl_default/.config
```

All three should be `=y`.

### 4. Build

```bash
cd ~/PX4-Autopilot

# Clean build (first time only)
make distclean

# SITL build
make px4_sitl none_iris
```

If you see linker errors about duplicate symbols, check that the CMakeLists.txt
paths correctly resolve to `../ekf2/EKF/`. Run:

```bash
ls src/modules/ekf2/EKF/ekf.cpp
```

This file must exist.

### 5. Start in SITL

After `make px4_sitl none_iris` launches the NuttX shell:

```
pxh> ekf_tera start
```

Verify it's running:

```
pxh> ekf_tera status
```

Expected output:
```
ekf_tera: GPS-denied estimation lane
  EKF dt: 0.0050s, attitude: 1, local position: 0
  EV ctrl: 9, GPS ctrl: 0 (should be 0)
  control_status: 0x...
  fault_status:   0x00000000
```

**Key things to verify:**
- `GPS ctrl: 0` — confirms GPS is disabled on this instance
- `EV ctrl: 1` — confirms external vision HPOS
- `fault_status: 0x00000000` — no filter faults

### 6. Auto-start on boot

To have ekf_tera start automatically, add it to the airframe init script.
For SITL airframe 10016, edit `ROMFS/px4fmu_common/init.d-posix/airframes/10016_none_iris`:

```bash
# Add at the end of the file:
ekf_tera start
```

For real hardware, add to the extras.txt on the SD card:

```bash
ekf_tera start
```

### 7. Set EKFT_ parameters (optional)

From the NuttX shell or QGroundControl:

```
param set EKFT_EVP_NOISE 0.1     # EV position noise (m)
param set EKFT_EVA_NOISE 0.1     # EV attitude noise (rad)
param set EKFT_EV_DELAY 100      # EV pipeline delay (ms)
param set EKFT_MAG_NOISE 0.5     # Mag heading noise (rad)
param set EKFT_BARO_NOISE 3.5    # Baro height noise (m)
```

## Verifying Lane 2 Output in Logs

After a flight (or SITL run), download the `.ulg` log file and inspect with
`pyulog`:

```bash
# List all topics in the log
ulog_info -v flight.ulg | grep estimator

# Extract ekf_tera's position estimates (estimator_local_position instance 0)
ulog2csv flight.ulg -m estimator_local_position

# Compare with EKF2's position (vehicle_local_position)
ulog2csv flight.ulg -m vehicle_local_position
```

Both CSV files will have x, y, z columns. Plotting them side-by-side shows
how the GPS-denied lane tracks relative to the GPS-aided lane.


## What's Next

1. **Verify clean build** — `make px4_sitl none_iris` compiles without errors
2. **Verify startup** — `ekf_tera start` / `ekf_tera status` shows correct config
3. **Feed EV data** — test with the vision echo publisher
4. **Compare lanes** — plot estimator_local_position vs vehicle_local_position
5. **Tune EV delay** — adjust EKFT_EV_DELAY based on actual pipeline latency
6. **Enable EV horizontal velocity** — change `ekf2_ev_ctrl` from 0 to 1 (add HPOS bit)
7. **Lane switching** — future work: mechanism to promote Lane 2 to primary

## Troubleshooting

**Build error: "EKF/ekf.h: No such file or directory"**
The include path isn't resolving. Check that `src/modules/ekf2/EKF/` exists and
the CMakeLists.txt INCLUDES section correctly points to `${EKF_DIR}`.

**Build error: duplicate symbols / multiple definition**
Both ekf2 and ekf_tera compile the ecl EKF sources independently. With
UNITY_BUILD enabled, this should work fine. If you see duplicate symbols,
try building without UNITY_BUILD by removing that flag from CMakeLists.txt.

**ekf_tera status shows "attitude: 0, local position: 0"**
The EKF hasn't converged yet. It needs valid mag data for yaw alignment and
valid baro data for height. Check that vehicle_magnetometer and vehicle_air_data
are being published:
```
listener vehicle_magnetometer 1
listener vehicle_air_data 1
```

**"GPS ctrl: non-zero"**
ConfigureEkfParams() isn't being called or a parameter update is overriding it.
Check that ConfigureEkfParams() runs in both the constructor and the parameter
update path in Run().
