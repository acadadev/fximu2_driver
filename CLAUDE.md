# fximu2_driver: map for Claude

ROS 2 Jazzy driver for the FXIMU2 board. This repo is **public**
(github.com/acadadev/fximu2_driver): commit and push only when the user asks; README.md is
for users, this file and TODO.md are public too. It lives in the workspace
`~/workspaces/fximu2_ws` (as `src/fximu2_driver`). The firmware is a separate, private
project, `~/ti/workspace_v12/fximu2_firmware` (its CLAUDE.md has the packet, parameter and
calibration details). The old `~/workspaces/fximu_ws` (FXIMU3F) is read only.

## Build and run

```bash
cd ~/workspaces/fximu2_ws && env -i HOME=$HOME PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc -c 'source /opt/ros/jazzy/setup.bash && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release'
```

- On echo use another domain than the robot's: two `/fximu2_node` on one domain make the
  launch configure the wrong node ("Failed to make transition 'TRANSITION_CONFIGURE'").
  The user's shell sets ROS_DOMAIN_ID=1: unset it, or use 77 for tests.
- `/dev/fximu` comes from the fximu_driver udev rule (same VID/PID as FXIMU3F).
- RViz (desktop only): `ROS_DOMAIN_ID=1 rviz2 -d ~/fximu.rviz` for the duckiebot.

Tests: `~/ti/workspace_v12/fximu2_firmware/TESTPLAN.md`; host tests (tables, calibration
maths of the scripts here) `~/ti/workspace_v12/fximu2_firmware/tools/test/run_host_tests.sh`.

Open work and unsettled questions (with the test for each): `TODO.md`.

## On the duckiebot

ROS_DOMAIN_ID=1, ssh `duckiebot` (user can), workspace `/home/can/fximu2_ws` (src is a
clone of the GitHub repo; `firmware/` holds the board tools and the image). Service
`fximu2_upstart` (files in `~/Documents/REPOS/rosrider_sysinit/duckiebot/`), restart with
`ssh root@duckiebot systemctl restart fximu2_upstart` or `sudo -n systemctl` as can.
Deploy from echo: firmware's `tools/deploy_robot.sh` (`-d -n` driver only; it pulls from
GitHub, so push first). Robot changes and deploys only when the user asks.

## Package map

| File | What |
|---|---|
| `src/fximu2_node.cpp` | lifecycle node: serial reader thread, packet parsing, PassiveTimeMapper, publishes `/imu/data` + `/imu/mag` (reliable, KeepLast 100), pushes the yaml on every connect, mirrors calibration, `~/calibrate`, watchdog (reconnect, link stats, calibration resync) |
| `include/fximu2_driver/protocol.hpp` | packet constants, CRC, codes, PARAMS table (must match the firmware's params.h) |
| `include/.../time_mapper.hpp` | board time → host time (from fximu_driver) |
| `src/serial.cpp` | plain POSIX serial |
| `launch/fximu2.launch.py` | LifecycleNode, auto configure + activate, respawn 5 s; no RViz |
| `params/fximu2.yaml` | every non-calibration board parameter, plus topics, frames, variances |
| `rviz/fximu2.rviz` | data only (a copy with the mag 2D view is `~/fximu.rviz`) |
| `scripts/fximu2_accel_cal.py` | six guided phases (every face up), fit offset + scale against g, writes the board; also has the `Board` class (params + topic access) the other tools import |
| `scripts/fximu2_mag_cal.py` | 3D tumble on the robot (mag_raw), sector-averaged ellipsoid fit → hard + soft iron |
| `scripts/fximu2_mag_spin.py` | 2 flat turns on the floor, circle fit → horizontal hard iron refinement into mag_bias |
| `scripts/fximu2_heading.py` | live tilt-compensated compass heading, |B|, dip; labelled N/E/S/W rows |

Rules the code depends on:
- Calibration params are read from the board on connect, after `~/calibrate` and after
  auto_level codes; a `ros2 param set` of one writes the board (refused while unplugged).
  `sync_calibration()` waits for replies from the reader thread: never call it from the
  reader thread (the auto_level codes set `resync_`, the watchdog does it).
- Every non-calibration param is pushed from the yaml on connect, so a setting lasts only if
  it is in the yaml.
- Link stats are logged at once when an error count rises, else every 10 minutes.
- Three mag switches: `enable_mag` (board, sensor group: the FXOS8700 samples the mag;
  false = accel only, packet mag 0, a 25 Hz accel rate runs at 50), `publish_mag` (driver:
  `/imu/mag` exists only while this and `enable_mag` are true, made and dropped live in
  `after_set()`; default false: `Board.mag_topic_on()` in the mag tools switches it on and
  `close()` off again), `use_mag` (board, runtime: the filter's heading correction). All three
  switch live. `use_mag` without `enable_mag` is not refused: the board runs without the
  mag and the driver warns. `mag_pub_` changes live, so the reader thread copies it under
  `mag_pub_mutex_`.
- The tools end with `os._exit(0)` (rclpy could hang on exit) and ask before writing.
  Each saves its recording in the current directory (`accel_poses_*`, `magf_*`,
  `magspin_*`); `fit FILE` re-fits one.

## Calibration order for a board

1. Bench, board off the robot: `fximu2_accel_cal.py` (six faces; extras check the fit).
2. Mounted, robot level and still: `~/calibrate` (gyro offsets + mount roll/pitch).
3. On the robot, battery: `fximu2_mag_cal.py --field <WMM µT>`, then `fximu2_mag_spin.py`,
   check with `fximu2_heading.py`; then `use_mag: true` (needs `enable_mag`, the default).
The duckiebot's board went through all of it on 2026-12-13 (`auto_level` and `use_mag` on).
