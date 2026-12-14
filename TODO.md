# fximu2_driver TODO

Open work on the driver side, and the things we are not sure of, each with the test that
would settle it. Nothing here is done yet. The board and bench/robot test plan is
`~/ti/workspace_v12/fximu2_firmware/TESTPLAN.md`; this file is for what is still unknown or
missing.

## Documentation

- [ ] README is behind the code:
  - `~/calibrate` is now gyro offsets + level (mount roll, pitch), robot level and still,
    any heading; over 10° from level the gyro offsets only. README still says "gyro and
    accel offsets, flat".
  - Link statistics: logged at once when an error count rises, else every 10 min (README
    says every 10 s).
  - Missing: `auto_level`, `use_mag`, `enable_mag`/`publish_mag` (live), `accel_raw`/`mag_raw`, the mount parameters,
    `fximu2_params.py wipe-calibration`, factory defaults keeping calibration.
- [ ] A `CALIBRATION.md`: what each calibration corrects, the physical reference it uses (g,
  level floor, Earth's field, a turn), the order for a new board, where each value lives
  (EEPROM, session RAM, yaml), how to check each one, typical good results (the duckiebot's
  2026-12-13 numbers), and what the tools' warnings mean.
- [ ] Document the data path for users: sensor axes → offset/scale → axis map → mount
  rotation → filter; frames (`imu_link`, ENU world, magnetic north).
- [ ] Document the SYS_CODEs the node logs and what to do about each.

## Calibration tools

- [ ] Calibration backup and restore: each tool writes a dated yaml record of what it wrote
  (board serial or a name given on the command line), plus a `restore FILE` command, so a
  lost EEPROM does not mean redoing the six faces. Planned on 2026-12-13, not built.
- [ ] A `fximu2_cal_show.py` (or a driver service) that prints the whole calibration in one
  table with its sources and dates.
- [ ] `fximu2_mag_spin.py`: the |B| and dip "range" is max − min, which a few hand jerks blow
  up (40° seen): use the 5-95 % range and skip samples where |a| is far from g. Add the
  mag-vs-gyro heading comparison (done by hand on 2026-12-13: RMS 2.6° → 2.2°) to its report.
- [ ] `fximu2_accel_cal.py`: a jig mode for the 3D-printed rhombicuboctahedron (26 rest
  faces: 6 faces, 12 edges, 8 corners), stepping through them like the six phases. Shape not
  decided yet.
- [ ] `mount_yaw`: no tool. Options: from one reference direction (a wall or the carpet's
  grid), or learned from AprilTag fixes (the constant between the tag heading and the mag
  heading).
- [ ] `fximu2_heading.py`: one exit printed a traceback (seen once under `timeout -s INT`);
  find out why.
- [ ] A driver service for the calibration commands that today need the driver stopped
  (`wipe-calibration`, factory defaults): with a confirmation key, like the firmware's.

## Driver

- [ ] Yaw covariance: `orientation_variance_yaw` is one fixed number (3e-3 with `use_mag`),
  now wrong half the time since `use_mag` switches live.
  The firmware knows whether the filter used the mag (`with_mag`), but the packet does not
  carry it. Carry it, and report a larger yaw variance when the mag is off or rejected.
- [ ] Covariances from data: gyro, accel and mag variances in the yaml are guesses. Measure
  them from a still recording on the robot and set them.
- [ ] Diagnostics: publish `diagnostic_msgs` (link counts, time mapper, last SYS_CODE,
  calibration state, auto_level result) so capcom can show the IMU's health.
- [ ] Declination: heading is magnetic, while the world frame claims ENU (true east). Decide:
  a `declination` parameter (firmware or driver), or document "magnetic".
- [ ] QoS: reliable KeepLast(100) is fixed. Make it a parameter if a consumer needs
  best effort.
- [ ] `.gitignore`: the tools write recordings into the current directory
  (`accel_poses_*`, `magf_*`, `magspin_*`); ignore them in case one is run from the repo.

## Not sure: tests to settle

| Question | Why we are not sure | Test |
|---|---|---|
| Is the gyro z scale right? | Mag vs gyro over 702°: agree within 0.2 %. carpet_driver's first spin: gyro/tags 0.979-0.986, but the board's orientation yaw/tags 0.990-0.995 | Integrate `angular_velocity` on the host and compare with the board's orientation yaw over the same spin. If they differ, the host integration (stamps, dropped samples, the 50 Hz window mean) is wrong, not the gyro. Then 10 hand turns to a mark, gyro vs mark |
| Does the accel drift with temperature? | Bench after calibration: 9.802 m/s²; robot later: 9.783 | Log |a| at rest from a cold start for 30 min (board warming), and on the robot after 1 h of driving |
| Is the dock level enough for auto_level? | The duckiebot boots on its dock; any dock slope becomes the session's "level" | Compare the auto_level session roll/pitch at the dock with `~/calibrate` on open floor. Over 0.5°: level the dock, or turn auto_level off |
| Is a SYS_CODE ever lost? | The firmware keeps one pending code; a second one in the same packet window replaces a SAMPLE_MISSED only, else is dropped | Count codes by forcing two at once (calibrate right after a sensor restart). If lost, queue them in the firmware |
| Does the heading depend on where the robot is? | Indoors |B| was 41 µT in the air, 36 µT on the floor; concrete bends the field | Drive the carpet; compare the mag heading with the AprilTag heading at each fix; map the error over the carpet |
| How much latency is there? | `time_latency_ns` is 0; USB and the 50 Hz window add some | Tap test: a sharp knock seen in accel vs a microphone or the camera; or the gyro vs camera during a fast turn |
| Do the motors matter at full current? | Tested driving straight at normal speed only | `fximu2_heading.py` during hard acceleration and while stalled against a wall |
| Does the accel calibration hold with `enable_mag` false? | On the duckiebot 2026-12-14, at rest: \|a\| 9.79 m/s² with the mag on (hybrid), 9.83 with it off (accel only), back to 9.79 on; calibrated in hybrid mode | Six faces (`fximu2_accel_cal.py check`) with `enable_mag` false. If it differs, either calibrate per mode or keep the mag on whenever the accel matters |
| Does the yaw hold over an hour with `use_mag`? | Seen for minutes only | TESTPLAN R9 for 60 min, logging the mag heading and the filter yaw |
| Is `gain_mag` 0.001 right? | Default from the L475 port, not tuned | Step response after a 90° turn, and the R10 disturbance test at 0.0005 / 0.001 / 0.002 |
