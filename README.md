# fximu2_driver

A ROS 2 (Jazzy) driver for the FXIMU2 board: FXIMU v01c, with a TM4C123GH6PM,
an FXOS8700CQ and an FXAS21002C. The board runs its own orientation filter and streams
over USB CDC. The node publishes `sensor_msgs/Imu` on `/imu/data` and
`sensor_msgs/MagneticField` (in tesla) on `/imu/mag` when `publish_mag` is true (default
false; the mag tools switch it on while they run).

## Build and run

```bash
mkdir -p ~/fximu2_ws/src && cd ~/fximu2_ws/src
git clone https://github.com/acadadev/fximu2_driver.git
cd ~/fximu2_ws
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch fximu2_driver fximu2.launch.py              # [params_file:=...]
```

The node is a lifecycle node, and the launch file configures and activates it. The
launch file doesn't start RViz. On a desktop with `rviz_imu_plugin`:

```bash
rviz2 -d $(ros2 pkg prefix fximu2_driver)/share/fximu2_driver/rviz/fximu2.rviz
```

The node opens the board as `/dev/fximu`. The udev rule for that name comes from
[fximu_driver](https://github.com/acadadev/fximu_driver). The FXIMU2 board has the same
USB VID/PID/serial as the FXIMU3F, so don't plug both in at once.

## What the node does

- Reads the board's 64-byte `'$'` packets and maps the board's time stamps to host time
  (`PassiveTimeMapper`, the same algorithm as in `fximu_driver`).
- On every connect, it sends all of the board parameters in `params/fximu2.yaml`. The board
  answers each write with an `'R'` packet, and the node logs any values the board rejects.
  If a sensor parameter changed (rates, ranges, gyro low pass, low noise), the node restarts
  the sensors once, at the end.
- `ros2 param set /fximu2_node NAME VALUE` sends the value to the board at once. The set
  succeeds only if the board accepts it.
- The board keeps its calibration in EEPROM. The node never sends calibration values. It
  reads them back and logs them on connect and after each calibration.
- `ros2 service call /fximu2_node/calibrate std_srvs/srv/Trigger` calibrates the gyro and
  accel offsets. Hold the board still and flat for `calibration_time` seconds.
- After an unplug or a board reset, the node reconnects on its own. It logs link statistics
  every 10 s.

## Tools

These run against the running driver:

| Script | What |
|--------|------|
| `fximu2_accel_cal.py` | Accelerometer offset and scale: six faces, a fit, then a write to the board |
| `fximu2_mag_cal.py` | Magnetometer hard and soft iron, from a 3D tumble |
| `fximu2_mag_spin.py` | Refines the horizontal hard iron: turn the mounted robot in place on its floor |
| `fximu2_heading.py` | Live compass heading from the calibrated magnetometer |

Each one lists its options with `--help`, for example
`ros2 run fximu2_driver fximu2_mag_cal.py --help`.

## Files

| Path | What |
|------|------|
| `src/fximu2_node.cpp` | The node |
| `src/serial.cpp` | Raw tty with a reader thread (no asio) |
| `include/fximu2_driver/protocol.hpp` | Packet constants and the parameter table; they must match the firmware's `params.h` |
| `include/fximu2_driver/time_mapper.hpp` | Copied from `fximu_driver` |
| `params/fximu2.yaml` | Driver and board parameters |
| `rviz/fximu2.rviz` | Imu (axes) and Mag displays, fixed frame `imu_link` |

## License

Apache License 2.0, see [LICENSE](LICENSE).
