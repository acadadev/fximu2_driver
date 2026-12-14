#!/usr/bin/env python3
"""fximu2_heading - compass heading from the calibrated magnetometer, live, through the driver.

  ros2 run fximu2_driver fximu2_heading.py [--declination DEG] [--window S]

Shows the heading of the robot's +x axis (its nose), clockwise from north as on a compass, from
/imu/mag tilted back to level with the accel of /imu/data. Also |B| and the dip angle (both should
stay the same in every direction once calibrated), and the filter's own yaw as a heading (with
use_mag false that one is the gyro's integration, so it drifts and has an arbitrary zero).
Needs enable_mag; publish_mag is switched on while it runs and off again at the end.

To check the heading: put the robot facing a known direction (a phone compass beside it, or a
wall whose direction you know), type a label (N, E, S, W, ...) and press Enter: the row is kept.
Ctrl-C prints the table of kept rows. The error should be the same small number at every
direction; one that changes with direction (one sign up, the other down) is a calibration error,
one that is the same everywhere is the declination or the compass. Drive the motors while
watching it to see their effect.

--declination: degrees east of north of the magnetic field (from the World Magnetic Model);
with it the heading is from true north. Default 0: magnetic north.
"""
import argparse
import math
import os
import select
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fximu2_accel_cal import Board  # noqa: E402


def heading(m, a):
    """heading of the body +x, deg clockwise from magnetic north; dip deg; level |B| part"""
    u = a / np.linalg.norm(a)                       # up, in body axes (accel reads +g up at rest)
    mh = m - (m @ u) * u                            # field, horizontal part
    f = np.array([1.0, 0.0, 0.0]) - u[0] * u        # the nose, level
    f /= np.linalg.norm(f)
    left = np.cross(u, f)
    # facing north the field is ahead (+f); facing east it is on the left (+left)
    h = math.degrees(math.atan2(mh @ left, mh @ f)) % 360.0
    dip = math.degrees(math.atan2(-(m @ u), np.linalg.norm(mh)))
    return h, dip


def yaw_heading(q):
    x, y, z, w = q
    yaw_enu = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return (90.0 - yaw_enu) % 360.0                 # ENU yaw 0 = east, counter-clockwise


def diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


LABELS = {'n': 0, 'ne': 45, 'e': 90, 'se': 135, 's': 180, 'sw': 225, 'w': 270, 'nw': 315}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--declination', type=float, default=0.0)
    ap.add_argument('--window', type=float, default=0.5, help='s averaged for the display')
    args = ap.parse_args()

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, MagneticField
    board = Board('fximu2_heading', listen=False)
    board.mag_topic_on()
    node = board.node
    mags, imus = [], []
    node.create_subscription(MagneticField, '/imu/mag', lambda m: mags.append(
        (time.time(), m.magnetic_field.x * 1e6, m.magnetic_field.y * 1e6, m.magnetic_field.z * 1e6)),
        qos_profile_sensor_data)
    node.create_subscription(Imu, '/imu/data', lambda m: imus.append(
        (time.time(), m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
         m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)), qos_profile_sensor_data)

    print('type a label (N, E, S, W, NE ... or any text) and Enter to keep a row; Ctrl-C ends\n')
    rows = []
    last = 0.0
    cur = None
    stdin_open = True
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.time()
            if stdin_open and select.select([sys.stdin], [], [], 0)[0]:
                raw = sys.stdin.readline()
                stdin_open = raw != ''          # end of input (no terminal): only the display
                label = raw.strip()
                if stdin_open and cur is not None:
                    rows.append((label,) + cur)
                    print(f'\n  kept: {label or "-"}  heading {cur[0]:6.1f} deg')
            for buf in (mags, imus):
                while buf and buf[0][0] < now - max(args.window, 0.1) - 1.0:
                    buf.pop(0)
            M = np.array([x[1:] for x in mags if x[0] > now - args.window])
            I = np.array([x[1:] for x in imus if x[0] > now - args.window])
            if len(M) == 0 or len(I) == 0:
                if now - last > 1:
                    last = now
                    print('\rno data on /imu/mag or /imu/data: driver running, ROS_DOMAIN_ID right?', end='', flush=True)
                continue
            m, a = M.mean(axis=0), I[:, :3].mean(axis=0)
            h, dip = heading(m, a)
            h = (h + args.declination) % 360.0
            yh = (yaw_heading(I[-1, 3:7]) + args.declination) % 360.0
            b = np.linalg.norm(m)
            tilt = math.degrees(math.acos(max(-1.0, min(1.0, a[2] / np.linalg.norm(a)))))
            cur = (h, b, dip, yh, tilt)
            if now - last > 0.2:
                last = now
                print(f'\rheading {h:6.1f} deg   |B| {b:5.1f} uT   dip {dip:5.1f} deg   tilt {tilt:4.1f} deg'
                      f'   filter yaw as heading {yh:6.1f} deg   ', end='', flush=True)
    except KeyboardInterrupt:
        pass
    print('\n')
    if rows:
        print('  label     heading   |B| uT   dip deg   error (if the label is a direction)')
        for label, h, b, dip, yh, tilt in rows:
            ref = LABELS.get(label.lower())
            e = f'{diff(h, ref):+6.1f} deg' if ref is not None else ''
            print(f'  {label or "-":<8s}  {h:6.1f}   {b:6.1f}   {dip:6.1f}    {e}')
        errs = [diff(r[1], LABELS[r[0].lower()]) for r in rows if r[0].lower() in LABELS]
        if len(errs) >= 2:
            e = np.array(errs)
            print(f'\nerror: mean {e.mean():+.1f} deg (declination, or how the compass was read), '
                  f'spread {e.max() - e.min():.1f} deg (the calibration: small is good)')
    board.close()
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()
