#!/usr/bin/env python3
"""fximu2_mag_spin - refine the magnetometer's horizontal hard iron by turning the robot on its floor.

  ros2 run fximu2_driver fximu2_mag_spin.py [--turns N] [--yes]
  ros2 run fximu2_driver fximu2_mag_spin.py fit FILE [--yes]      fit a saved recording again

Run it after fximu2_mag_cal.py (the 3D tumble), with the board mounted. Put the robot flat on the
floor where it works and turn it slowly in place, by hand or by driving, N full turns (default 2;
either way round). The gyro counts the turns; the tool stops by itself.

Why: turning flat, only the horizontal field changes direction in the robot's frame, so its
horizontal components trace a circle. The circle's centre should be at zero; where it is not,
that is hard iron the tumble fit left (the field indoors is not uniform, and the tumble was in the
air). Heading error from it goes once around with the heading. The tool fits the circle to the
calibrated /imu/mag (body axes, each sample levelled with the accel), and moves mag_bias by the
centre, taken back into the sensor's axes through the mount rotation, the axis map and the soft
iron: mag_bias += soft^-1 * map^T * mount^T * centre. Only mag_bias x/y/z change; the vertical
part of the centre cannot be seen in a flat turn and is left as it is.

Check after: |B| and the dip should stay the same all the way round; fximu2_heading.py.
Writes magspin_<time>.txt (t, mag x y z uT, accel x y z, gyro z) in the current directory.
"""
import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fximu2_accel_cal import Board  # noqa: E402

BINS = 36               # 10 degree heading bins for the coverage


def mount_matrix(roll, pitch, yaw):
    """as params.c: R = Rz(yaw) Ry(pitch) Rx(roll), degrees; robot = R * board"""
    k = math.pi / 180
    cr, sr = math.cos(roll * k), math.sin(roll * k)
    cp, sp = math.cos(pitch * k), math.sin(pitch * k)
    cy, sy = math.cos(yaw * k), math.sin(yaw * k)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_matrix(axis):
    """as imu.c map_axes: out[i] = sign(axis[i]) * in[|axis[i]| - 1]"""
    P = np.zeros((3, 3))
    for i, a in enumerate(axis):
        P[i, abs(int(a)) - 1] = 1.0 if a > 0 else -1.0
    return P


def level(m, a):
    """the field in a frame turning with the robot but level: x the nose, z up"""
    u = a / np.linalg.norm(a)
    f = np.array([1.0, 0.0, 0.0]) - u[0] * u
    f /= np.linalg.norm(f)
    left = np.cross(u, f)
    return np.array([m @ f, m @ left, m @ u])


def circle_fit(x, y):
    """least squares circle (Kasa), then a few Gauss-Newton steps on the radial residual"""
    A = np.column_stack([x, y, np.ones_like(x)])
    c, *_ = np.linalg.lstsq(A, x * x + y * y, rcond=None)
    cx, cy = c[0] / 2, c[1] / 2
    r = math.sqrt(c[2] + cx * cx + cy * cy)
    p = np.array([cx, cy, r])
    for _ in range(20):
        dx, dy = x - p[0], y - p[1]
        d = np.hypot(dx, dy)
        J = np.column_stack([-dx / d, -dy / d, -np.ones_like(d)])
        step, *_ = np.linalg.lstsq(J, -(d - p[2]), rcond=None)
        p = p + step
        if np.abs(step).max() < 1e-9:
            break
    return p


def stats(M, A):
    """|B| and dip, mean and spread, over the turn"""
    b = np.linalg.norm(M, axis=1)
    L = np.array([level(m, a) for m, a in zip(M, A)])
    dip = np.degrees(np.arctan2(-L[:, 2], np.hypot(L[:, 0], L[:, 1])))
    return b.mean(), b.max() - b.min(), dip.mean(), dip.max() - dip.min()


def analyse(data):
    """data rows: t, m xyz (uT, body, calibrated), a xyz, wz. Returns the body offset (x, y, 0)"""
    M, A = data[:, 1:4], data[:, 4:7]
    L = np.array([level(m, a) for m, a in zip(M, A)])
    cx, cy, r = circle_fit(L[:, 0], L[:, 1])
    ang = np.degrees(np.arctan2(L[:, 1] - cy, L[:, 0] - cx)) % 360
    cover = len(np.unique((ang // (360 / BINS)).astype(int)))
    resid = np.hypot(L[:, 0] - cx, L[:, 1] - cy) - r
    d = np.array([cx, cy, 0.0])
    before = stats(M, A)
    after = stats(M - d, A)
    err_now = math.degrees(math.atan2(math.hypot(cx, cy), r))
    print(f'\n{len(data)} samples, heading coverage {cover}/{BINS} bins of 10 deg')
    print(f'horizontal field (circle radius) {r:.2f} uT, circle RMS {np.sqrt(np.mean(resid ** 2)):.2f} uT')
    print(f'circle centre (body x, y): {cx:+.2f} {cy:+.2f} uT  -> heading error now up to +-{err_now:.1f} deg, '
          'once around')
    print(f'over the turn          |B| mean {before[0]:.1f} uT range {before[1]:.1f} uT   dip mean {before[2]:.1f} '
          f'range {before[3]:.1f} deg')
    print(f'with the centre moved  |B| mean {after[0]:.1f} uT range {after[1]:.1f} uT   dip mean {after[2]:.1f} '
          f'range {after[3]:.1f} deg')
    good = True
    if cover < BINS - 2:
        print('warning: the turn did not cover every heading: turn it once more all the way round')
        good = False
    if math.hypot(cx, cy) > 10:
        print('warning: the centre is over 10 uT away: something magnetic near, or the 3D calibration is off; '
              'run fximu2_mag_cal.py again first')
        good = False
    return d, good


def record(board, turns):
    from sensor_msgs.msg import Imu
    from rclpy.qos import qos_profile_sensor_data
    imu = []
    board.node.create_subscription(Imu, '/imu/data', lambda m: imu.append(
        (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z, m.angular_velocity.z,
         m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)), qos_profile_sensor_data)
    rows = []
    turned = 0.0
    t_prev = None
    last = 0.0
    print(f'robot flat on its floor: turn it slowly in place, {turns} full turns, either way. Ctrl-C stops.\n')
    try:
        while abs(turned) < 360.0 * turns:
            board.spin(0.05)
            while imu:
                ax, ay, az, wz, t = imu.pop(0)
                if t_prev is not None and 0 < t - t_prev < 0.5:
                    turned += math.degrees(wz * (t - t_prev))
                t_prev = t
                if board.samples:
                    m = board.samples[-1]
                    rows.append((t, m[1], m[2], m[3], ax, ay, az, wz))
            if time.time() - last > 0.25:
                last = time.time()
                n = abs(turned) / 360.0
                bar = '#' * int(40 * min(n / turns, 1.0))
                print(f'\r  turned {turned:+7.0f} deg  ({n:4.2f} of {turns})  {bar:<40s}', end='', flush=True)
            if len(board.samples) > 200:
                del board.samples[:100]
    except KeyboardInterrupt:
        pass
    print()
    return np.array(rows) if rows else np.zeros((0, 8))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', nargs='?', default='record', choices=['record', 'fit'])
    ap.add_argument('file', nargs='?')
    ap.add_argument('--turns', type=float, default=2.0)
    ap.add_argument('--yes', action='store_true', help='write without asking')
    args = ap.parse_args()

    board = Board('fximu2_mag_spin', mag=True)
    if board.get('mag_raw'):
        board.close()
        sys.exit('mag_raw is on: this needs the calibrated field. Set mag_raw false first.')
    if args.mode == 'fit':
        if not args.file:
            sys.exit('fit needs a file')
        data = np.loadtxt(args.file, ndmin=2)
    else:
        data = record(board, args.turns)
        if len(data):
            path = time.strftime('magspin_%Y%m%d_%H%M%S.txt')
            np.savetxt(path, data, fmt='%.6f')
            print(f'{len(data)} samples saved to {path}')
    if len(data) < 100:
        board.close()
        sys.exit(f'only {len(data)} samples: nothing to fit')

    d, good = analyse(data)

    bias = np.array([board.get(f'mag_bias_{a}') for a in 'xyz'])
    soft = np.array([[board.get(f'mag_soft_{r}{c}') for c in 'xyz'] for r in 'xyz'])
    P = axis_matrix([board.get(f'mag_axis_{a}') for a in 'xyz'])
    R = mount_matrix(board.get('mount_roll'), board.get('mount_pitch'), board.get('mount_yaw'))
    new = bias + np.linalg.solve(soft, P.T @ R.T @ d)
    print(f'\nmag_bias (uT, sensor axes):  now   x {bias[0]:+8.3f}  y {bias[1]:+8.3f}  z {bias[2]:+8.3f}')
    print(f'                             new   x {new[0]:+8.3f}  y {new[1]:+8.3f}  z {new[2]:+8.3f}')

    answer = 'y' if args.yes else input(f'\nwrite the new mag_bias to the board{"" if good else " despite the warnings"}? [y/N] ')
    if answer.strip().lower() == 'y':
        board.set({f'mag_bias_{a}': float(new[i]) for i, a in enumerate('xyz')})
        print('written to the board (EEPROM). Check it with fximu2_heading.py, or turn it again with this tool:\n'
              'the centre should now be near zero.')
    else:
        print('not written')
    board.close()


if __name__ == '__main__':
    main()
    sys.stdout.flush()
    os._exit(0)
