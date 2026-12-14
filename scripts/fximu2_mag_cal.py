#!/usr/bin/env python3
"""fximu2_mag_cal - magnetometer hard and soft iron of the FXIMU2, through the running driver.

  ros2 run fximu2_driver fximu2_mag_cal.py [--seconds S] [--field UT] [--yes]   record, fit, write
  ros2 run fximu2_driver fximu2_mag_cal.py fit FILE [--field UT] [--yes]        fit a saved recording
  ros2 run fximu2_driver fximu2_mag_cal.py check [--seconds S] [--field UT]     |B| spread, calibrated

Turn the board slowly in every direction, as if rolling it over the surface of a ball: every
face up, every edge up, and spinning about each. The coverage line shows how much of the sphere
of field directions has been seen; aim for 80 % or more. Ctrl-C ends the recording; the fit uses
what was recorded. Calibrate it where it will be used: anything magnetic that moves with the
board (the robot's motors, battery, screws) is part of the fit. Keep away from steel and magnets
that do not move with it (desk legs, a laptop, the floor's rebar).

Method (EllipsoidFit, FXIMU's calibration, as the L475 port's mag_cal.py):
  1. average the samples in 9 x 19 sectors of the sphere around the data's centre, so directions
     held longer do not weigh more
  2. least-squares ellipsoid through the sector means; its centre is the hard iron
  3. soft iron = evecs diag(r/a, r/b, r/c) evecs^T, r = (a b c)^(1/3): the ellipsoid becomes a
     sphere of the same size
The firmware applies mag_soft * (raw - mag_bias) in the FXOS8700's own axes (uT), then the axis
maps and the mount rotation.

The physical reference is the Earth's field: after calibration |B| must be the same in every
direction (spread 1-3 %), and equal to the local total intensity of the World Magnetic Model for
where you are (give it with --field, in uT; 25-65 uT on the Earth).

The driver must be running (ROS_DOMAIN_ID of the robot). During the recording the tool switches
the board to mag_raw (mag as measured, sensor axes) and back afterwards. Writes magf_<time>.txt
(raw samples, uT, x y z) in the current directory.
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fximu2_accel_cal import Board  # noqa: E402

DIVS = 10  # sector grid: DIVS-1 polar x 2*DIVS-1 azimuth sectors, as in EllipsoidFit


def sectors(d, center):
    dc = d - center
    r = np.linalg.norm(dc, axis=1)
    theta = np.arccos(np.clip(dc[:, 2] / np.where(r > 0, r, 1), -1, 1))
    phi = np.arctan2(dc[:, 1], dc[:, 0])
    u = np.linspace(0, np.pi, DIVS)
    v = np.linspace(-np.pi, np.pi, 2 * DIVS)
    i = np.clip(np.searchsorted(u, theta, side='right') - 1, 0, DIVS - 2)
    j = np.clip(np.searchsorted(v, phi, side='right') - 1, 0, 2 * DIVS - 2)
    return i * (2 * DIVS - 1) + j


def n_sectors():
    return (DIVS - 1) * (2 * DIVS - 1)


def mid_center(d):
    return 0.5 * (d.min(0) + d.max(0))


def coverage(d):
    """percent of the sphere's sectors seen; a board lying still scatters noise in all directions
    around its own centre, so it counts only once the cloud has the size of a real field"""
    c = mid_center(d)
    if np.median(np.linalg.norm(d - c, axis=1)) < 10:
        return 0.0
    return 100 * len(np.unique(sectors(d, c))) / n_sectors()


def regularize(d):
    k = sectors(d, mid_center(d))
    return np.array([d[k == s].mean(0) for s in np.unique(k)])


def ellipsoid_fit(X):
    x, y, z = X.T
    D = np.array([x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z])
    v = np.linalg.solve(D @ D.T, D @ np.ones(len(x)))
    A = np.array([[v[0], v[3], v[4], v[6]],
                  [v[3], v[1], v[5], v[7]],
                  [v[4], v[5], v[2], v[8]],
                  [v[6], v[7], v[8], -1]])
    center = np.linalg.solve(-A[:3, :3], v[6:9])
    T = np.eye(4)
    T[3, :3] = center
    R = T @ A @ T.T
    M = R[:3, :3] / -R[3, 3]
    evals, evecs = np.linalg.eigh(0.5 * (M + M.T))
    if (evals <= 0).any():
        raise ValueError('the fit is not an ellipsoid: cover more directions and record again')
    return center, np.sqrt(1.0 / evals), evecs


def spread(p):
    """std of |p| as a percentage of the mean: 0 for points on a sphere around the origin"""
    n = np.linalg.norm(p, axis=1)
    return 100 * n.std() / n.mean()


def fit(d, field):
    cov = coverage(d)
    if cov < 30:
        raise ValueError(f'coverage {cov:.0f} %: too few directions for an ellipsoid; turn the '
                         'board in every direction and record again')
    reg = regularize(d)
    center, radii, evecs = ellipsoid_fit(reg)
    r = np.cbrt(np.prod(radii))
    soft = evecs @ np.diag(r / radii) @ evecs.T
    cal = (d - center) @ soft.T

    print(f'\n{len(d)} samples, {len(reg)} of {n_sectors()} sectors, coverage {cov:.0f} %')
    print(f'hard iron (centre):  x {center[0]:+8.2f}  y {center[1]:+8.2f}  z {center[2]:+8.2f}  uT')
    print(f'ellipsoid radii:     {radii[0]:.2f} {radii[1]:.2f} {radii[2]:.2f} uT  -> field {r:.1f} uT')
    print('soft iron:')
    for row in soft:
        print('   ' + '  '.join(f'{q:+.5f}' for q in row))
    print(f'\n|B| spread: raw {spread(d - mid_center(d)):.1f} %,  hard iron only {spread(d - center):.1f} %,'
          f'  hard + soft {spread(cal):.1f} %   (lower is better; 1-3 % is good)')
    good = True
    if cov < 60:
        print('warning: coverage under 60 %: the fit is extrapolating; record again and turn more')
        good = False
    if field:
        e = 100 * (r - field) / field
        print(f'field {r:.1f} uT against the model\'s {field:.1f} uT: {e:+.1f} %')
        if abs(e) > 10:
            print('warning: more than 10 % from the model: steel or a magnet nearby, or a wrong --field?')
            good = False
    elif not 25 <= r <= 65:
        print(f'warning: field {r:.0f} uT is far from the Earth\'s (25-65 uT): steel or a magnet nearby?')
        good = False
    if spread(cal) > 5:
        print('warning: |B| spread over 5 % after the fit')
        good = False
    return center, soft, good


def record(board, seconds):
    print(f'recording up to {seconds:.0f} s: turn the board in every direction, like rolling a ball. '
          'Ctrl-C to stop.\n')
    t0 = time.time()
    last = 0.0
    try:
        while time.time() - t0 < seconds:
            board.spin(0.05)
            now = time.time()
            n = len(board.samples)
            if n > 20 and now - last >= 0.5:
                last = now
                d = np.array(board.samples)[:, 1:4]
                cov = coverage(d)
                bar = '#' * int(cov / 2.5)
                print(f'\r{now - t0:5.0f} s  {n:6d} samples  coverage {cov:5.1f} % {bar:<40s}'
                      f'{"  good, Ctrl-C when done" if cov >= 80 else ""}', end='', flush=True)
            elif n == 0 and now - t0 > 3 and now - last >= 1:
                last = now
                print('\rno data on /imu/mag: driver running, enable_mag and publish_mag true, ROS_DOMAIN_ID right?',
                      end='', flush=True)
    except KeyboardInterrupt:
        pass
    print()
    return np.array(board.samples)[:, 1:4] if board.samples else np.zeros((0, 3))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', nargs='?', default='record', choices=['record', 'fit', 'check'])
    ap.add_argument('file', nargs='?')
    ap.add_argument('--seconds', type=float, default=180)
    ap.add_argument('--field', type=float, default=0.0, help='local total intensity from the WMM, uT')
    ap.add_argument('--yes', action='store_true', help='write without asking')
    args = ap.parse_args()

    board = None
    if args.mode == 'fit':
        if not args.file:
            sys.exit('fit needs a file')
        d = np.loadtxt(args.file, ndmin=2)
    else:
        board = Board('fximu2_mag_cal', mag=True)
        raw_before = board.get('mag_raw')
        want_raw = args.mode == 'record'
        try:
            if raw_before != want_raw:
                board.set({'mag_raw': want_raw})
                time.sleep(0.3)
                board.spin(0.1)
                board.samples.clear()
            d = record(board, args.seconds)
        finally:
            if raw_before != want_raw:
                board.set({'mag_raw': raw_before})
        if args.mode == 'check':
            if len(d) > 50:
                n = np.linalg.norm(d, axis=1)
                print(f'{len(d)} samples, coverage {coverage(d):.0f} %: |B| {n.mean():.1f} uT, spread {spread(d):.1f} %'
                      f'{f", model {args.field:.1f} uT" if args.field else ""}')
            board.close()
            return
        if len(d):
            path = time.strftime('magf_%Y%m%d_%H%M%S.txt')
            np.savetxt(path, d, fmt='%.4f', delimiter='\t')
            print(f'{len(d)} samples saved to {path} (uT, x y z, FXOS8700 axes)')
        if len(d) < 200:
            board.close()
            sys.exit(f'only {len(d)} samples: nothing to fit')

    try:
        center, soft, good = fit(d, args.field)
    except (ValueError, np.linalg.LinAlgError) as e:
        if board:
            board.close()
        sys.exit(f'fit failed: {e}')

    if board is None:
        print('\n(fit only: run with a board to write it)')
        return
    answer = 'y' if args.yes else input(f'\nwrite this to the board{"" if good else " despite the warnings"}? [y/N] ')
    if answer.strip().lower() == 'y':
        vals = {f'mag_bias_{a}': float(center[i]) for i, a in enumerate('xyz')}
        vals.update({f'mag_soft_{r}{c}': float(soft[i, j]) for i, r in enumerate('xyz') for j, c in enumerate('xyz')})
        board.set(vals)
        print('written to the board (EEPROM). Check it with: fximu2_mag_cal.py check')
    else:
        print('not written')
    board.close()


if __name__ == '__main__':
    main()
    sys.stdout.flush()
    os._exit(0)     # rclpy can hang in its shutdown after Ctrl-C handling; nothing is left to do
