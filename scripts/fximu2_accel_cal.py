#!/usr/bin/env python3
"""fximu2_accel_cal - accelerometer offset and scale of the FXIMU2, through the running driver.

  ros2 run fximu2_driver fximu2_accel_cal.py [--g G] [--yes]          six phases, fit, write
  ros2 run fximu2_driver fximu2_accel_cal.py fit FILE [--g G] [--yes]  fit a saved recording again
  ros2 run fximu2_driver fximu2_accel_cal.py check [--g G]             |a| per face, calibrated

Six phases, one per face of the board: z up (flat), z down (upside down), then standing on its
edges with x up, x down, y up, y down. In each phase the tool shows where up is while you set the
board down (nothing is recorded then), and says when that face is up. Press Enter: it waits until
the board is still, measures for a few seconds, beeps and names the next face. After the six,
extra poses at any tilt (on a corner, against a book) are optional: each one checks the fit.

The physical reference is gravity: at rest every pose must read the same |a|, the local g
(default 9.80665 m/s^2; give yours with --g, it varies by about 0.5 % over the Earth). The fit
finds, per sensor axis, the offset b and scale s with |s * (a - b)| = g in every pose. The
firmware applies a = (raw - accel_offset) * accel_scale in the sensor's own axes, before the
axis maps and the mount rotation, so this calibration belongs to the board and survives
mounting it on a robot; the mount tilt is a separate calibration.

The driver must be running (ROS_DOMAIN_ID of the robot). During the recording the tool switches
the board to accel_raw (accel as measured, sensor axes) and switches it back afterwards.
Writes accel_poses_<time>.txt (mean raw accel per pose, m/s^2) in the current directory.
"""
import argparse
import os
import sys
import time

import numpy as np

NODE = '/fximu2_node'
TOPIC = '/imu/data'
STILL_WINDOW = 0.8      # s of stillness before a pose is taken
HOLD = 3.0              # s averaged for the pose
FACE_TOL = 20.0         # deg: the face counts as up within this
GYRO_STILL = 0.05       # rad/s, mean |w| over the window
ACCEL_STILL = 0.08      # m/s^2, std of each accel axis over the window
MIN_ANGLE = 25.0        # deg between poses
FACES = [(0, 1, 'x up'), (0, -1, 'x down'), (1, 1, 'y up'), (1, -1, 'y down'), (2, 1, 'z up'), (2, -1, 'z down')]


def faces_seen(poses):
    seen = set()
    for a in poses:
        u = a / np.linalg.norm(a)
        for axis, sign, name in FACES:
            if sign * u[axis] > 0.7:            # within about 45 degrees of that face up
                seen.add(name)
    return seen


def fit(poses, g):
    """offset b, scale s per axis: least squares of |s * (a - b)| - g, Gauss-Newton."""
    A = np.asarray(poses, float)
    x = np.concatenate([np.zeros(3), np.ones(3)])
    for _ in range(50):
        b, s = x[:3], x[3:]
        d = A - b
        v = s * d
        n = np.linalg.norm(v, axis=1)
        r = n - g
        # d n / d b_j = -s_j v_j / n ; d n / d s_j = d_j v_j / n
        J = np.hstack([-(s * v) / n[:, None], (d * v) / n[:, None]])
        step, *_ = np.linalg.lstsq(J, -r, rcond=None)
        x = x + step
        if np.abs(step).max() < 1e-9:
            break
    b, s = x[:3], x[3:]
    rank = np.linalg.matrix_rank(J)
    return b, s, rank


def report(poses, b, s, g):
    A = np.asarray(poses, float)
    before = np.linalg.norm(A, axis=1) - g
    after = np.linalg.norm(s * (A - b), axis=1) - g
    print(f'\n{len(A)} poses, g = {g:.5f} m/s^2')
    print('  pose   raw a (m/s^2)                  |a|-g before   after')
    for i, a in enumerate(A):
        print(f'  {i + 1:3d}   {a[0]:+7.3f} {a[1]:+7.3f} {a[2]:+7.3f}      {before[i]:+7.3f}     {after[i]:+7.4f}')
    print(f'\n|a| - g, RMS: before {np.sqrt(np.mean(before ** 2)):.3f} m/s^2, after {np.sqrt(np.mean(after ** 2)):.4f} m/s^2')
    print(f'accel_offset (m/s^2):  x {b[0]:+.4f}  y {b[1]:+.4f}  z {b[2]:+.4f}')
    print(f'accel_scale:           x {s[0]:.5f}  y {s[1]:.5f}  z {s[2]:.5f}')
    warn = []
    if np.abs(b).max() > 1.5:
        warn.append('an offset over 1.5 m/s^2 (150 mg)')
    if np.abs(s - 1).max() > 0.08:
        warn.append('a scale more than 8 % from 1')
    if np.sqrt(np.mean(after ** 2)) > 0.05:
        warn.append('residual over 0.05 m/s^2: a pose was not still, or g is wrong')
    for w in warn:
        print(f'warning: {w}')
    return not warn


class Board:
    """the driver's parameters and topic, through rclpy"""

    def __init__(self, name='fximu2_accel_cal', mag=False, listen=True):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically
        from sensor_msgs.msg import Imu, MagneticField
        self.rclpy = rclpy
        # Ctrl-C must only end the recording, not shut rclpy down under us
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(name)
        self.get_cli = self.node.create_client(GetParameters, NODE + '/get_parameters')
        self.set_cli = self.node.create_client(SetParametersAtomically, NODE + '/set_parameters_atomically')
        self.samples = []
        self._publish_mag_off = False
        if not listen:
            pass    # the caller subscribes itself
        elif mag:   # (t, x, y, z) in uT
            self.node.create_subscription(MagneticField, '/imu/mag', self._mag, qos_profile_sensor_data)
        else:
            self.node.create_subscription(Imu, TOPIC, self._imu, qos_profile_sensor_data)
        if not self.get_cli.wait_for_service(timeout_sec=10.0):
            sys.exit(f'{NODE} not found: is the driver running, and ROS_DOMAIN_ID the robot\'s?')
        if mag:
            self.mag_topic_on()

    def mag_topic_on(self):
        """/imu/mag needs enable_mag and publish_mag: publish_mag (default false) is switched on
        here and back off in close(); enable_mag false ends the tool (switching it restarts the sensors)"""
        if not self.get('enable_mag'):
            self.close()
            sys.exit('enable_mag is false: the board does not sample the mag. Set it true first.')
        if not self.get('publish_mag'):
            self.set({'publish_mag': True})
            self._publish_mag_off = True
            print('publish_mag switched on for this tool (off again at the end)')

    def _imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.samples.append((t, m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
                             m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))

    def _mag(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        f = m.magnetic_field
        self.samples.append((t, f.x * 1e6, f.y * 1e6, f.z * 1e6))

    def _call(self, cli, req):
        fut = cli.call_async(req)
        self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=10.0)
        if not fut.done() or fut.result() is None:
            raise RuntimeError(f'no answer from {cli.srv_name}')
        return fut.result()

    def get(self, name):
        from rcl_interfaces.srv import GetParameters
        from rclpy.parameter import parameter_value_to_python
        r = self._call(self.get_cli, GetParameters.Request(names=[name]))
        return parameter_value_to_python(r.values[0])

    def set(self, values):
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter
        req = SetParametersAtomically.Request(
            parameters=[Parameter(k, value=v).to_parameter_msg() for k, v in values.items()])
        r = self._call(self.set_cli, req).result
        if not r.successful:
            raise RuntimeError(f'the driver refused: {r.reason}')

    def spin(self, t):
        self.rclpy.spin_once(self.node, timeout_sec=t)

    def close(self):
        if self._publish_mag_off:
            self._publish_mag_off = False
            try:
                self.set({'publish_mag': False})
            except Exception as e:
                print(f'publish_mag left on: {e}')
        try:
            self.node.destroy_node()
            self.rclpy.try_shutdown()
        except Exception:
            pass


PHASES = [(2, 1, 'z up', 'flat, the way it lies on the robot'),
          (2, -1, 'z down', 'upside down'),
          (0, 1, 'x up', 'standing on an edge, +x pointing up'),
          (0, -1, 'x down', 'standing on the opposite edge, +x pointing down'),
          (1, 1, 'y up', 'standing on an edge, +y pointing up'),
          (1, -1, 'y down', 'standing on the opposite edge, +y pointing down')]


def key_pressed():
    """a line typed on stdin (Enter), without blocking; None when nothing was typed"""
    import select
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.readline().strip().lower()
    return None


def window(board, seconds):
    s = board.samples
    if not s:
        return None
    t_last = s[-1][0]
    w = np.array([x for x in s[-400:] if x[0] > t_last - seconds])
    return w if len(w) else None


def is_still(w):
    return (w is not None and len(w) >= 10 and np.linalg.norm(w[:, 4:7], axis=1).mean() < GYRO_STILL
            and w[:, 1:4].std(axis=0).max() < ACCEL_STILL)


def face_angle(u, axis, sign):
    return np.degrees(np.arccos(np.clip(sign * u[axis], -1, 1)))


def measure(board):
    """wait for still, then average HOLD s; starts over if it moves. Ctrl-C: None"""
    board.samples.clear()
    t_hold = None
    last = 0.0
    while True:
        board.spin(0.05)
        w = window(board, STILL_WINDOW)
        if w is None:
            continue
        t_last = w[-1, 0]
        if not is_still(w):
            if t_hold is not None:
                print('\n  it moved: waiting for still again')
            t_hold = None
        elif t_hold is None:
            t_hold = t_last
        elif t_last - t_hold >= HOLD:
            h = np.array([x for x in board.samples if x[0] >= t_hold])
            return h[:, 1:4].mean(axis=0)
        if time.time() - last > 0.25:
            last = time.time()
            state = f'measuring {t_last - t_hold:3.1f} / {HOLD:.0f} s' if t_hold is not None else 'waiting for still'
            print(f'\r  {state:<30s}', end='', flush=True)


def setup(board, title):
    """live 'up' display until Enter; nothing is recorded. Returns the typed line"""
    last = 0.0
    while True:
        board.spin(0.05)
        k = key_pressed()
        if k is not None:
            return k
        w = window(board, 0.3)
        if w is not None and time.time() - last > 0.2:
            last = time.time()
            a = w[:, 1:4].mean(axis=0)
            u = a / max(np.linalg.norm(a), 1e-6)
            print(f'\r  up = (x {u[0]:+.2f}  y {u[1]:+.2f}  z {u[2]:+.2f})  {title(u):<44s}', end='', flush=True)
        if len(board.samples) > 2000:
            del board.samples[:1000]


def record(board):
    poses = []
    print('six phases, one per face. Set the board down, press Enter, keep your hands off until it beeps.\n'
          'Ctrl-C stops.\n')
    try:
        k = 0
        while k < len(PHASES):
            axis, sign, name, how = PHASES[k]
            print(f'\nphase {k + 1}/6: {name} ({how}). Enter when it is set down.')

            def title(u):
                d = face_angle(u, axis, sign)
                return f'{name}: {d:4.1f} deg off' + ('  ok, press Enter' if d < FACE_TOL else '  turn it')
            setup(board, title)
            print()
            a = measure(board)
            u = a / np.linalg.norm(a)
            if face_angle(u, axis, sign) > FACE_TOL:
                print(f'\n  that was not {name} ({face_angle(u, axis, sign):.0f} deg off): this phase again')
                continue
            poses.append(a)
            print(f'\a\r  DONE phase {k + 1}/6: a = ({a[0]:+.3f} {a[1]:+.3f} {a[2]:+.3f}), |a| {np.linalg.norm(a):.3f} m/s^2'
                  + ' ' * 10)
            k += 1
        print('\nall six faces done. Extra poses check the fit: set it at any tilt (a corner, against a book)\n'
              'and press Enter, or type f and Enter to fit now.')
        while True:
            print(f'\nextra pose {len(poses) - 5}: Enter to measure, f + Enter to fit')
            if setup(board, lambda u: '') == 'f':
                break
            print()
            a = measure(board)
            u = a / np.linalg.norm(a)
            near = min(np.degrees(np.arccos(np.clip(u @ (p / np.linalg.norm(p)), -1, 1))) for p in poses)
            if near < MIN_ANGLE:
                print(f'\n  only {near:.0f} deg from a pose already taken: tilt it more')
                continue
            poses.append(a)
            print(f'\a\r  DONE extra pose: a = ({a[0]:+.3f} {a[1]:+.3f} {a[2]:+.3f}), |a| {np.linalg.norm(a):.3f}' + ' ' * 10)
    except KeyboardInterrupt:
        print()
    return poses


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', nargs='?', default='record', choices=['record', 'fit', 'check'])
    ap.add_argument('file', nargs='?')
    ap.add_argument('--g', type=float, default=9.80665, help='local gravity, m/s^2')
    ap.add_argument('--yes', action='store_true', help='write without asking')
    args = ap.parse_args()

    if args.mode == 'fit':
        if not args.file:
            sys.exit('fit needs a file')
        poses = np.loadtxt(args.file, ndmin=2)
        board = None
    else:
        board = Board()
        raw_before = board.get('accel_raw')
        want_raw = args.mode == 'record'
        try:
            if raw_before != want_raw:
                board.set({'accel_raw': want_raw})
                time.sleep(0.3)
                board.spin(0.1)
                board.samples.clear()
            poses = record(board)
        finally:
            if raw_before != want_raw:
                board.set({'accel_raw': raw_before})
        if args.mode == 'check':
            A = np.asarray(poses, float)
            if len(A):
                e = np.linalg.norm(A, axis=1) - args.g
                for i, a in enumerate(A):
                    print(f'  pose {i + 1:2d}: |a| - g = {e[i]:+.4f} m/s^2')
                print(f'RMS {np.sqrt(np.mean(e ** 2)):.4f} m/s^2 (calibrated: a few hundredths)')
            board.close()
            return
        if len(poses):
            path = time.strftime('accel_poses_%Y%m%d_%H%M%S.txt')
            np.savetxt(path, np.asarray(poses), fmt='%.6f')
            print(f'{len(poses)} poses saved to {path}')

    missing = [f[2] for f in FACES if f[2] not in faces_seen(poses)]
    if len(poses) < 6 or missing:
        print(f'{len(poses)} poses, missing faces: {", ".join(missing) or "none"}: not enough for a fit')
        if board:
            board.close()
        sys.exit(1)
    b, s, rank = fit(poses, args.g)
    if rank < 6:
        sys.exit('the poses do not determine all six values: add poses on the missing faces')
    good = report(poses, b, s, args.g)

    if board is None:
        print('\n(fit only: run with a board to write it)')
        return
    answer = 'y' if args.yes else input(f'\nwrite this to the board{"" if good else " despite the warnings"}? [y/N] ')
    if answer.strip().lower() == 'y':
        vals = {f'accel_offset_{a}': float(b[i]) for i, a in enumerate('xyz')}
        vals.update({f'accel_scale_{a}': float(s[i]) for i, a in enumerate('xyz')})
        board.set(vals)
        print('written to the board (EEPROM). Check it with: fximu2_accel_cal.py check')
    else:
        print('not written')
    board.close()


if __name__ == '__main__':
    main()
    sys.stdout.flush()
    os._exit(0)     # rclpy can hang in its shutdown after Ctrl-C handling; nothing is left to do
