#!/usr/bin/env python3
"""Dual-motor live monitor and Motor 2 identification CSV recorder.

Matches the Teensy IDENT2 firmware. Press t to request one bounded M2 test.
PI operation (0-9, x, a/d, j/k) remains available.
"""
import csv
import re
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np
import serial

SER_PORT = '/dev/cu.usbmodem202183301'  # Change if your Teensy port changes
BAUD_RATE = 230400
DATA_DIR = Path('ident2_data')
HIST_N = 1200

lock = threading.Lock()
messages = deque()
shutdown = threading.Event()
connection = None

state = {
    'm1_angle': 0., 'm2_angle': 0., 'm1_target': 0., 'm2_target': 0.,
    'm1_vel': 0., 'm2_vel': 0., 'm1_desvel': 0., 'm2_desvel': 0.,
    'm1_pwm': 0., 'm2_pwm': 0., 'm1_mode': 'Idle', 'm2_mode': 'Idle',
    'upper_q': np.array([1., 0., 0., 0.]),
    'forearm_q': np.array([1., 0., 0., 0.]),
    'ident_status': 'No identification test', 'last_t': 0.,
}

ident_fields = ['time_ms', 'elapsed_ms', 'phase', 'pwm_signed',
                'angle_deg', 'velocity_deg_s', 'encoder_counts', 'delta_counts']
ident_rows = []
ident_open = False
ident_start = None


def normalize(q):
    magnitude = np.linalg.norm(q)
    return q / magnitude if magnitude > 1e-12 else np.array([1., 0., 0., 0.])


def multiply(a, b):
    w, x, y, z = a
    W, X, Y, Z = b
    return np.array([w*W-x*X-y*Y-z*Z, w*X+x*W+y*Z-z*Y,
                     w*Y-x*Z+y*W+z*X, w*Z+x*Y-y*X+z*W])


def rotate(v, q):
    q = normalize(q)
    out = multiply(multiply(q, np.r_[0., v]), np.array([q[0], -q[1], -q[2], -q[3]]))
    return out[1:]


# Same display rotation and segment lengths as the original visualizer.
DISP_ROT = normalize(multiply(np.array([-.70710678, 0., 0., .70710678]),
                              np.array([-.70710678, 0., .70710678, 0.])))


def arm_points():
    upper = normalize(multiply(DISP_ROT, state['upper_q']))
    fore = normalize(multiply(DISP_ROT, state['forearm_q']))
    updir = rotate(np.array([-1., 0., 0.]), upper)
    frdir = rotate(np.array([-1., 0., 0.]), fore)
    shoulder = np.zeros(3)
    upper_imu = shoulder + 1.0 * updir
    elbow = shoulder + 6.25 * updir
    fore_imu = elbow + 3.0 * frdir
    hand = elbow + 4.0 * frdir
    return [shoulder, upper_imu, elbow, fore_imu, hand]


def save_ident(reason):
    global ident_rows, ident_open
    ident_open = False
    if not ident_rows:
        state['ident_status'] = f'Ended ({reason}); no rows captured'
        return
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    stamp = ident_start or datetime.now().strftime('%Y%m%d_%H%M%S')
    path = DATA_DIR / f'ident2_{stamp}.csv'
    with path.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=ident_fields)
        writer.writeheader()
        writer.writerows(ident_rows)
    state['ident_status'] = f'{reason}: {len(ident_rows)} rows -> {path}'
    print('Saved:', path, 'reason:', reason)
    ident_rows = []


def parse_line(line):
    global ident_rows, ident_open, ident_start
    if line.startswith('IDENT2_BEGIN,'):
        ident_rows = []
        ident_open = True
        ident_start = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        state['ident_status'] = 'Identification running'
        print('Motor 2 identification started')
        return
    if line.startswith('IDENT2_REFUSED,'):
        state['ident_status'] = line
        print(line)
        return
    if line.startswith('IDENT2_END,'):
        save_ident(line.split(',', 2)[-1])
        return
    if line.startswith('IDENT2,'):
        parts = line.split(',')
        if len(parts) == 9 and ident_open:
            try:
                row = dict(zip(ident_fields, parts[1:]))
                for key in ('time_ms', 'elapsed_ms', 'encoder_counts', 'delta_counts'):
                    row[key] = int(row[key])
                for key in ('pwm_signed', 'angle_deg', 'velocity_deg_s'):
                    row[key] = float(row[key])
                ident_rows.append(row)
            except ValueError:
                print('Bad IDENT2 record:', line)
        return
    if line.startswith('VELOCITY,'):
        p = line.split(',')
        if len(p) == 6:
            try:
                state.update(m1_desvel=float(p[2]), m1_vel=float(p[3]),
                             m2_desvel=float(p[4]), m2_vel=float(p[5]))
            except ValueError:
                pass
        return
    if line.startswith('STATE,'):
        p = line.split(',')
        if len(p) == 20:
            try:
                state.update(last_t=float(p[1]) / 1000.,
                             m1_mode=p[3], m1_target=float(p[4]),
                             m1_angle=float(p[5]), m1_pwm=float(p[8]),
                             m2_mode=p[10], m2_target=float(p[11]),
                             m2_angle=float(p[12]), m2_pwm=float(p[15]))
            except ValueError:
                pass
        return
    match = re.match(r'^\s*(qUpperZeroed|qForearmZeroed)\s*:\s*(.*)', line)
    if match:
        try:
            q = normalize(np.array([float(x.strip()) for x in match.group(2).split(',')]))
            if q.shape == (4,):
                state['upper_q' if match.group(1) == 'qUpperZeroed' else 'forearm_q'] = q
        except ValueError:
            pass
        return
    if line.startswith(('STOP,', 'ERROR:', 'LIMIT,', 'IDENT2_')):
        print(line)


def reader():
    while not shutdown.is_set():
        try:
            raw = connection.readline()
            if raw:
                with lock:
                    messages.append(raw.decode(errors='replace').strip())
        except (OSError, serial.SerialException) as exc:
            print('Serial connection lost:', exc)
            shutdown.set()
            break


def send(cmd):
    try:
        connection.write(cmd.encode('ascii'))
        connection.flush()
        print('Sent:', repr(cmd))
    except (OSError, serial.SerialException) as exc:
        print('Cannot send:', exc)


def main():
    global connection
    try:
        connection = serial.Serial(SER_PORT, BAUD_RATE, timeout=0.1)
    except (OSError, serial.SerialException) as exc:
        print(f'Unable to open {SER_PORT}: {exc}')
        return
    threading.Thread(target=reader, daemon=True).start()
    plt.ion()
    fig = plt.figure(figsize=(15, 10))
    grid = fig.add_gridspec(3, 2, width_ratios=[.75, 1.25], hspace=.55, wspace=.27)
    ax3d = fig.add_subplot(grid[:, 0], projection='3d')
    axes = [fig.add_subplot(grid[i, 1]) for i in range(3)]
    labels = [('Angle (deg)', 'Joint position'), ('Velocity (deg/s)', 'Joint speed'),
              ('Signed PWM', 'Motor command')]
    histories = {key: deque(maxlen=HIST_N) for key in
                 ['t', 'm1_angle', 'm2_angle', 'm1_target', 'm2_target',
                  'm1_vel', 'm2_vel', 'm1_desvel', 'm2_desvel', 'm1_pwm', 'm2_pwm']}
    plot_pairs = [('m1_angle', 'm1_target', 'm2_angle', 'm2_target'),
                  ('m1_vel', 'm1_desvel', 'm2_vel', 'm2_desvel'),
                  ('m1_pwm', 'm2_pwm')]
    lines = {}
    for axis, (ylabel, title), keys in zip(axes, labels, plot_pairs):
        axis.set_title(title)
        axis.set_ylabel(ylabel)
        axis.set_xlabel('Time (s)')
        axis.grid(alpha=.3)
        for key in keys:
            line, = axis.plot([], [], '--' if ('target' in key or 'desvel' in key) else '-',
                              label=key)
            lines[key] = line
        axis.legend(fontsize=7)
    ax3d.set_title('3D arm from IMUs')
    ax3d.set(xlim=(-11, 11), ylim=(-11, 11), zlim=(-11, 11))
    limbs = [ax3d.plot([], [], [], linewidth=3)[0] for _ in range(2)]
    dots = [ax3d.plot([], [], [], marker='o')[0] for _ in range(5)]
    status = fig.text(.02, .015, '', fontsize=8, va='bottom')
    start = time.monotonic()
    last_time = None

    def on_key(event):
        if not event.key:
            return
        key = event.key.lower()
        if key == 't':
            send('t')
        elif key in list('0123456789jkxadrm'):
            send(key)
        elif key in ('s', 'p', 'e', 'space'):
            send('s')
        elif key == 'left':
            send('a')
        elif key == 'right':
            send('d')
        elif key == 'g':
            for history in histories.values():
                history.clear()
        elif key == 'q':
            send('s')
            shutdown.set()
            plt.close(fig)

    fig.canvas.mpl_connect('key_press_event', on_key)

    def update(_):
        nonlocal last_time
        with lock:
            batch = list(messages)
            messages.clear()
        for msg in batch:
            parse_line(msg)
        t = state['last_t']
        if t != last_time:
            last_time = t
            histories['t'].append(time.monotonic() - start)
            for key in histories:
                if key != 't':
                    histories[key].append(state[key])
        for key, line in lines.items():
            line.set_data(histories['t'], histories[key])
        if histories['t']:
            low, high = histories['t'][0], histories['t'][-1]
            for ax in axes:
                ax.set_xlim(low, max(low + 1, high + .4))
                ax.relim()
                ax.autoscale_view(scalex=False, scaley=True)
        points = arm_points()
        for point, dot in zip(points, dots):
            dot.set_data([point[0]], [point[1]])
            dot.set_3d_properties([point[2]])
        for limb, pair in zip(limbs, ((0, 2), (2, 4))):
            a, b = points[pair[0]], points[pair[1]]
            limb.set_data([a[0], b[0]], [a[1], b[1]])
            limb.set_3d_properties([a[2], b[2]])
        status.set_text('Keys: t IDENT2 | j/k motor | 0-9 target | x oscillate | a/d manual | s stop | g clear | q quit\n'
                        f'M1 {state["m1_mode"]} {state["m1_angle"]:.1f}°; '
                        f'M2 {state["m2_mode"]} {state["m2_angle"]:.1f}° | {state["ident_status"]}')
        return list(lines.values()) + limbs + dots + [status]

    animator = animation.FuncAnimation(fig, update, interval=35, cache_frame_data=False)
    fig._ident_animator = animator
    try:
        plt.ioff()
        plt.show()
    finally:
        shutdown.set()
        if ident_open:
            save_ident('monitor_closed_partial')
        if connection and connection.is_open:
            try:
                connection.write(b's')
                connection.close()
            except (OSError, serial.SerialException):
                pass


if __name__ == '__main__':
    main()
