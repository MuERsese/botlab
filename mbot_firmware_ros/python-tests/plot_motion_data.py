"""Plot a CSV recorded with log_motion_data.py.

    python3 plot_motion_data.py run.csv [run2.csv ...]

Figure 1: commanded vs measured linear / angular velocity over time (step response)
Figure 2: x-y trajectory of /odom and /gyrodom (odometry comparison, square test)
"""
import csv
import sys

import matplotlib.pyplot as plt


def load(path):
    data = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            d = data.setdefault(row['topic'], {k: [] for k in ('t', 'x', 'y', 'theta', 'vx', 'wz')})
            for k in d:
                d[k].append(float(row[k]) if row[k] != '' else float('nan'))
    return data


def main():
    paths = sys.argv[1:] or ['motion_log.csv']
    fig_v, (ax_v, ax_w) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    fig_xy, ax_xy = plt.subplots(figsize=(6, 6))

    for path in paths:
        data = load(path)
        label = path.rsplit('/', 1)[-1]
        if 'cmd_vel' in data:
            c = data['cmd_vel']
            ax_v.step(c['t'], c['vx'], where='post', label=f'{label} cmd')
            ax_w.step(c['t'], c['wz'], where='post', label=f'{label} cmd')
        for topic in ('odom', 'gyrodom'):
            if topic not in data:
                continue
            o = data[topic]
            if topic == 'odom':
                ax_v.plot(o['t'], o['vx'], label=f'{label} measured')
                ax_w.plot(o['t'], o['wz'], label=f'{label} measured')
            ax_xy.plot(o['x'], o['y'], label=f'{label} /{topic}')

    ax_v.set_ylabel('linear velocity [m/s]')
    ax_w.set_ylabel('angular velocity [rad/s]')
    ax_w.set_xlabel('time [s]')
    ax_v.legend()
    ax_w.legend()
    ax_v.grid(True)
    ax_w.grid(True)
    fig_v.tight_layout()

    ax_xy.set_xlabel('x [m]')
    ax_xy.set_ylabel('y [m]')
    ax_xy.set_aspect('equal')
    ax_xy.grid(True)
    ax_xy.legend()
    fig_xy.tight_layout()
    plt.show()


if __name__ == '__main__':
    main()
