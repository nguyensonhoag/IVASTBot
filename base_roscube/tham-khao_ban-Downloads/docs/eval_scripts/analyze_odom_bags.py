#!/usr/bin/env python3
# ============================================================
# analyze_odom_bags.py — Offline odometry evaluation (scenarios 0/1/2)
#
# Reads the rosbags recorded per src/docs/evaluation_plan.md and computes:
#   Scenario 0 (bag0)      : O4 stationary odom noise
#   Scenario 1 (bag1_*)    : O1 linear scale error (vs nominal tape distance)
#   Scenario 2 (bag2_cw/ccw): O2 rotation scale error (vs commanded N turns)
# plus data-integrity stats (rates, gaps) for every bag.
#
# Outputs plots to src/docs/eval_plots/ and prints a results summary.
#
# Usage:
#   source /opt/ros/humble/setup.bash
#   python3 analyze_odom_bags.py
# ============================================================

import math
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# Figure titles disabled on request — plots are embedded with external captions.
# Drops the top image title (suptitle, or set_title on single-axes figures) while
# keeping per-panel subplot titles, axis labels and legends untouched.
from matplotlib.axes import Axes as _Axes
from matplotlib.figure import Figure as _Figure
_orig_set_title = _Axes.set_title
_Axes.set_title = (lambda self, *a, **k:
                   self if len(self.figure.axes) <= 1
                   else _orig_set_title(self, *a, **k))
_Figure.suptitle = lambda self, *a, **k: None

from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry

WS = '/home/ngonanhduy/Documents/ivastbot_ws'
BAGS = os.path.join(WS, 'bags')
PLOTS = os.path.join(WS, 'src/docs/eval_plots')
ODOM_TOPIC = '/drivetrain_controller/odom'

NOMINAL_STRAIGHT_M = 4.0   # tape-measured straight-line distance (scenario 1)
NOMINAL_TURNS = 5          # commanded full turns (scenario 2)

os.makedirs(PLOTS, exist_ok=True)

plt.rcParams.update({'figure.dpi': 120, 'font.size': 9,
                     'axes.grid': True, 'grid.alpha': 0.3})


def yaw_from_quat(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy),
                      1.0 - 2.0 * (qy * qy + qz * qz))


def read_bag(name):
    """Return dict with odom arrays + per-topic timestamp lists."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=os.path.join(BAGS, name),
                               storage_id='sqlite3'),
                ConverterOptions('', ''))
    stamps = {}   # topic -> [t_ns]
    odom = {'t': [], 'x': [], 'y': [], 'yaw': [], 'vx': [], 'wz': []}
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        stamps.setdefault(topic, []).append(t_ns)
        if topic == ODOM_TOPIC:
            m = deserialize_message(data, Odometry)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            odom['t'].append(t_ns * 1e-9)
            odom['x'].append(p.x)
            odom['y'].append(p.y)
            odom['yaw'].append(yaw_from_quat(q.x, q.y, q.z, q.w))
            odom['vx'].append(m.twist.twist.linear.x)
            odom['wz'].append(m.twist.twist.angular.z)
    out = {k: np.asarray(v) for k, v in odom.items()}
    out['t'] -= out['t'][0]
    out['yaw_unwrapped'] = np.unwrap(out['yaw'])
    out['stamps'] = stamps
    return out


def integrity(bag, name):
    """Rate and max-gap stats for odom + scan_raw (data reliability check)."""
    rows = {}
    for topic in (ODOM_TOPIC, '/scan_raw'):
        t = np.asarray(bag['stamps'][topic]) * 1e-9
        dt = np.diff(t)
        rows[topic] = dict(count=len(t), rate=1.0 / np.mean(dt),
                           max_gap_ms=1e3 * np.max(dt))
    o, s = rows[ODOM_TOPIC], rows['/scan_raw']
    print(f"  [integrity] {name}: odom {o['count']} msgs @ {o['rate']:.1f} Hz "
          f"(max gap {o['max_gap_ms']:.0f} ms) | scan_raw {s['count']} msgs "
          f"@ {s['rate']:.1f} Hz (max gap {s['max_gap_ms']:.0f} ms)")
    return rows


def scenario0(bag):
    disp = np.hypot(bag['x'] - bag['x'][0], bag['y'] - bag['y'][0])
    dyaw = np.degrees(bag['yaw_unwrapped'] - bag['yaw_unwrapped'][0])
    res = dict(max_disp_mm=1e3 * disp.max(),
               final_disp_mm=1e3 * disp[-1],
               max_dyaw_deg=np.abs(dyaw).max(),
               max_abs_vx=np.abs(bag['vx']).max(),
               max_abs_wz=np.abs(bag['wz']).max())

    fig, ax = plt.subplots(3, 1, figsize=(7, 6), sharex=True)
    ax[0].plot(bag['t'], 1e3 * (bag['x'] - bag['x'][0]), label='x')
    ax[0].plot(bag['t'], 1e3 * (bag['y'] - bag['y'][0]), label='y')
    ax[0].set_ylabel('Position deviation [mm]')
    ax[0].legend()
    ax[0].set_title('Scenario 0 — Stationary test (robot idle, people walking nearby)')
    ax[1].plot(bag['t'], dyaw, color='tab:green')
    ax[1].set_ylabel('Yaw deviation [deg]')
    ax[2].plot(bag['t'], bag['vx'], label='linear vel [m/s]')
    ax[2].plot(bag['t'], bag['wz'], label='angular vel [rad/s]')
    ax[2].set_ylabel('Odom twist')
    ax[2].set_xlabel('Time [s]')
    ax[2].legend()
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario0_stationary_drift.png'))
    plt.close(fig)
    return res


def scenario1(bags_by_speed):
    results = {}
    fig_t, ax_t = plt.subplots(figsize=(7, 4))
    fig_v, ax_v = plt.subplots(figsize=(7, 4))
    for speed, bag in bags_by_speed.items():
        dx, dy = np.diff(bag['x']), np.diff(bag['y'])
        path_len = np.sum(np.hypot(dx, dy))
        # project displacement on initial heading (mean yaw of first 1 s)
        yaw0 = np.mean(bag['yaw_unwrapped'][bag['t'] < 1.0])
        X = (bag['x'] - bag['x'][0]) * np.cos(yaw0) + \
            (bag['y'] - bag['y'][0]) * np.sin(yaw0)
        Y = -(bag['x'] - bag['x'][0]) * np.sin(yaw0) + \
            (bag['y'] - bag['y'][0]) * np.cos(yaw0)
        vx = bag['vx']
        cruise = np.median(vx[vx > 0.8 * vx.max()])
        results[speed] = dict(
            path_len=path_len,
            along=X[-1], lateral=Y[-1],
            dyaw_deg=np.degrees(bag['yaw_unwrapped'][-1]
                                - bag['yaw_unwrapped'][0]),
            cruise=cruise,
            scale_err_pct=100.0 * (path_len - NOMINAL_STRAIGHT_M)
            / NOMINAL_STRAIGHT_M)
        ax_t.plot(X, 1e3 * Y, label=f'set {speed} m/s')
        ax_v.plot(bag['t'], vx, label=f'set {speed} m/s')
    ax_t.set_xlabel('Distance along initial heading [m]')
    ax_t.set_ylabel('Lateral deviation [mm]')
    ax_t.set_title('Scenario 1 — Straight-line runs (odom trajectory, '
                   'heading-aligned frame)')
    ax_t.legend()
    fig_t.tight_layout()
    fig_t.savefig(os.path.join(PLOTS, 'scenario1_trajectories.png'))
    ax_v.set_xlabel('Time [s]')
    ax_v.set_ylabel('Odom linear velocity [m/s]')
    ax_v.set_title('Scenario 1 — Velocity profiles')
    ax_v.legend()
    fig_v.tight_layout()
    fig_v.savefig(os.path.join(PLOTS, 'scenario1_velocity_profiles.png'))
    plt.close('all')
    return results


def scenario2(bags_by_dir):
    results = {}
    fig_y, ax_y = plt.subplots(figsize=(7, 4))
    fig_d, ax_d = plt.subplots(figsize=(5, 5))
    for direction, bag in bags_by_dir.items():
        total_deg = np.degrees(bag['yaw_unwrapped'][-1]
                               - bag['yaw_unwrapped'][0])
        nominal = NOMINAL_TURNS * 360.0 * (1 if total_deg > 0 else -1)
        disp = np.hypot(bag['x'] - bag['x'][0], bag['y'] - bag['y'][0])
        results[direction] = dict(
            total_deg=total_deg,
            err_deg=total_deg - nominal,
            err_deg_per_turn=(total_deg - nominal) / NOMINAL_TURNS,
            max_center_drift_mm=1e3 * disp.max(),
            mean_abs_wz=np.mean(np.abs(bag['wz'][np.abs(bag['wz'])
                                                 > 0.1])))
        ax_y.plot(bag['t'], np.degrees(bag['yaw_unwrapped']
                                       - bag['yaw_unwrapped'][0]),
                  label=f'{direction.upper()} (odom)')
        ax_d.plot(1e3 * (bag['x'] - bag['x'][0]),
                  1e3 * (bag['y'] - bag['y'][0]),
                  label=f'{direction.upper()}', alpha=0.8)
    for ref in (NOMINAL_TURNS * 360.0, -NOMINAL_TURNS * 360.0):
        ax_y.axhline(ref, color='k', ls='--', lw=0.8)
    ax_y.text(0.5, NOMINAL_TURNS * 360.0, f'+{NOMINAL_TURNS} turns',
              va='bottom', fontsize=8)
    ax_y.text(0.5, -NOMINAL_TURNS * 360.0, f'-{NOMINAL_TURNS} turns',
              va='top', fontsize=8)
    ax_y.set_xlabel('Time [s]')
    ax_y.set_ylabel('Accumulated yaw [deg]')
    ax_y.set_title(f'Scenario 2 — In-place rotation, {NOMINAL_TURNS} full '
                   'turns each direction (0.5 rad/s)')
    ax_y.legend()
    fig_y.tight_layout()
    fig_y.savefig(os.path.join(PLOTS, 'scenario2_rotation_yaw.png'))
    ax_d.set_xlabel('x [mm]')
    ax_d.set_ylabel('y [mm]')
    ax_d.set_title('Scenario 2 — Reported rotation-center drift (odom XY)')
    ax_d.axis('equal')
    ax_d.legend()
    fig_d.tight_layout()
    fig_d.savefig(os.path.join(PLOTS, 'scenario2_rotation_center_drift.png'))
    plt.close('all')
    return results


def main():
    print('=== Loading bags ===')
    bags = {n: read_bag(n) for n in
            ('bag0', 'bag1_0.2', 'bag1_0.4', 'bag1_0.6',
             'bag2_ccw', 'bag2_cw')}
    print('=== Data integrity ===')
    integ = {n: integrity(b, n) for n, b in bags.items()}

    print('=== Scenario 0 (O4 stationary noise) ===')
    r0 = scenario0(bags['bag0'])
    print(' ', r0)

    print('=== Scenario 1 (O1 linear scale, nominal 4.000 m) ===')
    r1 = scenario1({s: bags[f'bag1_{s}'] for s in ('0.2', '0.4', '0.6')})
    for s, r in r1.items():
        print(f"  v={s}: path={r['path_len']:.4f} m "
              f"(err {r['scale_err_pct']:+.2f}% vs 4.000 m), "
              f"along={r['along']:.4f} m, lateral={1e3*r['lateral']:+.0f} mm, "
              f"dyaw={r['dyaw_deg']:+.2f} deg, cruise={r['cruise']:.3f} m/s")

    print(f'=== Scenario 2 (O2 rotation scale, nominal {NOMINAL_TURNS} turns) ===')
    r2 = scenario2({d: bags[f'bag2_{d}'] for d in ('ccw', 'cw')})
    for d, r in r2.items():
        print(f"  {d}: total={r['total_deg']:+.1f} deg, "
              f"err={r['err_deg']:+.1f} deg "
              f"({r['err_deg_per_turn']:+.2f} deg/turn), "
              f"center drift max={r['max_center_drift_mm']:.0f} mm, "
              f"mean |wz|={r['mean_abs_wz']:.3f} rad/s")

    print(f'\nPlots saved to {PLOTS}')


if __name__ == '__main__':
    main()
