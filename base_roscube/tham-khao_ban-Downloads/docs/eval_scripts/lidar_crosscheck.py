#!/usr/bin/env python3
# ============================================================
# lidar_crosscheck.py — Independent lidar-based verification of odometry
#
# Uses /scan (self-scan filtered) as a ground-truth referee:
#
#   Scenario 1 (straight runs): true travelled distance.
#     Plain ICP/NN matching degenerates in a corridor (translation along
#     the corridor axis is unconstrained by the side walls), so instead we
#     keep only points in a narrow strip ahead of the robot (|y| < 0.5 m)
#     — i.e. end-of-corridor walls / furniture — and let every (start
#     point, end point) pair vote for D = x_start − x_end. The histogram
#     peak of the votes is the physical displacement.
#
#   Scenario 2 (in-place rotation): physical net heading residual after
#     N commanded turns, from circular correlation of the start/end range
#     profiles. Sign convention: lidar is mounted upright (base→laser
#     q=(0,0,1,0), z parallel), so a CCW robot rotation ψ shifts scan
#     features by −ψ in laser bearing and the best correlation shift
#     equals +ψ directly. Verified: both CW and CCW bags then yield the
#     same angular scale factor to within 0.2 %.
#
# Run after analyze_odom_bags.py. Outputs plots to src/docs/eval_plots/.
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
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

WS = '/home/ngonanhduy/Documents/ivastbot_ws'
BAGS = os.path.join(WS, 'bags')
PLOTS = os.path.join(WS, 'src/docs/eval_plots')
ODOM_TOPIC = '/drivetrain_controller/odom'
NOMINAL_TURNS = 5

plt.rcParams.update({'figure.dpi': 120, 'font.size': 9,
                     'axes.grid': True, 'grid.alpha': 0.3})


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def read_bag(name):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=os.path.join(BAGS, name),
                               storage_id='sqlite3'),
                ConverterOptions('', ''))
    scans, odom, laser_tf = [], [], None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == '/scan':
            scans.append((t_ns * 1e-9, deserialize_message(data, LaserScan)))
        elif topic == ODOM_TOPIC:
            m = deserialize_message(data, Odometry)
            odom.append((t_ns * 1e-9, m.pose.pose.position.x,
                         m.pose.pose.position.y,
                         yaw_from_quat(m.pose.pose.orientation)))
        elif topic == '/tf_static' and laser_tf is None:
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.child_frame_id == 'laser':
                    t, q = tr.transform.translation, tr.transform.rotation
                    laser_tf = (t.x, t.y, yaw_from_quat(q))
    t0 = scans[0][0]
    scans = [(t - t0, s) for t, s in scans]
    odom = np.array([(t - t0, x, y, yaw) for t, x, y, yaw in odom])
    return scans, odom, laser_tf


def median_scan(scans, t_lo, t_hi):
    """Median range per fixed 0.5-deg angle bin over a (stationary) window."""
    grid = np.arange(-180.0, 180.0, 0.5)
    acc = [[] for _ in grid]
    for t, s in scans:
        if not (t_lo <= t <= t_hi):
            continue
        ang = np.degrees(s.angle_min
                         + np.arange(len(s.ranges)) * s.angle_increment)
        ang = (ang + 180.0) % 360.0 - 180.0
        r = np.asarray(s.ranges)
        ok = np.isfinite(r) & (r > 0.15) & (r < 12.0)
        idx = ((ang[ok] + 180.0) / 0.5).astype(int) % len(grid)
        for i, ri in zip(idx, r[ok]):
            acc[i].append(ri)
    med = np.array([np.median(a) if len(a) >= 2 else np.nan for a in acc])
    return grid, med


def scan_to_base_points(grid_deg, ranges, laser_tf):
    lx, ly, lyaw = laser_tf
    ok = np.isfinite(ranges)
    a = np.radians(grid_deg[ok])
    x_l = ranges[ok] * np.cos(a)
    y_l = ranges[ok] * np.sin(a)
    c, s = np.cos(lyaw), np.sin(lyaw)
    return np.column_stack((c * x_l - s * y_l + lx,
                            s * x_l + c * y_l + ly))


def gaussian_smooth(h, sigma_bins):
    k = np.arange(-4 * sigma_bins, 4 * sigma_bins + 1)
    g = np.exp(-0.5 * (k / sigma_bins) ** 2)
    return np.convolve(h, g / g.sum(), mode='same')


def crosscheck_straight(name):
    """Pairwise-vote estimate of physical displacement from /scan."""
    scans, odom, laser_tf = read_bag(name)
    t_end = scans[-1][0]
    grid, r_start = median_scan(scans, 0.0, 1.5)
    _, r_end = median_scan(scans, t_end - 1.5, t_end)
    p_s = scan_to_base_points(grid, r_start, laser_tf)
    p_e = scan_to_base_points(grid, r_end, laser_tf)
    # forward strip only: end-of-corridor structure constrains x
    strip = lambda p: p[(np.abs(p[:, 1]) < 0.5) & (p[:, 0] > 0.3), 0]
    xs, xe = strip(p_s), strip(p_e)
    votes = (xs[:, None] - xe[None, :]).ravel()
    bins = np.arange(3.0, 4.8, 0.02)
    h, edges = np.histogram(votes, bins=bins)
    hs = gaussian_smooth(h.astype(float), 1.5)
    centers = 0.5 * (edges[:-1] + edges[1:])
    D = centers[np.argmax(hs)]
    odom_D = float(np.sum(np.hypot(np.diff(odom[:, 1]), np.diff(odom[:, 2]))))
    return D, odom_D, centers, hs


def crosscheck_rotation(name):
    """Physical net heading residual (mod 360 deg) after the rotation."""
    scans, odom, _ = read_bag(name)
    t_end = scans[-1][0]
    _, r_start = median_scan(scans, 0.0, 1.5)
    _, r_end = median_scan(scans, t_end - 1.5, t_end)
    shifts = np.arange(-180.0, 180.0, 0.5)
    res = []
    for s_deg in shifts:
        diff = np.abs(np.roll(r_end, int(round(s_deg / 0.5))) - r_start)
        res.append(np.nanmedian(diff))
    res = np.asarray(res)
    residual = shifts[np.nanargmin(res)]  # = physical rotation, mod 360
    yaw_un = np.degrees(np.unwrap(odom[:, 3]))
    odom_total = yaw_un[-1] - yaw_un[0]
    sign = 1.0 if odom_total > 0 else -1.0
    physical_total = sign * NOMINAL_TURNS * 360.0 + residual
    return dict(residual=residual, physical_total=physical_total,
                odom_total=odom_total,
                scale=odom_total / physical_total,
                shifts=shifts, res=res)


def main():
    print('=== Scenario 1 cross-check: lidar-measured displacement ===')
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.4), sharey=False)
    ratios = []
    for ax, speed in zip(axes, ('0.2', '0.4', '0.6')):
        D, od, centers, hs = crosscheck_straight(f'bag1_{speed}')
        ratios.append(od / D)
        print(f'  v={speed}: lidar D = {D:.3f} m | odom D = {od:.3f} m '
              f'| odom/lidar = {od / D:.4f}')
        ax.plot(centers, hs, lw=1)
        ax.axvline(D, color='tab:red', lw=1, label=f'lidar: {D:.2f} m')
        ax.axvline(od, color='tab:blue', ls='--', lw=1,
                   label=f'odom: {od:.2f} m')
        ax.set_title(f'set speed {speed} m/s')
        ax.set_xlabel('Displacement candidate [m]')
        ax.legend(fontsize=7)
    axes[0].set_ylabel('Pairwise votes (smoothed)')
    fig.suptitle('Scenario 1 — Lidar cross-check of travelled distance: '
                 'votes from forward-strip wall points (peak = physical '
                 'displacement)', y=1.04)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario1_lidar_crosscheck.png'),
                bbox_inches='tight')
    plt.close(fig)
    print(f'  mean odom/lidar scale = {np.mean(ratios):.4f} '
          f'-> linear scale error {100 * (np.mean(ratios) - 1):+.2f}%')

    print('=== Scenario 2 cross-check: physical heading after 5 turns ===')
    fig, axes = plt.subplots(1, 2, figsize=(9, 3.4), sharey=True)
    for ax, d in zip(axes, ('ccw', 'cw')):
        r = crosscheck_rotation(f'bag2_{d}')
        print(f"  {d}: physical = {r['physical_total']:+.1f} deg "
              f"(residual {r['residual']:+.1f} deg past 5 turns) | "
              f"odom = {r['odom_total']:+.1f} deg | "
              f"odom/physical = {r['scale']:.4f}")
        odom_resid = r['odom_total'] - np.sign(r['odom_total']) * 1800.0
        ax.plot(r['shifts'], r['res'], lw=1)
        ax.axvline(r['residual'], color='tab:red', lw=1,
                   label=f"lidar: {r['residual']:+.1f}°")
        ax.axvline(odom_resid, color='tab:blue', ls='--', lw=1,
                   label=f'odom: {odom_resid:+.1f}°')
        ax.set_title(d.upper())
        ax.set_xlabel('Residual heading past 5 turns [deg]')
        ax.legend(fontsize=7)
    axes[0].set_ylabel('Median range residual [m]')
    fig.suptitle('Scenario 2 — Lidar cross-check of net heading: circular '
                 'correlation of start/end scans (minimum = physical '
                 'residual)', y=1.02)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario2_lidar_crosscheck.png'),
                bbox_inches='tight')
    plt.close(fig)


if __name__ == '__main__':
    main()
