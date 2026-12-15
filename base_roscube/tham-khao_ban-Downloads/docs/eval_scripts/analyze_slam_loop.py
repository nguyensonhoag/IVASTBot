#!/usr/bin/env python3
# ============================================================
# analyze_slam_loop.py — Scenario 4, closed-loop run (bag4_for5)
#
# Adds the S2 (loop closure) metric on top of the per-run stats of
# analyze_slam_bags.py. The driver returned to the physical start
# position at the end of the run, so:
#   - raw-odom  end-start distance  = odom loop-closure error
#   - SLAM-pose end-start distance  = SLAM loop error + parking offset
#   - lidar referee: ICP between the median stationary scans at the
#     very start and very end measures the TRUE physical parking
#     offset, separating "driver didn't stop exactly on the mark"
#     from actual SLAM error.
# Also re-runs the S4 comparison of this new map against bag4_slam_1.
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
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from analyze_slam_bags import (yaw_from_quat, compose_traj, correction_stats,
                               grid_to_array, save_pgm_yaml, wall_stats,
                               occupied_points, coarse_align, icp_2d,
                               read_bag, WS, BAGS, PLOTS, MAPS_OUT)

RUN = 'bag4_for5'
REF = 'bag4_slam_1'

plt.rcParams.update({'figure.dpi': 120, 'font.size': 9,
                     'axes.grid': True, 'grid.alpha': 0.3})


def read_scans_and_static(name):
    """Return list of (t, LaserScan) on /scan plus the static
    base_link->laser transform (x, y, yaw)."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=os.path.join(BAGS, name),
                               storage_id='sqlite3'),
                ConverterOptions('', ''))
    scans, laser_tf = [], None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == '/scan':
            scans.append((t_ns * 1e-9, deserialize_message(data, LaserScan)))
        elif topic == '/tf_static' and laser_tf is None:
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.child_frame_id == 'laser':
                    tt = tr.transform.translation
                    laser_tf = (tt.x, tt.y,
                                yaw_from_quat(tr.transform.rotation))
    return scans, laser_tf


def median_scan_points(scans, rmax=10.0):
    """Median range profile over a scan window -> 2-D points (laser frame)."""
    n = min(len(s.ranges) for _, s in scans)
    ranges = np.array([np.asarray(s.ranges[:n], float) for _, s in scans])
    ranges[~np.isfinite(ranges)] = np.nan
    med = np.nanmedian(ranges, axis=0)
    s0 = scans[0][1]
    ang = s0.angle_min + np.arange(n) * s0.angle_increment
    ok = np.isfinite(med) & (med > 0.1) & (med < rmax)
    return np.column_stack((med[ok] * np.cos(ang[ok]),
                            med[ok] * np.sin(ang[ok])))


def se2(x, y, w):
    c, s = math.cos(w), math.sin(w)
    return np.array([[c, -s, x], [s, c, y], [0, 0, 1]])


def se2_params(T):
    return float(T[0, 2]), float(T[1, 2]), math.atan2(T[1, 0], T[0, 0])


def main():
    map_odom, odom_base, odom_xy, grid = read_bag(RUN)
    traj = compose_traj(map_odom, odom_base)
    path_len = float(np.hypot(np.diff(traj[:, 1]),
                              np.diff(traj[:, 2])).sum())
    corr = correction_stats(map_odom, path_len)
    walls = wall_stats(grid)
    save_pgm_yaml(grid, os.path.join(MAPS_OUT, RUN))

    # ── Loop-closure errors (S2) ─────────────────────────────────────────
    odom_loop = float(np.hypot(odom_xy[-1, 1] - odom_xy[0, 1],
                               odom_xy[-1, 2] - odom_xy[0, 2]))
    slam_loop = float(np.hypot(traj[-1, 1] - traj[0, 1],
                               traj[-1, 2] - traj[0, 2]))
    yaw_odom_loop = math.degrees(abs(
        (odom_base[-1, 3] - odom_base[0, 3] + math.pi) % (2 * math.pi)
        - math.pi))

    # lidar referee: median scans over first/last stationary 2 s
    scans, laser_tf = read_scans_and_static(RUN)
    t0, t1 = scans[0][0], scans[-1][0]
    first = [s for s in scans if s[0] < t0 + 2.0]
    last = [s for s in scans if s[0] > t1 - 2.0]
    p_start = median_scan_points(first)
    p_end = median_scan_points(last)
    # ICP aligns the END scan onto the START scan:
    # T_icp = pose of laser_end expressed in laser_start frame.
    aligned, R, t, d = icp_2d(p_end, p_start, iters=60, trim=0.5)
    T_icp = np.eye(3)
    T_icp[:2, :2], T_icp[:2, 2] = R, t
    T_bl = se2(*laser_tf)                       # base -> laser (static)
    T_phys = T_bl @ T_icp @ np.linalg.inv(T_bl)  # base_end in base_start
    px, py, pw = se2_params(T_phys)
    phys_loop = math.hypot(px, py)
    icp_med = float(np.median(d))

    print(f'{RUN}: path {path_len:.1f} m | duration {traj[-1, 0]:.0f} s')
    print(f'  odom loop error : {odom_loop:.3f} m '
          f'({100 * odom_loop / path_len:.2f}% of path), '
          f'yaw {yaw_odom_loop:.1f} deg')
    print(f'  SLAM loop error : {slam_loop:.3f} m '
          f'({100 * slam_loop / path_len:.2f}% of path)')
    print(f'  lidar physical parking offset: {phys_loop:.3f} m, '
          f'{math.degrees(pw):.1f} deg  (ICP median resid '
          f'{100 * icp_med:.1f} cm)')
    print(f'  -> SLAM map-frame error beyond parking offset: '
          f'{abs(slam_loop - phys_loop):.3f} m')
    c = corr
    print(f'  NET odom drift (L4): {c["net_m"]:.3f} m ({c["net_pct"]:.2f}%),'
          f' {c["net_deg"]:.1f} deg ({c["net_deg_per_m"]:.3f} deg/m)')
    print(f'  corr jumps>5cm: {c["jumps_5cm"]} (max {c["max_jump_cm"]:.1f} '
          f'cm) | free {walls["free_m2"]:.1f} m2 | '
          f'walls >=3 cells: {walls["thick_share_pct"]:.1f}%')

    # ── Plot 1: map + trajectories with start/end ────────────────────────
    fig, ax = plt.subplots(figsize=(7, 6))
    a, res, (ox, oy) = grid_to_array(grid)
    img = np.full(a.shape, 0.82)
    img[a == 0] = 1.0
    img[a == 100] = 0.0
    ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower',
              extent=[ox, ox + a.shape[1] * res, oy, oy + a.shape[0] * res])
    ax.plot(odom_xy[:, 1], odom_xy[:, 2], color='tab:orange', lw=0.8,
            label='raw odom path')
    ax.plot(traj[:, 1], traj[:, 2], color='tab:blue', lw=0.9,
            label='SLAM path')
    ax.plot(traj[0, 1], traj[0, 2], 'o', color='tab:green', ms=7,
            label='start')
    ax.plot(traj[-1, 1], traj[-1, 2], 'x', color='tab:red', ms=9,
            label='end (returned to start)')
    ax.set_title(f'Scenario 4 closed loop ({RUN}) — path {path_len:.1f} m\n'
                 f'odom loop error {odom_loop:.2f} m vs '
                 f'SLAM loop error {slam_loop:.2f} m')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.grid(False)
    ax.legend(fontsize=8, loc='best')
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario4_loop_map_trajectory.png'),
                bbox_inches='tight')
    plt.close(fig)

    # ── Plot 2: loop-closure evidence (scans + error bars) ───────────────
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.8))
    ax = axes[0]
    ax.scatter(p_start[:, 0], p_start[:, 1], s=2, color='tab:blue',
               label='median scan at START')
    ax.scatter(p_end[:, 0], p_end[:, 1], s=2, color='tab:red', alpha=0.6,
               label='median scan at END (raw)')
    ax.scatter(aligned[:, 0], aligned[:, 1], s=2, color='tab:green',
               alpha=0.6, label='END after ICP onto START')
    ax.set_title('Start vs end stationary scans (laser frame)\n'
                 f'ICP physical parking offset: {100 * phys_loop:.1f} cm, '
                 f'{math.degrees(pw):.1f} deg')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.axis('equal')
    ax.legend(fontsize=7, markerscale=3)
    ax = axes[1]
    names = ['raw odom\nloop error', 'SLAM pose\nloop error',
             'physical parking\noffset (lidar ICP)']
    vals = [100 * odom_loop, 100 * slam_loop, 100 * phys_loop]
    bars = ax.bar(names, vals,
                  color=['tab:orange', 'tab:blue', 'tab:green'])
    for b, v in zip(bars, vals):
        ax.text(b.get_x() + b.get_width() / 2, v + 0.5, f'{v:.1f} cm',
                ha='center', fontsize=9)
    ax.set_ylabel('End-start distance [cm]')
    ax.set_title('Loop-closure error (S2): SLAM vs raw odometry\n'
                 '(SLAM error should be close to the physical offset)')
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario4_loop_closure.png'),
                bbox_inches='tight')
    plt.close(fig)

    # ── Plot 3: correction stream (shows loop-closure snap) ─────────────
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot(c['t'], 100 * np.cumsum(c['d_xy']), color='tab:blue')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Accumulated map->odom correction [cm]')
    ax.set_title(f'Closed-loop run ({RUN}) — SLAM correction over time\n'
                 '(large late steps = loop-closure snaps)')
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario4_loop_odom_correction.png'))
    plt.close(fig)

    # ── S4: agreement of this map vs run 1 of the previous session ──────
    _, _, _, grid_ref = read_bag(REF)
    p_ref = occupied_points(grid_ref)
    p_new = occupied_points(grid)
    p_coarse = coarse_align(p_new, p_ref)
    aligned_map, _, _, d = icp_2d(p_coarse, p_ref, trim=0.3)
    med = np.median(d)
    within5 = 100.0 * (d < 0.05).sum() / len(d)
    within10 = 100.0 * (d < 0.10).sum() / len(d)
    print(f'  S4 vs {REF}: median NN {100 * med:.1f} cm | '
          f'within 5 cm: {within5:.1f}% | within 10 cm: {within10:.1f}%')

    fig, ax = plt.subplots(figsize=(6.5, 6))
    ax.scatter(p_ref[:, 0], p_ref[:, 1], s=1, color='tab:blue',
               label='previous run 1')
    ax.scatter(aligned_map[:, 0], aligned_map[:, 1], s=1, alpha=0.6,
               color='tab:red', label='closed-loop run (aligned)')
    ax.set_title('Closed-loop map vs previous run 1 after global alignment\n'
                 f'median wall deviation {100 * med:.1f} cm, '
                 f'{within10:.0f}% within 10 cm')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.axis('equal')
    ax.legend(fontsize=8, markerscale=6)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario4_loop_overlay.png'))
    plt.close(fig)

    print(f'Plots in {PLOTS}; map exported to {MAPS_OUT}/{RUN}.pgm/.yaml')


if __name__ == '__main__':
    main()
