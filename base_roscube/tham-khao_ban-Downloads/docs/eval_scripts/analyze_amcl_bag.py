#!/usr/bin/env python3
# ============================================================
# analyze_amcl_bag.py — Scenario 5: AMCL repeatability (L1-L4)
#
# Protocol actually driven (run1): origin -> P1 -> P2 -> P3 -> P2
# -> P1 -> origin, twice, stopping at each point (variable dwell).
#
# Stops are auto-detected (cmd_vel == 0 AND odom displacement ~ 0
# for >= MIN_DWELL seconds), then clustered by position into
# waypoints. Per waypoint:
#   L1 = spread of the mean AMCL map-frame pose across visits
#        (includes the driver's parking error -> upper bound)
# L2 = /amcl_pose covariance (major/minor axis), vs corridor axis
# L3 = discrete jumps in the map->odom correction while moving
# L4 = net map->odom transform at end = accumulated odom drift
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
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from tf2_msgs.msg import TFMessage

from analyze_slam_bags import (yaw_from_quat, compose_traj,
                               grid_to_array, BAGS, PLOTS)

RUN = 'bag5_amcl_run1'
MIN_DWELL = 3.0      # s of stillness to count as a waypoint stop
CLUSTER_R = 0.7      # m — stops closer than this are the same waypoint

plt.rcParams.update({'figure.dpi': 120, 'font.size': 9,
                     'axes.grid': True, 'grid.alpha': 0.3})


def read_bag(name):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=os.path.join(BAGS, name),
                               storage_id='sqlite3'),
                ConverterOptions('', ''))
    map_odom, odom_base, odom, cmd, amcl, grid = [], [], [], [], [], None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        if topic == '/tf':
            for tr in deserialize_message(data, TFMessage).transforms:
                tt, q = tr.transform.translation, tr.transform.rotation
                row = (t, tt.x, tt.y, yaw_from_quat(q))
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    map_odom.append(row)
                elif tr.header.frame_id == 'odom':
                    odom_base.append(row)
        elif topic == '/drivetrain_controller/odom':
            m = deserialize_message(data, Odometry)
            odom.append((t, m.pose.pose.position.x, m.pose.pose.position.y,
                         m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif topic == '/cmd_vel':
            m = deserialize_message(data, Twist)
            cmd.append((t, m.linear.x, m.angular.z))
        elif topic == '/amcl_pose':
            m = deserialize_message(data, PoseWithCovarianceStamped)
            p, c = m.pose.pose, m.pose.covariance
            amcl.append((t, p.position.x, p.position.y,
                         yaw_from_quat(p.orientation),
                         c[0], c[1], c[7], c[35]))   # xx xy yy yawyaw
        elif topic == '/map' and grid is None:
            grid = deserialize_message(data, OccupancyGrid)
    t0 = odom[0][0]
    shift = lambda a: np.array([(r[0] - t0, *r[1:]) for r in a])
    return (shift(map_odom), shift(odom_base), shift(odom), shift(cmd),
            shift(amcl), grid)


def detect_stops(odom, cmd):
    """Windows where cmd_vel is zero and the base barely moves."""
    t = odom[:, 0]
    # zero-order-hold cmd_vel onto the odom timeline
    idx = np.clip(np.searchsorted(cmd[:, 0], t, 'right') - 1, 0, None)
    cmd_still = (np.abs(cmd[idx, 1]) < 1e-3) & (np.abs(cmd[idx, 2]) < 1e-3)
    odom_still = (np.abs(odom[:, 3]) < 0.02) & (np.abs(odom[:, 4]) < 0.05)
    still = cmd_still & odom_still
    stops, i = [], 0
    while i < len(t):
        if still[i]:
            j = i
            while j + 1 < len(t) and still[j + 1]:
                j += 1
            if t[j] - t[i] >= MIN_DWELL:
                # trim 0.5 s margins to avoid deceleration/start transients
                stops.append((t[i] + 0.5, t[j] - 0.5))
            i = j + 1
        else:
            i += 1
    return stops


def main():
    map_odom, odom_base, odom, cmd, amcl, grid = read_bag(RUN)
    traj = compose_traj(map_odom, odom_base)        # continuous map-frame pose
    path_len = float(np.hypot(np.diff(traj[:, 1]),
                              np.diff(traj[:, 2])).sum())
    dur = traj[-1, 0]
    print(f'{RUN}: {dur:.0f} s | path {path_len:.1f} m | '
          f'{len(amcl)} amcl_pose updates')

    # ── stops -> per-visit mean map-frame pose ───────────────────────────
    stops = detect_stops(odom, cmd)
    visits = []
    for (ta, tb) in stops:
        m = (traj[:, 0] >= ta) & (traj[:, 0] <= tb)
        if m.sum() < 10:
            continue
        visits.append(dict(t=(ta, tb), dwell=tb - ta,
                           x=traj[m, 1].mean(), y=traj[m, 2].mean(),
                           jitter_cm=100 * np.hypot(
                               traj[m, 1].std(), traj[m, 2].std())))
    print(f'detected {len(visits)} stops >= {MIN_DWELL}s '
          f'(dwell {min(v["dwell"] for v in visits):.0f}-'
          f'{max(v["dwell"] for v in visits):.0f} s)')

    # cluster visits into waypoints (greedy, order of first visit)
    wps = []
    for v in visits:
        for w in wps:
            if math.hypot(v['x'] - w['cx'], v['y'] - w['cy']) < CLUSTER_R:
                w['visits'].append(v)
                w['cx'] = np.mean([u['x'] for u in w['visits']])
                w['cy'] = np.mean([u['y'] for u in w['visits']])
                break
        else:
            wps.append(dict(cx=v['x'], cy=v['y'], visits=[v]))
    # name by first-visit order: origin, P1, P2, P3...
    names = ['origin'] + [f'P{i}' for i in range(1, len(wps))]

    print('=== L1: repeatability per waypoint (includes parking error) ===')
    l1_rows = []
    for name, w in zip(names, wps):
        xs = np.array([v['x'] for v in w['visits']])
        ys = np.array([v['y'] for v in w['visits']])
        d = np.hypot(xs - xs.mean(), ys - ys.mean())
        row = dict(name=name, n=len(xs), cx=xs.mean(), cy=ys.mean(),
                   std_cm=100 * float(np.hypot(xs.std(), ys.std())),
                   max_cm=200 * float(d.max()) if len(xs) > 1 else 0.0,
                   xs=xs, ys=ys)
        l1_rows.append(row)
        print(f"  {name}: {row['n']} visits | std {row['std_cm']:.1f} cm | "
              f"max pairwise spread {row['max_cm']:.1f} cm")

    # ── L2: covariance ellipse axes over the run ─────────────────────────
    sig_maj, sig_min = [], []
    for r in amcl:
        C = np.array([[r[4], r[5]], [r[5], r[6]]])
        ev = np.linalg.eigvalsh(C)
        sig_min.append(math.sqrt(max(ev[0], 0)))
        sig_maj.append(math.sqrt(max(ev[1], 0)))
    sig_maj, sig_min = np.array(sig_maj), np.array(sig_min)
    print('=== L2: AMCL covariance (1-sigma ellipse axes) ===')
    print(f'  major axis: median {100 * np.median(sig_maj):.1f} cm, '
          f'p95 {100 * np.percentile(sig_maj, 95):.1f} cm, '
          f'max {100 * sig_maj.max():.1f} cm')
    print(f'  minor axis: median {100 * np.median(sig_min):.1f} cm | '
          f'yaw sigma median '
          f'{math.degrees(math.sqrt(np.median(amcl[:, 7]))):.1f} deg')

    # ── L3: map->odom correction jumps ───────────────────────────────────
    d_xy = np.hypot(np.diff(map_odom[:, 1]), np.diff(map_odom[:, 2]))
    jt = map_odom[1:, 0]
    jumps = d_xy > 0.05
    net_m = float(np.hypot(map_odom[-1, 1] - map_odom[0, 1],
                           map_odom[-1, 2] - map_odom[0, 2]))
    print(f'=== L3: correction jumps >5 cm: {int(jumps.sum())} '
          f'(max {100 * d_xy.max():.1f} cm) ===')
    print(f'=== L4: net map->odom at end {net_m:.2f} m over {path_len:.1f} m '
          f'({100 * net_m / path_len:.2f}%) — odom drift AMCL absorbed ===')

    # ── Plot 1: map + trajectory + stops ─────────────────────────────────
    fig, ax = plt.subplots(figsize=(9, 5))
    a, res, (ox, oy) = grid_to_array(grid)
    img = np.full(a.shape, 0.82)
    img[a == 0] = 1.0
    img[a == 100] = 0.0
    ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower',
              extent=[ox, ox + a.shape[1] * res, oy, oy + a.shape[0] * res])
    ax.plot(traj[:, 1], traj[:, 2], color='tab:blue', lw=0.8,
            label='AMCL-corrected pose (tf)')
    colors = plt.cm.tab10(np.linspace(0, 1, len(wps)))
    for name, w, col in zip(names, wps, colors):
        for v in w['visits']:
            ax.plot(v['x'], v['y'], 'o', color=col, ms=6, mec='k', mew=0.4)
        ax.annotate(name, (w['cx'], w['cy']),
                    textcoords='offset points', xytext=(6, 8), fontsize=9)
    ax.set_title(f'Scenario 5 ({RUN}) — AMCL pose on the static map, '
                 f'{path_len:.1f} m driven\ndots = detected stops '
                 f'({len(visits)} visits at {len(wps)} waypoints)')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.grid(False)
    ax.legend(fontsize=8, loc='lower right')
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario5_amcl_trajectory.png'),
                bbox_inches='tight')
    plt.close(fig)

    # ── Plot 2: per-waypoint repeatability (zoomed) ──────────────────────
    n = len(l1_rows)
    fig, axes = plt.subplots(1, n, figsize=(3.2 * n, 3.4))
    for ax, row in zip(np.atleast_1d(axes), l1_rows):
        dx = 100 * (row['xs'] - row['cx'])
        dy = 100 * (row['ys'] - row['cy'])
        ax.scatter(dx, dy, s=40, c=range(len(dx)), cmap='viridis',
                   edgecolors='k', linewidths=0.4, zorder=3)
        for i, (u, v) in enumerate(zip(dx, dy)):
            ax.annotate(str(i + 1), (u, v), textcoords='offset points',
                        xytext=(4, 4), fontsize=7)
        lim = max(10.0, 1.3 * max(np.abs(np.r_[dx, dy]), default=1))
        ax.add_patch(plt.Circle((0, 0), row['std_cm'], fill=False,
                                color='tab:red', ls='--', lw=1))
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect('equal')
        ax.set_title(f"{row['name']} — {row['n']} visits\n"
                     f"std {row['std_cm']:.1f} cm", fontsize=9)
        ax.set_xlabel('dx [cm]')
    np.atleast_1d(axes)[0].set_ylabel('dy [cm]')
    fig.suptitle('L1 — AMCL pose at repeated visits to each waypoint '
                 '(visit order numbered;\nred dashed = std; includes '
                 'manual parking error)', y=1.04)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario5_waypoint_repeatability.png'),
                bbox_inches='tight')
    plt.close(fig)

    # ── Plot 3: covariance + correction jumps over time ──────────────────
    fig, axes = plt.subplots(2, 1, figsize=(8.5, 6), sharex=True)
    ax = axes[0]
    ax.plot(amcl[:, 0], 100 * sig_maj, color='tab:red',
            label='major axis (1-sigma)')
    ax.plot(amcl[:, 0], 100 * sig_min, color='tab:blue',
            label='minor axis (1-sigma)')
    for (ta, tb) in stops:
        ax.axvspan(ta, tb, color='gray', alpha=0.15)
    ax.set_ylabel('AMCL pos. uncertainty [cm]')
    ax.set_title('L2 — AMCL covariance ellipse axes (gray bands = stops '
                 'at waypoints)')
    ax.legend(fontsize=8)
    ax = axes[1]
    ax.plot(jt, 100 * d_xy, color='tab:blue', lw=0.7)
    ax.axhline(5, color='tab:red', ls='--', lw=0.8, label='5 cm threshold')
    for (ta, tb) in stops:
        ax.axvspan(ta, tb, color='gray', alpha=0.15)
    ax.set_ylabel('map->odom step [cm]')
    ax.set_xlabel('Time [s]')
    ax.set_title(f'L3 — AMCL correction steps ({int(jumps.sum())} jumps '
                 f'> 5 cm, max {100 * d_xy.max():.1f} cm)')
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario5_covariance_jumps.png'))
    plt.close(fig)

    print(f'Plots in {PLOTS}')


if __name__ == '__main__':
    main()
