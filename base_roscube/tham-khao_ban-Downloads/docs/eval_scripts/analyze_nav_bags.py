#!/usr/bin/env python3
# ============================================================
# analyze_nav_bags.py — Scenario 6+7: Nav2 point-to-point (N1-N6)
#
# Goals are sent with waypoint_goto (action client, nothing on
# /goal_pose), so legs are reconstructed from the /plan stream:
# Nav2 replans at ~1 Hz while a goal is active, so a gap in plan
# messages (or an endpoint change) separates legs. Each leg's goal
# is identified by matching the plan endpoint against the saved
# waypoints YAML (the ground truth for N2).
#
# Per leg:  N1 success (settled within tolerance of the waypoint),
#           N2 final pose error vs waypoint (pos + yaw),
#           N3 duration + actual path length vs first plan length,
#           N4 smoothness (peak |accel| from cmd_vel, settle time
#              within 0.5 m of goal).
# Session 2 extra (N5/N6): mid-leg stops (vel ~ 0 while far from
# goal) = obstacle reactions -> wait duration + min frontal
# clearance from /scan during the stop; detour vs first plan.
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
import yaml as pyyaml

from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from analyze_slam_bags import (yaw_from_quat, compose_traj, grid_to_array,
                               BAGS, PLOTS)

WS = '/home/ngonanhduy/Documents/ivastbot_ws'
WP_FILE = os.path.join(WS, 'src/navigation/maps/my_map_waypoints.yaml')
SESSIONS = ('bag6_nav_session1', 'bag6_nav_session2')
LEG_GAP = 4.0        # s without /plan messages -> new leg
XY_TOL = 0.25        # goal checker tolerance (nav2.yaml, 12/6 tuning)
FRONT_HALF_W = 0.4   # m half-width of the frontal strip for clearance

plt.rcParams.update({'figure.dpi': 120, 'font.size': 9,
                     'axes.grid': True, 'grid.alpha': 0.3})


def load_waypoints():
    wps = pyyaml.safe_load(open(WP_FILE))['waypoints']
    out = {}
    for name, w in wps.items():
        yaw = math.atan2(2 * w['qw'] * w['qz'], 1 - 2 * w['qz'] ** 2)
        out[name] = (w['x'], w['y'], yaw)
    return out


def read_bag(name):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=os.path.join(BAGS, name),
                               storage_id='sqlite3'),
                ConverterOptions('', ''))
    map_odom, odom_base, odom, cmd, plans, scans = [], [], [], [], [], []
    grid, laser_tf = None, None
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
            odom.append((t, m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif topic == '/cmd_vel':
            m = deserialize_message(data, Twist)
            cmd.append((t, m.linear.x, m.angular.z))
        elif topic == '/plan':
            m = deserialize_message(data, Path)
            if m.poses:
                xy = np.array([(p.pose.position.x, p.pose.position.y)
                               for p in m.poses])
                length = float(np.hypot(*np.diff(xy, axis=0).T).sum())
                plans.append((t, xy[-1, 0], xy[-1, 1], length))
        elif topic == '/scan':
            scans.append((t, deserialize_message(data, LaserScan)))
        elif topic == '/map' and grid is None:
            grid = deserialize_message(data, OccupancyGrid)
        elif topic == '/tf_static' and laser_tf is None:
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.child_frame_id == 'laser':
                    tt = tr.transform.translation
                    laser_tf = (tt.x, tt.y,
                                yaw_from_quat(tr.transform.rotation))
    t0 = odom[0][0]
    shift = lambda a: np.array([(r[0] - t0, *r[1:]) for r in a])
    return (shift(map_odom), shift(odom_base), shift(odom), shift(cmd),
            shift(plans), [(t - t0, s) for t, s in scans], grid, laser_tf)


def front_clearance(scans, laser_tf, times):
    """Min frontal obstacle distance (base frame, |y|<FRONT_HALF_W, x>0.1)
    for each scan; returns arrays (t, clearance) sampled at scan times,
    later interpolated at `times` if needed."""
    lx, ly, lyaw = laser_tf
    c, s = math.cos(lyaw), math.sin(lyaw)
    out_t, out_d = [], []
    for t, sc in scans:
        r = np.asarray(sc.ranges, float)
        a = sc.angle_min + np.arange(len(r)) * sc.angle_increment
        ok = np.isfinite(r) & (r > 0.05) & (r < 8.0)
        xl, yl = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        xb = lx + c * xl - s * yl
        yb = ly + s * xl + c * yl
        m = (xb > 0.1) & (np.abs(yb) < FRONT_HALF_W)
        out_t.append(t)
        out_d.append(xb[m].min() if m.any() else np.inf)
    return np.array(out_t), np.array(out_d)


def segment_legs(plans, wps):
    """Split the /plan stream into legs on time gaps; goal = endpoint
    of the leg's last plan, matched to the nearest saved waypoint."""
    legs, start = [], 0
    for i in range(1, len(plans) + 1):
        if i == len(plans) or plans[i, 0] - plans[i - 1, 0] > LEG_GAP:
            chunk = plans[start:i]
            gx, gy = chunk[-1, 1], chunk[-1, 2]
            name, dist = min(((n, math.hypot(gx - w[0], gy - w[1]))
                              for n, w in wps.items()), key=lambda kv: kv[1])
            legs.append(dict(t0=chunk[0, 0], t_last_plan=chunk[-1, 0],
                             gx=gx, gy=gy, plan_len0=chunk[0, 3],
                             n_plans=len(chunk), goal=name,
                             goal_match_m=dist,
                             plan_lens=chunk[:, [0, 3]]))
            start = i
    return legs


def analyze_session(name, wps):
    (map_odom, odom_base, odom, cmd, plans, scans,
     grid, laser_tf) = read_bag(name)
    traj = compose_traj(map_odom, odom_base)
    legs = segment_legs(plans, wps)
    ct, cd = front_clearance(scans, laser_tf, None)

    # moving = translating OR rotating (final in-place rotation must
    # extend the leg, otherwise the settled yaw is read too early)
    moving = (np.abs(odom[:, 1]) > 0.02) | (np.abs(odom[:, 2]) > 0.05)
    for k, leg in enumerate(legs):
        t_next = legs[k + 1]['t0'] if k + 1 < len(legs) else traj[-1, 0]
        # leg ends when the robot stops for good after the last plan
        m = (odom[:, 0] >= leg['t_last_plan']) & (odom[:, 0] < t_next)
        idx = np.where(m & moving)[0]
        t_end = odom[idx[-1], 0] if len(idx) else leg['t_last_plan']
        leg['t_end'] = t_end
        # settled pose: median over up to 3 s of stillness after t_end
        w = (traj[:, 0] > t_end) & (traj[:, 0] < min(t_end + 3.0, t_next))
        if not w.any():
            w = (traj[:, 0] > t_end - 1.0) & (traj[:, 0] < t_next)
        fx, fy = np.median(traj[w, 1]), np.median(traj[w, 2])
        # settled yaw: composed map->odom + odom->base at the window end
        t_yaw = traj[w, 0][-1]
        mo = map_odom[max(np.searchsorted(map_odom[:, 0], t_yaw) - 1, 0)]
        ob = odom_base[np.clip(np.searchsorted(odom_base[:, 0], t_yaw) - 1,
                               0, len(odom_base) - 1)]
        fyaw = mo[3] + ob[3]
        gx_, gy_, gyaw = wps[leg['goal']]
        leg['err_m'] = math.hypot(fx - gx_, fy - gy_)
        leg['err_deg'] = math.degrees(
            abs((fyaw - gyaw + math.pi) % (2 * math.pi) - math.pi))
        leg['success'] = leg['err_m'] <= XY_TOL + 0.10
        leg['dur'] = t_end - leg['t0']
        seg = (traj[:, 0] >= leg['t0']) & (traj[:, 0] <= t_end)
        leg['path_m'] = float(np.hypot(np.diff(traj[seg, 1]),
                                       np.diff(traj[seg, 2])).sum())
        leg['detour'] = leg['path_m'] / max(leg['plan_len0'], 1e-6)
        # N4: accel from odom vx over 0.1 s windows (cmd_vel has several
        # publishers with near-coincident stamps -> bogus dv/dt spikes);
        # p99 instead of max to shed encoder quantisation noise
        mo_a = (odom[:, 0] >= leg['t0']) & (odom[:, 0] <= t_end)
        ta, va = odom[mo_a, 0], odom[mo_a, 1]
        if len(ta) > 20:
            n = max(int(0.1 / max(np.median(np.diff(ta)), 1e-3)), 1)
            acc = np.diff(va[::n]) / np.diff(ta[::n])
            leg['peak_acc'] = float(np.percentile(np.abs(acc), 99))
        else:
            leg['peak_acc'] = 0.0
        # duplicate command: goal re-sent while already at the waypoint
        leg['dup'] = leg['plan_len0'] < 0.5 and leg['path_m'] < 0.5
        d2g = np.hypot(traj[seg, 1] - gx_, traj[seg, 2] - gy_)
        tt = traj[seg, 0]
        near = np.where(d2g < 0.5)[0]
        leg['settle_s'] = float(t_end - tt[near[0]]) if len(near) else 0.0
        # N5/N6: mid-leg stops (still while > 0.6 m from goal)
        mo_ = (odom[:, 0] >= leg['t0']) & (odom[:, 0] <= t_end)
        to_ = odom[mo_, 0]
        still = (np.abs(odom[mo_, 1]) < 0.02) & (np.abs(odom[mo_, 2]) < 0.05)
        d2g_o = np.interp(to_, tt, d2g) if len(tt) else np.zeros_like(to_)
        blocked = still & (d2g_o > 0.6) & (to_ > leg['t0'] + 2.0)
        stops, i = [], 0
        while i < len(to_):
            if blocked[i]:
                j = i
                while j + 1 < len(to_) and blocked[j + 1]:
                    j += 1
                if to_[j] - to_[i] >= 1.5:
                    sm = (ct >= to_[i]) & (ct <= to_[j])
                    clr = float(cd[sm].min()) if sm.any() else float('nan')
                    stops.append(dict(t=(to_[i], to_[j]),
                                      dur=to_[j] - to_[i], clear=clr))
                i = j + 1
            else:
                i += 1
        leg['stops'] = stops
    return dict(name=name, legs=legs, traj=traj, grid=grid,
                odom=odom, cmd=cmd, ct=ct, cd=cd)


def print_session(s, wps):
    n_real = sum(not L['dup'] for L in s['legs'])
    print(f"=== {s['name']} — {n_real} legs "
          f"(+{len(s['legs']) - n_real} duplicate goal commands) ===")
    for i, L in enumerate(s['legs'], 1):
        stop_txt = ''
        if L['stops']:
            stop_txt = ' | mid-leg stops: ' + ', '.join(
                f"{st['dur']:.0f}s (clear {st['clear']:.2f}m)"
                for st in L['stops'])
        print(f"  leg {i:2d} -> {L['goal']:<16} "
              f"{'DUP ' if L['dup'] else 'OK  ' if L['success'] else 'FAIL'}"
              f" "
              f"err {100 * L['err_m']:5.1f} cm / {L['err_deg']:4.1f} deg | "
              f"{L['dur']:5.1f} s | path {L['path_m']:5.1f} m "
              f"(plan {L['plan_len0']:.1f}, x{L['detour']:.2f}) | "
              f"settle {L['settle_s']:.1f} s | acc {L['peak_acc']:.2f}"
              + stop_txt)


def plot_trajectory(s, wps, fname, title):
    fig, ax = plt.subplots(figsize=(10, 4.5))
    a, res, (ox, oy) = grid_to_array(s['grid'])
    img = np.full(a.shape, 0.82)
    img[a == 0] = 1.0
    img[a == 100] = 0.0
    ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower',
              extent=[ox, ox + a.shape[1] * res, oy, oy + a.shape[0] * res])
    colors = plt.cm.tab10(np.arange(10) % 10)
    traj = s['traj']
    for i, L in enumerate(s['legs']):
        m = (traj[:, 0] >= L['t0']) & (traj[:, 0] <= L['t_end'])
        ax.plot(traj[m, 1], traj[m, 2], lw=1.1, color=colors[i % 10],
                label=f"leg {i + 1} -> {L['goal']}")
        for st in L['stops']:
            mm = (traj[:, 0] >= st['t'][0]) & (traj[:, 0] <= st['t'][1])
            if mm.any():
                ax.plot(traj[mm, 1].mean(), traj[mm, 2].mean(), 's',
                        color='red', ms=7, mfc='none', mew=1.5)
    for nm, (x, y, _) in wps.items():
        ax.plot(x, y, '*', color='gold', ms=13, mec='k', mew=0.6)
        ax.annotate(nm, (x, y), textcoords='offset points', xytext=(5, 7),
                    fontsize=7)
    ax.set_title(title)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.grid(False)
    ax.legend(fontsize=6, loc='center left', bbox_to_anchor=(1.0, 0.5))
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, fname), bbox_inches='tight')
    plt.close(fig)


def main():
    wps = load_waypoints()
    s1 = analyze_session(SESSIONS[0], wps)
    s2 = analyze_session(SESSIONS[1], wps)
    print_session(s1, wps)
    print_session(s2, wps)

    plot_trajectory(s1, wps,
                    'scenario6_session1_trajectory.png',
                    'Scenario 6 session 1 — 10 clean legs between saved '
                    'waypoints\n(stars = waypoint ground truth from YAML)')
    plot_trajectory(s2, wps,
                    'scenario6_session2_trajectory.png',
                    'Scenario 6 session 2 — obstacle legs '
                    '(red squares = obstacle stops)\nlegs 1-3 fire '
                    'extinguisher, leg 4 person walking, leg 5 person '
                    'blocking')

    # ── per-leg metric bars, session 1 (duplicate commands excluded) ─────
    legs = [L for L in s1['legs'] if not L['dup']]
    fig, axes = plt.subplots(1, 3, figsize=(12.5, 3.6))
    x = np.arange(1, len(legs) + 1)
    axes[0].bar(x, [100 * L['err_m'] for L in legs], color='tab:blue')
    axes[0].axhline(100 * XY_TOL, color='tab:red', ls='--', lw=1,
                    label='xy tolerance 25 cm')
    axes[0].set_title('N2 — final position error vs waypoint [cm]')
    axes[0].legend(fontsize=7)
    axes[1].bar(x, [L['err_deg'] for L in legs], color='tab:orange')
    axes[1].axhline(28.6, color='tab:red', ls='--', lw=1,
                    label='yaw tolerance 28.6 deg')
    axes[1].set_title('N2 — final yaw error [deg]')
    axes[1].legend(fontsize=7)
    axes[2].bar(x, [L['detour'] for L in legs], color='tab:green')
    axes[2].axhline(1.0, color='k', lw=0.8)
    axes[2].set_title('N3 — actual path / first plan length')
    axes[2].set_ylim(0, max(2.0, max(L['detour'] for L in legs) * 1.15))
    for ax in axes:
        ax.set_xlabel('leg')
        ax.set_xticks(x)
    fig.suptitle('Session 1 (clean) — per-leg Nav2 metrics', y=1.02)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario6_session1_metrics.png'),
                bbox_inches='tight')
    plt.close(fig)

    # ── session 2 timeline: speed + frontal clearance ────────────────────
    fig, axes = plt.subplots(2, 1, figsize=(10, 5.5), sharex=True)
    od = s2['odom']
    axes[0].plot(od[:, 0], od[:, 1], lw=0.6, color='tab:blue')
    axes[0].set_ylabel('odom vx [m/s]')
    axes[0].set_title('Session 2 — robot speed (top) and frontal clearance '
                      '(bottom); shaded = obstacle stops')
    axes[1].plot(s2['ct'], np.clip(s2['cd'], 0, 5), lw=0.6,
                 color='tab:green')
    axes[1].set_ylabel('frontal clearance [m]')
    axes[1].set_xlabel('Time [s]')
    axes[1].set_ylim(0, 5)
    for L in s2['legs']:
        for ax in axes:
            ax.axvline(L['t0'], color='gray', lw=0.7, ls=':')
        for st in L['stops']:
            for ax in axes:
                ax.axvspan(st['t'][0], st['t'][1], color='red', alpha=0.15)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario6_session2_timeline.png'),
                bbox_inches='tight')
    plt.close(fig)

    print(f'Plots in {PLOTS}')


if __name__ == '__main__':
    main()
