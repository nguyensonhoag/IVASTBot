#!/usr/bin/env python3
# ============================================================
# analyze_slam_bags.py — Offline SLAM evaluation (scenario 4)
#
# For each bag4_slam_N:
#   - extracts the final /map (also exported as PGM+YAML for reuse)
#   - reconstructs the SLAM trajectory (map->odom ∘ odom->base from /tf)
#     and the raw odom trajectory for comparison
#   - measures the map->odom correction stream: accumulated correction
#     per metre travelled (= real-world odom drift, L4) and discrete
#     correction jumps (loop closures / scan-match snaps)
#   - wall quality stats: occupied area, wall thickness distribution
# Across runs:
#   - aligns occupied cells of runs 2,3 onto run 1 with 2-D ICP
#     (coarse rotation search fallback) and reports inter-run agreement
#     (S4 repeatability): median NN distance + overlap percentages
#
# Outputs plots to src/docs/eval_plots/ and maps to maps_from_slam_bags/.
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

from scipy import ndimage
from scipy.spatial import cKDTree

from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry, OccupancyGrid
from tf2_msgs.msg import TFMessage

WS = '/home/ngonanhduy/Documents/ivastbot_ws'
BAGS = os.path.join(WS, 'bags')
PLOTS = os.path.join(WS, 'src/docs/eval_plots')
MAPS_OUT = os.path.join(WS, 'maps_from_slam_bags')
RUNS = ('bag4_slam_1', 'bag4_slam_2', 'bag4_slam_3')

os.makedirs(MAPS_OUT, exist_ok=True)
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
    map_odom, odom_base, odom_msgs, last_map = [], [], [], None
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
        elif topic == '/map':
            last_map = deserialize_message(data, OccupancyGrid)
        elif topic == '/drivetrain_controller/odom':
            m = deserialize_message(data, Odometry)
            odom_msgs.append((t, m.pose.pose.position.x,
                              m.pose.pose.position.y))
    t0 = min(map_odom[0][0], odom_base[0][0])
    return (np.array([(t - t0, x, y, w) for t, x, y, w in map_odom]),
            np.array([(t - t0, x, y, w) for t, x, y, w in odom_base]),
            np.array([(t - t0, x, y) for t, x, y in odom_msgs]),
            last_map)


def compose_traj(map_odom, odom_base):
    """SLAM trajectory in map frame: T_map_odom(t) ∘ T_odom_base(t),
    zero-order hold on the (slower-changing) map->odom stream."""
    mo_t = map_odom[:, 0]
    idx = np.clip(np.searchsorted(mo_t, odom_base[:, 0], 'right') - 1, 0, None)
    mx, my, mw = (map_odom[idx, 1], map_odom[idx, 2], map_odom[idx, 3])
    c, s = np.cos(mw), np.sin(mw)
    x = mx + c * odom_base[:, 1] - s * odom_base[:, 2]
    y = my + s * odom_base[:, 1] + c * odom_base[:, 2]
    return np.column_stack((odom_base[:, 0], x, y))


def correction_stats(map_odom, path_len):
    """map->odom correction stream. SLAM starts with map==odom, so the
    final transform magnitude = NET odom drift over the run (L4); the
    accumulated |delta| also contains scan-matcher jitter, reported
    separately as context."""
    d_xy = np.hypot(np.diff(map_odom[:, 1]), np.diff(map_odom[:, 2]))
    net_m = float(np.hypot(map_odom[-1, 1], map_odom[-1, 2]))
    net_deg = abs(math.degrees(map_odom[-1, 3]))
    return dict(net_m=net_m, net_deg=net_deg,
                net_pct=100.0 * net_m / path_len,
                net_deg_per_m=net_deg / path_len,
                accum_m=float(d_xy.sum()),
                jumps_5cm=int((d_xy > 0.05).sum()),
                max_jump_cm=100.0 * d_xy.max(),
                d_xy=d_xy, t=map_odom[1:, 0])


def grid_to_array(grid):
    a = np.asarray(grid.data, dtype=np.int8).reshape(
        grid.info.height, grid.info.width)
    return a, grid.info.resolution, (grid.info.origin.position.x,
                                     grid.info.origin.position.y)


def save_pgm_yaml(grid, stem):
    a, res, (ox, oy) = grid_to_array(grid)
    img = np.full(a.shape, 205, np.uint8)
    img[a == 0] = 254
    img[a == 100] = 0
    img = np.flipud(img)
    with open(f'{stem}.pgm', 'wb') as f:
        f.write(f'P5\n{a.shape[1]} {a.shape[0]}\n255\n'.encode())
        f.write(img.tobytes())
    with open(f'{stem}.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(stem)}.pgm\n'
                f'resolution: {res}\norigin: [{ox}, {oy}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def wall_stats(grid):
    a, res, _ = grid_to_array(grid)
    occ = a == 100
    free = a == 0
    n_occ = int(occ.sum())
    # wall thickness: erosion survival (3x3) — cells still occupied after
    # peeling one layer belong to walls >= 3 cells (~15 cm) thick
    survive1 = int(ndimage.binary_erosion(occ).sum())
    return dict(free_m2=free.sum() * res * res,
                occ_cells=n_occ,
                thick_share_pct=100.0 * survive1 / max(n_occ, 1))


def occupied_points(grid):
    a, res, (ox, oy) = grid_to_array(grid)
    r, c = np.nonzero(a == 100)
    return np.column_stack((ox + (c + 0.5) * res, oy + (r + 0.5) * res))


def coarse_align(src, dst, res=0.05):
    """Global SE(2) alignment via rotation grid search + FFT translation
    correlation on rasterized occupancy (robust to corridor degeneracy
    that traps plain ICP in along-axis local minima)."""
    from scipy.signal import fftconvolve

    def raster(p, x0, y0, nx, ny):
        ix = np.clip(((p[:, 0] - x0) / res).astype(int), 0, nx - 1)
        iy = np.clip(((p[:, 1] - y0) / res).astype(int), 0, ny - 1)
        im = np.zeros((ny, nx))
        im[iy, ix] = 1.0
        return ndimage.binary_dilation(im, iterations=1).astype(float)

    allp = np.vstack((src, dst))
    x0, y0 = allp.min(0) - 1.0
    x1, y1 = allp.max(0) + 1.0
    nx, ny = int((x1 - x0) / res), int((y1 - y0) / res)
    im_dst = raster(dst, x0, y0, nx, ny)
    best = None
    for ang in np.radians(np.arange(-180, 180, 2.0)):
        c, s = np.cos(ang), np.sin(ang)
        ctr = src.mean(0)
        p = (src - ctr) @ np.array([[c, -s], [s, c]]).T + ctr
        im_src = raster(p, x0, y0, nx, ny)
        corr = fftconvolve(im_dst, im_src[::-1, ::-1], mode='same')
        k = np.unravel_index(np.argmax(corr), corr.shape)
        score = corr[k]
        if best is None or score > best[0]:
            shift = ((k[1] - nx // 2) * res, (k[0] - ny // 2) * res)
            best = (score, ang, shift, ctr)
    _, ang, (tx, ty), ctr = best
    c, s = np.cos(ang), np.sin(ang)
    out = (src - ctr) @ np.array([[c, -s], [s, c]]).T + ctr + [tx, ty]
    return out


def icp_2d(src, dst, iters=30, trim=0.5):
    """Point-to-point 2-D ICP, returns aligned src + (R, t) + residual."""
    tree = cKDTree(dst)
    R, t = np.eye(2), np.zeros(2)
    cur = src.copy()
    for _ in range(iters):
        d, j = tree.query(cur, k=1)
        ok = d < trim
        if ok.sum() < 50:
            break
        P, Q = cur[ok], dst[j[ok]]
        Pc, Qc = P - P.mean(0), Q - Q.mean(0)
        U, _, Vt = np.linalg.svd(Pc.T @ Qc)
        Ri = Vt.T @ U.T
        if np.linalg.det(Ri) < 0:
            Vt[-1] *= -1
            Ri = Vt.T @ U.T
        ti = Q.mean(0) - Ri @ P.mean(0)
        cur = cur @ Ri.T + ti
        R, t = Ri @ R, Ri @ t + ti
    d, _ = tree.query(cur, k=1)
    return cur, R, t, d


def main():
    runs = {}
    for name in RUNS:
        map_odom, odom_base, odom_xy, grid = read_bag(name)
        traj = compose_traj(map_odom, odom_base)
        seg = np.hypot(np.diff(traj[:, 1]), np.diff(traj[:, 2]))
        path_len = float(seg.sum())
        corr = correction_stats(map_odom, path_len)
        runs[name] = dict(grid=grid, traj=traj, odom_xy=odom_xy,
                          path_len=path_len, corr=corr,
                          walls=wall_stats(grid),
                          start_end_m=float(np.hypot(
                              traj[-1, 1] - traj[0, 1],
                              traj[-1, 2] - traj[0, 2])))
        save_pgm_yaml(grid, os.path.join(MAPS_OUT, name))
        w = runs[name]['walls']
        c = corr
        print(f"{name}: path {path_len:.1f} m | start-end "
              f"{runs[name]['start_end_m']:.2f} m | NET odom drift "
              f"{c['net_m']:.3f} m ({c['net_pct']:.2f}% of path), "
              f"{c['net_deg']:.1f} deg ({c['net_deg_per_m']:.3f} deg/m) "
              f"| accum corr {c['accum_m']:.2f} m, jumps>5cm "
              f"{c['jumps_5cm']} (max {c['max_jump_cm']:.1f} cm) "
              f"| free {w['free_m2']:.1f} m2 | occ cells {w['occ_cells']} "
              f"| walls >=3 cells: {w['thick_share_pct']:.1f}%")

    # ── Plot: maps + trajectories ────────────────────────────────────────
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.6))
    for ax, name in zip(axes, RUNS):
        r = runs[name]
        a, res, (ox, oy) = grid_to_array(r['grid'])
        img = np.full(a.shape, 0.82)
        img[a == 0] = 1.0
        img[a == 100] = 0.0
        ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower',
                  extent=[ox, ox + a.shape[1] * res,
                          oy, oy + a.shape[0] * res])
        ax.plot(r['odom_xy'][:, 1], r['odom_xy'][:, 2], color='tab:orange',
                lw=0.8, label='raw odom path')
        ax.plot(r['traj'][:, 1], r['traj'][:, 2], color='tab:blue', lw=0.9,
                label='SLAM path')
        ax.plot(r['traj'][0, 1], r['traj'][0, 2], 'o', color='tab:green',
                ms=6, label='start')
        ax.plot(r['traj'][-1, 1], r['traj'][-1, 2], 'x', color='tab:red',
                ms=8, label='end')
        ax.set_title(f"{name.replace('bag4_slam_', 'run ')} — "
                     f"path {r['path_len']:.1f} m")
        ax.set_xlabel('x [m]')
        ax.grid(False)
    axes[0].set_ylabel('y [m]')
    axes[0].legend(fontsize=7, loc='lower right')
    fig.suptitle('Scenario 4 — Final SLAM maps with SLAM vs raw-odom '
                 'trajectories (map frame)', y=1.0)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario4_maps_trajectories.png'),
                bbox_inches='tight')
    plt.close(fig)

    # ── Plot: map->odom correction stream (odom drift, L4) ──────────────
    fig, ax = plt.subplots(figsize=(7, 4))
    for name in RUNS:
        c = runs[name]['corr']
        ax.plot(c['t'], 100 * np.cumsum(c['d_xy']),
                label=name.replace('bag4_slam_', 'run '))
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Accumulated map->odom correction [cm]')
    ax.set_title('Scenario 4 — SLAM correction applied on top of odometry\n'
                 '(slope = odom drift rate; steps = scan-match/loop-closure '
                 'snaps)')
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario4_odom_correction.png'))
    plt.close(fig)

    # ── Inter-run agreement (S4): coarse FFT align + ICP refine ─────────
    print('=== S4 repeatability: alignment onto run 1 ===')
    p1 = occupied_points(runs[RUNS[0]]['grid'])
    fig, ax = plt.subplots(figsize=(6.5, 6))
    ax.scatter(p1[:, 0], p1[:, 1], s=1, color='tab:blue', label='run 1')
    colors = {'bag4_slam_2': 'tab:orange', 'bag4_slam_3': 'tab:green'}
    aligned_pts = {RUNS[0]: p1}
    for name in RUNS[1:]:
        p = occupied_points(runs[name]['grid'])
        p_coarse = coarse_align(p, p1)
        aligned, R, t, d = icp_2d(p_coarse, p1, trim=0.3)
        aligned_pts[name] = aligned
        med = np.median(d)
        within5 = 100.0 * (d < 0.05).sum() / len(d)
        within10 = 100.0 * (d < 0.10).sum() / len(d)
        print(f'  {name}: median NN {100 * med:.1f} cm | '
              f'within 5 cm: {within5:.1f}% | within 10 cm: {within10:.1f}%')
        ax.scatter(aligned[:, 0], aligned[:, 1], s=1,
                   color=colors[name], alpha=0.6,
                   label=name.replace('bag4_slam_', 'run ') + ' (aligned)')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('Scenario 4 — Occupied cells of the 3 runs after global '
                 'alignment\n(wall agreement = S4 repeatability)')
    ax.axis('equal')
    ax.legend(fontsize=8, markerscale=6)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'scenario4_map_overlay.png'))
    plt.close(fig)

    # ── Corridor width per run (S1 proxy without tape reference) ────────
    # PCA axis of run-1 walls; per 0.5 m slice along the axis take the
    # max free-space EDT (= corridor half-width at the centreline).
    print('=== Corridor width per run (dimensional repeatability) ===')
    v = np.linalg.svd(p1 - p1.mean(0))[2][0]
    widths = {}
    for name in RUNS:
        a, res, (ox, oy) = grid_to_array(runs[name]['grid'])
        occ = a == 100
        free = a == 0
        edt = ndimage.distance_transform_edt(~occ) * res
        r, c = np.nonzero(free)
        pts = np.column_stack((ox + (c + 0.5) * res, oy + (r + 0.5) * res))
        # express free cells in run-1 axis frame via this run's alignment:
        # widths are rotation/translation invariant, so we only need the
        # along-axis binning to be consistent — project onto run-1 axis
        # after mapping points through the same transform as the walls.
        # For width statistics the projection axis within each map is its
        # own PCA axis (corridor direction), which is equivalent.
        v_own = np.linalg.svd(occupied_points(runs[name]['grid'])
                              - occupied_points(runs[name]['grid']).mean(0)
                              )[2][0]
        s = pts @ v_own
        e = edt[r, c]
        bins = np.arange(s.min(), s.max() + 0.5, 0.5)
        idx = np.digitize(s, bins)
        wmax = [2 * e[idx == i].max() for i in np.unique(idx)
                if (idx == i).sum() > 20]
        widths[name] = np.median(wmax)
        print(f'  {name}: median corridor width = {widths[name]:.3f} m')
    spread = max(widths.values()) - min(widths.values())
    print(f'  spread across runs = {100 * spread:.1f} cm')

    print(f'Plots in {PLOTS}; extracted maps (PGM+YAML) in {MAPS_OUT}')


if __name__ == '__main__':
    main()
