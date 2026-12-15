# X. Simultaneous Localization and Mapping (SLAM)

## X.1 The SLAM Problem

Before iVASTBot can navigate autonomously it must possess a map of the third floor of building A25 and be able to place itself within it. These two requirements create a circular dependency: building an accurate map requires knowing the robot's trajectory, but accurately estimating the trajectory requires a map to correct against. **Simultaneous Localization and Mapping (SLAM)** is the problem of solving both at once, from nothing but the robot's motion commands and its sensor readings [4].

Figure X.1 illustrates the general structure. The robot moves through poses $\mathbf{x}_{k-1}, \mathbf{x}_k, \mathbf{x}_{k+1}, \ldots$ driven by control inputs $u_k$ (in practice: wheel odometry). At each pose it observes nearby landmarks $m_i, m_j$ as measurements $z_{k,i}$. The true trajectory and true landmark positions (white) are unknown; SLAM maintains an *estimate* of both (filled yellow/blue) and refines them as new observations arrive. The gap between estimated and true poses is localization error; the gap between estimated and true landmarks is mapping error — the two are coupled and must be reduced together.

![Figure X.1 — SLAM general formulation. Yellow triangles are estimated robot poses; white triangles are true poses. Blue stars are estimated landmark positions; white stars are true positions. Red lines are observations $z_{k,j}$; dashed arrows are control inputs $u_k$ [4].](images/SLAM_basic.png)

For iVASTBot the "landmarks" are not discrete points but the continuous walls and furniture detected by a 2D lidar, and the result is not a list of landmark coordinates but a **2D occupancy grid** — a binary image of the floor. The SLAM problem therefore reduces to: *given a sequence of lidar scans and wheel odometry increments, find the robot trajectory and the occupancy grid that are jointly most consistent with all the data.*

## X.2 Pose-Graph SLAM and the Choice of SLAM Toolbox

Two broad algorithmic families tackle this problem. **Filter-based** methods (e.g. the Extended Kalman Filter, GMapping's Rao-Blackwellized particle filter) maintain a probability distribution over the *current* pose and map and update it recursively with each scan — they are compact and reactive but cannot revise past estimates. **Graph-based** methods instead record the full history as a *pose graph* and periodically re-optimize the entire trajectory at once.

iVASTBot uses the graph-based approach implemented by **SLAM Toolbox** [10], the default 2D SLAM package of ROS 2. The critical advantage of the graph formulation is **loop closure**: when the robot re-enters a previously mapped area, a new constraint connecting the current pose to the historical one is added to the graph, and the optimizer corrects the *entire* accumulated trajectory in a single global step. This eliminates the slow drift that any open-loop odometry estimate accumulates over a full lap of the floor — essential in a long-corridor environment like building A25.

Formally, the trajectory is a graph whose **nodes** are sampled robot poses $\mathbf{x}_i = (x_i, y_i, \theta_i)$ and whose **edges** are relative-pose constraints $\mathbf{z}_{ij}$ between pairs of poses. Two kinds of edge exist: *odometry edges* between consecutive poses (from wheel odometry, Section X, *Localization*, §X.2) and *scan-match edges* between any two poses whose laser scans align well. The optimal trajectory minimizes the sum of squared, information-weighted constraint residuals:

$$
\mathbf{x}^{*} = \arg\min_{\mathbf{x}}\;
\sum_{(i,j)\in\mathcal{E}}
\mathbf{e}_{ij}(\mathbf{x}_i,\mathbf{x}_j)^{\top}\,
\boldsymbol{\Omega}_{ij}\,
\mathbf{e}_{ij}(\mathbf{x}_i,\mathbf{x}_j),
\qquad
\mathbf{e}_{ij} = \mathbf{z}_{ij} - \mathbf{x}_i^{-1}\,\mathbf{x}_j,
$$

where $\mathbf{e}_{ij}$ is the residual between the measured relative pose $\mathbf{z}_{ij}$ and the one predicted from the current trajectory estimate, and $\boldsymbol{\Omega}_{ij}$ is the information matrix (inverse covariance) of the constraint. Sections X.3–X.4 follow the data through the pipeline that builds and solves this graph.

```
 /scan_raw  (raw lidar)
      │
      ▼
 scan_filter                   §X.3 — footprint box test, self-scan removal
      │  /scan  (clean scan)
      ▼
 Scan Matcher  ◄── odometry    §X.4 — correlative search, coarse-to-fine angular sweep
      │  scan-match edges
      ▼
 Pose Graph ◄─────────────┐
      │                   │   §X.4 — large-window search; chain-of-10 acceptance
      │              Loop Closure
      ▼
 Ceres Optimizer               §X.4 — Levenberg-Marquardt, sparse Cholesky
      │  optimized poses
      ▼
 Ray-Tracing                   §X.4 — free/occupied evidence counting per cell
      │
      ▼
 map.pgm + map.yaml            → loaded by AMCL and Nav2 costmaps
```
*Figure X.2 — SLAM Toolbox data-flow pipeline. Sections X.3–X.4 cover each stage in detail. The loop-closure branch feeds back into the pose graph and triggers a global re-optimization before the map is re-rendered.*

## X.3 Scan Pre-processing: Self-Scan Removal

The lidar sits *on* the robot, so a fraction of every revolution strikes the robot's own body — antenna masts, frame, payload — and returns valid-looking short ranges. Left in place, these points appear to SLAM as a permanent ring of obstacles attached to the robot, which corrupts both scan matching and the occupancy map. The `scan_filter` node removes them before SLAM ever sees the scan, publishing a cleaned `/scan` from the raw `/scan_raw`.

The filter applies a **footprint box** test. The lidar's pose in the robot body frame, $(\ell_x, \ell_y, \psi)$, is looked up from the URDF-driven TF tree at start-up. For each beam at range $r$ and angle $\alpha$, the endpoint is projected into the base frame:

$$
\begin{bmatrix} b_x \\ b_y \end{bmatrix}
=
\begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix}
\begin{bmatrix} r\cos\alpha \\ r\sin\alpha \end{bmatrix}
+
\begin{bmatrix} \ell_x \\ \ell_y \end{bmatrix}.
$$

The beam is discarded (range set to $\infty$) whenever the endpoint falls inside the robot's bounding box with a small safety padding $p = 0.03\ \text{m}$:

$$
|b_x| < \tfrac{1}{2}L_x + p \;\wedge\; |b_y| < \tfrac{1}{2}L_y + p,
\qquad L_x = L_y = 0.50\ \text{m}.
$$

The output preserves the scan's angular structure exactly — same beam count, same `angle_min` and `angle_increment` — so SLAM receives a geometrically consistent scan with self-hits removed.

## X.4 Mapping Pipeline: Scan Matching, Loop Closure, and Occupancy Grid

**Scan matching** forms the front-end of the pipeline. SLAM Toolbox keeps a sliding buffer of recent scans (`scan_buffer_size: 10`) rasterized into a **correlation grid** — an occupancy image in which each past hit is blurred by a Gaussian kernel (`smear_deviation: 0.1 m`) so near-misses still score partial credit. To match a new scan, the matcher takes the odometry-predicted pose as a seed and exhaustively scores candidate poses in a window around it:

$$
\rho(\mathbf{p}) = \frac{1}{N}\sum_{k=1}^{N} \text{grid}\!\bigl(\mathbf{p} \oplus \mathbf{m}_k\bigr),
$$

where $\mathbf{m}_k$ are the scan points and $\oplus$ applies the candidate transform. The search spans $\pm 0.25\ \text{m}$ in translation and a coarse-to-fine angular sweep (coarse $\pm 0.349\ \text{rad}$, refined to $\approx 0.2°$). The score is penalized for straying from the odometry seed (`distance_variance_penalty: 0.5`, `angle_variance_penalty: 1.0`) so the matcher cannot ignore odometry and snap to any superficially similar wall. The best-scoring candidate becomes the edge measurement $\mathbf{z}_{ij}$ and its covariance $\boldsymbol{\Omega}_{ij}$. A new pose node is only added after the robot has moved at least `0.1 m` or `0.1 rad` and at least `0.5 s` has elapsed, keeping the graph sparse.

**Loop closure** corrects the drift that sequential scan matching alone cannot prevent. Whenever the robot re-enters a previously visited area, the back-end searches a much larger window (`loop_search_space_dimension: 8.0 m`) and requires at least 10 consecutive scans to agree (`loop_match_minimum_chain_size: 10`) before accepting a candidate. A coarse match (threshold `0.35`) is followed by a fine refinement; only a strong fine response (`0.45`) is admitted as a true loop, adding a long-range edge back to the historical region.

**Graph optimization** is triggered every time new edges are added. The **Ceres** solver re-minimizes the full pose-graph objective of Section X.2 using `LEVENBERG_MARQUARDT` (guarantees a cost decrease each iteration) and `SPARSE_NORMAL_CHOLESKY` (exploits the graph's sparsity so cost scales linearly with the number of poses). When a loop closes, this step redistributes the accumulated drift across every pose in the cycle in a single global correction — the corridor that had slowly bowed open snaps shut.

**Occupancy grid rendering** is the final step. The floor is tiled into `0.05 m` cells and the optimized poses are ray-traced into it: cells a beam passes through accumulate *free* evidence; the endpoint cell accumulates *occupied* evidence. A cell must be observed at least `min_pass_through: 2` times and its occupied fraction must exceed `occupancy_threshold: 0.1` before it is marked as an obstacle, rejecting spurious single returns. The finished grid is saved as a standard ROS map pair (`.pgm` image + `.yaml` metadata) and becomes the static input consumed by AMCL and the Nav2 costmaps during all subsequent autonomous operation.

## X.5 Role in the Transform Tree

SLAM Toolbox's contribution is not only the occupancy map — it is also the live `map→odom` transform that makes spatial reasoning possible *during* the mapping session. As the pose graph is optimized and loop closures are applied, the module continuously re-publishes the corrected `map→odom` at 50 Hz (`transform_publish_period: 0.02 s`), broadcasting the running correction between the drifting odometry frame and the globally consistent map frame.

**The mapping-to-navigation handoff.** When mapping is complete and the operator switches to the autonomous navigation configuration, SLAM Toolbox is no longer launched. Its role as the publisher of `map→odom` passes entirely to **AMCL** (Section X, *Localization*, §X.4), which reads the saved occupancy map and takes over publishing the same transform — now correcting drift against the fixed map rather than a growing graph. From the perspective of every other component in the system, nothing changes: `map→odom` is still present in the TF tree at the same frame names and a similar rate. The handoff is invisible to Nav2, the costmaps, and the conversation layer.
