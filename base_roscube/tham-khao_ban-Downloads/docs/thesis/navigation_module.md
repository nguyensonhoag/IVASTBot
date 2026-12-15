# X. Autonomous Navigation

## X.1 Overview and Architecture

Once the floor has been mapped and the robot can localize itself within it (Section X, *Localization*), the remaining task is **autonomous navigation**: given a goal pose, plan a collision-free route and drive it in real time while reacting to obstacles that were not present when the map was built — passing visitors, open doors, moved furniture. iVASTBot performs all of this with **Nav2** [13], the standard navigation stack of ROS 2.

![Figure X.1 — Nav2 architecture. A Pose Goal enters the Planner Server, which uses the Global costmap to compute a route. That route is handed to the Controller, which uses the Local costmap to produce velocity commands for the Robot HW Controller. Recovery Behavior is invoked when either server fails. TF, the map, and live sensor data are shared inputs to the whole stack.](images/nav2_architecture.png)

As shown in Figure X.1, Nav2 is not a monolithic planner but a set of independent **action servers** coordinated by a **behavior tree**. Three external inputs feed the stack:

- **TF** — the live transform tree (`map → odom → base_link`) produced by AMCL and the drive controller; every server queries TF to know where the robot and its sensor readings are in space.
- **Map** — the static occupancy grid saved from the SLAM session, loaded once at start-up as the baseline for the global costmap.
- **Sensor data** — live lidar scans (`/scan`) used by both costmaps to detect and clear dynamic obstacles.

The main data path (red arrows in the figure) flows top to bottom:

1. A **Pose Goal** (`NavigateToPose` action) arrives — sent either from RViz manually or programmatically by the conversation layer's `guide_node`.
2. The **Planner Server** queries the **Global costmap** (the full-floor cost grid) and computes a collision-free route from the robot's current pose to the goal.
3. That route is handed to the **Controller**, which queries the **Local costmap** (a small rolling window around the robot) and runs at 20 Hz to produce the velocity command that follows the route while avoiding live obstacles.
4. The velocity command reaches the **Robot HW Controller** — the `diff_drive_controller` and `ids830_hw` interface described in Section X (*Motion Control*) — which turns it into wheel motion.

**Recovery Behavior** (right side of the figure) is invoked when either the planner or the controller reports failure — for example, the path is blocked or the robot has stopped making progress. The behavior server runs a configurable sequence of recovery actions before re-attempting navigation; the specific recovery policy used in this project is described in Section X.5.

The sections that follow cover each component: the global planner (X.2), the local controller (X.3), the costmaps (X.4), and the behavior tree and recoveries (X.5).

## X.2 Global Planner Server

The global planner's job is to answer one question each time a goal arrives: *what is the shortest collision-free route from the robot's current pose to the goal, given the current state of the map?* iVASTBot uses **`nav2_smac_planner/SmacPlanner2D`**, which solves this problem with an **A\* search** directly on the global costmap grid.

A\* maintains two sets of cells — an *open set* (frontier, not yet fully evaluated) and a *closed set* (already expanded) — and repeatedly picks the most promising cell from the open set to expand next. Figure X.2 illustrates this on a small grid: the blue cells have been expanded and moved to the closed set; the yellow cells are the current frontier; the black column is a lethal obstacle A\* will not enter; and the orange line is the optimal path that routes around it from S to G.

![Figure X.2 — A\* search on a grid. Blue: expanded cells (closed set). Yellow: frontier cells (open set). Black: lethal obstacle. Orange: optimal path found from Start (S) to Goal (G).](images/astar_search.png)

Each cell $n$ is evaluated by:

$$
f(n) = g(n) + h(n),
$$

where $g(n)$ is the cost accumulated from the start and $h(n)$ is the heuristic estimate of the remaining cost to the goal. A\* always expands the cell with the lowest $f$ value, which guarantees it finds the optimal path as long as $h$ never overestimates the true remaining cost. SmacPlanner2D uses the **Euclidean distance** to the goal as the heuristic — admissible and consistent on a 2D grid — so the result is always optimal.

On a plain occupancy grid every free cell has equal step cost, which means many paths through the middle of an open corridor are tied in cost — the planner can flip between them on successive replans, producing a visibly flickering route. To fix this, the accumulated cost $g$ is augmented with a penalty proportional to the cell's costmap value $\hat{c}(n)$:

$$
g(n) = g(n_{\text{prev}}) + \text{length} \cdot \bigl(1 + \texttt{cost\_travel\_multiplier} \cdot \hat{c}(n)\bigr).
$$

With `cost_travel_multiplier: 2.0`, cells near walls carry a higher cost than the centreline, so the unique minimum-cost path runs naturally down the middle of the corridor and stays stable across replans. The planner accepts the goal within `tolerance: 0.25 m`, allows routing through unmapped space (`allow_unknown: true`), and is capped at `max_planning_time: 2.0 s`. The resulting grid path is refined by the `smoother_server` (`SimpleSmoother`) into a smooth curve the differential-drive base can follow without sharp corners.

**Static obstacle avoidance.** A\* never expands a cell whose costmap value is lethal (254) — meaning any cell occupied by a wall, a piece of furniture, or the inflation halo immediately surrounding it is simply excluded from the search. The inflation layer (Section X.4) extends this exclusion outward from every obstacle by up to `inflation_radius: 0.60 m`, creating a smooth cost gradient the planner follows away from walls. The result is that the planned path always maintains a physical clearance margin from every known obstacle in the map, before the robot has moved a single wheel.

## X.3 Local Controller: Dynamic Window Approach (DWB)

While the global planner produces a static route over the full map, the **local controller** is responsible for actually driving the robot along that route in real time — reacting to dynamic obstacles, matching the robot's physical motion limits, and emitting the velocity command sent to the wheels at every control cycle. iVASTBot uses the **DWB** controller (`nav2_dwb_controller`), Nav2's implementation of the **Dynamic Window Approach (DWA)** [12].

DWA's core idea is to reason about motion *in velocity space* rather than in position space. Instead of asking "what path should I follow?", it asks "what velocity should I apply right now, given what I can physically achieve and what the nearby environment looks like?" Every cycle, the controller samples a grid of candidate velocities, simulates where each would take the robot, scores each trajectory against a set of objectives, and sends the best-scoring velocity to the base. The three steps are:

**Step 1 — Sample the dynamic window.** The *dynamic window* is the set of velocities $(v_x, \omega)$ that are reachable within one control cycle from the robot's current velocity, given the platform's acceleration limits. Candidates are drawn on a discrete grid of `vx_samples: 20` linear and `vtheta_samples: 40` angular steps, bounded by the platform's operating limits:

$$
v_x \in [0,\ 0.30]\ \text{m/s}, \qquad \omega \in [-0.60,\ 0.60]\ \text{rad/s},
$$

with $a_x \le 0.8\ \text{m/s}^2$ and $a_\theta \le 1.5\ \text{rad/s}^2$. These values are kept **identical** to the limits in the velocity smoother and the drive controller, so DWB never scores a trajectory the base physically cannot execute.

**Step 2 — Simulate each candidate.** Each candidate velocity is projected forward for `sim_time: 2.5 s` under the constant-velocity differential-drive model, producing a short predicted trajectory. A longer simulation horizon allows the controller to anticipate upcoming obstacles and plan smoother avoidance manoeuvres; 2.5 s was chosen as a balance between foresight and CPU cost at 20 Hz.

**Step 3 — Score and select.** Each trajectory is graded by a weighted sum of **critic** functions:

$$
G(v_x, \omega) = \sum_i w_i \, c_i(\text{trajectory}).
$$

The critics and their weights encode the desired driving behaviour:

| Critic | Weight | Purpose |
|---|---|---|
| `PathDist` | 10.0 | Stay close to the global path |
| `PathAlign` | 10.0 | Align heading with the path direction |
| `GoalDist` | 5.0 | Make progress toward the goal |
| `GoalAlign` | 5.0 | Align heading toward the goal |
| `RotateToGoal` | 20.0 | Achieve the final heading (dominant near the goal) |
| `BaseObstacle` | 2.0 | Penalize proximity to costmap obstacles |
| `Oscillation` | — | Forbid back-and-forth limit cycles |

**Dynamic obstacle avoidance.** Unlike the global planner, which works from a static saved map, DWB reacts to obstacles that appear *after* the map was built — a visitor walking across the corridor, a door left open, a chair pushed out. The rolling local costmap is updated at 5 Hz from live lidar scans, so a new obstacle appears as a high-cost region within one scan cycle. The `BaseObstacle` critic then assigns a heavy penalty to any simulated trajectory that passes through that region, causing DWB to prefer trajectories that curve around the new obstacle. If no safe trajectory exists — for example, the passage is completely blocked — DWB reports failure and the behavior tree triggers a recovery (Section X.5).

The two path critics (`PathDist`, `PathAlign`) dominate during straight travel, keeping the robot on the centreline route computed by Smac. `BaseObstacle` is deliberately set to a *moderate* value of 2.0 — high enough to maintain clearance from walls, but not so high that overlapping inflation halos at a doorway make every trajectory through the opening appear unacceptably expensive and cause the robot to freeze. The goal is considered reached within `xy_goal_tolerance: 0.25 m` and `yaw_goal_tolerance: 0.5 rad`; both are intentionally loose — the position tolerance is sized to roughly $1.5\sigma$ of the corridor localization noise (Section X, *Localization*, §X.4) so the robot does not hunt for a goal more precisely than it can localize, and the yaw tolerance stops unnecessary micro-spinning at the final heading.

## X.4 Costmap Representation

Neither the global planner nor the local controller reasons directly about raw lidar points or the SLAM occupancy grid. Instead, both consume a **costmap** — a 2D grid (`resolution: 0.05 m`, matching the SLAM map) in which each cell holds a single integer *traversal cost* in the range $[0, 254]$: 0 is freely passable, 254 is lethal (the robot's footprint would collide with an obstacle), and values in between encode a graded safety margin. The costmap is the shared spatial abstraction that converts heterogeneous inputs — the saved map, live lidar, robot geometry — into a uniform representation that planners and controllers can query without knowing anything about sensors.

Nav2 runs **two separate costmap instances** with different scopes and update rates, tailored to the needs of the two servers that consume them:

- The **global costmap** spans the entire saved map and is updated at 1 Hz. It is the input to the A\* planner and must represent the full environment accurately; update speed matters less because the global plan is only recomputed when a new goal arrives or the current plan is blocked.
- The **local costmap** is a $4 \times 4\ \text{m}$ rolling window centred on the robot, updated at 5 Hz. It is the input to the DWB controller and must react quickly to obstacles appearing directly ahead; its small size keeps the update computationally cheap at the high rate needed for real-time avoidance.

### X.4.1 Layer Stack

Both costmaps are built as a **stack of layers** that are computed independently and merged into the final cost grid. Each layer contributes information about a different aspect of the environment.

**Static layer** (global costmap only). The saved SLAM occupancy grid is loaded once at start-up and placed as the permanent baseline of the global costmap. Cells the SLAM map marks as occupied become lethal (254); cells marked free become 0; unknown cells are left at a configurable intermediate value. This layer does not change during operation — it encodes everything that was known about the environment when the map was built: walls, permanent furniture, room boundaries.

**Obstacle layer.** Live lidar scans from `/scan` are continuously ray-traced into both costmaps to reflect the current state of the environment. Ray-tracing serves two purposes simultaneously: cells at beam endpoints are *marked* as occupied (a new obstacle is detected), and cells that a beam passes through without hitting are *cleared* (an obstacle that was previously seen there has moved away). This clearing behaviour is what allows the robot to react correctly when a person walks out of the way — the costmap actively removes the obstacle rather than leaving a ghost behind. The global costmap accepts returns up to `obstacle_max_range: 5.0 m`; the local costmap uses `obstacle_max_range: 3.0 m`, limiting it to the immediately relevant area.

**Inflation layer.** Raw obstacle cells alone would produce a binary map — lethal or free — with no gradient for the planner or controller to follow. The inflation layer solves this by growing a **cost halo** around every obstacle cell, decaying exponentially with distance $d$ from the nearest obstacle:

$$
c(d) =
\begin{cases}
254 & d \le r_{\text{ins}} \\
253 \, e^{-\kappa(d - r_{\text{ins}})} & r_{\text{ins}} < d \le r_{\text{inf}} \\
0 & d > r_{\text{inf}}
\end{cases}
$$

with `cost_scaling_factor` $\kappa = 3.0$ and `inflation_radius` $r_{\text{inflation}} = 0.60\ \text{m}$. The robot's $0.5 \times 0.5\ \text{m}$ square footprint has an inscribed radius of $r_{\text{inscribed}} = 0.25\ \text{m}$, so any cell within 0.25 m of an obstacle is lethal regardless of cost. Beyond that, the exponentially decaying halo provides a smooth gradient: the A\* planner's cost-travel penalty climbs steeply near walls and falls to zero at 0.60 m, naturally pushing planned paths toward the open centre of the corridor; the DWB controller's `BaseObstacle` critic uses the same gradient to score simulated trajectories, preferring those that stay in low-cost regions.

Figure X.3 shows both costmaps rendered in RViz during a live navigation session. In the global view (left), the dark regions are lethal obstacle cells from the static layer; the coloured halos (cyan to purple) are the inflation gradient; the red-circled regions highlight new obstacles detected by the obstacle layer that were not present in the saved map. In the local costmap (right), the robot footprint is visible at the centre, surrounded by its own inflation zone; the static layer provides the structural context of the room, and the inflation layer's gradient is visible as the colour transition from cyan (low cost, open space) to purple (high cost, near a wall).

![Figure X.3 — Costmap layers rendered in RViz. Left: global costmap showing the static layer (walls), obstacle layer (red circles — live obstacles), and inflation halos. Right: local costmap showing the robot footprint at centre, the inflation layer gradient (high-cost halo around obstacles), and the static layer (saved map) as structural context.](images/combined_layers.png)

### X.4.2 Inflation Radius as a Building Constraint

The choice of `inflation_radius: 0.60 m` is a direct consequence of the building's doorway geometry. An inflation radius of 0.75 m was tried first — it would provide comfortable wall clearance in open corridors — but the halos of the two door-frame columns on either side of each room entrance overlapped completely, filling the doorway with lethal or near-lethal cost and making it impassable to the planner. Reducing the radius to 0.60 m narrows each halo just enough that a gap of passable cost remains in the centre of each doorway, while still exceeding the robot's inscribed radius by 0.35 m in open space. This 0.60 m value is therefore the tightest viable inflation for this specific floor plan, and any physical change to the doorway geometry (widened openings, added frames) would require re-evaluating it.

## X.5 Behavior Tree, Recoveries, and Output Smoothing

The `bt_navigator` runs the navigation cycle as a **behavior tree** — an XML graph of fallbacks and sequences that calls the planner and controller as leaf nodes and decides what to do when one fails. iVASTBot uses a **customized tree** derived from the Nav2 default with one safety-critical modification: **all `BackUp` recovery behaviors are removed.** The robot has no rear-facing lidar, so reversing is blind motion — unacceptable when operating among walking visitors.

The tree's top level is a `RecoveryNode` (up to 6 retries) wrapping a `PipelineSequence` that replans the global path at 1 Hz and follows it. When navigation stalls, a `RoundRobin` of permitted recoveries cycles through: clear the costmaps, then `Spin` (rotate in place to re-perceive the environment), then `Wait`. The `behavior_server` lists only `spin`, `drive_on_heading`, `assisted_teleop`, and `wait`; `backup` is absent.

The no-reverse rule is enforced a second time at the output stage. Every velocity command passes through a **`velocity_smoother`** before reaching the drive controller, which limits jerk by ramping commands within the acceleration bounds and — decisively — clamps the minimum linear velocity to $0.0\ \text{m/s}$. Any backward command from any source is squashed to zero before it reaches the wheels. The smoother's velocity and acceleration limits $[0.30,\ 0,\ 0.60]$ m/s and $[0.8,\ 0,\ 1.5]$ m/s² are kept identical to the DWB and drive-controller limits so all three layers agree on what motion is feasible.

## X.6 Summary

| Component | Plugin / setting | Key project value |
|---|---|---|
| Global planner | `SmacPlanner2D` (A\*) | `cost_travel_multiplier: 2.0`, `tolerance: 0.25 m` |
| Local controller | `DWBLocalPlanner` (DWA) | `max_vel_x: 0.3`, `max_vel_theta: 0.6`, `sim_time: 2.5 s` |
| Costmaps | static + obstacle + inflation | `inflation_radius: 0.60 m`, `cost_scaling_factor: 3.0` |
| Goal tolerance | `SimpleGoalChecker` | `xy: 0.25 m`, `yaw: 0.5 rad` |
| Orchestration | custom BT, `velocity_smoother` | no `BackUp`, min linear vel clamped to 0 |

In summary, iVASTBot's navigation is the standard Nav2 stack adapted around three realities of the deployment: long parallel corridors (answered by Smac's centreline-stable paths and goal tolerances sized to the localization noise), narrow doorways (answered by a 0.60 m inflation cap and a moderate obstacle critic weight), and the absence of a rear sensor (answered by removing every reversing behavior from the behavior tree and hard-clamping backward velocity at the smoother).
