# X.W Evaluation: Control, Mapping, and Navigation

This section reports how well the robot's movement stack performs. The stack is a
chain — wheel odometry feeds the map builder, the map feeds the localizer, and the
localizer feeds the path planner — so it is evaluated bottom-up, in the same order
the errors propagate:

1. **Control / odometry** — does the robot measure its own motion correctly, and how
   was it tuned to get there?
2. **Mapping (SLAM)** — is the map it builds consistent and metrically correct?
3. **Localization (AMCL)** — can it find itself on that map reliably?
4. **Navigation (Nav2)** — can it drive from point to point and avoid obstacles?

A note on method runs through the whole section. No expensive ground-truth equipment
(motion capture, surveyed maps) was available. Instead, three substitutes were used:
a tape measure and floor tape for short absolute distances; internal consistency
(the robot returning to its own start point, or the same corridor mapped three
times); and cross-checks between layers (the lidar `/scan`, which is fully
independent of the wheel encoders, acts as a referee for odometry). Each metric below
states which substitute it relies on, because that choice sets how far the number can
be trusted. All figures were extracted offline from recorded rosbags.

---

## X.W.1 Control and Odometry

Odometry is the robot's estimate of its own position from wheel encoders alone. It is
dead reckoning: every control cycle adds a small motion increment to a running total,
so **every error accumulates**. A 1% scale error is only 4 cm over 4 m, but 1 m over
100 m; a 1° heading error becomes 17 cm of sideways drift after 10 m. Because SLAM
and AMCL both use odometry as their starting guess between lidar scans, odometry
errors do not stay contained — they show up later as a distorted map or a jumpy pose.
For that reason odometry was treated as a gate: it had to pass before any mapping was
recorded.

### The tuning progress

The odometry did not work correctly at first, and getting it right was a multi-step
process worth describing, because the final numbers only make sense against where
they started. Four separate faults were found and fixed.

**Fault 1 — wrong gear ratio (the root cause).** The configured motor-to-wheel gear
ratio was `14`, but analysis of a straight-line bag showed the wheels reporting about
twice as many turns as they physically made. The true effective ratio was `28`. This
single error had been hidden for a long time by a "magic" compensation factor of
`0.545` stuffed into the wheel-separation multiplier — close enough to one-half that
the odometry *looked* roughly right, while actually being wrong on both the distance
and the rotation scale in different ways. The fix was to correct the gear ratio at the
physical layer it belonged to (`14 → 28`) and remove the compensating fudge factor.

**Fault 2 — drift from stale velocity.** The controller integrated distance from
wheel *velocity* (`d = v × Δt`) at 100 Hz, but the encoder was only read over the CAN
bus at 50 Hz, and dropped CAN frames left the last velocity value frozen. Integrating
a stale velocity meant phantom distance was added on every dropped frame, so the
position drifted even when the robot was standing still. Switching the controller to
position feedback (`d = φ(t) − φ(t−1)`, using the absolute encoder count) removed the
accumulation: after the fix, 30 s of standing still produced zero drift.

**Fault 3 — CAN frames overwriting encoder data.** The CAN receive buffer held only
one slot per message ID, and the motor driver returned both encoder-read responses
and write-command acknowledgements on the same ID. A late acknowledgement could
overwrite encoder data still waiting to be parsed, causing a failed read (which fed
Fault 2). The fix was to buffer only genuine read-response frames.

**Fault 4 — no velocity/acceleration limits, causing wheel slip.** The old limits
(15 m/s, 20 rad/s) were effectively no limit, so sharp `cmd_vel` steps made the wheels
slip on the floor. The encoder sees the wheel spin but not the slip, so every slip
became unrecoverable odometry error. Limits were set to the drivetrain's real ceiling
(0.65 m/s, 1.5 rad/s, with bounded acceleration).

After the structural fixes, the two scale factors were calibrated separately, each
with its own experiment that has an independent "true" answer. The translation scale
was set from a tape-measured 4 m straight line (`wheel_radius_multiplier = 1.012`),
and the rotation scale from a hand-counted 10-turn in-place rotation
(`wheel_separation_multiplier`). The order matters — the rotation scale depends on the
wheel radius, so the straight-line calibration must come first. One lesson recorded
during this work is that a single loop-closure test is a poor calibration tool: the
old parameters had a +7.7% distance error and a −2.5% rotation error that happened to
cancel on one particular loop shape, making a bad set "look" acceptable. Only the
isolated single-axis tests (tape measure, turn counting) revealed the real errors.

### Verification results

The odometry was evaluated against three metrics (O1 translation scale, O2 rotation
scale, O4 standstill noise), with pass thresholds taken from the evaluation plan. The
table below shows the state before and after the multiplier calibration on 11 June.

| Metric | Threshold | Before tuning | After tuning | Result |
|---|---|---|---|---|
| O4 — standstill drift (99 s) | ≈ 0 | ≈ 0 (0.0007 mm) | — | Pass |
| O1 — translation scale, 0.4 m/s | < 2% | −9.4% | **−0.40%** | Pass |
| O1 — translation scale, 0.6 m/s | < 2% | −10.3% | **−0.83%** | Pass |
| O2 — rotation scale, 5 turns CW | < 2°/turn | +9.3°/turn | **−0.99°/turn** | Pass |
| O2 — rotation scale, 5 turns CCW | < 2°/turn | +8.7°/turn | **+0.05°/turn** | Pass |
| Straightness over 4 m | — | 12 mm | 13 mm, Δyaw −0.10° | Unchanged |

*Table X.1 — Odometry before and after calibration. The before-tuning values fail both
scale thresholds by a wide margin; after tuning all metrics pass. Ground truth is the
independent lidar cross-check (±3–5 cm over 4 m).*

Two observations are worth separating. First, the *signal quality* of the odometry was
good even before tuning: zero standstill drift, near-perfect left/right symmetry
(left and right wheel rotations matched to within 0.01 rad), and a steady 100 Hz data
rate with no dropped frames. The straightness was also good throughout — about 12–13 mm
of lateral deviation over 4 m. The problem was purely the two scale factors, which is
a calibration fault, not a sensing or mechanical fault. Second, after calibration the
scale errors dropped below 1% in translation and to roughly 0.05–1°/turn in rotation,
both inside threshold. Figure X.1 shows the before/after comparison against the pass
bands.

![Odometry before/after calibration](../eval_plots/recalib_before_after.png)
*Figure X.1 — Odometry scale error before and after calibration, against the ±2%
(translation) and ±2°/turn (rotation) pass bands. Red bars (before) overshoot both
bands; green bars (after) sit inside.*

One side effect should be noted for later sections: because the velocity command loop
closes on the encoder, the robot's true speed runs about 10% higher than the commanded
speed, so the 0.65 m/s limit corresponds to roughly 0.72 m/s on the floor.

**Limitations.** Each condition was measured once, so there is no repeatability
statistic — accepted here because the errors found were systematic and far larger than
any noise. Ground truth came from the lidar cross-check rather than a per-run tape
measure (±3–5 cm over 4 m). There is also one unresolved item that does not block the
later work: the root-cause `gear_ratio`/`encoder_ppr` figure should still be pinned
down with a manual 10-turn wheel-spin test so the multipliers can be returned to ≈ 1.0
for cleanliness, rather than carrying a correction factor.

---

## X.W.2 Mapping (SLAM)

The map was built with SLAM Toolbox over a corridor section, evaluated across three
independent scans of the same corridor plus a fourth closed-loop run added the next
day. With no surveyed reference available, the strongest metric here is **map
repeatability (S4)** — whether three separate scans of the same corridor agree with
each other — and **loop closure (S2)** — whether a closed-loop run returns to its own
start.

| Metric | Result | Assessment |
|---|---|---|
| S4 — repeatability across 3 maps | median wall offset **2.4–2.5 cm** (≈ ½ a map cell); 83% of wall points agree within 5 cm, 94% within 10 cm | Good |
| S2 — loop closure (closed-loop run) | SLAM end-to-start gap **2.3 cm** vs a true 2.2 cm parking offset (lidar ICP) → pure map error **~1 mm** | Good |
| S3 — wall quality | walls mostly 1–2 cells thick, sharp edges; no double walls | Good |
| S1 proxy — corridor width on map | 2.51 / 2.71 / 2.63 m — a 19.6 cm (~7%) spread between scans | Needs one tape measurement to settle |
| L4 — field odometry drift absorbed | 5.0–6.6% in position, 0.06–0.78°/m in heading | Upper bound (see below) |

*Table X.2 — SLAM evaluation. Repeatability and loop closure are strong; absolute
scale (S1) is unconfirmed without a tape reference.*

The repeatability result is the most meaningful: walls reappear at a median offset of
2.4–2.5 cm across independent scans, which is about half the map resolution (5 cm
cells). In other words, the walls land back at roughly the resolution limit of the
grid. The ~6% of points that differ by more than 10 cm are mostly explained by a
blocking chair the operator moved between runs (it appears as clutter in the middle of
the corridor, not a mapping error), edge regions seen by only one scan, and a few
glass-reflection artifacts. With the chair excluded, the true wall agreement would be
higher than the reported figure.

The closed-loop run is the clearest single piece of evidence. Over a 20.4 m loop with
several tight turns, raw odometry alone drifted 1.58 m (7.7%) by the end, but the SLAM
estimate closed to within 2.3 cm of the start — and the lidar measured the robot
*actually* parking 2.2 cm off its start mark, so the part of the gap attributable to
the map itself is about 1 mm. The map reference frame stayed essentially fixed across
20 m of travel despite the large raw-odometry drift, which is direct evidence that the
loop-closure mechanism is working. Figure X.2 shows how the raw-odometry path (orange)
and the SLAM path (blue) separate over distance — that separation is exactly the drift
the map builder is correcting.

![SLAM maps and trajectories](../eval_plots/scenario4_maps_trajectories.png)
*Figure X.2 — Final maps for the three scans, with the SLAM path (blue) and raw-odometry
path (orange) overlaid. The two paths separate with distance; the gap is the odometry
drift SLAM absorbs.*

Two cautions belong with these numbers. The L4 "drift absorbed" figure (5–6.6%) is
much higher than the <1% measured on a straight line, but it is an upper bound, not a
pure odometry result: it includes the scan-matcher's own corrective snaps along the
corridor (5–14 jumps over 5 cm per run, largest 28.6 cm), which happen because two
parallel corridor walls weakly constrain motion *along* the corridor. This
along-corridor weakness — geometric degeneracy — is flagged here because it is the
single thread that predicts the localization behaviour in the next section.

**Limitations.** There is still no tape measurement, so the absolute scale of the map
(S1) is unconfirmed; the 19.6 cm width spread between scans could be a real map error
or could be doorway recesses falling into different cut lines. The mapped paths were
short (about 11–20 m each) and covered only one corridor, which is not representative
of the wider lobby where the robot will actually work. The driver also walked freely
rather than following a fixed route, so the three open scans could not be compared to a
common start mark — which is why the closed-loop run was added to recover the S2 metric.

---

## X.W.3 Localization (AMCL)

Localization was evaluated over a 684 s, 55 m teleoperated run on the static map from
the closed-loop scan, visiting four waypoints repeatedly. The headline question is
repeatability (L1): when the robot is parked at the same waypoint several times, how
tightly does its estimated pose cluster?

| Metric | Threshold | Result | Assessment |
|---|---|---|---|
| L1 — pose repeatability | σ < 5 cm | P3: **2.5 cm**; origin: 8.9 cm; P2: 11.1 cm; P1: **19.1 cm** | Mixed — see below |
| L2 — covariance | smaller is better | major axis median 27.5 cm (max 43 cm); minor axis 9.6 cm; yaw σ 8.1° | Spreads along corridor |
| L3 — pose jumps | fewer is better | **70** jumps over 10 cm (max 26.7 cm); **0** jumps over 5° (max 4.7°) | Position slips; heading stable |
| L4 — odometry drift absorbed | reference | 2.40 m / 55 m = 4.4% | Consistent with SLAM run |

*Table X.3 — AMCL evaluation. The position metrics vary strongly with location, while
heading stays stable everywhere.*

The repeatability result only passes the 5 cm threshold at one waypoint (P3, 2.5 cm),
and fails it at the others, reaching 19.1 cm at P1 in the middle of the corridor. This
is not a configuration fault — it is the same corridor degeneracy seen in mapping,
and the data shows it cleanly. At every waypoint the spread is 2–3 times larger along
the corridor axis than across it, which is the signature of two parallel walls failing
to constrain the along-corridor position. P3 is the exception precisely because it sits
against the end wall, which locks down the along-corridor direction and brings the
spread to 2.5 cm — evidence that the hardware and algorithm are capable when the
geometry allows it. Figure X.3 shows this directly: the pose clusters are stretched
along the x-axis and tight at P3.

![AMCL waypoint repeatability](../eval_plots/scenario5_waypoint_repeatability.png)
*Figure X.3 — AMCL pose at repeated waypoint visits. Red dashed circle is the standard
deviation. Clusters stretch along the corridor (x) and are tight only at P3 (against
the end wall).*

The heading estimate, by contrast, was reliable everywhere: not one pose jump exceeded
5° over the whole 55 m run, even though 70 position jumps exceeded 10 cm. The robot
never lost its bearing; it only slid along the corridor. The covariance behaved
consistently with this — the position uncertainty grew in the middle of the corridor
and shrank each time the robot saw the end wall or a doorway.

The practical conclusion carried into navigation is a realistic error budget for this
corridor: about ±20 cm along the corridor, ±5 cm across it, and ±5° in heading. The
corridor is effectively the worst case; the open reception lobby, with more furniture
and columns to lock onto, should localize better.

**Limitations.** Only two laps were run (P3 was visited just twice), so standard
deviations from 2–4 samples are rough estimates. The L1 figures also include the
manual parking error, since there was no independent per-stop lidar reference — they
are therefore an upper bound on the AMCL-only error, though the strong along/across
anisotropy shows AMCL slip is the dominant term. Only one run was recorded, so
repeatability across different AMCL start poses is untested.

---

## X.W.4 Navigation (Nav2)

End-to-end navigation was evaluated on the larger map (lobby plus corridor, ~35 m)
across 15 clean point-to-point legs and 5 obstacle legs, using the parameters tuned on
12 June (notably `xy_goal_tolerance` widened from 0.15 to 0.25 m on the strength of the
AMCL results above).

| Metric | Result | Assessment |
|---|---|---|
| N1 — arrival rate | **15/15 legs reached the correct position**; 2/15 ended 57–86° off in heading after an abnormal final-turn phase | Position pass / heading issue |
| N2 — final pose error | position 4.1–18.6 cm (median ~13.6 cm), all < 25 cm; heading median ~23°, within tolerance except the 2 turn failures | Pass |
| N3 — path efficiency | actual/planned length 0.98–1.21 on normal legs; effective speed ~0.26 m/s | Pass |
| N4 — smoothness | acceleration p99 0.70–0.95 m/s² (within limits); settle 3–9 s, except the 2 turn legs at 24 s | Pass / issue |
| N5 — static obstacles (×3 fire extinguisher) | avoided without stopping; minimum clearance 0.90–1.04 m; detour +6–15% | Pass |
| N6 — people (walk-across ×1, sudden block ×1) | no collision, no intervention; slowed to ~0.05–0.1 m/s, kept ≥0.53 m clearance, went around | Pass |

*Table X.4 — Nav2 evaluation. Position arrival and obstacle avoidance pass; the one
real defect is an intermittent final-heading turn that fails to converge.*

On position, navigation reached the correct goal on all 15 legs, with final position
error always under 25 cm and a median near 13.6 cm. This median sits right at the old
0.15 m tolerance, which confirms the tuning decision: 10 of the 15 legs finished more
than 15 cm from the goal, so the old tolerance would have pushed over half the legs
into goal-hunting or false failures. Widening to 0.25 m was a data-driven choice, not a
guess. Path efficiency was close to optimal on the longer legs (ratio ~1.0); the higher
1.2–1.5 ratios appear only on short legs where the cost is mostly the initial turn and
inflation avoidance, amounting to 1–2 m in absolute terms.

The one genuine defect is the **final-heading turn**. On 2 of 15 legs the robot reached
the correct position, entered the final orient-in-place phase, spun continuously for
17–22 s (about two full turns) without converging, and ended 57–86° off heading; a
re-sent goal then let it finish correctly. The most likely cause is that the configured
progress checker counts only positional progress, so a long in-place rotation looks like
"no progress" and triggers a recovery (which itself includes a spin) before aborting.
This matches the observed ~2 turns of total rotation. It could not be confirmed because
the behaviour-tree log was not recorded. The proposed fix is to switch to a progress
checker that counts angular progress, or to raise the movement-time allowance, and to
record the behaviour-tree log next time.

Obstacle handling was safe in every trial. Static obstacles (fire extinguishers placed
in the path) were nearly free — about +4 s and +6% path length on a 16 m leg — and
cleared with 0.9–1.0 m to spare, without stopping. For people, the robot slowed to a
crawl and kept at least 0.53–0.54 m clearance (close to the 0.60 m inflation radius),
then went around and resumed. Figure X.4 shows the speed dropping to near zero exactly
when frontal clearance collapses to 0.5–1.5 m, with the robot never fully stopped for
more than ~1.5 s mid-leg.

![Session 2 speed and clearance](../eval_plots/scenario6_session2_timeline.png)
*Figure X.4 — Robot speed (top) and frontal clearance (bottom) during the obstacle
session. Speed drops to a crawl each time clearance collapses, then recovers.*

One behavioural point is worth raising rather than scoring. Faced with a person standing
in the way, the robot went *around* rather than stopping to wait, because the lobby was
wide enough for the planner to find a path. This is valid avoidance, but for a
receptionist robot it is a policy question: if the intended behaviour is to stop and
yield to a person, that needs an added layer (for example, slowing on person detection
or a dynamic keep-out zone), because Nav2 by default does not distinguish a person from
a fire extinguisher.

**Limitations.** The N2 errors are measured from the settled AMCL pose against the
waypoint file, so they fold in the localization error from the previous section; there
is no independent tape measurement at the stop points. Goal action results
(succeeded/aborted) were not in the bag, so legs were classified from motion data and
the operator's re-sent goals — the behaviour-tree log should be recorded next time.
Each obstacle type with a person was tried only once, so N6 is a single observation, not
a statistic. The lobby was wide, so the harder case of an obstacle fully blocking a
narrow passage (forcing the robot to stop and wait, since reversing is disabled) was not
tested.

---

## X.W.5 Summary

Read as a chain, the movement stack holds together. Odometry, once four faults were
fixed and the two scale factors calibrated, measures translation to better than 1% and
rotation to about 1°/turn, with no standstill drift — good enough to gate the mapping
work. The map is consistent across repeated scans (median 2.4–2.5 cm) and closes a
20 m loop to within about 1 mm of map error. Localization stays locked in heading
(no jump over 5° in 55 m) and is accurate where the geometry allows (2.5 cm against an
end wall), but slides up to ±20 cm along a feature-poor corridor — a property of the
environment, not the configuration, which sets the realistic position budget.
Navigation reaches every goal position, avoids both static obstacles and people safely
with at least half a metre of clearance, and runs smoothly within its acceleration
limits.

Two items remain open. The clear functional defect is the final-heading turn that fails
to converge on about 1 in 8 legs, with a concrete proposed fix (an angle-aware progress
checker). The open design question is how the robot should treat people — going around,
as it does now, versus stopping to yield — which is a policy choice rather than a
performance fault. Across the evaluation, the recurring limitation is sample size:
most metrics come from a single run per condition, so the numbers describe behaviour
under good, single-session conditions and should be confirmed with repeated trials and
a richer set of recorded logs.
