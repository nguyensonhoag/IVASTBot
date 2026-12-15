# X. Localization

## X.1 Overview: Two-Stage State Estimation

For iVASTBot to navigate autonomously it must always know *where it is*. This is the localization problem, and the system solves it with two complementary, cascaded estimators rather than one. The reason for two stages is fundamental: a single sensor modality is never sufficient. Wheel encoders alone drift — every tiny slip and imperfection in the kinematic model accumulates into an unbounded position error over time. A laser scan alone, without any motion prior, is slow to converge and susceptible to symmetric, featureless environments. Together they are robust: the encoders provide a fast, low-latency motion prediction and the laser corrects the drift before it grows large.

The two stages map directly onto the standard ROS 2 transform tree:

```
map ──────────────────────────────► odom ──────────────────────────► base_link
      (AMCL publishes map→odom)           (diff_drive publishes odom→base_link)
      laser-scan correction               encoder dead-reckoning
```

**Stage 1 — Wheel Odometry (Sections X.2–X.3).** The `diff_drive_controller`, running at 100 Hz, reads the wheel encoders, applies the differential-drive forward kinematics, and integrates the result into a continuously updated `odom→base_link` pose. This is the system's primary motion estimate: high-rate, reactive, and entirely self-contained. It is also the input to Stage 2's motion model. The *command* half of the drive controller — converting velocity commands to wheel speeds and motor CAN words — is described in the Motion Control section (Section X, *Differential-Drive Modeling and the Motion-Control Pipeline*, §X.1–X.3); this section covers only the *feedback* half that produces the odometry.

**Stage 2 — Map-based correction (Section X.4).** AMCL (Adaptive Monte Carlo Localization) maintains a particle cloud representing the robot's belief over its pose in the pre-built map. Every control cycle it advances the cloud using the Stage 1 odometry as its motion model, then re-weights each particle by how well the live laser scan matches the map at that hypothesized pose, and periodically resamples. The correction it publishes as `map→odom` is exactly the accumulated error that dead-reckoning has built up — closing the loop between the encoder-based estimate and the laser-grounded truth.

The robot's best available pose at any moment is the composition of both transforms: `map→odom` (from AMCL) followed by `odom→base_link` (from the drive controller). Every component that needs a pose — the global planner, the local controller, the conversation layer's self-location query — reads this composed chain from the TF tree.

---

## X.2 Wheel Odometry: Forward Kinematics and Pose Integration

The feedback chain begins at the IDS830 servo drives. Each servo reports a 32-bit absolute encoder pulse count $C$, read back over the CAN bus (registers `0xE8`/`0xE9`) by the `ids830_hw` hardware interface's `read()` method. Encoder polling is deliberately throttled to **every second control cycle** (50 Hz effective) to leave CAN bus bandwidth for the outgoing speed commands and to prevent response frames from colliding with command acknowledgements. Each parsed reading is age-checked and rejected if older than 100 ms, so stale data never enters the integrator.

**From pulse counts to wheel-angle increments.** From two successive readings the interface forms the count difference $\Delta C = C_k - C_{k-1}$ and converts it to a wheel-angle increment by dividing by the total counts per wheel revolution — the product of the encoder resolution $N$ and the gear ratio $G$:

$$
\Delta\varphi = \frac{\Delta C}{N\,G}\cdot 2\pi,
\qquad N\,G = 10{,}000 \times 28 = 280{,}000\ \text{counts per wheel revolution}.
$$

The right wheel's value is negated to undo its mirror mounting so that both wheels report positive increments for forward motion. The interface accumulates these increments into a running joint position ($\varphi \mathrel{+}= \Delta\varphi$) and divides by the elapsed time to compute joint velocity ($\dot\varphi = \Delta\varphi / \Delta t$) — the two quantities the `diff_drive_controller` reads back each cycle.

**Forward kinematics: from wheel arcs to body motion.** Given the per-wheel angle increments, the controller converts each to a ground arc length $\Delta s_i = r\,\Delta\varphi_i$ (where $r = 0.060\ \text{m}$ is the wheel rolling radius) and applies the standard differential-drive forward-kinematic map:

$$
\Delta s = \frac{\Delta s_R + \Delta s_L}{2}, \qquad
\Delta\theta = \frac{\Delta s_R - \Delta s_L}{b},
$$

where $b = 0.365\ \text{m}$ is the wheel separation (track). The linear advance $\Delta s$ is the mean of the two wheel arcs; the heading change $\Delta\theta$ is their difference divided by the track. Both parameters carry empirical correction multipliers described in Section X.3.

**Pose integration.** The incremental body motion is integrated into an absolute pose using a **second-order midpoint (exponential) update**, which evaluates the heading at the midpoint of the arc rather than at its start:

$$
x_k = x_{k-1} + \Delta s\,\cos\!\Bigl(\theta_{k-1} + \tfrac{\Delta\theta}{2}\Bigr),
\qquad
y_k = y_{k-1} + \Delta s\,\sin\!\Bigl(\theta_{k-1} + \tfrac{\Delta\theta}{2}\Bigr),
\qquad
\theta_k = \theta_{k-1} + \Delta\theta.
$$

This is markedly more accurate than naive Euler integration when the robot turns while moving: the Euler scheme uses the *old* heading for the entire arc, which introduces a systematic error proportional to $\Delta\theta^2$ per step. The midpoint scheme reduces this to third-order, which is negligible at 100 Hz.

The result is published at 100 Hz both as a `nav_msgs/Odometry` message and as the `odom→base_link` TF transform. Every downstream consumer — AMCL, the Nav2 costmaps, the conversation layer's TF lookup — reads from this transform rather than the odometry topic directly, which means they always get the latest available value regardless of when AMCL last ran.

**Why integrate position, not velocity.** The controller is configured with `position_feedback: true` and `open_loop: false`, meaning odometry is integrated from the **absolute encoder position** increments rather than from the reported joint velocity. The velocity signal is refreshed at only 50 Hz and holds a stale value whenever a CAN frame is dropped; integrating that stale velocity at 100 Hz would inject a small cumulative error at each missed frame. Integrating position increments instead makes the odometry exact with respect to pulses actually counted — a dropped frame simply widens the next $\Delta t$ without losing any counts.

---

## X.3 Odometry Calibration

The nominal parameters $r$ and $b$ never reproduce the true motion exactly. Real wheels are slightly compressed under load, the effective contact point shifts outward during skid-steer turns, and — as revealed by the calibration campaign — the assumed encoder scale may itself be wrong. The `diff_drive_controller` exposes three correction factors to absorb these discrepancies: a shared **wheel radius multiplier** $\kappa_r$ and a **wheel-separation multiplier** $\kappa_b$, so that the forward-kinematic equations of Section X.2 effectively use

$$
r_{\text{eff}} = \kappa_r\, r, \qquad b_{\text{eff}} = \kappa_b\, b.
$$

Both were determined empirically on 11 June 2026 using lidar scans as an independent ground-truth reference — the lidar is entirely decoupled from the wheel encoders and can verify travel distance and rotation angle with ±3–5 cm uncertainty over 4 m runs.

**Linear scale calibration (metric O1).** Straight-line runs of nominally 4.0 m at three speeds showed the odometry consistently under-reading by approximately 9.8%: the lidar measured 3.99–4.05 m of actual travel while the odometry reported only 3.60–3.63 m. The error was nearly independent of speed, confirming it is a pure scale factor rather than a velocity-dependent slip effect. The radius multiplier compensates by scaling every wheel arc upward:

$$
\kappa_r = \frac{1.012}{0.9022} \approx 1.122
\;\Longrightarrow\;
r_{\text{eff}} \approx 0.0673\ \text{m}.
$$

**Angular scale calibration (metric O2).** In-place rotation tests over five full turns showed the odometry consistently over-reporting the rotated angle by approximately 2.5% in both directions, confirming a systematic error in the effective track rather than a wheel-asymmetry effect ($|\Delta\varphi_L| = |\Delta\varphi_R|$ to within 0.01 rad). Because $\Delta\theta \propto 1/b_{\text{eff}}$, increasing the effective track shrinks the reported rotation proportionally:

$$
\kappa_b = 1.028
\;\Longrightarrow\;
b_{\text{eff}} \approx 0.375\ \text{m},
$$

consistent with the physical observation that the 62.5 mm wide wheels push the true ground contact point outward relative to the nominal track mid-line during skid-steer rotation.

**What $\kappa_r$ is really compensating.** A radius multiplier as large as 1.122 is too big to be tyre deflection alone. Cross-checking the encoder data against the lidar ground truth implies an effective counts-per-revolution of $280{,}000 \times 0.9022 \approx 252{,}600$, suggesting the configured product $N \cdot G = 10{,}000 \times 28 = 280{,}000$ overestimates the true mechanical ratio by roughly 10.8%. The multiplier absorbs this discrepancy at the odometry layer; the cleaner fix — determining the true counts-per-revolution from a hand-rotation bench test and returning $\kappa_r$ toward 1.0 — is noted as follow-up work. Either way, both multipliers are interdependent and **must be recalibrated whenever the wheels, encoders, gear configuration, or floor surface change**.

**Post-calibration verification.** Immediately after applying the new multipliers, the same test runs were repeated. The results confirmed that both metrics passed their acceptance criteria:

| Metric | Before calibration | After calibration | Threshold |
|---|---|---|---|
| O1 linear scale (0.4 m/s) | −9.4% | **−0.40%** | < 2% |
| O1 linear scale (0.6 m/s) | −10.3% | **−0.83%** | < 2% |
| O2 angular scale (CW, 5 turns) | +9.3°/turn | **−0.99°/turn** | < 2°/turn |
| O2 angular scale (CCW, 5 turns) | +8.7°/turn | **+0.05°/turn** | < 2°/turn |
| Lateral straightness | 12 mm / 4 m | 13 mm / 4 m | — |

The calibrated odometry provides AMCL's motion model with a dead-reckoning estimate whose scale error is well under 1%, which is the single most important factor in keeping the particle cloud from dispersing during long straight-corridor traversals.

---

## X.4 Map-Based Localization: Adaptive Monte Carlo Localization (AMCL)

Once a map exists and the wheel odometry is calibrated, the robot places itself within the map using **AMCL** (Adaptive Monte Carlo Localization), the standard Nav2 localization package [11]. AMCL maintains a cloud of weighted pose hypotheses (particles) and runs a three-step loop — **predict, update, resample** — to keep the cloud converged on the true pose.

In the **predict** step, each particle is displaced by the latest wheel odometry increment with added Gaussian noise, spreading the cloud to reflect motion uncertainty. Because the odometry is well-calibrated (Section X.3), the motion-model noise parameters were tightened from their defaults (`alpha1: 0.2` vs. the default 0.5); a cloud that disperses less during straight travel converges faster when scan updates arrive.

In the **update** step, each particle's weight is scored against the live laser scan using the **likelihood-field** sensor model: for each beam endpoint the pre-computed distance $d$ to the nearest map obstacle gives a measurement probability

$$
p(z \mid \mathbf{x}, \text{map})
\;=\;
z_{\text{hit}}\,\exp\!\left(-\frac{d^{2}}{2\,\sigma_{\text{hit}}^{2}}\right)
+
\frac{z_{\text{rand}}}{z_{\text{max}}},
$$

with $z_{\text{hit}} = 0.8$, $\sigma_{\text{hit}} = 0.2\ \text{m}$, $z_{\text{rand}} = 0.5$. Particles whose hypothetical pose explains the scan well accumulate weight; the rest fade out over successive resamples.

In the **resample** step, particles are drawn in proportion to their weights, concentrating the cloud on high-likelihood poses. One project-specific adjustment was made here: resampling is throttled to `resample_interval: 2` (every second update rather than every one). The deployment environment contains long, featureless corridors in which the scan likelihood is nearly flat along the corridor axis, making the along-axis position poorly observable. Resampling too aggressively in this geometry collapses particle diversity prematurely and can produce a corrective snap when an observable feature (a doorway or wall end) finally constrains the ambiguous axis. The looser interval preserves diversity until genuine constraints are seen.

Once the cloud converges, AMCL publishes the corrective `map→odom` transform at the scan rate. Any consumer reading `map→base_link` from the TF tree receives the best available fused estimate — lidar-corrected position and orientation — without knowing or caring whether SLAM Toolbox or AMCL is the current publisher.

---

## X.5 Summary

The table below collects the key parameters of both localization stages and their roles.

| Stage | Component | Key parameter | Value | Role |
|---|---|---|---|---|
| Wheel Odometry | `ids830_hw` | Encoder poll rate | 50 Hz (every 2nd cycle) | Balance CAN bandwidth vs. odometry freshness |
| Wheel Odometry | `diff_drive_controller` | Pose integration | Midpoint exponential | Reduce heading-change integration error |
| Wheel Odometry | `diff_drive_controller` | `position_feedback` | `true` | Integrate absolute counts, not stale velocity |
| Calibration | `controllers.yaml` | `left/right_wheel_radius_multiplier` | 1.122 | Correct 10.8% encoder/gear scale error |
| Calibration | `controllers.yaml` | `wheel_separation_multiplier` | 1.028 | Correct effective track from skid-steer contact offset |
| Map correction | AMCL | `min/max_particles` | 500 / 2000 | Adaptive cloud size |
| Map correction | AMCL | `alpha1` (rotation→rotation noise) | 0.2 | Tighter predict after calibration |
| Map correction | AMCL | `laser_model_type` | `likelihood_field` | Pre-computed distance map for fast update |
| Map correction | AMCL | `resample_interval` | 2 | Preserve diversity in featureless corridors |
| Map correction | AMCL | `update_min_d / update_min_a` | 0.15 m / 0.15 rad | Tighter correction trigger to limit dead-reckoning snap |

Together, the two stages give iVASTBot a localization chain whose quality degrades gracefully with environment geometry: in well-featured regions (near doorways, corridor ends, and room corners) the particle cloud converges to within a few centimetres; in the most geometrically degenerate section — the middle of a long featureless corridor — the along-axis uncertainty grows to ±10–20 cm but the cross-axis and heading estimates remain tight (see Section X, *Experimental Evaluation*, §X.2 for measured results). This residual uncertainty is explicitly accounted for in the navigation layer's goal tolerances and costmap inflation settings, so the system remains stable and safe throughout the full deployment environment.
