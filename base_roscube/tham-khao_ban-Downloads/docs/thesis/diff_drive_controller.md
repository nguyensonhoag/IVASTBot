# X. Differential-Drive Modeling and the Motion-Control Pipeline

## X.1 Kinematic Model

iVASTBot is a **differential-drive** (two-wheel) mobile robot: two independently driven rear wheels provide both propulsion and steering, while two passive front casters carry load without constraining motion. The robot is treated as a rigid body moving on a plane, so its configuration is fully described by the pose

$$
\mathbf{q} = \begin{bmatrix} x & y & \theta \end{bmatrix}^{\top},
$$

where $(x, y)$ is the position of the base origin (the midpoint of the drive axle) in the `odom` frame and $\theta$ its heading. The robot is commanded — and modeled — in terms of a **body twist** $(v, \omega)$: a forward linear velocity $v$ along the robot's heading and a yaw rate $\omega$ about the vertical axis. In ROS 2 this twist is exactly the `geometry_msgs/Twist` carried on `/cmd_vel` (`linear.x` $= v$, `angular.z` $= \omega$); every other lateral or vertical component is structurally zero because a differential-drive base cannot move sideways — it is subject to the **nonholonomic** rolling constraint $\dot{x}\sin\theta - \dot{y}\cos\theta = 0$.

Two physical parameters close the model. Let

- $r$ — the drive-wheel rolling radius, and
- $b$ — the **wheel separation** (track), the lateral distance between the two wheel-ground contact lines.

On the iVASTBot chassis these were measured as $r = 0.060\ \text{m}$ (120 mm-diameter wheels) and $b = 0.365\ \text{m}$ (the mean of the 0.40 m outer and 0.33 m inner wheel spacing). These are the *nominal* geometric values; Section X.5 shows how they are corrected by calibration multipliers before being used for odometry.

The continuous-time kinematics of the base are the standard unicycle equations:

$$
\dot{x} = v\cos\theta, \qquad
\dot{y} = v\sin\theta, \qquad
\dot{\theta} = \omega .
$$

Everything that follows is a discrete, real-time realization of this model, split into two directions of information flow: a **command path** (a desired body twist becomes wheel — and ultimately motor — commands, Sections X.2–X.3) and a **feedback path** (measured wheel rotation becomes an estimated pose, Sections X.4–X.5). The whole loop is executed by the ROS 2 `diff_drive_controller` together with the custom `ids830_hw` hardware interface, both driven by the `controller_manager` at a fixed **update rate of 100 Hz** (the `read()` → `update()` → `write()` cycle).

## X.2 Inverse Kinematics: From Body Twist to Wheel Speeds

Each control cycle, `diff_drive_controller` converts the commanded body twist $(v, \omega)$ into the two wheel speeds that realize it. Under the pure-rolling, no-slip assumption, the linear speed of each wheel contact point is the body's forward speed plus or minus the contribution of the yaw rate at half-track:

$$
v_L = v - \omega\,\frac{b}{2}, \qquad
v_R = v + \omega\,\frac{b}{2}.
$$

Dividing by the wheel radius gives the **wheel angular velocities** that the controller actually commands at the two wheel joints:

$$
\dot{\varphi}_L = \frac{1}{r}\!\left(v - \omega\,\frac{b}{2}\right), \qquad
\dot{\varphi}_R = \frac{1}{r}\!\left(v + \omega\,\frac{b}{2}\right).
$$

These two relations are the inverse-kinematic map $(v,\omega)\!\rightarrow\!(\dot\varphi_L,\dot\varphi_R)$; the matching forward map, used for odometry, is recovered in Section X.4. Two intuitive limits are worth noting: for pure translation $(\omega = 0)$ both wheels spin equally, $\dot\varphi_L = \dot\varphi_R = v/r$; for a spin in place $(v = 0)$ they spin equal and opposite, $\dot\varphi_{R} = -\dot\varphi_{L} = \omega b/(2r)$.

Before these wheel speeds are emitted, the controller applies **velocity and acceleration limiting** to the body twist, configured for safe indoor reception operation:

$$
|v| \le 0.65\ \text{m/s}, \quad -1.2 \le \dot v \le 0.8\ \text{m/s}^2, \qquad
|\omega| \le 1.5\ \text{rad/s}, \quad -2.0 \le \dot\omega \le 1.5\ \text{rad/s}^2 .
$$

The linear cap of $0.65\ \text{m/s}$ is set just below the drivetrain's physical ceiling, derived in Section X.3. Limiting acceleration as well as velocity is not cosmetic: an unbounded step in `cmd_vel` makes the wheels slip, and wheel slip is invisible to the encoders, so it injects unrecoverable error into the odometry. Smoothing the command profile keeps the no-slip assumption — on which the entire model rests — approximately valid.

## X.3 Hardware Command Chain: Wheel Speed → Motor RPM → CAN Word

The wheel angular velocities produced by the controller are expressed in SI units (rad/s) at the *wheel*, but the IDS830 servos accept a proprietary integer speed word referenced to the *motor* shaft. The `ids830_hw` interface bridges this gap in its `write()` method through a three-step conversion. First, the wheel rate is converted to wheel rpm and stepped up through the gearbox to a motor rpm using the gear ratio $G$:

$$
n_{\text{motor}} = \underbrace{\dot{\varphi}\,\frac{60}{2\pi}}_{\text{wheel rpm}} \cdot\, G, \qquad G = 28 .
$$

Second, the motor rpm is clamped to the servo's rated range $\pm 3000\ \text{rpm}$ and mapped to the IDS830's internal 16-bit speed value by the device's fixed scaling law:

$$
\text{value} = \left\lfloor \frac{n_{\text{motor}}}{3000}\cdot 8192 \right\rceil ,
$$

i.e. full scale $3000\ \text{rpm} \leftrightarrow 8192$ counts, transmitted as a signed (two's-complement) 16-bit word in an 8-byte CAN frame over the SLCAN serial adapter at 500 kbit/s. Third, because the right motor is mounted mirror-imaged relative to the left, its commanded value is **negated** so that a positive body $v$ drives both wheels forward.

This chain also fixes the robot's top speed. With $G = 28$ and the rated $3000\ \text{rpm}$, the maximum wheel rate is $3000/28 = 107.1\ \text{wheel-rpm} = 11.22\ \text{rad/s}$, which at $r = 0.060\ \text{m}$ gives a maximum linear speed

$$
v_{\max} = 11.22 \times 0.060 \approx 0.67\ \text{m/s},
$$

confirming that the $0.65\ \text{m/s}$ software cap of Section X.2 sits just under the physical limit. Two embedded-systems details protect the CAN bus and the motion quality: a small rpm **deadband** ($|n| < 3$ is forced to zero) prevents jitter near standstill and lets the interface stop emitting traffic entirely when the robot is idle, and both motor speed words are always written **in the same cycle** whenever either changes, so the wheels never run one control period out of sync (a desync that would briefly veer the robot).

## X.4 Feedback Chain: Encoder Counts → Wheel Motion → Forward Kinematics

The localization loop is closed by the motor encoders. Each IDS830 reports a 32-bit absolute pulse count $C$, read back over CAN (registers `0xE8`/`0xE9`) by the `read()` method. Encoder polling is deliberately throttled to **every second control cycle (50 Hz effective)** to leave bus bandwidth for the speed commands and to avoid response frames colliding with command acknowledgements; each parsed reading is also age-checked (rejected if older than 100 ms) so stale data never enters the integrator.

From two successive readings the interface forms the count increment $\Delta C = C_k - C_{k-1}$ and converts it to a **wheel-angle increment**. The conversion divides by the number of counts per wheel revolution, which is the product of the encoder resolution $N$ and the gear ratio $G$:

$$
\Delta\varphi = \frac{\Delta C}{N\,G}\,\cdot 2\pi, \qquad
N\,G = 10000 \times 28 = 280{,}000\ \text{counts per wheel revolution} .
$$

The interface accumulates these increments into a per-wheel joint position ($\varphi \mathrel{+}= \Delta\varphi$) and divides by the elapsed time to obtain a joint velocity ($\dot\varphi = \Delta\varphi/\Delta t$), again negating the right wheel to undo the mirror mounting. These two quantities — wheel position and wheel velocity — are exactly the state interfaces that `diff_drive_controller` reads back.

The controller then applies the **forward-kinematic** map, the inverse of Section X.2. Converting each wheel-angle increment to a ground arc length $\Delta s_i = r\,\Delta\varphi_i$, the body's incremental motion over the interval is

$$
\Delta s = \frac{\Delta s_R + \Delta s_L}{2}, \qquad
\Delta\theta = \frac{\Delta s_R - \Delta s_L}{b},
$$

— the linear advance is the average of the two wheel arcs, and the heading change is their difference divided by the track. The pose is then integrated with a **second-order (midpoint) exponential** update that evaluates the heading at the middle of the arc rather than at its start, which is markedly more accurate than naive Euler integration when the robot turns while moving:

$$
x_k = x_{k-1} + \Delta s\,\cos\!\Big(\theta_{k-1} + \tfrac{\Delta\theta}{2}\Big), \quad
y_k = y_{k-1} + \Delta s\,\sin\!\Big(\theta_{k-1} + \tfrac{\Delta\theta}{2}\Big), \quad
\theta_k = \theta_{k-1} + \Delta\theta .
$$

The result is published at 100 Hz both as a `nav_msgs/Odometry` message and as the `odom → base_link` TF transform that the navigation stack consumes.

A deliberate configuration choice underlies this path: the controller runs with `position_feedback: true` and `open_loop: false`, meaning odometry is integrated from the **absolute encoder position** rather than from the reported wheel velocity. The velocity signal is only refreshed at 50 Hz and is held at a stale value whenever a CAN frame is dropped; integrating that stale velocity at 100 Hz would inject a small, *cumulative* drift each time. Integrating position increments instead makes the odometry exact with respect to the pulses actually counted, regardless of momentary read failures — a dropped reading simply widens the next $\Delta t$ without losing any counts.

## X.5 Odometry Calibration

The nominal parameters $r$ and $b$ never reproduce the true motion exactly: real wheels are slightly compressed, the contact point shifts outward during a skid-steer turn, and — as discussed below — the assumed encoder scale may itself be wrong. The `diff_drive_controller` exposes this slack as three correction factors that scale the geometry actually used by the odometry: a per-wheel **radius multiplier** $\kappa_r$ and a **wheel-separation multiplier** $\kappa_b$, so that Section X.4 effectively uses

$$
r_{\text{eff}} = \kappa_r\, r, \qquad b_{\text{eff}} = \kappa_b\, b .
$$

These were determined empirically (11 June 2026) by cross-checking the integrated odometry against ground-truth distances and angles recovered from the lidar scans at the start and end of controlled motions.

**Linear scale** was fixed with a straight-line test: commanded $\approx 4.0\ \text{m}$ runs measured $3.99$–$4.05\ \text{m}$ by lidar but only $3.60$–$3.63\ \text{m}$ on odometry, an under-read of factor $\approx 0.9022$. The radius multiplier compensates by scaling every wheel arc up:

$$
\kappa_r = \frac{1.012}{0.9022} \approx 1.122 \;\Rightarrow\; r_{\text{eff}} \approx 0.0673\ \text{m}.
$$

**Angular scale** was fixed with a rotation test: over five in-place turns the odometry over-reported the rotated angle by $\approx 2.5\%$. Because $\Delta\theta \propto 1/b$, *increasing* the effective track shrinks the reported rotation by the same proportion:

$$
\kappa_b = 1.028 \;\Rightarrow\; b_{\text{eff}} \approx 0.365 \times 1.028 \approx 0.375\ \text{m},
$$

consistent with the physical observation that the wheels' 62.5 mm width pushes the true contact point outward when the robot skid-steers.

It is worth being honest about what the radius multiplier is really compensating. A factor as large as $1.122$ is too big to be tyre deflection alone; the likely root cause is a mismatch in the assumed counts-per-revolution $N\,G$. The straight-line ratio implies an effective $280{,}000 \times 0.9022 \approx 252{,}600$ counts per wheel revolution, suggesting the true encoder/gear product differs from the configured $10000 \times 28$. The multiplier absorbs this discrepancy at the odometry layer; the cleaner fix — re-deriving $N\,G$ from a hand-rotation count test and returning $\kappa_r$ toward $1.0$ — is noted as follow-up work. Either way, the two multipliers are not independent of the underlying $r$ and $b$, so the entire calibration **must be repeated whenever the wheels, the encoder/gear configuration, or the floor surface change.**

## X.6 Summary

The motion-control pipeline is a faithful, real-time discretization of the unicycle model wrapped around two layers of unit conversion. A commanded body twist $(v,\omega)$ is limited, mapped through the inverse kinematics to wheel speeds, stepped up through the gearbox and the IDS830 scaling law to a CAN speed word, and driven onto the motors; in the other direction, encoder pulses are divided by the counts-per-revolution to wheel-angle increments, mapped through the forward kinematics and a midpoint pose integration to an `odom → base_link` estimate, and corrected by empirical radius and separation multipliers. The design's two load-bearing decisions — limiting acceleration to keep wheels from slipping, and integrating odometry from encoder *position* rather than *velocity* — both exist to protect the no-slip kinematic assumptions against the realities of a custom CAN drivetrain, and the calibration of Section X.5 ties the abstract parameters $r$ and $b$ to the specific robot that the equations are meant to describe.
