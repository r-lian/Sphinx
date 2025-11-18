# Technical Explanation: Thrust-Vector-Controlled Hopper Design & Simulation

This document provides an end-to-end explanation for every file in the `Design` and `Sim` folders of the Sphinx TVC hopper project. For each artifact we highlight four pillars:

1. **Purpose**  the role the file plays inside the control architecture.
2. **Mathematics**  equations, models, or numerical methods implemented.
3. **Implementation details**  how the code evaluates those equations.
4. **Intuition**  a plain-language explanation of why each calculation matters.

---

## DESIGN FOLDER

### `tvc_ik.py`  Thrust Vector Control Inverse Kinematics

**Purpose.** Map desired nozzle pitch/yaw commands into the two servo angles that drive the linear actuators on the gimbal.

**Reference frames & rotation math.** The script builds a 3-2-1 (rollpitchyaw) direction-cosine matrix:
```
R = Rx(phi) * Ry(theta) * Rz(psi)
```
with
```
Rx(phi) = [[1, 0, 0],
           [0, cos(phi),  sin(phi)],
           [0, -sin(phi), cos(phi)]]
Ry(theta) = [[ cos(theta), 0, -sin(theta)],
             [ 0,          1,  0          ],
             [ sin(theta), 0,  cos(theta)]]
Rz(psi)   = [[ cos(psi),  sin(psi), 0],
             [-sin(psi),  cos(psi), 0],
             [ 0,         0,       1]]
```
`get_DCM` returns `R.T` so body-frame attachment vectors can be rotated into the inertial frame with the expected convention.

**Roll closure (`get_roll`).** There are only pitch and yaw servos, but both share a linkage. `get_roll` enforces the geometric compatibility condition so the rod-end stays on the cone defined by the servo clevis. The helper computes intermediate scalars (`sigma`, `gamma`) and feeds them into `atan2` to recover the roll that keeps both actuators at matching lengths.

**Actuator geometry workflow.** For each grid point in the 10 deg pitch/yaw envelope:
1. Solve for the compatible roll via `get_roll`.
2. Rotate the rod-end vectors (`L_RE_*`) with the DCM.
3. Subtract tail-stock vectors (`L_TS_*`) to obtain the instantaneous actuator vectors.
4. Project those vectors into the servo plane (perpendicular to the hinge axis) to find the required servo swing.
5. Use the law of cosines (`get_angle_from_triangle`) on the triangle defined by the servo arm, the attachment arm, and the actuator length.
6. Compute servo horn angles as `pi - structural_angle - triangle_angle`.
7. Plot the servo angles over the pitch/yaw grid to verify travel limits.

**Intuition.** The linkage is a triangle that changes shape as the engine tilts. Inverse kinematics guarantees we never command an impossible triangle and lets us pre-compute servo limits for every attitude.

---

### `servo_inertial_calc.py`  Servo Torque from Inertial Loads

**Purpose.** Estimate how much torque a servo must provide to accelerate the motor mass itself (ignoring aerodynamic loads) at 2 Hz motion.

**Math.** Treat the motor as a point mass, `m = 1 lb = 0.4536 kg`, at radius `d = 2 in = 0.0508 m`. Inertia about the pivot is `I = m d^2`. With sinusoidal motion at frequency `f = 2 Hz`, the angular velocity amplitude is `omega = 2 pi f` and the maximum angular acceleration is `alpha = 2 * omega^2` (the derivative of `omega * sin(omega t)`). Required torque is `tau = I * alpha`. Converting torque to linear force with moment arm `r = 0.5 in` gives `F = tau / r`. Multiplying by the servo horn (`0.9 in`) yields the servo torque.

**Outputs.** Prints servo torque, pushrod force, and angular acceleration to compare against actuator specs.

---

### `tail_wags_dog.py`  Tail-Wags-Dog Frequency Limit

**Purpose.** Find the maximum command frequency before nozzle inertia dominates the available thrust torque (the tail-wags-dog effect).

**Derivation.**
- Motor mass `m = 0.12 lb = 0.0544 kg` at radius `d = 2.01 in` gives inertia `I = m d^2`.
- Actuator attachment radius `l = 0.5 in`.
- Available restoring force from thrust is `T * cos(theta_max)` with `theta_max = 2 deg` and thrust margin `T = 1.5 * g`.
- Equate thrust torque and inertial torque: `T cos(theta_max) * l = I * 2 * omega^2`.
- Solve for `f = omega / (2 pi)`.

**Result.** Prints the critical TWD frequency; controller bandwidth must sit comfortably below this number.

---

### `test.py`  Linear Actuator Trade Study

**Purpose.** Confirm the selected linear actuators meet force, stroke, and speed requirements across the full attitude envelope.

**Force model.** `get_T2F_ratio_all_params` computes the torque-per-unit-force vector:
```
tau_over_F = (L_TS x (R * L_RE)) / ||R * L_RE - L_TS||
```
The script builds a 3x3 matrix whose columns are: (1) the thrust direction, (2) the pitch actuator leverage vector, (3) the yaw actuator leverage vector. Given a required gimbal torque `t_g`, it solves `T * F = t_g` for the actuator forces.

**Stroke and slew rate.** Instantaneous actuator length is `||L_TS - R * L_RE||`. The code records min/max lengths, compares them with retracted/extended limits, and estimates required linear speed `(max_length - min_length) / slew_time`. Datasheet speed is derated linearly with load, so the script confirms the requirement against that derated value.

**Outputs.** Heatmaps of pitch/yaw actuator forces and lengths plus textual confirmation that force, stroke, and speed requirements are satisfied, with margins.

---

### `controllability.py`  Linear Controllability Check

**Purpose.** Show that the linearized 12-state model is controllable using the available inputs.

**Model & linearization.** Defines the same nonlinear dynamics as the simulator, then builds Jacobians `A = df/dx`, `B = df/du` at hover (`x = 0`, `u = [m g, 0, 0, 0]`).

**Test.** Uses `control.ctrb(A, B)` to assemble the controllability matrix `C = [B, AB, A^2 B, ..., A^11 B]`. `matrix_rank(C)` returning 12 proves full controllability; otherwise you would need more actuators or a different operating point.

---

### `Design/figs/servo_angles.png`

Heatmaps generated by `tvc_ik.py`, used to visually inspect servo travel limits.

---

## SIM FOLDER

Contains the nonlinear plant, disturbance models, cascaded controllers, mission simulations, Monte Carlo tools, and frequency-domain studies.

### Core data/configuration files

- `params.json`: mass, principal inertias, and gimbal arm length used throughout the codebase.
- `controller_gains.json`: nominal PID gains for roll torque, attitude, altitude, position, and vertical-velocity loops. Loaded by every simulation script.
- `disturbance_config.json` / `disturbance_rejection_config.json`: enable/disable wind, gust, impulse, and noise models with tunable amplitudes, start times, and durations.

### `dynamics.py`  Nonlinear Plant

**State vector.** `[x, xdot, y, ydot, z, zdot, thetax, thetaxdot, thetay, thetaydot, thetaz, thetazdot]`.

**Inputs.** Total thrust `T`, differential thrust command `T_d` (converted to torque by `0.05 * T_d`), and gimbal deflections `b_y`, `b_z`.

**Equations.** Translational accelerations are thrust projections:
```
xddot = -g + (T/m) * cos(thetay + b_y) * cos(thetaz + b_z) + Fx/m
```
and similarly for `yddot` and `zddot`. Rotational accelerations combine gimbal torques and differential thrust effects, e.g.
```
thetayddot = [ -T * sin(b_y) * cos(b_z) * L + torque(T_d) * cos(b_y) * sin(b_z) ] / Iyy + My/Iyy
```
External forces/moments (Fx, Fy, Fz, Mx, My, Mz) are provided by the disturbance model.

**Integration.** Forward Euler with timestep `dt`; altitude `x` is clamped to zero to represent ground contact.

### `disturbances.py`  Disturbance Library

Implements:
- `ConstantForce`, `StepForce`, `SineGust` for deterministic winds.
- `ImpulseForce`, `ImpulseTorque` for square pulses over configurable durations.
- `NoiseDisturbance` producing Gaussian noise on all force and moment channels.
- `CompositeDisturbance` that sums the outputs of any subset of the above.

### `controllers.py`  Cascaded Control Stack

**Support classes.**
- `Controller`: base class storing `dt`.
- `AdvancedPID`: discrete PID with derivative filtering, saturation, and anti-windup. Internal `P/I/D` terms can be reset during mode changes.
- `ControllerBlock`: stores reference commands and provides a `reset()` hook that cascades into each contained controller.

**ThrottleController.**
- Converts desired collective thrust `T_c` and roll torque `M_c` into individual rotor speeds using thrust (`k_t`) and torque (`k_theta`) coefficients plus a thrust split ratio `c = 0.8`.
- Formulas:
  - `w_top = sqrt( (T_c/k_t) + (M_c)/(k_theta * (1 + c)) )`
  - `w_bot = sqrt( (T_c/k_t) - (c * M_c)/(k_theta * (1 + c)) )`

**TVC block.** Unity pass-through from commanded gimbal angles `{b_yc, b_zc}` to actual `{b_y, b_z}`. Placeholder for future servo dynamics.

**AttitudeController.**
- References: vertical command (`x_c` in altitude mode or `xdot_c` in velocity mode), desired pitch/yaw (`thetay_c`, `thetaz_c`), and desired roll rate (`thetaxdot_c`).
- Controllers:
  - Two gimbal PID loops limited to 10 deg.
  - Altitude and vertical-velocity loops limited to 30% of hover thrust (`0.7 * m g` to `1.1 * m g`).
  - Roll-torque loop limited to 0.25 Nm.
- Mode switching between `ALT` and `XDOT` resets the affected PIDs to avoid integrator windup.
- Converts desired vertical thrust to actual thrust via `T_c = Tx / (cos(thetay + b_yc) * cos(thetaz + b_zc))` to compensate for tilt losses. Outputs both `T_c` and `M_c`.

**PositionController.**
- Outer loop on lateral position `{y, z}` with setpoints `{y_c, z_c}`.
- Produces desired pitch/yaw in the inertial frame (limited to 7 deg), then rotates them into the body frame using the current roll angle before passing them to the attitude controller.

### `freq_analysis.py`  Classical Frequency Response

- Builds the 12-state linear model with `A`/`B` matrices identical to `controllability.py`.
- Uses `ss2tf` to obtain transfer functions, applies PID gains from `controller_gains.json`, and forms open-loop transfer functions `L = Gc * G`.
- Scans for unity-gain crossover frequency and computes phase margin `abs(phase + 180 deg)`.
- Plots Bode magnitude/phase for the plant, controller, loop, and (optionally) closed-loop responses.

### `ethan_freq/`  Identification & Loop-Shaping Sandbox

- `gains.json`: alternate gain set with different sign conventions.
- `freq_analysis_ethan.py`: extends the plant with actuator dynamics (`T_act`, `M_act`, `b_y_act`, `b_z_act`) modeled as first-order lags (tau_T = tau_M = 0.05 s, tau_servo = 0.002 s). Simulates nonlinear responses, then curve-fits simplified transfer functions (first order, ramp, lightly damped second order) to match the data.
- `cl_tf_analysis.py`: constructs symbolic PID controllers `(Kd s^2 + Kp s + Ki)/s`, multiplies by simplified plant models (e.g., `G_inner = -7.892/(s - 0.9074)`), and generates Nyquist plots, root loci, Bode plots, and step responses. Uses `stability_margins` to report gain/phase margins.
- `rl_calcs.py`: evaluates phase contributions of existing poles/zeros at a desired closed-loop pole and infers controller zeros/gain needed. Prints equivalent PID parameters.
- `test.py`: brute-force PID search for a toy plant `(s - 5)/(s (s + 7))` to demonstrate automated controller tuning.

### Mission-level simulations

#### `simulation.py`
- Loads nominal disturbance config and gains.
- Builds `Dynamics`, `TVC`, `ThrottleController`, `AttitudeController`, and `PositionController`.
- Runs a 120 s flight with modes: ASCENT (track +3 m/s), HOVER (hold 50 m), DESCENT (-1 m/s with lateral translation), HOVER2 (hold near y=z=5 m), LAND (-0.5 m/s to touchdown).
- Mode transitions depend on altitude or dwell time; switching between ALT and XDOT modes resets controller integrators.
- Logs all states and actuator commands (`w_top`, `w_bot`, `b_y`, `b_z`), plots them with shaded mode regions, and saves figures under `figs/CDR/full_flight/` when `savefig` is true. Prints landing velocities for requirement tracking.

#### `sim_ascent_descent.py`
- Earlier variant that still commands abstract thrust (`T`) and differential thrust (`T_d`) instead of individual rotor speeds. Shares the same flight-mode structure and plotting pipeline (outputs stored under `figs/PDR/`).

#### `sim_jolt.py`
- Disturbance-rejection scenario: enables impulse torque and impulse force at 20 s plus continuous sensor noise.
- Holds position/altitude constant and records how quickly the controller damps the disturbance. Saves jolt figures for PDR documentation.

#### `disturbance_rejection.py`
- Mirrors `simulation.py` but loads `disturbance_rejection_config.json`, which enables impulses at 30 s. Logs actuator commands and saves figures to `figs/CDR/disturbance_rejection/`.

#### `monte_carlo.py`
- Runs `N = 50` instances of the `Simulation` class (imported from `simulation.py`).
- Converts meters to feet and plots each trajectory in 3D (Y vs Z vs altitude) to visualize lateral dispersion under different wind/noise scenarios (as configured in the JSONs).
- Reports worst-case landing vertical and lateral velocities across the batch.

### Remaining artifacts

- `Sim/figs/**`: image outputs for PDR/CDR decks (disturbance rejection, full-flight, Monte Carlo, etc.).
- `Sim/__init__.py`: empty file marking the folder as a module.

---

## System-Level Perspective

1. **Design folder** provides the hardware feasibility analysis: inverse kinematics, actuator sizing, servo inertial loads, tail-wags-dog limits, and controllability.
2. **Sim folder** acts as the digital twin: nonlinear dynamics, disturbances, cascaded controllers, classical analysis tools, mission simulations, and Monte Carlo robustness studies.

**Control architecture intuition.**
- Outer position loop converts lateral position errors into small pitch/yaw commands.
- Attitude loop converts desired attitudes into gimbal deflections and thrust magnitude, while compensating for tilt-induced loss of vertical thrust.
- Roll/torque loop keeps roll rate near zero by asking the throttle mixer for differential torque `M_c`.
- Plant integrates those commands; disturbances inject winds, impulses, or noise so robustness can be assessed.

**Mathematical themes.**
- Rigid-body dynamics with thrust-vector coupling.
- Linearization for controllability and frequency-domain analysis.
- Nonlinear time-domain simulation for mission validation.
- Classical loop-shaping (Bode, Nyquist, root locus) plus system identification to keep bandwidth hierarchy healthy.
- Geometric studies confirming the mechanical system can realize the control commands.

Taken together, the `Design` and `Sim` folders implement a full workflow: prove the mechanical concept, size actuators, design/tune controllers, analyze margins, and verify nominal plus disturbed performance before flight.
