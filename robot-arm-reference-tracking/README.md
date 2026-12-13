# Robot Arm Reference Tracking with Integral Action

A controller that makes the second joint of a two-link robot arm follow a reference angle, even though only the first joint has a motor.

## Model

The arm has two rotating links. Only joint 1 is driven; joint 2 moves only through the coupling between the links and gravity. The dynamics have the standard form

```
M(q) q'' + C(q, q') q' + N(q, q') = [tau1; 0]
```

- `q = [q1; q2]` are the joint angles
- `M` is the mass matrix, `C` holds the Coriolis and centrifugal terms, `N` holds gravity and viscous friction
- The motor torque is limited to |tau1| ≤ 100 N·m

The simulator derives `M`, `C` and `N` symbolically from the link geometry.

## Design

The state is x = [q1, q2, q1', q2']. I linearized the dynamics about x = 0 with zero torque. This equilibrium is unstable without control (one open-loop eigenvalue is about +2.76), but the linearization is fully controllable (rank 4).

The control law is

```
tau1 = -K x + k_ref r - k_int ∫ (q2 - r) dt
```

- **K** places the closed-loop poles at −1, −3, −4 and −20 (`place`).
- **k_ref** = −1 / (C (A − BK)⁻¹ B), with C = [0 1 0 0], so that the linear model settles exactly at q2 = r.
- **k_int** = −0.4 adds integral action, to remove the error the linear feedforward leaves on the nonlinear arm.
- **Anti-windup:** the integrator stops accumulating whenever the command would exceed the torque limit.

## Reference

A piecewise-constant reference tests holding positions on both sides:

| Time | r(t) |
|---|---|
| t < 5 s | 0 |
| 5–15 s | π/4 |
| 15–25 s | −π/4 |
| 25–35 s | π/4 |
| t ≥ 35 s | 0 |

## Results

- **Without integral action (k_int = 0):** q2 follows the timing and direction of every step but settles short of ±π/4, by about 0.047 rad (2.7°). The feedforward gain is exact only for the linear model, and at ±π/4 the nonlinear terms are no longer small.
- **With k_int = −0.4:** the gap shrinks over each hold. By the end of each 10 s hold it is 0.004–0.028 rad (0.2–1.6°). The integrator is slow (its closed-loop pole is near −0.02), so the error is still shrinking when the next step arrives rather than reaching zero.
- **Torque:** the peak command on this trajectory is about 48 N·m, below the 100 N·m limit, so the anti-windup logic does not activate here. It matters for larger steps.

A faster integrator could remove the remaining error. Simply raising k_int destabilized the arm in testing, so the integral gain should be designed together with K, by placing poles for the system with the integrator state added, rather than tuned by hand.

## Files

- `src/simulate_robot_arm_tracking.m`: simulation environment (provided by the course)
- `src/robot_arm_integral_controller.m`: tracking controller with integral action and anti-windup
- `reports/robot_arm_reference_tracking_report.pdf`: project report

## How to run

From the `src` folder in MATLAB:

```matlab
r = @(t) (t>=5 & t<15)*pi/4 - (t>=15 & t<25)*pi/4 + (t>=25 & t<35)*pi/4;
simulate_robot_arm_tracking('robot_arm_integral_controller', 'reference', r, 'tStop', 45)
```

The first run derives the equations of motion symbolically and caches them in `Project03_EOMs.mat`. Delete that file to regenerate them. To compare with no integral action, set `data.k_int = 0` in the controller.
