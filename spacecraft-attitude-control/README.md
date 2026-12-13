# Spacecraft Attitude Control with Pole Placement

A state-feedback controller that holds a rigid spacecraft in a steady spin about a chosen axis, using torque on only two of its three axes.

## Model

The spacecraft is a 1 kg box measuring 1.5 m × 1.0 m × 0.2 m. Its principal moments of inertia are

```
J1 = 0.0867,   J2 = 0.1908,   J3 = 0.2708   (kg·m²)
```

J1 is the smallest because axis 1 runs along the 1.5 m side, so the mass sits closest to it. J3 is the largest because axis 3 runs along the 0.2 m side, so the mass is spread farthest from it.

Euler's equations give the angular velocity dynamics. Torque can be applied about axes 1 and 2, but not axis 3:

```
w1' = ((J2 - J3)/J1) w2 w3 + tau1/J1
w2' = ((J3 - J1)/J2) w3 w1 + tau2/J2
w3' = ((J1 - J2)/J3) w1 w2
```

Each torque is limited to |tau| ≤ 1 N·m.

## Analysis

Steady spin at 1 rad/s about any principal axis is an equilibrium with zero torque. I linearized the equations about each one and checked controllability:

| Equilibrium | Open-loop behavior | rank of controllability matrix | Controllable? |
|---|---|---|---|
| w = [1, 0, 0] (smallest inertia) | marginally stable (eigenvalues ±0.61i, 0) | 3 | Yes |
| w = [0, 1, 0] (middle inertia) | unstable (eigenvalue +0.60) | 3 | Yes |
| w = [0, 0, 1] (largest inertia) | marginally stable (eigenvalues ±0.94i, 0) | 2 | No |

The open-loop results match the classical intermediate-axis result: spin about the middle axis is unstable. Spin about axis 3 cannot be controlled, because w3 has no torque and its linearized dynamics do not couple back to the axes that do.

## Design

For the two controllable equilibria, the controller uses

```
tau = -K (w - w_e)
```

with K chosen by `place` so that the closed-loop poles are −2.5, −3.0 and −3.5. These are fairly slow poles, chosen to keep the torque within its limit for moderate errors. For w_e = [1, 0, 0], MATLAB gives

```
K = [ 0.2600   0.0098  -0.0766
      0.0009   1.1450  -4.1576 ]
```

If the reference spin changes during a run, the controller re-linearizes and re-places the poles.

## Results

- From small and moderate initial errors, the angular velocity converges to the target spin about either controllable axis, and the torques decay to zero.
- For larger initial errors, the torques saturate at ±1 N·m and the controller can lose the spin. The linear design only holds near the equilibrium.

## Limitations

- The simulator can add an unknown constant disturbance torque of up to ±0.5 N·m on each axis (`'disturbance', true`). This controller has no integral action, so it cannot cancel a constant disturbance. w1 settles away from the target, by roughly d1/K11, which can approach 2 rad/s. For some disturbance values the spacecraft leaves the region where the linear design works and starts tumbling. Adding an integrator on the angular-velocity error would address this.
- Only angular velocity is controlled, not orientation.

## Files

- `src/simulate_spacecraft_attitude.m`: simulation environment (provided by the course)
- `src/spacecraft_pole_placement_controller.m`: pole-placement controller
- `src/generate_spacecraft_report_results.m`: controllability analysis, gains, and the simulations used in the report
- `reports/spacecraft_attitude_control_report.pdf`: project report

## How to run

From the `src` folder in MATLAB:

```matlab
% Controllability analysis, gains, and the three report simulations
generate_spacecraft_report_results

% A single simulation about w_e = [1 0 0]
simulate_spacecraft_attitude('spacecraft_pole_placement_controller', ...
    'reference', @(t) [1 0 0], 'initcond', [0.8; 0.05; 0.02], 'vecplot', [0 0 1])
```
