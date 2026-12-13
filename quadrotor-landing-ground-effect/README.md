# Quadrotor Landing with Ground Effect

A controller that brings a quadrotor down from 1–2 m and holds it in a steady hover 1 mm above the ground, without hitting it.

## Model

Only vertical motion is modeled. Near the ground, the rotors push against the surface and get extra lift, so thrust is amplified by a height-dependent factor:

```
m z'' = -m g + (1 + F_G(z)) T,      F_G(z) = c1 / (z^2 + c2)
```

- `z` is height, `T` is thrust
- m = 1 kg, g = 9.81 m/s², c1 = 0.00831, c2 = 0.00615
- Thrust is limited to 0 ≤ T ≤ 20 N
- Each run starts at a random height between 1 and 2 m and a random vertical velocity between −4 and 4 m/s
- A run fails if the quadrotor reaches z < 0 at any point in the 10 s simulation

## Design

The target hover height is z0 = 0.001 m. The thrust that holds the quadrotor still there is

```
T0 = m g / (1 + F_G(z0))  ≈  4.17 N
```

Around that point, the controller adds a correction based on height error and vertical velocity:

```
T = T0 - k1 (z - z0) - k2 z'
```

The command is then clamped to the thrust limits.

## Results

Each gain pair was tested on 100 random starting conditions. "Time to target" is the first time the height comes within ±10% of z0 (±0.1 mm).

| k1 | k2 | Success rate | Avg. time to target |
|---|---|---|---|
| 15 | 10 | 100% | 4.35 s |
| 20 | 10 | 100% | 3.38 s |
| 30 | 10 | 100% | 2.28 s |
| 30 | 9 | 90% | 1.33 s |
| 30 | 8.995 | 95% | 1.40 s |
| 30 | 8 | 0% | — |

The pattern is a trade-off between speed and safety. With k2 = 10, every landing succeeds. Lowering k2 toward 9 makes the approach faster but leaves less margin, and some runs hit the ground. At k2 = 8.6 or lower, nearly every run crashes (the report's full table covers 20 gain pairs).

The controller in `src` uses k1 = 30 and k2 = 8.995, the fastest setting tested. For reliability, k1 = 30 and k2 = 10 is the better choice. A later re-run of 1,000 trials at k1 = 30, k2 = 8.995 gave a 92.8% success rate, consistent with the 95% above.

## Limitations

- The controller assumes the mass is exactly 1 kg. The simulator can randomize the true mass (`'perturbmodel', true`). With no integral action, a heavier quadrotor settles below the target and hits the ground, and a lighter one hovers too high.
- No sensor noise or wind is modeled.

## Files

- `src/simulate_quadrotor_landing.m`: simulation environment (provided by the course)
- `src/quadrotor_pd_controller.m`: landing controller
- `src/evaluate_quadrotor_controller.m`: runs 100 random trials and reports the success rate and average time to target
- `reports/quadrotor_landing_ground_effect_report.pdf`: project report

## How to run

From the `src` folder in MATLAB:

```matlab
% One simulation with animation
simulate_quadrotor_landing('quadrotor_pd_controller')

% 100 random trials: success rate and average time to target
evaluate_quadrotor_controller
```

To try other gains, change `data.k1` and `data.k2` in `quadrotor_pd_controller.m`.
