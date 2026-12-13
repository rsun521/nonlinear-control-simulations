# LQR Control and State Estimation for a Self-Balancing Robot

An observer-based LQR controller that keeps a two-wheeled robot upright while it drives along a randomly generated road.

## Model

The robot is an inverted pendulum on two independently driven wheels. The controller works with six states:

| State | Meaning | Measured? |
|---|---|---|
| φ | body tilt angle | yes |
| φ' | tilt rate | **no** |
| v | forward speed | yes |
| w | turning rate | yes |
| e_lateral | sideways distance from the road centerline | yes |
| e_heading | heading relative to the road direction | yes |

The inputs are the right and left wheel torques, each limited to ±5 N·m. The simulator derives the tilt, speed and turning dynamics symbolically. I added the road-error dynamics:

```
e_lateral' = -v sin(e_heading)
e_heading' = w - (road turning rate)
```

## Roads

`generate_road.m` builds a random 120 m road, 3 m wide, from straight pieces and arcs with radii between 1.8 m and 6 m. A run ends in a crash if the robot leaves the road (|e_lateral| > 1.5 m) or tips far enough to drop its payload. It ends in success when the robot reaches the end of the road.

## Design

**Linearization.** The operating point is driving straight at 6.1 m/s, upright, with zero torque. I computed the Jacobians of the six-state model with respect to the state and the torques, and evaluated them there.

**LQR.** The feedback gain comes from `lqr` with

```
Q = diag(200, 100, 15, 5, 120, 120)     % φ, φ', v, w, e_lateral, e_heading
R = diag(1, 1)
```

Tilt has the largest weight, so staying upright comes first. Lateral and heading errors come next.

**Observer.** Tilt rate is not measured, so a Luenberger observer estimates the full state from the five measured outputs. Its poles are at −8 to −13, faster than the controller. The observer runs at the simulator's 50 Hz rate and is updated with forward Euler. It is fed the torque actually applied, after saturation.

**Control law.**

```
u = u_e - K (x_hat - x_e),   clamped to ±5 N·m
```

## Results

- Starting from rest, the robot speeds up to 6.1 m/s in about 4 seconds and stays balanced.
- In a test on five randomly generated roads, it finished three. On the other two it ran off the road, once within the first 4 seconds.

## Limitations

- The controller is linearized for a straight road and does not use the road curvature that the simulator provides (`sensors.r_road`). Curves therefore act as a disturbance, and lateral error builds up on them. On the tightest arcs (1.8 m radius at 6.1 m/s), the robot needs to turn at about 3.4 rad/s, which is far from the straight-road operating point.
- A simple curvature feedforward (setting the reference turning rate to v / r_road) rescued one of the failed roads but caused a crash on another, so it is not a drop-in fix. Using curvature well probably requires re-linearizing for turning, or scheduling the gains on curvature.

## Files

- `src/simulate_self_balancing_robot.m`: simulation environment (provided by the course)
- `src/lqr_observer_controller.m`: observer-based LQR controller
- `src/generate_road.m`: random road generator (provided by the course; saves `road.mat`)

## How to run

From the `src` folder in MATLAB:

```matlab
generate_road('seed', 1)        % creates road.mat
simulate_self_balancing_robot('lqr_observer_controller')
```

The first run derives the equations of motion symbolically and caches them in `Project05_EOMs.mat`. Use a different seed to get a different road.
