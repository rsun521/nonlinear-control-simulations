# Nonlinear Control Simulations

Four MATLAB projects from Math 301 (linear control systems) at Vassar College, Fall 2025. Each one takes a nonlinear mechanical system, linearizes it around an operating point, designs a controller with linear state-space methods, and then tests that controller on the full nonlinear model in simulation.

| Project | System | Control method | Main result |
|---|---|---|---|
| [Quadrotor landing](quadrotor-landing-ground-effect) | Vertical quadrotor dynamics with ground effect | PD state feedback around hover | Hovers 1 mm above the ground; 100% success over 100 random starts with moderate gains |
| [Spacecraft attitude control](spacecraft-attitude-control) | Rigid-body rotation with torque on two axes | Controllability analysis, pole placement | Stabilizes spin about the two controllable axes |
| [Robot arm reference tracking](robot-arm-reference-tracking) | Two-link arm with one motor | Pole placement, feedforward, integral action | Second joint follows a ±π/4 step reference |
| [LQR self-balancing robot](lqr-self-balancing-robot) | Two-wheeled balancing robot on a curved road | Infinite-horizon LQR with a state observer | Balances and drives at 6.1 m/s; finished 3 of 5 random test roads |

## Methods used

- Linearization with Jacobians about an equilibrium state and input
- Controllability analysis
- Pole placement (`place`)
- Infinite-horizon LQR (`lqr`)
- Luenberger observer for unmeasured states
- Reference tracking with feedforward gain and integral action
- Actuator saturation and anti-windup
- Nonlinear simulation with `ode45`

## Repository layout

```
nonlinear-control-simulations/
├── quadrotor-landing-ground-effect/
│   ├── src/        simulator, controller, 100-trial evaluation script
│   └── reports/    project report (PDF)
├── spacecraft-attitude-control/
│   ├── src/        simulator, controller, analysis and report script
│   └── reports/
├── robot-arm-reference-tracking/
│   ├── src/        simulator, controller
│   └── reports/
└── lqr-self-balancing-robot/
    └── src/        simulator, controller, road generator
```

Each project folder has its own README with the model, the design, the results, and the known limitations.

## Requirements

- MATLAB
- Control System Toolbox (`place`, `ctrb`, `lqr`)
- Symbolic Math Toolbox (robot arm and self-balancing robot, which derive their equations of motion symbolically)

## Running a project

Open MATLAB in the project's `src` folder and call the simulator with the name of the controller file. For example:

```matlab
cd quadrotor-landing-ground-effect/src
simulate_quadrotor_landing('quadrotor_pd_controller')
```

Each project README lists the exact commands. Press `q` in the figure window to stop a simulation early.

## What I wrote

The simulation environments (`simulate_*.m` and `generate_road.m`) were provided as part of the course. I wrote the controllers, the analysis and evaluation scripts, and the reports.

## Author

Ruize Sun  
B.A. Applied Mathematics & Physics, Vassar College  
