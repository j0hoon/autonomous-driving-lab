<div align="center">

[![English](assets/badges/lang-en.svg)](README.en.md)
[![한국어](assets/badges/lang-ko.svg)](README.md)
[![中文](assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Autonomous Driving Lab

A repository for implementing autonomous driving algorithms from scratch, running experiments, and documenting the mathematical derivations and results.

- **Derivations**: Step-by-step math from problem formulation to final equations
- **Implementations**: Core algorithms written from scratch
- **Experimental Results**: Comparisons measured on the same vehicle model and scenarios
- **Animations & Viewer**: Animated examples for each topic, plus an interactive **[Viewer](https://j0hoon.github.io/autonomous-driving-lab/?lang=en)** to tweak parameters
- **Key Papers**: 3 representative papers per topic and why each was chosen

> Foundations, Vehicle Models, Control, Planning, Estimation, Learning, Prediction, and Integration chapters are all available. If you are new here, start with the [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.en.md), or jump straight to the conclusions in the [5-Controller Comparison](02_control/06_comparison/README.en.md), the [5-Planner Comparison](03_planning/06_comparison/README.en.md), and the [full stack](07_integration/01_full_stack/README.en.md).

![Learning Roadmap](assets/figures/learning_roadmap.svg)

## Structure

| Directory | Description |
| --- | --- |
| `00_foundations/` | Coordinate transforms, Frenet frame, optimization basics |
| `01_vehicle_models/` | Kinematic and dynamic bicycle models, tire models |
| `02_control/` | Path tracking and vehicle control |
| `03_planning/` | Path and trajectory planning |
| `04_estimation/` | State estimation and localization |
| `05_learning/` | Reinforcement learning-based driving |
| `06_prediction/` | Tracking and prediction of other vehicles |
| `07_integration/` | Full-stack integration of estimation, prediction, planning, and control |
| `adlab/` | Shared vehicle models, scenarios, and evaluation metrics |
| `docs/` | Browser-based interactive viewer |

Chapter directories are added as each topic begins. See [PLAN.md](PLAN.md) for the roadmap and [docs/STYLE.md](docs/STYLE.md) for writing guidelines.

## Roadmap

- **00 Foundations**
  - [x] [Coordinate Transforms and Frenet Frame](00_foundations/01_frenet/README.en.md)
  - [x] [Least Squares and QP](00_foundations/02_least_squares_qp/README.en.md) (QP: Quadratic Programming)
- **01 Vehicle Models**
  - [x] [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.en.md)
  - [x] [Dynamic bicycle model and Tire Models](01_vehicle_models/02_dynamic_bicycle/README.en.md)
- **02 Control**
  - [x] [PID](02_control/01_pid/README.en.md): Proportional-Integral-Derivative
  - [x] [Pure Pursuit](02_control/02_pure_pursuit/README.en.md)
  - [x] [Stanley](02_control/03_stanley/README.en.md)
  - [x] [LQR](02_control/04_lqr/README.en.md): Linear Quadratic Regulator
  - [x] [MPC](02_control/05_mpc/README.en.md): Model Predictive Control
  - [x] [Controller Comparison](02_control/06_comparison/README.en.md)
  - [x] [Safety Filter](02_control/07_safety_filter/README.en.md): CBF (Control Barrier Function) and RSS (Responsibility-Sensitive Safety)
- **03 Planning**
  - [x] [A\*](03_planning/01_astar/README.en.md)
  - [x] [Hybrid A\*](03_planning/02_hybrid_astar/README.en.md)
  - [x] [RRT and RRT\*](03_planning/03_rrt_star/README.en.md): Rapidly-exploring Random Tree
  - [x] [Frenet Lattice Planner](03_planning/04_frenet_lattice/README.en.md)
  - [x] [Optimization-Based Path Planning](03_planning/05_path_optimization/README.en.md)
  - [x] [Planner Comparison](03_planning/06_comparison/README.en.md)
  - [x] [ST-Graph Speed Planning](03_planning/07_speed_planning/README.en.md): Station-Time
- **04 Estimation**
  - [x] [Kalman Filter](04_estimation/01_kalman_filter/README.en.md)
  - [x] [EKF and UKF](04_estimation/02_ekf_ukf/README.en.md): Extended Kalman Filter / Unscented Kalman Filter
  - [x] [Particle Filter](04_estimation/03_particle_filter/README.en.md)
  - [x] [ESKF](04_estimation/04_eskf/README.en.md): Error-State Kalman Filter
- **05 Learning**
  - [x] [DQN](05_learning/01_dqn/README.en.md): Deep Q-Network
  - [x] [PPO](05_learning/02_ppo/README.en.md): Proximal Policy Optimization
  - [x] [SAC](05_learning/03_sac/README.en.md): Soft Actor-Critic
  - [x] [Comparison with LQR and MPC](05_learning/02_ppo/README.en.md#6-experiments)
- **06 Prediction**
  - [x] [IMM Tracking and Short-Term Prediction](06_prediction/01_imm/README.en.md): Interacting Multiple Model
  - [x] [IDM and MOBIL](06_prediction/02_idm_mobil/README.en.md): Intelligent Driver Model / Minimizing Overall Braking Induced by Lane changes
- **07 Integration**
  - [x] [Full-Stack Integrated Driving](07_integration/01_full_stack/README.en.md): remove one part at a time and measure where estimation error ends up

## Common Vehicle Model

The baseline model is a rear-axle-referenced kinematic bicycle model.

$$
\begin{aligned}
\dot{x} &= v \cos\theta \\
\dot{y} &= v \sin\theta \\
\dot{\theta} &= \frac{v}{L} \tan\delta \\
\dot{v} &= a
\end{aligned}
$$

![Kinematic bicycle model](assets/figures/kinematic_bicycle.svg)

| Symbol | Meaning |
| --- | --- |
| $x, y$ | Position of the rear axle center |
| $\theta$ | Vehicle heading angle |
| $v$ | Longitudinal velocity |
| $L$ | Wheelbase |
| $\delta$ | Front wheel steering angle (control input) |
| $a$ | Longitudinal acceleration (control input) |

## Evaluation Metrics

| Metric | Description |
| --- | --- |
| Tracking Error | RMS (Root Mean Square) and maximum of lateral error and heading error |
| Collision Rate | Fraction of scenarios in which a collision occurred |
| Ride Comfort | Acceleration, jerk, and steering rate |
| Computation Time | Mean and maximum computation time per control step |

## Reference Repositories

### Theory & Implementation

- [Algorithms for Automated Driving](https://github.com/thomasfermi/Algorithms-for-Automated-Driving): Web book and CARLA labs covering lane detection, control, and camera calibration
- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python): Jupyter book on Kalman filters
- [SLAM in Autonomous Driving](https://github.com/gaoxiang12/slam_in_autonomous_driving): C++ code for the ESKF and LiDAR SLAM book
- [chhRobotics](https://github.com/CHH3213/chhRobotics): Vehicle models, coordinate transforms, planning, and control (Python)
- [MPCC](https://github.com/alexliniger/MPCC): Model Predictive Contouring Control for autonomous racing

### Algorithm Collections

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics): Robotics algorithm examples and textbook
- [CppRobotics](https://github.com/onlytailei/CppRobotics): C++ implementation of PythonRobotics
- [MotionPlanning](https://github.com/zhm-real/MotionPlanning): Autonomous driving path planning and tracking
- [PathPlanning](https://github.com/zhm-real/PathPlanning): Search- and sampling-based path planning
- [Motion Planning for Autonomous Driving with MPC](https://github.com/TGoldC/Motion-Planning-for-Autonomous-Driving-with-MPC): CommonRoad-based MPC
- [ros_motion_planning](https://github.com/ai-winter/ros_motion_planning): ROS C++ planners
- [python_motion_planning](https://github.com/ai-winter/python_motion_planning): Path planning, tracking, and trajectory optimization (Python)
- [self-driving-car](https://github.com/ndrplz/self-driving-car): Collection of Udacity self-driving car projects

### Reinforcement Learning

- [HighwayEnv](https://github.com/Farama-Foundation/HighwayEnv): Driving decision-making environments
- [rl-agents](https://github.com/eleurent/rl-agents): Implementations of reinforcement learning and planning agents
- [Autonomous Driving in CARLA using Deep RL](https://github.com/idreesshaikh/Autonomous-Driving-in-Carla-using-Deep-Reinforcement-Learning): CARLA-based PPO driving

### Curated Lists

- [End-to-end Autonomous Driving](https://github.com/OpenDriveLab/End-to-end-Autonomous-Driving): End-to-end autonomous driving resources
- [Awesome Autonomous Driving](https://github.com/autonomousdrivingkr/Awesome-Autonomous-Driving): Papers, datasets, and courses by topic

## License

The code and documentation in this repository are licensed under the [MIT License](LICENSE).
