<div align="center">

[![English](assets/badges/lang-en.svg)](README.en.md)
[![한국어](assets/badges/lang-ko.svg)](README.md)
[![中文](assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Autonomous Driving Lab

<!-- hero:start -->
<p align="center">
<img src="gallery/results/carla_drive.gif" width="720"><br>
<sub>The full stack driving downtown in CARLA (Car Learning to Act, a driving simulator), 3x speed. No collision and no lane departure in 8 drives. <a href="08_carla/07_integration/01_full_stack/README.en.md">Details</a></sub>
</p>

<!-- hero:end -->

A repository for implementing autonomous driving algorithms from scratch, running experiments, and documenting the mathematical derivations and results.

- **Derivations**: Step-by-step math from problem formulation to final equations
- **Implementations**: Core algorithms written from scratch
- **Experimental Results**: Comparisons measured on the same vehicle model and scenarios
- **Animations & Viewer**: Animated examples for each topic, plus an interactive **[Viewer](https://j0hoon.github.io/autonomous-driving-lab/?lang=en)** to tweak parameters
- **Key Papers**: 3 representative papers per topic and why each was chosen

> Foundations, Vehicle Models, Control, Planning, Estimation, Learning, Prediction, and Integration chapters are all available. If you are new here, start with the [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.en.md), or jump straight to the conclusions in the [5-Controller Comparison](02_control/06_comparison/README.en.md), the [5-Planner Comparison](03_planning/06_comparison/README.en.md), and the [full stack](07_integration/01_full_stack/README.en.md).

<!-- gallery:start -->
## At a Glance

Within a group, every method solves the **same situation**. The name leads to the derivation and the code; CARLA leads to the same method tested in the simulator's cities. [gallery/run.py](gallery/run.py) makes the animations and numbers of the first four groups.

### Path search: around two walls to the goal

Same start, goal and car. Light blue is what was searched, dashed is the plan, and the blue line is where the car really went. The car turns red when it touches a wall.

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/astar.gif" width="100%"><br><b><a href="03_planning/01_astar/README.en.md">A&#42;</a></b> · <a href="08_carla/03_planning/01_astar/README.en.md">CARLA</a><br>length 87.9 m · max lateral error 1.92 m · <b>hits a wall</b></td>
<td width="50%" align="center"><img src="gallery/results/hybrid_astar.gif" width="100%"><br><b><a href="03_planning/02_hybrid_astar/README.en.md">Hybrid A&#42;</a></b> · <a href="08_carla/03_planning/02_hybrid_astar/README.en.md">CARLA</a><br>length 85.4 m · max lateral error 0.28 m · clearance 0.59 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/rrt.gif" width="100%"><br><b><a href="03_planning/03_rrt_star/README.en.md">RRT</a></b> · <a href="08_carla/03_planning/03_rrt_star/README.en.md">CARLA</a><br>length 114.5 m · max lateral error 4.72 m · <b>hits a wall</b></td>
<td width="50%" align="center"><img src="gallery/results/rrt_star.gif" width="100%"><br><b><a href="03_planning/03_rrt_star/README.en.md">RRT&#42;</a></b> · <a href="08_carla/03_planning/03_rrt_star/README.en.md">CARLA</a><br>length 84.5 m · max lateral error 0.43 m · clearance 1.02 m</td>
</tr>
</table>

### Avoidance on a road: three obstacles at 10 m/s

Light blue shows the candidates. Both methods pass without touching anything.

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/lattice.gif" width="100%"><br><b><a href="03_planning/04_frenet_lattice/README.en.md">Frenet Lattice</a></b> · <a href="08_carla/03_planning/04_frenet_lattice/README.en.md">CARLA</a><br>length 180.7 m · max lateral error 6 cm · clearance 0.28 m</td>
<td width="50%" align="center"><img src="gallery/results/path_qp.gif" width="100%"><br><b><a href="03_planning/05_path_optimization/README.en.md">Path QP</a></b> · <a href="08_carla/03_planning/05_path_optimization/README.en.md">CARLA</a><br>length 179.9 m · max lateral error 12 cm · clearance 0.54 m</td>
</tr>
</table>

### Path tracking: a winding road at 10 m/s, starting 1 m off

Five controllers and three learned policies. The policies only learned on a straight road, so the steering angle a bend needs is added from outside. The error is the RMS (Root Mean Square) lateral error from 3 s after the start. When started 3 m off, only PID loses the road.

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/pid.gif" width="100%"><br><b><a href="02_control/01_pid/README.en.md">PID</a></b> · <a href="08_carla/02_control/01_pid/README.en.md">CARLA</a><br>error 5.4 cm · steering rate 12.8 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/pure_pursuit.gif" width="100%"><br><b><a href="02_control/02_pure_pursuit/README.en.md">Pure Pursuit</a></b> · <a href="08_carla/02_control/02_pure_pursuit/README.en.md">CARLA</a><br>error 0.5 cm · steering rate 3.8 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/stanley.gif" width="100%"><br><b><a href="02_control/03_stanley/README.en.md">Stanley</a></b> · <a href="08_carla/02_control/03_stanley/README.en.md">CARLA</a><br>error 2.8 cm · steering rate 4.9 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/lqr.gif" width="100%"><br><b><a href="02_control/04_lqr/README.en.md">LQR</a></b> · <a href="08_carla/02_control/04_lqr/README.en.md">CARLA</a><br>error 1.1 cm · steering rate 4.7 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/mpc.gif" width="100%"><br><b><a href="02_control/05_mpc/README.en.md">MPC</a></b> · <a href="08_carla/02_control/05_mpc/README.en.md">CARLA</a><br>error 0.2 cm · steering rate 4.5 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/dqn.gif" width="100%"><br><b><a href="05_learning/01_dqn/README.en.md">DQN</a></b> · <a href="08_carla/05_learning/01_dqn/README.en.md">CARLA</a><br>error 22.6 cm · steering rate 47.0 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/ppo.gif" width="100%"><br><b><a href="05_learning/02_ppo/README.en.md">PPO</a></b> · <a href="08_carla/05_learning/02_ppo/README.en.md">CARLA</a><br>error 1.1 cm · steering rate 4.2 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/sac.gif" width="100%"><br><b><a href="05_learning/03_sac/README.en.md">SAC</a></b> · <a href="08_carla/05_learning/03_sac/README.en.md">CARLA</a><br>error 7.9 cm · steering rate 2.7 deg/s</td>
</tr>
</table>

### Localization: the same 30 s drive

The green car is the real position, blue the estimate, and the orange circle what the filter believes. Sensors differ, so compare methods with the same sensor. The error is the position error over the last 10 s, median of 20 noise draws.

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/kalman.gif" width="100%"><br><b><a href="04_estimation/01_kalman_filter/README.en.md">Kalman Filter</a></b> · <a href="08_carla/04_estimation/01_kalman_filter/README.en.md">CARLA</a><br>GNSS (Global Navigation Satellite System) once per second<br>error 1.42 m</td>
<td width="50%" align="center"><img src="gallery/results/eskf.gif" width="100%"><br><b><a href="04_estimation/04_eskf/README.en.md">ESKF</a></b> · <a href="08_carla/04_estimation/04_eskf/README.en.md">CARLA</a><br>the same GNSS + IMU (Inertial Measurement Unit)<br>error 1.05 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/ekf.gif" width="100%"><br><b><a href="04_estimation/02_ekf_ukf/README.en.md">EKF</a></b> · <a href="08_carla/04_estimation/02_ekf_ukf/README.en.md">CARLA</a><br>range and bearing to landmarks, start about 5 m wrong<br>error 0.11 m</td>
<td width="50%" align="center"><img src="gallery/results/ukf.gif" width="100%"><br><b><a href="04_estimation/02_ekf_ukf/README.en.md">UKF</a></b> · <a href="08_carla/04_estimation/02_ekf_ukf/README.en.md">CARLA</a><br>range and bearing to landmarks, start about 5 m wrong<br>error 0.11 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/particle.gif" width="100%"><br><b><a href="04_estimation/03_particle_filter/README.en.md">Particle Filter</a></b> · <a href="08_carla/04_estimation/03_particle_filter/README.en.md">CARLA</a><br>ranges only, unknown start<br>error 0.56 m · found in 13 of 20</td>
</tr>
</table>

### In the cities of CARLA

The same methods tested again with a physics-engine car on city roads. [Chapter 08](08_carla/README.en.md) lists all of them and what changed.

<table>
<tr>
<td width="50%" align="center"><img src="08_carla/02_control/06_comparison/results/carla.gif" width="100%"><br><a href="08_carla/02_control/06_comparison/README.en.md">A bend: the PID of chapter 02, and the PID told about the slip angle</a></td>
<td width="50%" align="center"><img src="08_carla/03_planning/02_hybrid_astar/results/carla.gif" width="100%"><br><a href="08_carla/03_planning/02_hybrid_astar/README.en.md">Reverse parking planned by Hybrid A&#42;</a></td>
</tr>
<tr>
<td width="50%" align="center"><img src="08_carla/02_control/07_safety_filter/results/carla.gif" width="100%"><br><a href="08_carla/02_control/07_safety_filter/README.en.md">Safety filter: stopping for a truck at 20 m/s</a></td>
<td width="50%" align="center"><img src="08_carla/04_estimation/03_particle_filter/results/carla.gif" width="100%"><br><a href="08_carla/04_estimation/03_particle_filter/README.en.md">Particle Filter: starting anywhere in the city</a></td>
</tr>
</table>

### Other topics

<table>
<tr>
<td width="50%" align="center"><img src="01_vehicle_models/02_dynamic_bicycle/results/animation.gif" width="100%"><br><b><a href="01_vehicle_models/02_dynamic_bicycle/README.en.md">Dynamic Bicycle Model</a></b><br>With slipping tires the car turns wider than the kinematic model</td>
<td width="50%" align="center"><img src="02_control/07_safety_filter/results/animation.gif" width="100%"><br><b><a href="02_control/07_safety_filter/README.en.md">CBF / RSS</a></b><br>Only the filter that knows the braking distance stops before the wall</td>
</tr>
<tr>
<td width="50%" align="center"><img src="03_planning/07_speed_planning/results/animation.gif" width="100%"><br><b><a href="03_planning/07_speed_planning/README.en.md">ST Graph</a></b><br>Waits for a pedestrian, then follows the car that cuts in</td>
<td width="50%" align="center"><img src="06_prediction/01_imm/results/animation.gif" width="100%"><br><b><a href="06_prediction/01_imm/README.en.md">IMM</a></b><br>Notices that a car turns and predicts 2 s ahead</td>
</tr>
<tr>
<td width="50%" align="center"><img src="06_prediction/02_idm_mobil/results/animation.gif" width="100%"><br><b><a href="06_prediction/02_idm_mobil/README.en.md">IDM / MOBIL</a></b><br>How agile drivers are makes or dissolves a jam</td>
<td width="50%" align="center"><img src="07_integration/01_full_stack/results/animation.gif" width="100%"><br><b><a href="07_integration/01_full_stack/README.en.md">Full stack</a></b><br>From estimation to steering in one loop</td>
</tr>
</table>

<!-- gallery:end -->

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
| `08_carla/` | The same questions tested again in CARLA (Car Learning to Act, a driving simulator) |
| `gallery/` | Code that makes the animations and numbers of this page |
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
- **08 CARLA**
  - [x] [All 26 topics tested again in CARLA](08_carla/README.en.md): what stays the same with a physics-engine car on city roads, and why the rest changes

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
