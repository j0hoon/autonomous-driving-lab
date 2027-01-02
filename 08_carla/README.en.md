<div align="center">

[![English](../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../assets/badges/lang-ko.svg)](README.md)
[![中文](../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# CARLA Experiments

These are companion documents that re-test the same questions from Chapters 01 through 07 using the cities and vehicles of CARLA (Car Learning to Act, an autonomous driving simulator). Principles and mathematical derivations remain in the original documents; here, we check whether the original conclusions hold on a physics engine and city roads, and why they change when they do.

![The same question twice](../assets/figures/carla_pairs.svg)

The physical properties of the common vehicle used across all experiments are measured first in [CARLA Vehicle Measurement](00_vehicle_measurement/README.en.md).

## Chapter 01: Vehicle Models

| Topic | Original | CARLA Experiment | What We Learned in CARLA |
| --- | --- | --- | --- |
| Kinematic Bicycle Model | [Original](../01_vehicle_models/01_kinematic_bicycle/README.en.md) | [CARLA Experiment](01_vehicle_models/01_kinematic_bicycle/README.en.md) | Integration error is negligible at 0.1 mm. The no-slip assumption makes a 2 s prediction off by 0.28 m at 10 m/s |
| Dynamic Bicycle Model and Tires | [Original](../01_vehicle_models/02_dynamic_bicycle/README.en.md) | [CARLA Experiment](01_vehicle_models/02_dynamic_bicycle/README.en.md) | Even at 30 m/s, this car turns within 1.4% of the kinematic model. Instead, the body crabs at an angle, causing position drift |

## Chapter 02: Control

| Topic | Original | CARLA Experiment | What We Learned in CARLA |
| --- | --- | --- | --- |
| PID | [Original](../02_control/01_pid/README.en.md) | [CARLA Experiment](02_control/01_pid/README.en.md) | Without the derivative term, it oscillates here too. The required derivative gain grows with speed |
| Pure Pursuit | [Original](../02_control/02_pure_pursuit/README.en.md) | [CARLA Experiment](02_control/02_pure_pursuit/README.en.md) | The stability boundary is about half that of the original car. Starting far off-path requires looking farther ahead |
| Stanley | [Original](../02_control/03_stanley/README.en.md) | [CARLA Experiment](02_control/03_stanley/README.en.md) | Convergence time remains 2 s regardless of speed. On curves, the rear drifts outward rather than inward |
| LQR | [Original](../02_control/04_lqr/README.en.md) | [CARLA Experiment](02_control/04_lqr/README.en.md) | Even with curvature feedforward, 4–12 cm of error remains due to slip angle. Excessively high gains outpace the wheels and leave the road |
| MPC | [Original](../02_control/05_mpc/README.en.md) | [CARLA Experiment](02_control/05_mpc/README.en.md) | Looking 0.5 s ahead is sufficient. Only MPC that knows wheel limits completes a sudden 3.5 m lane shift |
| Controller Comparison | [Original](../02_control/06_comparison/README.en.md) | [CARLA Experiment](02_control/06_comparison/README.en.md) | Ported as-is, all five controllers drift outward on curves. Compensating for slip angle brings all five back to center |
| Safety Filter: CBF and RSS | [Original](../02_control/07_safety_filter/README.en.md) | [CARLA Experiment](02_control/07_safety_filter/README.en.md) | The Chapter 02 filter overshoots the wall by 2.8 m at 20 m/s. Adding delay and braking margin stops it 1.2 m short |

## Chapter 03: Planning

| Topic | Original | CARLA Experiment | What We Learned in CARLA |
| --- | --- | --- | --- |
| A\* | [Original](../03_planning/01_astar/README.en.md) | [CARLA Experiment](03_planning/01_astar/README.en.md) | Grid paths collide at corners. On roads, searching a lane graph keeps lateral error within 13 cm |
| Hybrid A\* | [Original](../03_planning/02_hybrid_astar/README.en.md) | [CARLA Experiment](03_planning/02_hybrid_astar/README.en.md) | Tracks the path with 0.29 m lateral error. Reverse parking only succeeds after fixing the final segment to connect in reverse |
| RRT and RRT\* | [Original](../03_planning/03_rrt_star/README.en.md) | [CARLA Experiment](03_planning/03_rrt_star/README.en.md) | RRT\* shortens paths to within 5–6% of the shortest. Driving raw jagged paths crashes 8 out of 10 times |
| Frenet Lattice Planner | [Original](../03_planning/04_frenet_lattice/README.en.md) | [CARLA Experiment](03_planning/04_frenet_lattice/README.en.md) | Starting steering ahead of time keeps lateral acceleration within 12% of the formula for lane changes of 3 s or longer |
| Optimization-Based Path Planning | [Original](../03_planning/05_path_optimization/README.en.md) | [CARLA Experiment](03_planning/05_path_optimization/README.en.md) | Picking the wrong side increases cost by 3.7x. Always choosing the smaller detour loses once obstacles are 14 m apart |
| Planner Comparison | [Original](../03_planning/06_comparison/README.en.md) | [CARLA Experiment](03_planning/06_comparison/README.en.md) | With original gains in a parking lot, A\* and RRT\* paths collide 13 out of 14 times. Hybrid A\* never collides |
| ST-Graph Speed Planning | [Original](../03_planning/07_speed_planning/README.en.md) | [CARLA Experiment](03_planning/07_speed_planning/README.en.md) | Following only planned accelerations overshoots the stop line by 0.9–5.8 m. Adding position and speed feedback stops within 7 cm |

## Chapter 04: Estimation

| Topic | Original | CARLA Experiment | What We Learned in CARLA |
| --- | --- | --- | --- |
| Kalman Filter | [Original](../04_estimation/01_kalman_filter/README.en.md) | [CARLA Experiment](04_estimation/01_kalman_filter/README.en.md) | Because acceleration persists for ~1.7 s, the filter is overconfident even with exact noise variance. Modeling the correlation time fixes it |
| EKF and UKF | [Original](../04_estimation/02_ekf_ukf/README.en.md) | [CARLA Experiment](04_estimation/02_ekf_ukf/README.en.md) | The more accurate the sensor, the sooner EKF breaks down. When the model is wrong, UKF fails just the same |
| Particle Filter | [Original](../04_estimation/03_particle_filter/README.en.md) | [CARLA Experiment](04_estimation/03_particle_filter/README.en.md) | Even with 12,800 particles, it localizes only 62% of the time. Softening the observation likelihood raises success to 84% without false confidence |
| ESKF | [Original](../04_estimation/04_eskf/README.en.md) | [CARLA Experiment](04_estimation/04_eskf/README.en.md) | Ignoring slope on hills drifts by 33 m in 15 s. During a 26 s GNSS outage it drifts 21 m, and the filter knows its own uncertainty |

## Chapter 05: Learning

| Topic | Original | CARLA Experiment | What We Learned in CARLA |
| --- | --- | --- | --- |
| DQN | [Original](../05_learning/01_dqn/README.en.md) | [CARLA Experiment](05_learning/01_dqn/README.en.md) | Coarse discrete steering angles drift 31 cm on curves. Adding curvature feedforward externally brings it down to 3 cm |
| PPO | [Original](../05_learning/02_ppo/README.en.md) | [CARLA Experiment](05_learning/02_ppo/README.en.md) | A policy trained on a straight road transfers directly. At large errors, its cost is 5% lower than LQR |
| SAC | [Original](../05_learning/03_sac/README.en.md) | [CARLA Experiment](05_learning/03_sac/README.en.md) | A policy trained for 5 minutes drives as well as one trained for 80 minutes. Most remaining error comes from reference-point mismatch |

## Chapter 06: Tracking and Prediction

| Topic | Original | CARLA Experiment | What We Learned in CARLA |
| --- | --- | --- | --- |
| IMM Tracking and Short-Term Prediction | [Original](../06_prediction/01_imm/README.en.md) | [CARLA Experiment](06_prediction/01_imm/README.en.md) | LiDAR measures visible surfaces rather than vehicle centers, biasing estimates by nearly 2 m. Fitting a bounding box to point shapes cuts it to a few cm |
| IDM and MOBIL | [Original](../06_prediction/02_idm_mobil/README.en.md) | [CARLA Experiment](06_prediction/02_idm_mobil/README.en.md) | Twelve sluggish drivers create phantom traffic jams on a roundabout. Even a 0.19 m/s² error in the pedal table makes that jam appear to vanish |

## Chapter 07: Integration

| Topic | Original | CARLA Experiment | What We Learned in CARLA |
| --- | --- | --- | --- |
| Full-Stack Integration | [Original](../07_integration/01_full_stack/README.en.md) | [CARLA Experiment](07_integration/01_full_stack/README.en.md) | Using Chapter 07 as-is departs the lane in all 8 drives. Adapting it to this vehicle stays in-lane on all 8 drives |

## Abbreviations

PID (Proportional-Integral-Derivative) · LQR (Linear Quadratic Regulator) · MPC (Model Predictive Control) · CBF (Control Barrier Function) · RSS (Responsibility-Sensitive Safety) · RRT (Rapidly-exploring Random Tree) · ST (Station-Time) · EKF (Extended Kalman Filter) · UKF (Unscented Kalman Filter) · ESKF (Error-State Kalman Filter) · GNSS (Global Navigation Satellite System) · DQN (Deep Q-Network) · PPO (Proximal Policy Optimization) · SAC (Soft Actor-Critic) · IMM (Interacting Multiple Model) · IDM (Intelligent Driver Model) · MOBIL (Minimizing Overall Braking Induced by Lane changes)
