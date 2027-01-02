<div align="center">

[![English](assets/badges/lang-en.svg)](README.en.md)
[![한국어](assets/badges/lang-ko.svg)](README.md)
[![中文](assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Autonomous Driving Lab

本仓库用于亲手实现自动驾驶算法、开展实验，并系统整理数学推导与实验结果。

- **公式推导**：从问题定义到最终公式的完整推导过程
- **算法实现**：从零编写的核心算法代码
- **实验结果**：在相同车辆模型与场景下测得的对比结果
- **动画与交互式可视化**：每个主题配有动态示例，以及可实时调参的 **[交互式视图](https://j0hoon.github.io/autonomous-driving-lab/?lang=zh)**
- **代表论文**：每个主题精选 3 篇论文及推荐理由

> 基础、车辆模型、控制、规划、状态估计、强化学习、跟踪与预测、系统集成章节均已公开。初次阅读建议从 [Kinematic bicycle model（运动学自行车模型）](01_vehicle_models/01_kinematic_bicycle/README.zh.md) 开始，也可以直接查看 [5 种控制器综合对比](02_control/06_comparison/README.zh.md)、[5 种规划器综合对比](03_planning/06_comparison/README.zh.md) 和 [全栈集成](07_integration/01_full_stack/README.zh.md) 的结论。

![学习路线](assets/figures/learning_roadmap.svg)

## 目录结构

| 文件夹 | 内容 |
| --- | --- |
| `00_foundations/` | 坐标变换、Frenet 坐标系、优化基础 |
| `01_vehicle_models/` | 运动学/动力学自行车模型、轮胎模型 |
| `02_control/` | 路径跟踪与车辆控制 |
| `03_planning/` | 路径与轨迹规划 |
| `04_estimation/` | 状态估计与定位 |
| `05_learning/` | 基于强化学习的驾驶控制 |
| `06_prediction/` | 周围车辆的跟踪与预测 |
| `07_integration/` | 估计、预测、规划与控制的全栈集成 |
| `adlab/` | 公共车辆模型、测试场景与评估指标 |
| `docs/` | 浏览器端交互式可视化工具 |

章节目录会在开始对应主题时逐步添加。进度规划见 [PLAN.md](PLAN.md)，编写规范见 [docs/STYLE.md](docs/STYLE.md)。

## 学习路线图

- **00 Foundations（基础）**
  - [x] [坐标变换与 Frenet 坐标系](00_foundations/01_frenet/README.zh.md)
  - [x] [最小二乘与 QP](00_foundations/02_least_squares_qp/README.zh.md)（QP: Quadratic Programming，二次规划）
- **01 Vehicle Models（车辆模型）**
  - [x] [Kinematic bicycle model（运动学自行车模型）](01_vehicle_models/01_kinematic_bicycle/README.zh.md)
  - [x] [Dynamic bicycle model 与轮胎模型](01_vehicle_models/02_dynamic_bicycle/README.zh.md)
- **02 Control（控制）**
  - [x] [PID](02_control/01_pid/README.zh.md)：Proportional-Integral-Derivative，比例-积分-微分控制
  - [x] [Pure Pursuit（纯追踪）](02_control/02_pure_pursuit/README.zh.md)
  - [x] [Stanley](02_control/03_stanley/README.zh.md)
  - [x] [LQR](02_control/04_lqr/README.zh.md)：Linear Quadratic Regulator，线性二次调节器
  - [x] [MPC](02_control/05_mpc/README.zh.md)：Model Predictive Control，模型预测控制
  - [x] [控制器综合对比](02_control/06_comparison/README.zh.md)
  - [x] [安全滤波器](02_control/07_safety_filter/README.zh.md)：CBF（Control Barrier Function，控制障碍函数）与 RSS（Responsibility-Sensitive Safety，责任敏感安全）
- **03 Planning（规划）**
  - [x] [A\*](03_planning/01_astar/README.zh.md)
  - [x] [Hybrid A\*](03_planning/02_hybrid_astar/README.zh.md)
  - [x] [RRT 与 RRT\*](03_planning/03_rrt_star/README.zh.md)：Rapidly-exploring Random Tree，快速探索随机树
  - [x] [Frenet Lattice Planner](03_planning/04_frenet_lattice/README.zh.md)
  - [x] [基于优化的路径规划](03_planning/05_path_optimization/README.zh.md)
  - [x] [规划器综合对比](03_planning/06_comparison/README.zh.md)
  - [x] [ST 图速度规划](03_planning/07_speed_planning/README.zh.md)：Station-Time，沿路径里程与时间
- **04 Estimation（状态估计）**
  - [x] [Kalman Filter（卡尔曼滤波）](04_estimation/01_kalman_filter/README.zh.md)
  - [x] [EKF 与 UKF](04_estimation/02_ekf_ukf/README.zh.md)：Extended Kalman Filter（扩展卡尔曼滤波）/ Unscented Kalman Filter（无迹卡尔曼滤波）
  - [x] [Particle Filter（粒子滤波）](04_estimation/03_particle_filter/README.zh.md)
  - [x] [ESKF](04_estimation/04_eskf/README.zh.md)：Error-State Kalman Filter，误差状态卡尔曼滤波
- **05 Learning（强化学习）**
  - [x] [DQN](05_learning/01_dqn/README.zh.md)：Deep Q-Network
  - [x] [PPO](05_learning/02_ppo/README.zh.md)：Proximal Policy Optimization
  - [x] [SAC](05_learning/03_sac/README.zh.md)：Soft Actor-Critic
  - [x] [与 LQR、MPC 的对比](05_learning/02_ppo/README.zh.md#6-实验)
- **06 Prediction（跟踪与预测）**
  - [x] [IMM 跟踪与短期预测](06_prediction/01_imm/README.zh.md)：Interacting Multiple Model，交互多模型
  - [x] [IDM 与 MOBIL](06_prediction/02_idm_mobil/README.zh.md)：Intelligent Driver Model（智能驾驶员模型）/ Minimizing Overall Braking Induced by Lane changes（最小化换道引起的整体制动）
- **07 Integration（系统集成）**
  - [x] [全栈集成驾驶](07_integration/01_full_stack/README.zh.md)：逐个去掉模块，测量估计误差最终流向何处

## 公共车辆模型

默认模型是以车辆后轴中心为参考点的运动学自行车模型（kinematic bicycle model）。

$$
\begin{aligned}
\dot{x} &= v \cos\theta \\
\dot{y} &= v \sin\theta \\
\dot{\theta} &= \frac{v}{L} \tan\delta \\
\dot{v} &= a
\end{aligned}
$$

![Kinematic bicycle model](assets/figures/kinematic_bicycle.svg)

| 符号 | 含义 |
| --- | --- |
| $x, y$ | 后轴中心位置 |
| $\theta$ | 车辆航向角 |
| $v$ | 纵向速度 |
| $L$ | 轴距 |
| $\delta$ | 前轮转向角（控制输入） |
| $a$ | 纵向加速度（控制输入） |

## 评估指标

| 指标 | 说明 |
| --- | --- |
| 跟踪误差 | 横向误差与航向角误差的 RMS（Root Mean Square，均方根）及最大值 |
| 碰撞率 | 所有测试场景中发生碰撞的比例 |
| 乘坐舒适性 | 加速度、加加速度（jerk）与转向变化率 |
| 计算时间 | 每个控制周期的平均及最大计算耗时 |

## 参考仓库

### 理论与实现

- [Algorithms for Automated Driving](https://github.com/thomasfermi/Algorithms-for-Automated-Driving)：涵盖车道线检测、控制、相机标定的在线教材与 CARLA 实验
- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)：卡尔曼滤波 Jupyter 电子书
- [SLAM in Autonomous Driving](https://github.com/gaoxiang12/slam_in_autonomous_driving)：《自动驾驶中的 SLAM 技术》ESKF 与激光 SLAM C++ 代码
- [chhRobotics](https://github.com/CHH3213/chhRobotics)：车辆模型、坐标变换、规划与控制（Python）
- [MPCC](https://github.com/alexliniger/MPCC)：面向无人赛车的模型预测轮廓控制（Model Predictive Contouring Control）

### 算法实现合集

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)：机器人算法示例与教程
- [CppRobotics](https://github.com/onlytailei/CppRobotics)：PythonRobotics 的 C++ 实现
- [MotionPlanning](https://github.com/zhm-real/MotionPlanning)：自动驾驶路径规划与跟踪
- [PathPlanning](https://github.com/zhm-real/PathPlanning)：基于搜索与采样的路径规划
- [Motion Planning for Autonomous Driving with MPC](https://github.com/TGoldC/Motion-Planning-for-Autonomous-Driving-with-MPC)：基于 CommonRoad 的 MPC
- [ros_motion_planning](https://github.com/ai-winter/ros_motion_planning)：ROS C++ 规划器集合
- [python_motion_planning](https://github.com/ai-winter/python_motion_planning)：路径规划、跟踪与轨迹优化（Python）
- [self-driving-car](https://github.com/ndrplz/self-driving-car)：Udacity 自动驾驶项目合集

### 强化学习

- [HighwayEnv](https://github.com/Farama-Foundation/HighwayEnv)：驾驶决策仿真环境
- [rl-agents](https://github.com/eleurent/rl-agents)：强化学习与规划智能体实现
- [Autonomous Driving in CARLA using Deep RL](https://github.com/idreesshaikh/Autonomous-Driving-in-Carla-using-Deep-Reinforcement-Learning)：基于 CARLA 的 PPO 驾驶

### 资料汇总

- [End-to-end Autonomous Driving](https://github.com/OpenDriveLab/End-to-end-Autonomous-Driving)：端到端自动驾驶资料
- [Awesome Autonomous Driving](https://github.com/autonomousdrivingkr/Awesome-Autonomous-Driving)：按领域整理的论文、数据集与课程

## 许可证

本仓库的代码与文档均遵循 [MIT 许可证](LICENSE)。
