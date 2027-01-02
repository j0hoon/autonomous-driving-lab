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
<sub>全栈系统在 CARLA（Car Learning to Act，自动驾驶模拟器）市区行驶，3 倍速。8 次行驶中没有碰撞，也没有偏离车道。<a href="08_carla/07_integration/01_full_stack/README.zh.md">详情</a></sub>
</p>

<!-- hero:end -->

本仓库用于亲手实现自动驾驶算法、开展实验，并系统整理数学推导与实验结果。

- **公式推导**：从问题定义到最终公式的完整推导过程
- **算法实现**：从零编写的核心算法代码
- **实验结果**：在相同车辆模型与场景下测得的对比结果
- **动画与交互式可视化**：每个主题配有动态示例，以及可实时调参的 **[交互式视图](https://j0hoon.github.io/autonomous-driving-lab/?lang=zh)**
- **代表论文**：每个主题精选 3 篇论文及推荐理由

> 基础、车辆模型、控制、规划、状态估计、强化学习、跟踪与预测、系统集成章节均已公开。初次阅读建议从 [Kinematic bicycle model（运动学自行车模型）](01_vehicle_models/01_kinematic_bicycle/README.zh.md) 开始，也可以直接查看 [5 种控制器综合对比](02_control/06_comparison/README.zh.md)、[5 种规划器综合对比](03_planning/06_comparison/README.zh.md) 和 [全栈集成](07_integration/01_full_stack/README.zh.md) 的结论。

<!-- gallery:start -->
## 一览

同一组中的所有方法都求解**同样的情形**。点击名称可查看公式推导与实现，点击 CARLA 可查看同一方法在模拟器城市中的实验。前四组的动画和数字由 [gallery/run.py](gallery/run.py) 生成。

### 路径搜索：绕过两堵墙到达目标

起点、目标和车辆都相同。浅蓝色是搜索过的地方，虚线是规划的路径，蓝线是车辆实际走过的轨迹。车辆碰到墙时会变红。

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/astar.gif" width="100%"><br><b><a href="03_planning/01_astar/README.zh.md">A&#42;</a></b> · <a href="08_carla/03_planning/01_astar/README.zh.md">CARLA</a><br>长度 87.9 m · 最大横向误差 1.92 m · <b>撞墙</b></td>
<td width="50%" align="center"><img src="gallery/results/hybrid_astar.gif" width="100%"><br><b><a href="03_planning/02_hybrid_astar/README.zh.md">Hybrid A&#42;</a></b> · <a href="08_carla/03_planning/02_hybrid_astar/README.zh.md">CARLA</a><br>长度 85.4 m · 最大横向误差 0.28 m · 余量 0.59 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/rrt.gif" width="100%"><br><b><a href="03_planning/03_rrt_star/README.zh.md">RRT</a></b> · <a href="08_carla/03_planning/03_rrt_star/README.zh.md">CARLA</a><br>长度 114.5 m · 最大横向误差 4.72 m · <b>撞墙</b></td>
<td width="50%" align="center"><img src="gallery/results/rrt_star.gif" width="100%"><br><b><a href="03_planning/03_rrt_star/README.zh.md">RRT&#42;</a></b> · <a href="08_carla/03_planning/03_rrt_star/README.zh.md">CARLA</a><br>长度 84.5 m · 最大横向误差 0.43 m · 余量 1.02 m</td>
</tr>
</table>

### 道路避障：3 个障碍物，10 m/s

浅蓝色是参与比较的候选轨迹。两种方法都无碰撞通过。

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/lattice.gif" width="100%"><br><b><a href="03_planning/04_frenet_lattice/README.zh.md">Frenet Lattice</a></b> · <a href="08_carla/03_planning/04_frenet_lattice/README.zh.md">CARLA</a><br>长度 180.7 m · 最大横向误差 6 cm · 余量 0.28 m</td>
<td width="50%" align="center"><img src="gallery/results/path_qp.gif" width="100%"><br><b><a href="03_planning/05_path_optimization/README.zh.md">Path QP</a></b> · <a href="08_carla/03_planning/05_path_optimization/README.zh.md">CARLA</a><br>长度 179.9 m · 最大横向误差 12 cm · 余量 0.54 m</td>
</tr>
</table>

### 路径跟踪：弯曲道路，10 m/s，出发时偏离 1 m

5 种控制器和 3 种学习得到的策略。策略只在直道上学习，因此弯道所需的转向角由外部加入。误差是出发 3 秒之后横向误差的 RMS（Root Mean Square，均方根）。若偏离 3 m 出发，只有 PID 会偏离道路。

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/pid.gif" width="100%"><br><b><a href="02_control/01_pid/README.zh.md">PID</a></b> · <a href="08_carla/02_control/01_pid/README.zh.md">CARLA</a><br>误差 5.4 cm · 转向速度 12.8 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/pure_pursuit.gif" width="100%"><br><b><a href="02_control/02_pure_pursuit/README.zh.md">Pure Pursuit</a></b> · <a href="08_carla/02_control/02_pure_pursuit/README.zh.md">CARLA</a><br>误差 0.5 cm · 转向速度 3.8 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/stanley.gif" width="100%"><br><b><a href="02_control/03_stanley/README.zh.md">Stanley</a></b> · <a href="08_carla/02_control/03_stanley/README.zh.md">CARLA</a><br>误差 2.8 cm · 转向速度 4.9 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/lqr.gif" width="100%"><br><b><a href="02_control/04_lqr/README.zh.md">LQR</a></b> · <a href="08_carla/02_control/04_lqr/README.zh.md">CARLA</a><br>误差 1.1 cm · 转向速度 4.7 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/mpc.gif" width="100%"><br><b><a href="02_control/05_mpc/README.zh.md">MPC</a></b> · <a href="08_carla/02_control/05_mpc/README.zh.md">CARLA</a><br>误差 0.2 cm · 转向速度 4.5 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/dqn.gif" width="100%"><br><b><a href="05_learning/01_dqn/README.zh.md">DQN</a></b> · <a href="08_carla/05_learning/01_dqn/README.zh.md">CARLA</a><br>误差 22.6 cm · 转向速度 47.0 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/ppo.gif" width="100%"><br><b><a href="05_learning/02_ppo/README.zh.md">PPO</a></b> · <a href="08_carla/05_learning/02_ppo/README.zh.md">CARLA</a><br>误差 1.1 cm · 转向速度 4.2 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/sac.gif" width="100%"><br><b><a href="05_learning/03_sac/README.zh.md">SAC</a></b> · <a href="08_carla/05_learning/03_sac/README.zh.md">CARLA</a><br>误差 7.9 cm · 转向速度 2.7 deg/s</td>
</tr>
</table>

### 定位：同一条路行驶 30 秒

绿色车辆是真实位置，蓝线是估计，橙色圆是滤波器相信的范围。传感器不同，请在相同传感器之间比较。误差是最后 10 秒的位置误差，取 20 次不同噪声的中位数。

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/kalman.gif" width="100%"><br><b><a href="04_estimation/01_kalman_filter/README.zh.md">Kalman Filter</a></b> · <a href="08_carla/04_estimation/01_kalman_filter/README.zh.md">CARLA</a><br>每秒一次的 GNSS（Global Navigation Satellite System，全球导航卫星系统）<br>误差 1.42 m</td>
<td width="50%" align="center"><img src="gallery/results/eskf.gif" width="100%"><br><b><a href="04_estimation/04_eskf/README.zh.md">ESKF</a></b> · <a href="08_carla/04_estimation/04_eskf/README.zh.md">CARLA</a><br>相同的 GNSS + IMU（Inertial Measurement Unit，惯性测量单元）<br>误差 1.05 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/ekf.gif" width="100%"><br><b><a href="04_estimation/02_ekf_ukf/README.zh.md">EKF</a></b> · <a href="08_carla/04_estimation/02_ekf_ukf/README.zh.md">CARLA</a><br>到路标的距离和方位，起点约有 5 m 误差<br>误差 0.11 m</td>
<td width="50%" align="center"><img src="gallery/results/ukf.gif" width="100%"><br><b><a href="04_estimation/02_ekf_ukf/README.zh.md">UKF</a></b> · <a href="08_carla/04_estimation/02_ekf_ukf/README.zh.md">CARLA</a><br>到路标的距离和方位，起点约有 5 m 误差<br>误差 0.11 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/particle.gif" width="100%"><br><b><a href="04_estimation/03_particle_filter/README.zh.md">Particle Filter</a></b> · <a href="08_carla/04_estimation/03_particle_filter/README.zh.md">CARLA</a><br>只有到路标的距离，起点未知<br>误差 0.56 m · 20 次中找到 13 次</td>
</tr>
</table>

### 在 CARLA 的城市中

用物理引擎中的车辆和城市道路重新检验同样的方法。完整列表和发现见[第 08 章](08_carla/README.zh.md)。

<table>
<tr>
<td width="50%" align="center"><img src="08_carla/02_control/06_comparison/results/carla.gif" width="100%"><br><a href="08_carla/02_control/06_comparison/README.zh.md">弯道：第 02 章的 PID 与告知侧偏角后的 PID</a></td>
<td width="50%" align="center"><img src="08_carla/03_planning/02_hybrid_astar/results/carla.gif" width="100%"><br><a href="08_carla/03_planning/02_hybrid_astar/README.zh.md">用 Hybrid A&#42; 规划的倒车入库</a></td>
</tr>
<tr>
<td width="50%" align="center"><img src="08_carla/02_control/07_safety_filter/results/carla.gif" width="100%"><br><a href="08_carla/02_control/07_safety_filter/README.zh.md">安全滤波器：以 20 m/s 行驶时在卡车前停下</a></td>
<td width="50%" align="center"><img src="08_carla/04_estimation/03_particle_filter/results/carla.gif" width="100%"><br><a href="08_carla/04_estimation/03_particle_filter/README.zh.md">Particle Filter：不知道自己在城市的哪里就出发</a></td>
</tr>
</table>

### 其他主题

<table>
<tr>
<td width="50%" align="center"><img src="01_vehicle_models/02_dynamic_bicycle/results/animation.gif" width="100%"><br><b><a href="01_vehicle_models/02_dynamic_bicycle/README.zh.md">Dynamic Bicycle Model</a></b><br>轮胎打滑时，车辆的转弯半径大于运动学模型</td>
<td width="50%" align="center"><img src="02_control/07_safety_filter/results/animation.gif" width="100%"><br><b><a href="02_control/07_safety_filter/README.zh.md">CBF / RSS</a></b><br>只有知道制动距离的滤波器能在墙前停下</td>
</tr>
<tr>
<td width="50%" align="center"><img src="03_planning/07_speed_planning/results/animation.gif" width="100%"><br><b><a href="03_planning/07_speed_planning/README.zh.md">ST Graph</a></b><br>等待行人，然后跟在插入车辆后面</td>
<td width="50%" align="center"><img src="06_prediction/01_imm/results/animation.gif" width="100%"><br><b><a href="06_prediction/01_imm/README.zh.md">IMM</a></b><br>察觉对方车辆转弯并预测 2 秒之后</td>
</tr>
<tr>
<td width="50%" align="center"><img src="06_prediction/02_idm_mobil/results/animation.gif" width="100%"><br><b><a href="06_prediction/02_idm_mobil/README.zh.md">IDM / MOBIL</a></b><br>驾驶员的灵敏程度会制造或消除拥堵</td>
<td width="50%" align="center"><img src="07_integration/01_full_stack/results/animation.gif" width="100%"><br><b><a href="07_integration/01_full_stack/README.zh.md">Full stack</a></b><br>从估计到转向的完整闭环</td>
</tr>
</table>

<!-- gallery:end -->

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
| `08_carla/` | 在 CARLA（Car Learning to Act，自动驾驶模拟器）中重新检验同样的问题 |
| `gallery/` | 生成本页动画和数字的代码 |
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
- **08 CARLA**
  - [x] [在 CARLA 中重新检验全部 26 个主题](08_carla/README.zh.md)：换成物理引擎中的车辆和城市道路后，哪些结论不变，哪些改变以及原因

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
