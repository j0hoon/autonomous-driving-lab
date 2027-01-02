<div align="center">

[![English](../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../assets/badges/lang-ko.svg)](README.md)
[![中文](../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# CARLA 实验

本章节是第 01 章至第 07 章各主题的配套文档，在 CARLA（Car Learning to Act，自动驾驶模拟器）的城市道路与车辆上重新检验同样的问题。原理和公式推导保留在原文中，这里着重确认在物理引擎和真实城市道路上，原有结论是否依然成立；如果发生了变化，原因又是什么。

![两次检验同一个问题](../assets/figures/carla_pairs.svg)

所有实验共同使用的车辆物理特性，首先在 [CARLA 车辆测量](00_vehicle_measurement/README.zh.md) 中进行实测。

## 第 01 章 车辆模型

| 主题 | 原文 | CARLA 实验 | 在 CARLA 中的发现 |
| --- | --- | --- | --- |
| Kinematic Bicycle Model | [原文](../01_vehicle_models/01_kinematic_bicycle/README.zh.md) | [CARLA 实验](01_vehicle_models/01_kinematic_bicycle/README.zh.md) | 积分误差仅 0.1 mm，可以忽略。不打滑的假设导致在 10 m/s 下预测 2 秒后位置偏差达 0.28 m |
| 动态自行车模型与轮胎 | [原文](../01_vehicle_models/02_dynamic_bicycle/README.zh.md) | [CARLA 实验](01_vehicle_models/02_dynamic_bicycle/README.zh.md) | 这辆车即使在 30 m/s 下转向角速度也与运动学模型相差不到 1.4%。但车身会斜着行驶，导致位置偏移 |

## 第 02 章 控制

| 主题 | 原文 | CARLA 实验 | 在 CARLA 中的发现 |
| --- | --- | --- | --- |
| PID | [原文](../02_control/01_pid/README.zh.md) | [CARLA 实验](02_control/01_pid/README.zh.md) | 没有微分项在这里同样会振荡。所需的微分增益会随车速增大 |
| Pure Pursuit | [原文](../02_control/02_pure_pursuit/README.zh.md) | [CARLA 实验](02_control/02_pure_pursuit/README.zh.md) | 稳定边界大约只有原车的一半。出发偏离较大时必须看得更远 |
| Stanley | [原文](../02_control/03_stanley/README.zh.md) | [CARLA 实验](02_control/03_stanley/README.zh.md) | 收敛时间依然与速度无关，均为 2 秒。但在弯道上不是向内偏，而是向外甩出 |
| LQR | [原文](../02_control/04_lqr/README.zh.md) | [CARLA 实验](02_control/04_lqr/README.zh.md) | 即使加入了曲率前馈，侧偏角仍会留下 4~12 cm 误差。增益过大时车轮跟不上指令，会冲出道路 |
| MPC | [原文](../02_control/05_mpc/README.zh.md) | [CARLA 实验](02_control/05_mpc/README.zh.md) | 只需向前看 0.5 秒就足够。只有了解车轮极限的 MPC 能一次性完成 3.5 m 变道 |
| 控制器综合对比 | [原文](../02_control/06_comparison/README.zh.md) | [CARLA 实验](02_control/06_comparison/README.zh.md) | 直接照搬时，五种控制器在弯道上全都会向外偏移。告知侧偏角后全部回到车道中央 |
| 安全滤波器：CBF 与 RSS | [原文](../02_control/07_safety_filter/README.zh.md) | [CARLA 实验](02_control/07_safety_filter/README.zh.md) | 第 02 章的滤波器在 20 m/s 下会冲过墙体 2.8 m。加入延迟与制动余量后可在墙前 1.2 m 停下 |

## 第 03 章 规划

| 主题 | 原文 | CARLA 实验 | 在 CARLA 中的发现 |
| --- | --- | --- | --- |
| A\* | [原文](../03_planning/01_astar/README.zh.md) | [CARLA 实验](03_planning/01_astar/README.zh.md) | 栅格路径会在拐角处碰撞。在道路上搜索车道图可将横向误差控制在 13 cm 以内 |
| Hybrid A\* | [原文](../03_planning/02_hybrid_astar/README.zh.md) | [CARLA 实验](03_planning/02_hybrid_astar/README.zh.md) | 能以 0.29 m 横向误差跟踪路径。倒车入库必须修正为末段用倒车连接才能求解成功 |
| RRT 与 RRT\* | [原文](../03_planning/03_rrt_star/README.zh.md) | [CARLA 实验](03_planning/03_rrt_star/README.zh.md) | RRT\* 能将路径缩短到仅比最短路径长 5~6%。直接沿折线路径行驶 10 次中有 8 次发生碰撞 |
| Frenet Lattice Planner | [原文](../03_planning/04_frenet_lattice/README.zh.md) | [CARLA 实验](03_planning/04_frenet_lattice/README.zh.md) | 提前开始转向时，3 秒以上的变道横向加速度与公式误差在 12% 以内 |
| 基于优化的路径规划 | [原文](../03_planning/05_path_optimization/README.zh.md) | [CARLA 实验](03_planning/05_path_optimization/README.zh.md) | 选错绕行方向会导致代价高达 3.7 倍。每次都选绕行幅度更小一侧的策略在障碍物相距 14 m 时会落败 |
| 规划器综合对比 | [原文](../03_planning/06_comparison/README.zh.md) | [CARLA 实验](03_planning/06_comparison/README.zh.md) | 在停车场用原增益行驶时，A\* 和 RRT\* 的路径 14 次中有 13 次发生碰撞。Hybrid A\* 一次也没撞 |
| ST 图速度规划 | [原文](../03_planning/07_speed_planning/README.zh.md) | [CARLA 实验](03_planning/07_speed_planning/README.zh.md) | 仅按规划加速度执行会越过停止线 0.9~5.8 m。加入位置与速度反馈后可停在 7 cm 以内 |

## 第 04 章 状态估计

| 主题 | 原文 | CARLA 实验 | 在 CARLA 中的发现 |
| --- | --- | --- | --- |
| Kalman Filter | [原文](../04_estimation/01_kalman_filter/README.zh.md) | [CARLA 实验](04_estimation/01_kalman_filter/README.zh.md) | 由于加速度会持续约 1.7 秒，即使准确告知噪声大小，滤波器仍会过度自信。把持续时间纳入模型即可消除 |
| EKF 与 UKF | [原文](../04_estimation/02_ekf_ukf/README.zh.md) | [CARLA 实验](04_estimation/02_ekf_ukf/README.zh.md) | 传感器越精确，EKF 反而越早崩溃。模型出错时 UKF 也同样会出错 |
| Particle Filter | [原文](../04_estimation/03_particle_filter/README.zh.md) | [CARLA 实验](04_estimation/03_particle_filter/README.zh.md) | 即使使用 12800 个粒子也只有 62% 能找到正确位置。降低对观测证据的信任度后成功率升至 84%，且不会盲目确信错误位置 |
| ESKF | [原文](../04_estimation/04_eskf/README.zh.md) | [CARLA 实验](04_estimation/04_eskf/README.zh.md) | 在坡道上忽略倾角会在 15 秒内偏离 33 m。GNSS 中断 26 秒会偏离 21 m，但滤波器自身也知道误差达到了这个量级 |

## 第 05 章 强化学习

| 主题 | 原文 | CARLA 实验 | 在 CARLA 中的发现 |
| --- | --- | --- | --- |
| DQN | [原文](../05_learning/01_dqn/README.zh.md) | [CARLA 实验](05_learning/01_dqn/README.zh.md) | 转向角离散化过粗时在弯道会偏移 31 cm。从外部告知弯道曲率后降至 3 cm |
| PPO | [原文](../05_learning/02_ppo/README.zh.md) | [CARLA 实验](05_learning/02_ppo/README.zh.md) | 在直道上学到的策略可直接迁移。在大误差下其代价比 LQR 低 5% |
| SAC | [原文](../05_learning/03_sac/README.zh.md) | [CARLA 实验](05_learning/03_sac/README.zh.md) | 仅行驶 5 分钟学到的策略就与行驶 80 分钟的表现相当。残余误差主要来自参考点错位 |

## 第 06 章 跟踪与预测

| 主题 | 原文 | CARLA 实验 | 在 CARLA 中的发现 |
| --- | --- | --- | --- |
| IMM 跟踪与短期预测 | [原文](../06_prediction/01_imm/README.zh.md) | [CARLA 实验](06_prediction/01_imm/README.zh.md) | 激光雷达测量的是可见表面而非车辆中心，会产生近 2 m 偏差。按点云形状拟合包围盒后误差缩小到几厘米 |
| IDM 与 MOBIL | [原文](../06_prediction/02_idm_mobil/README.zh.md) | [CARLA 实验](06_prediction/02_idm_mobil/README.zh.md) | 12 辆反应迟缓的车辆会在环岛上无故拥堵。踏板查表只要偏差 0.19 m/s²，这种拥堵就会看似消失 |

## 第 07 章 系统集成

| 主题 | 原文 | CARLA 实验 | 在 CARLA 中的发现 |
| --- | --- | --- | --- |
| 全栈集成 | [原文](../07_integration/01_full_stack/README.zh.md) | [CARLA 实验](07_integration/01_full_stack/README.zh.md) | 直接照搬第 07 章时 8 次全部偏离车道。针对这辆车修正后 8 次全部保持在车道内 |

## 缩写

PID（Proportional-Integral-Derivative，比例-积分-微分） · LQR（Linear Quadratic Regulator，线性二次调节器） · MPC（Model Predictive Control，模型预测控制） · CBF（Control Barrier Function，控制障碍函数） · RSS（Responsibility-Sensitive Safety，责任敏感安全） · RRT（Rapidly-exploring Random Tree，快速扩展随机树） · ST（Station-Time，沿路径距离与时间） · EKF（Extended Kalman Filter，扩展卡尔曼滤波器） · UKF（Unscented Kalman Filter，无迹卡尔曼滤波器） · ESKF（Error-State Kalman Filter，误差状态卡尔曼滤波器） · GNSS（Global Navigation Satellite System，全球导航卫星系统） · DQN（Deep Q-Network，深度 Q 网络） · PPO（Proximal Policy Optimization，近端策略优化） · SAC（Soft Actor-Critic，柔性演员-评论家） · IMM（Interacting Multiple Model，交互式多模型） · IDM（Intelligent Driver Model，智能驾驶员模型） · MOBIL（Minimizing Overall Braking Induced by Lane changes，最小化变道引发的整体制动）
