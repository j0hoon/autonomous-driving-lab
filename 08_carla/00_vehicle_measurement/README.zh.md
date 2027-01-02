<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# CARLA 车辆测量

> **一句话总结**：不要轻信模拟器里的车，先实测。只要测出几项关键参数，就能用一个小模型几乎原样复现这辆车的动态特性。
>
> **全称**：CARLA（Car Learning to Act，自动驾驶模拟器）。在游戏引擎之上同时计算车辆物理。
>
> **前置阅读**：[Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.zh.md)、[Dynamic Bicycle Model](../../01_vehicle_models/02_dynamic_bicycle/README.zh.md) · **运行**：启动 CARLA 0.9.16 服务器，执行 `pip install -e . carla==0.9.16` 后运行 `python 08_carla/00_vehicle_measurement/run.py --port 2000`（约 35 秒）。没有服务器时可用 `--replot` 从已保存的实测数据重新生成表格和图像。

![斜向转弯的车辆](../../assets/figures/carla_measurement.svg)

## 1. 直观理解

第 02 章到第 07 章的车辆是按照我们自己写出的方程运动的：轴距 2.7 m、转向滞后 0.2 秒都是我们**自己设定的**。而 CARLA 里的车不是由我们规定的，它有轮胎也有发动机。要在里面使用前面章节的控制器，首先得搞清楚这究竟是一辆怎样的车。

这和第一次拿到实车时一样：把车停在开阔平地上，打打方向盘、踩踩踏板，把测出来的数字记下来。

![动态示例](results/animation.gif)

在 25 m/s 下把方向盘打到相同角度。橙色是用实测值建出的模型，蓝色是 CARLA，灰色是前面章节使用的运动学模型。橙色与蓝色几乎完全重合。

## 2. 问题定义

- **对象**：CARLA 0.9.16 中的 `vehicle.tesla.model3`，干燥平地，物理步长 0.005 秒
- **输入**：油门与刹车（0~1）、转向（-1~1），每 0.05 秒一次
- **输出**：填入前面章节 `VehicleParams` 的参数值，以及可替代 CARLA 的小型模型

CARLA 与本仓库的约定不同，所有转换均由 [bridge.py](../bridge.py) 负责。

| | 本仓库 | CARLA |
| --- | --- | --- |
| 坐标系 | 左侧为 $+y$ | 右侧为 $+y$ |
| 车辆位置 | 后轴中心 | 车身中心附近 |
| 转向 | 前轮转角 [rad] | 相对最大转角的比例，以内侧车轮为基准 |
| 加速 | 加速度 [m/s²] | 踏板踩下程度 |

| 符号 | 含义 | 数值 |
| --- | --- | --- |
| $L$ | 轴距 | 3.005 m |
| $a, b$ | 质心到前、后轴的距离 | $b \approx$ 1.69 m |
| $c$ | 每 1 N 载荷对应的轮胎侧偏刚度 | 14.07 /rad |
| $\rho$ | 转动惯量比 $I_z / (m a b)$ | 0.78 |
| $\alpha$ | 侧偏角 | |
| $r$ | 横摆角速度 | |

## 3. 公式推导

**第 1 步：轮胎刚度与载荷成正比。** CARLA 将车辆物理交给 PhysX 计算。在公开的 PhysX 源码中，单个轮胎的侧向刚度由静态垂向载荷 $F_z$ 与两个参数（`lat_stiff_value` = 20、`lat_stiff_max_load` = 3）决定。当载荷等于静态载荷时，有

$$
C = c F_z, \qquad c = 20\left(1 - \frac{1}{3} + \frac{1}{27}\right) = 14.07 \qquad (1)
$$

**第 2 步：前后轮的侧滑相同。** 稳态转弯时，每个车轴按其承担的载荷比例提供侧向力。由于刚度也按同样比例变化，载荷和质量互相消去，前后轮侧偏角完全相等：

$$
\alpha_f = \alpha_r = -\frac{a_y}{c g} \qquad (2)
$$

前后侧偏角相等意味着[不足转向梯度](../../01_vehicle_models/02_dynamic_bicycle/README.zh.md#4-分析与预测)为 0。也就是说，稳态转弯时的横摆角速度与运动学模型 $r = v\tan\delta / L$ 完全一致。

**第 3 步：但车辆会斜着转弯。** 由于后轮产生了 $\alpha_r$ 的侧滑，车身朝向会比实际行进方向更偏向弯道内侧。当车辆精确跟踪曲率为 $\kappa$ 的路径时，航向角误差为

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (3)
$$

**第 4 步：旋转的建立存在滞后。** 将式 (1) 代入横摆运动方程，可得到一阶滞后：

$$
\dot r = \frac{1}{\tau}\left(\frac{v\tan\delta}{L} - r\right), \qquad \tau = \rho\frac{v}{c g} \qquad (4)
$$

前面章节的车是方向盘慢。这辆车则是**车身响应慢，而且速度越快越慢。**

## 4. 分析与预测

> **预测**
> 1. 稳态转弯的横摆角速度与速度无关，始终与运动学模型一致。
> 2. 后轮侧偏角符合式 (2)。横向加速度为 3 m/s² 时约为 1.25 度。
> 3. 横摆旋转的滞后时间与速度成正比。

式 (1)~(4) 是在 3~15 m/s 区间试测几次之后建立的，因此对于预测 1 和 3，这一区间更接近事后解释而非独立验证。全部侧偏角数据以及 20、25 m/s 的结果都是在公式建立之后测得的。 $\rho$ 无法直接算得，而是通过实测数据拟合出来的。

## 5. 实现

- [bridge.py](../bridge.py)：创建道路和车辆，并将 CARLA 的状态转换为本仓库的 `State`
- [twin.py](../twin.py)：依据式 (1)~(4) 构建的小型模型 `Twin`，无需 CARLA 即可运行

两个类具有完全相同的调用接口，因此控制器无从分辨自己面对的是 CARLA 还是模型。

```python
front = np.arctan((self.rear_vy + p.wheelbase * self.yaw_rate) / self.v) - self.wheel
rear = np.arctan(self.rear_vy / self.v)
pull = p.grip_slope * GRAVITY / p.wheelbase              # 式 (1)
yaw_accel = -pull / p.inertia_ratio * (front - rear)     # 式 (4)
```

踏板响应不采用解析公式，而是用查表实现。先以 10 种踏板开度行驶并记录不同车速下的加速度，保存为表格；需要某个目标加速度时直接反向查表。

## 6. 实验

完整数据表见 [results/tables.md](results/tables.md)。

### 6.1 转向

![转向](results/turn.png)

**条件**：一次性打方向盘，使横向加速度约为 3 m/s²。

| v [m/s] | 横摆角速度 / 运动学模型 | 侧偏角预测 [deg] | 实测 [deg] | 滞后 $\tau$ [s] | $\tau c g / v$ |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5.4 | 0.996 | -1.46 | -1.76 | 0.053 | 1.36 |
| 10.2 | 0.997 | -1.28 | -1.26 | 0.060 | 0.82 |
| 15.0 | 0.996 | -1.23 | -1.19 | 0.085 | 0.78 |
| 19.8 | 0.994 | -1.21 | -1.16 | 0.112 | 0.78 |
| 24.7 | 0.991 | -1.20 | -1.14 | 0.136 | 0.76 |

- **预测 1 成立。** 即使在偏差最大的 25 m/s 下，误差也只有 0.9%。
- **预测 2 在 10 m/s 以上误差在 5% 以内，但第一行偏差较大。** 实测值偏大 20%，原因不是速度慢，而是**方向盘打得太大**。在这个速度下要达到 3 m/s²，车轮需要转约 20 度，超出了小角度假设的适用范围。在市区平缓弯道（半径约 51 m）同样以 5 m/s 行驶时，预测值为 0.202 度，实测为 0.200 度（见[控制器对比](../02_control/06_comparison/README.zh.md)中的记录）。
- **预测 3 在 10 m/s 以上同样成立。** 第一行的 0.053 秒里混入了车轮转到 20 度所耗的时间。用同样方法去测模型，真值 0.031 秒也会测成 0.042 秒。

前面章节假设滞后为 0.2 秒。这辆车在 10 m/s 下只有 0.06 秒，快了三倍以上。

### 6.2 方向盘

车轮收到指令后会毫无延迟地匀速转动：远离中位时约每秒 145~160 度，**回正到中位时达每秒 265 度**。前面章节假设两个方向均为每秒 60 度。

一开始我们忽略了这种不对称性。把两个方向设为相同时，在[控制器对比](../02_control/06_comparison/README.zh.md)里模型预测 PID（Proportional-Integral-Derivative，比例-积分-微分控制）会振荡，但 CARLA 里却很平稳，重新测量后才发现这一差异。

### 6.3 极限与踏板

![极限与踏板](results/limits.png)

即使在 10 m/s 下把车轮打到 30 度，车辆仍能以 16.9 m/s² 的横向加速度转弯，相当于重力的 1.7 倍。干燥路面上的普通乘用车大约在 0.9 倍重力处就会打滑。这是因为 CARLA 默认将轮胎摩擦系数设为了 3.5。**用 CARLA 的默认车辆无法测试轮胎失滑的工况。**

在 10 m/s 下仅松开踏板就会产生 4.1 m/s² 的减速度，而把刹车踩到底也只有 7.4 m/s²。要保持匀速，油门需要一直维持在约 0.4。

## 7. 局限性

- **只测量了一种车型**：换用其他车辆必须重新运行 `run.py`。
- **大角度转向**：车轮转角接近 20 度时式 (2) 会偏差 20%，不适用于泊车或掉头。
- **在空旷试验场测量**：只有本主题在空无一物的平地上运行，因为阶跃转向需要保证不会撞到任何物体。从下一个主题起都在 CARLA 的城市中行驶。
- **表中不含踏板滞后**：改变踏板输入后，加速度大约需要 0.3 秒才稳定下来，这一点将在[速度规划](../03_planning/07_speed_planning/README.zh.md#41-规划不会被原样执行)中单独测量。
- **仅限平地**：未测量坡道、湿滑路面或颠簸路面。

接下来的实验将用这个模型[先预测 5 种控制器的表现，再到 CARLA 中验证](../02_control/06_comparison/README.zh.md)。

## 8. 自测题

1. 在同一辆车上装载货物使质量翻倍，同时前后轴载荷比例保持不变。在 CARLA 中，式 (3) 给出的航向角误差会如何变化？

<details><summary>答案</summary>

不会变化。所需侧向力翻倍，但根据式 (1) 侧偏刚度也同时翻倍。真实轮胎的刚度增长慢于载荷增长，因此实际误差会变大。

</details>

2. 在 30 m/s 时的横摆旋转滞后是多少？

<details><summary>答案</summary>

由式 (4) 可得 0.78 × 30 / (14.07 × 9.81) ≈ 0.17 秒。直到这个车速，才接近前面章节假设的 0.2 秒。

</details>

## 参考资料

**论文**

1. A. Dosovitskiy, G. Ros, F. Codevilla, A. López, V. Koltun, [CARLA: An Open Urban Driving Simulator](https://proceedings.mlr.press/v78/dosovitskiy17a.html), Conference on Robot Learning, 2017 ([免费公开版](https://arxiv.org/abs/1711.03938))<br>CARLA 的原始论文。
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>通过实车测量比较两种模型，思路顺序与本文相同。

**延伸阅读**

- [PhysX 3.4 轮胎力计算源码](https://github.com/NVIDIAGameWorks/PhysX-3.4/blob/master/PhysX_3.4/Source/PhysXVehicle/src/PxVehicleUpdate.cpp)：式 (1) 的来源
- [CARLA 文档：车辆物理设置](https://carla.readthedocs.io/en/0.9.16/tuto_G_control_vehicle_physics/)
