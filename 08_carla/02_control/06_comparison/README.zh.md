<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 控制器综合对比：CARLA 实验

> **一句话总结**：把第 02 章的 5 种控制器原样搬到 CARLA，弯道上全都会向外偏移（最多达 24 cm），排名完全不可信。把这辆车过弯时的侧偏角告知控制器并重新调参后，五种控制器全部回到车道中央，差异只出现在弯道入口处。
>
> **缩写**：CARLA（Car Learning to Act，自动驾驶模拟器） · PID（Proportional-Integral-Derivative，比例-积分-微分） · LQR（Linear Quadratic Regulator，线性二次调节器） · MPC（Model Predictive Control，模型预测控制） · RMS（Root Mean Square，均方根）
>
> **原文**：[控制器综合对比](../../../02_control/06_comparison/README.zh.md) · **运行**：启动 CARLA 0.9.16 服务器后运行 `python 08_carla/02_control/06_comparison/run.py --port 2000`（约 2 分钟）。无服务器时 `--replot` 从保存的记录重新生成图表，`--tune` 重新执行调参。

![CARLA 画面](results/carla.gif)

俯视 PID 以 10 m/s 驶过市区（Town10HD）首个弯道。车前后的白线为参考路径。左侧沿用第 02 章配置，白线明显偏离车身中心；右侧加入弯道与侧滑补偿后稳稳压在白线上。该画面由 [film_drives.py](film_drives.py) 录制。

各控制器的单独实验见 [PID](../01_pid/README.zh.md)、[Pure Pursuit](../02_pure_pursuit/README.zh.md)、[Stanley](../03_stanley/README.zh.md)、[LQR](../04_lqr/README.zh.md) 与 [MPC](../05_mpc/README.zh.md)。这里将五者放在同一条道路上同场竞技。

## 1. 待验证的结论

| 原文结论 | 原实验数值（S 形道路，横向误差 RMS） | 在 CARLA 中可能变化的原因 |
| --- | --- | --- |
| 在稳健调参下，MPC 最精确 | MPC 0.5 cm，LQR 与 Pure Pursuit 1.2 cm | 控制器假设的车辆与实际车辆不再满足同一方程 |
| PID 精度最差 | 5.3 cm | PID 不知道路曲率，且真实道路的弯道更长 |
| 偏离 1 m 出发五者都能回归 | RMS 15~17 cm | 车轮更快，且滞后机制不同 |

## 2. 实验条件

| 道路 | 地图 | 长度 | 速度 | 首个长弯道 |
| --- | --- | ---: | ---: | ---: |
| 市区 | Town10HD | 340 m | 5, 10 m/s | 末段半径 51 m |
| 高速 | Town04 | 530 m | 15 m/s | 半径约 90 m |

- **车辆**：Tesla Model 3。无论哪种配置，设计均采用[实测参数](../../00_vehicle_measurement/README.zh.md)，第 02 章的控制器代码不做修改。
- **测量指标**：后轴横向误差，包括沿路径出发与向左偏离 1 m 出发。
- **与原实验的区别**：道路为真实地图，且轮胎会侧滑。无其他车辆，信号灯全绿。

| 配置 | 增益 | 弯道所需航向角误差 | PID 弯道前馈 |
| --- | --- | --- | --- |
| 沿用第 02 章 | 第 02 章的稳健调参 | 未知 | 无 |
| 补偿并重调参 | 在本车模型上按速度重新选优 | 用式 (1) 减去 | 加上 $\arctan(L\kappa)$ |

调参在[由实测值构建的模型](../../twin.py)上通过变道与半径 60 m 的弯道完成，不含两条测试道路，评分标准与第 02 章一致。

## 3. 预测

由于轮胎侧滑，车辆过弯时车身必须斜向内侧（见[推导](../../00_vehicle_measurement/README.zh.md#3-公式推导)）：

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (1)
$$

![被推离参考路径的车辆](../../../assets/figures/carla_controllers.svg)

控制器会把它当成需要修正的航向误差；当修正航向的力与减小横向误差的力相持平时，车辆便稳定在略微偏离路径的位置。这个稳态位置对每种控制器都可以手算得出（推导见各篇分文档）：

| 控制器 | 弯道中的稳态横向误差 | 式 |
| --- | --- | ---: |
| [LQR](../04_lqr/README.zh.md) | $e = -\dfrac{k_\theta}{k_e}\theta_e$ | (2) |
| [Pure Pursuit](../02_pure_pursuit/README.zh.md) | $e = -l_d\theta_e$ | (3) |
| [PID](../01_pid/README.zh.md) | $e = -\dfrac{\arctan(L\kappa) + k_d v\theta_e}{k_p}$ | (4) |
| [Stanley](../03_stanley/README.zh.md) | $e = -\left(\dfrac{v}{k} + L\right)\theta_e + \dfrac{L^2\kappa}{2}$ | (5) |
| 补偿：传给控制器的航向角 | $\theta_e \leftarrow \theta_e - \dfrac{\kappa v^2}{cg}$ | (6) |
| 补偿后的 Stanley | $e = \dfrac{L^2\kappa}{2} - L\theta_e$ | (7) |

**相比横向误差越看重航向角的控制器，向外偏移得越多。** 式 (6) 中的曲率从路径读取，而非用实测横摆角速度反算，因为把车辆自身旋转再反馈回去会削弱阻尼。

> **预测**
> 1. 沿用第 02 章时，各控制器按式 (2)~(5) 向外偏移。
> 2. 用式 (6) 补偿后，除 Stanley 外其余四者归零，Stanley 落在式 (7)。
> 3. 实测模型能准确预测 CARLA 的横向误差 RMS。

MPC 不做解析求解，仅由模型仿真预测。式 (1)~(5) 先在平地圆环上验证后，才首次跑这两条道路。式 (7) 是例外：看到道路结果后才发现初版补偿把 Stanley 的前轴位置也一并移动了，修正之后才写出式 (7)。

## 4. 实验结果

完整数据表见 [results/tables.md](results/tables.md)。

### 4.1 弯道内的稳态位置

首个长弯道最后四分之一段的平均横向误差 [cm]，正值表示弯道内侧。

| 控制器 | 10 m/s 原样，预测 | CARLA | 15 m/s 原样，预测 | CARLA | 10 m/s 补偿，预测 | CARLA | 15 m/s 补偿，预测 | CARLA |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | -23.1 | -22.9 | -24.5 | -23.9 | 0.0 | -0.2 | 0.0 | 0.6 |
| Pure Pursuit | -8.5 | -8.3 | -10.8 | -10.5 | 0.0 | 0.1 | 0.0 | 0.4 |
| Stanley | -2.5 | -2.4 | -13.9 | -13.2 | 4.6 | 4.7 | -0.4 | 0.1 |
| LQR | -7.3 | -7.5 | -10.5 | -10.1 | 0.0 | -0.2 | 0.0 | 0.4 |
| MPC | - | -7.5 | - | -10.3 | - | -0.2 | - | 0.5 |

**预测 1 和 2 成立。** 手算公式与 CARLA 的偏差均在 1 cm 以内。

### 4.2 全程道路

![两种配置的横向误差](results/comparison.png)

实线为 CARLA，虚线为模型；左右两图纵轴刻度不同。下表为横向误差 RMS [cm]：

| 控制器 | 原实验：S 弯，10 m/s | 5 m/s 原样 | 5 m/s 补偿 | 10 m/s 原样 | 10 m/s 补偿 | 15 m/s 原样 | 15 m/s 补偿 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | 5.3 | 10.7 | 0.4 | 14.6 | 1.5 | 14.0 | 1.2 |
| Pure Pursuit | 1.2 | 2.5 | 0.6 | 5.5 | **0.3** | 6.4 | 0.6 |
| Stanley | 2.7 | 4.6 | 5.1 | 1.4 | 3.0 | 7.7 | 0.6 |
| LQR | 1.2 | 1.2 | 0.4 | 4.8 | 1.3 | 6.2 | 1.2 |
| MPC | **0.5** | 1.1 | **0.3** | 4.8 | 0.7 | 6.2 | 0.8 |

- **预测 3 成立。** 全部 60 次行驶中，模型与 CARLA 偏差的中位数为 0.15 cm（2.2%），最大仅 0.53 cm。
- **直接照搬时，“MPC 最精确”的结论消失了。** 10 m/s 下 LQR 与 MPC 同为 4.8 cm，更大的侧滑偏移掩盖了两者的差别。
- **未补偿时 Stanley 在 10 m/s 拿第一纯属巧合。** 式 (5) 的两项恰好在这个速度下互相抵消；5 m/s 时偏内，15 m/s 时偏外。补偿后它恢复本色——前轴紧贴路径，后轴按式 (7) 偏内。
- **PID 垫底仅仅是因为不知道曲率。** 加上曲率前馈后，其表现与 LQR 不相上下。
- **补偿后的差距主要出现在弯道入口。** 地图弯道几乎没有缓和曲线：能前瞻的 Pure Pursuit 与 MPC 最大仅 2~4 cm，只看当前曲率的 PID 与 LQR 为 7~8 cm（10 m/s）。

### 4.3 偏离 1 m 出发

横向误差进入 10 cm 并保持 2 秒所需的收敛时间：

| 控制器 | 10 m/s 原样 [s] | 超调距离 [cm] | 10 m/s 补偿 [s] | 超调距离 [cm] | 15 m/s 补偿 [s] | 超调距离 [cm] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | 1.1 | 1 | 1.0 | 6 | 0.9 | 1 |
| Pure Pursuit | 1.8 | 11 | 1.6 | 13 | 1.9 | 21 |
| Stanley | 1.5 | 0 | 1.5 | 0 | 0.9 | 4 |
| LQR | 1.6 | 11 | 0.9 | 10 | 1.5 | 19 |
| MPC | 1.5 | 10 | 1.6 | 11 | 1.5 | 24 |

五者都在 2 秒内回归，与原结论一致。沿用第 02 章跑 15 m/s 耗时超过 10 秒，只是因为一出发就是弯道，未补偿的车辆直到出弯前一直偏移超过 10 cm。

## 5. 变化的原因

差异的根源只有一个——侧偏角。只要加上式 (6) 这一行，偏移便立刻消失。控制器代码原封不动，由 [twin.py](../../twin.py) 中的 `Compensated` 在外层包装：

```python
curvature = path.curvature[path.nearest_index(state)]
yaw = state.yaw - self.params.slip(curvature, state.v)             # 式 (6)
accel, steer = self.controller(replace(state, yaw=yaw), path)
```

提高增益虽也能压低偏移，却非常危险：第 02 章中横向误差最小的 LQR 在市区首个弯道四次全部冲出道路，原因已在 [LQR 第 5 节](../04_lqr/README.zh.md#5-变化的原因)查明。

传入原代码的两个接口量也必须调整：

- **转向角**：向控制器传入的 `state.steer` 不用车轮转角，而用车辆实际等效转角 $\arctan(Lr/v)$（ $r$ 为横摆角速度），因为这辆车滞后的是车身而非车轮。
- **MPC 约束**：第 02 章的 MPC 用滞后估算单步最大转角变化；这辆车由车轮转速决定，因此改传该值。

补偿之后，五种控制器都足够好用——彼此间这点差距远小于[传感器噪声](../../04_estimation/02_ekf_ukf/README.zh.md)带来的影响。

## 6. 局限性

- **假设状态完全精确**：使用了模拟器真值。
- **未进入打滑极限**：CARLA 默认轮胎[比真实轮胎强得多](../../00_vehicle_measurement/README.zh.md#63-极限与踏板)。
- **已知 $c$**：式 (6) 依赖实测轮胎刚度，实车中它会随轮胎与路面条件变化。
- **每个条件只跑一次**：因无噪声，复测几乎完全一致，但也不必过度解读微小的排名差异。

## 参考资料

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>在带轮胎模型的模拟器中对比多种控制器，同样观察到速度升高后运动学控制器向外偏移的现象。
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>在实车上测试了基于运动学模型的 MPC。
