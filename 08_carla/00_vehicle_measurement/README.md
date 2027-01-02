<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# CARLA 차량 측정

> **한 줄 요약**: 시뮬레이터의 차를 믿지 말고 잰다. 몇 가지를 재면 작은 모델로 그 차를 거의 그대로 흉내 낼 수 있다.
>
> **이름 풀이**: CARLA(Car Learning to Act, 자율주행 시뮬레이터). 게임 엔진 위에서 차의 물리까지 계산한다
>
> **먼저 읽기**: [Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.md), [Dynamic Bicycle Model](../../01_vehicle_models/02_dynamic_bicycle/README.md) · **실행**: CARLA 0.9.16 서버를 켜고 `pip install -e . carla==0.9.16` 후 `python 08_carla/00_vehicle_measurement/run.py --port 2000` (약 35초). 서버가 없으면 `--replot`으로 저장된 측정값에서 표와 그림만 다시 만든다

![비스듬히 도는 차](../../assets/figures/carla_measurement.svg)

## 1. 직관

02장부터 07장까지의 차는 우리가 만든 식으로 움직였다. 축거는 2.7 m, 핸들 지연은 0.2초라고 **정했다**. CARLA의 차는 우리가 정하지 않았다. 타이어도 있고 엔진도 있다. 여기서 앞 장의 제어기를 쓰려면 먼저 이 차가 어떤 차인지 알아야 한다.

실제 차를 처음 받았을 때와 같다. 넓은 평지에 세워 놓고 핸들을 꺾어 보고, 페달을 밟아 보고, 나온 숫자를 적는다.

![움직이는 예시](results/animation.gif)

25 m/s에서 같은 각도로 핸들을 꺾었다. 주황색은 측정값으로 만든 모델, 파란색은 CARLA, 회색은 앞 장들이 쓴 운동학 모델이다. 주황색과 파란색은 거의 겹친다.

## 2. 문제 정의

- **대상**: CARLA 0.9.16의 `vehicle.tesla.model3`, 마른 평지, 물리 계산 간격 0.005초
- **입력**: 스로틀과 브레이크(0~1), 조향(-1~1), 0.05초마다
- **출력**: 앞 장의 `VehicleParams`에 넣을 값, 그리고 CARLA를 대신할 작은 모델

CARLA와 이 레포는 약속이 다르다. [bridge.py](../bridge.py)가 이 차이를 모두 맡는다.

| | 이 레포 | CARLA |
| --- | --- | --- |
| 좌표계 | 왼쪽이 $+y$ | 오른쪽이 $+y$ |
| 차의 위치 | 뒷바퀴 축의 중심 | 차체 가운데 근처 |
| 조향 | 앞바퀴 각도 [rad] | 최대각에 대한 비율, 안쪽 바퀴 기준 |
| 가속 | 가속도 [m/s²] | 페달을 밟은 정도 |

| 기호 | 의미 | 값 |
| --- | --- | --- |
| $L$ | 축거 | 3.005 m |
| $a, b$ | 무게중심에서 앞, 뒤 차축까지의 거리 | $b \approx$ 1.69 m |
| $c$ | 하중 1 N당 타이어 강성 | 14.07 /rad |
| $\rho$ | 관성비 $I_z / (m a b)$ | 0.78 |
| $\alpha$ | 슬립각 | |
| $r$ | 요 각속도 | |

## 3. 수식 유도

**1단계. 타이어의 강성은 하중에 비례한다.** CARLA는 차의 물리를 PhysX에 맡긴다. 공개된 PhysX 코드에서 타이어 하나의 횡방향 강성은 정지 하중 $F_z$와 설정값 둘(`lat_stiff_value` = 20, `lat_stiff_max_load` = 3)로 정해진다. 하중이 정지 상태와 같으면 다음과 같다.

$$
C = c F_z, \qquad c = 20\left(1 - \frac{1}{3} + \frac{1}{27}\right) = 14.07 \qquad (1)
$$

**2단계. 앞뒤가 똑같이 미끄러진다.** 일정하게 돌 때 각 차축은 자기가 떠받치는 하중의 비율만큼 옆으로 민다. 강성도 같은 비율이므로 하중과 질량이 지워지고, 슬립각은 앞뒤가 같다.

$$
\alpha_f = \alpha_r = -\frac{a_y}{c g} \qquad (2)
$$

앞뒤가 같으면 [언더스티어 계수](../../01_vehicle_models/02_dynamic_bicycle/README.md#4-분석과-예측)는 0이다. 즉 정상 선회의 요 각속도는 운동학 모델 $r = v\tan\delta / L$과 같다.

**3단계. 대신 차는 비스듬히 돈다.** 뒷바퀴가 $\alpha_r$만큼 미끄러지므로 차체는 진행 방향보다 커브 안쪽을 더 본다. 곡률 $\kappa$인 길을 정확히 따라갈 때의 방향각 오차는 다음과 같다.

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (3)
$$

**4단계. 회전은 늦게 시작된다.** 요 방향의 운동 방정식에 식 (1)을 넣으면 1차 지연이 된다.

$$
\dot r = \frac{1}{\tau}\left(\frac{v\tan\delta}{L} - r\right), \qquad \tau = \rho\frac{v}{c g} \qquad (4)
$$

앞 장의 차는 핸들이 늦었다. 이 차는 **차체가 늦고, 빠를수록 더 늦다.**

## 4. 분석과 예측

> **예측**
> 1. 정상 선회의 요 각속도는 속도와 상관없이 운동학 모델과 같다.
> 2. 뒷바퀴의 미끄럼각은 식 (2)를 따른다. 횡가속도 3 m/s²에서 약 1.25도다.
> 3. 회전의 지연은 속도에 비례한다.

식 (1)~(4)는 3~15 m/s에서 몇 번 재 본 뒤에 세웠다. 그래서 예측 1과 3에서 그 구간은 확인이 아니라 설명에 가깝다. 미끄럼각 전체와 20, 25 m/s의 값은 식을 세운 뒤에 쟀다. $\rho$는 계산하지 못해서 측정값에 맞췄다.

## 5. 구현

- [bridge.py](../bridge.py): 도로와 차를 만들고, CARLA의 값을 이 레포의 `State`로 바꾼다
- [twin.py](../twin.py): 식 (1)~(4)로 만든 작은 모델 `Twin`. CARLA 없이 돈다

두 클래스는 쓰는 방법이 같다. 그래서 제어기는 상대가 CARLA인지 모델인지 모른다.

```python
front = np.arctan((self.rear_vy + p.wheelbase * self.yaw_rate) / self.v) - self.wheel
rear = np.arctan(self.rear_vy / self.v)
pull = p.grip_slope * GRAVITY / p.wheelbase              # 식 (1)
yaw_accel = -pull / p.inertia_ratio * (front - rear)     # 식 (4)
```

페달은 식으로 풀지 않고 표로 만들었다. 페달 10가지로 달리며 속도별 가속도를 재서 저장하고, 원하는 가속도가 들어오면 표를 거꾸로 읽는다.

## 6. 실험

전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 회전

![회전](results/turn.png)

**조건**: 횡가속도가 약 3 m/s²가 되도록 핸들을 한 번에 꺾음

| v [m/s] | 요 각속도 / 운동학 모델 | 미끄럼각 예측 [deg] | 측정 [deg] | 지연 $\tau$ [s] | $\tau c g / v$ |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5.4 | 0.996 | -1.46 | -1.76 | 0.053 | 1.36 |
| 10.2 | 0.997 | -1.28 | -1.26 | 0.060 | 0.82 |
| 15.0 | 0.996 | -1.23 | -1.19 | 0.085 | 0.78 |
| 19.8 | 0.994 | -1.21 | -1.16 | 0.112 | 0.78 |
| 24.7 | 0.991 | -1.20 | -1.14 | 0.136 | 0.76 |

- **예측 1은 맞다.** 가장 크게 벗어난 25 m/s에서도 0.9%다.
- **예측 2는 10 m/s 이상에서 5% 안으로 맞고, 첫 줄에서는 빗나갔다.** 측정값이 20% 크다. 느려서가 아니라 **핸들을 많이 꺾어서**다. 이 속도에서 3 m/s²로 돌려면 바퀴를 약 20도 꺾어야 하고, 그러면 작은 각을 가정한 식이 어긋난다. 도심의 완만한 커브(반지름 약 51 m)에서는 같은 5 m/s에서 예측 0.202도, 측정 0.200도다([제어기 비교](../02_control/06_comparison/README.md)의 기록).
- **예측 3도 10 m/s 이상에서 맞다.** 첫 줄의 0.053초에는 바퀴가 20도까지 도는 데 걸린 시간이 섞여 있다. 같은 방법으로 모델을 재면 참값 0.031초가 0.042초로 나온다.

앞 장들은 지연을 0.2초로 가정했다. 이 차는 10 m/s에서 0.06초다. 세 배 넘게 빠르다.

### 6.2 핸들

바퀴는 명령을 받으면 지연 없이 일정한 속도로 돈다. 가운데에서 멀어질 때는 초당 약 145~160도, **가운데로 돌아올 때는 265도**다. 앞 장의 가정은 어느 쪽이든 60도였다.

이 차이는 처음에 놓쳤다. 양쪽이 같다고 두었더니 [제어기 비교](../02_control/06_comparison/README.md)에서 모델은 PID(Proportional-Integral-Derivative, 비례-적분-미분 제어)가 흔들린다고 예측했는데 CARLA에서는 멀쩡했다. 그래서 다시 재서 알았다.

### 6.3 한계와 페달

![한계와 페달](results/limits.png)

10 m/s에서 핸들을 30도 꺾어도 차는 16.9 m/s²로 돈다. 중력의 1.7배다. 마른 도로의 승용차는 약 0.9배에서 미끄러진다. CARLA의 타이어 마찰 설정이 3.5이기 때문이다. **CARLA의 기본 차로는 미끄러지는 상황을 시험할 수 없다.**

페달에서 손을 떼는 것만으로 10 m/s에서 4.1 m/s²로 느려지고, 브레이크를 끝까지 밟아도 7.4 m/s²다. 속도를 유지하려면 스로틀을 0.4쯤 밟고 있어야 한다.

## 7. 한계

- **차 한 종류만 쟀다**: 다른 차는 `run.py`를 다시 돌려야 한다.
- **급한 조향**: 바퀴를 20도 가까이 꺾으면 식 (2)가 20% 어긋난다. 주차나 유턴에는 쓰지 않는다.
- **시험장에서 쟀다**: 이 주제만 아무것도 없는 평지에서 달린다. 핸들을 한 번에 꺾어도 부딪힐 것이 없어야 하기 때문이다. 다음 주제부터는 CARLA의 도시를 달린다.
- **페달의 지연은 표에 없다**: 페달을 바꾼 뒤 가속도가 자리를 잡기까지 약 0.3초가 걸린다. [속도 계획](../03_planning/07_speed_planning/README.md#41-계획은-그대로-실행되지-않는다)에서 따로 잰다.
- **평지뿐이다**: 오르막, 젖은 길, 요철은 재지 않았다.

다음 주제에서는 이 모델로 [제어기 5종의 결과를 먼저 예측하고 CARLA에서 확인한다](../02_control/06_comparison/README.md).

## 8. 확인 문제

1. 같은 차에 짐을 실어 질량이 두 배가 되었다. 짐은 앞뒤 차축에 원래와 같은 비율로 실린다. CARLA에서 식 (3)의 방향각 오차는 어떻게 되는가?

<details><summary>답</summary>

변하지 않는다. 필요한 힘이 두 배가 되지만 식 (1)에서 강성도 두 배가 된다. 실제 타이어는 하중만큼 강성이 늘지 않으므로 오차가 커진다.

</details>

2. 30 m/s에서 회전의 지연은 얼마인가?

<details><summary>답</summary>

식 (4)에서 0.78 × 30 / (14.07 × 9.81) ≈ 0.17초다. 이 속도가 되어야 앞 장에서 가정한 0.2초와 비슷해진다.

</details>

## 참고 자료

**논문**

1. A. Dosovitskiy, G. Ros, F. Codevilla, A. López, V. Koltun, [CARLA: An Open Urban Driving Simulator](https://proceedings.mlr.press/v78/dosovitskiy17a.html), Conference on Robot Learning, 2017 ([무료 공개본](https://arxiv.org/abs/1711.03938))<br>CARLA의 원전.
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>실제 차에서 재서 두 모델을 비교했다. 이 문서와 순서가 같다.

**더 볼 것**

- [PhysX 3.4의 타이어 힘 계산 코드](https://github.com/NVIDIAGameWorks/PhysX-3.4/blob/master/PhysX_3.4/Source/PhysXVehicle/src/PxVehicleUpdate.cpp): 식 (1)의 출처
- [CARLA 문서: 차량 물리 설정](https://carla.readthedocs.io/en/0.9.16/tuto_G_control_vehicle_physics/)
