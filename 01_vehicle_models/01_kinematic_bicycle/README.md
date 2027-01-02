<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kinematic Bicycle Model

> **한 줄 요약**: 바퀴가 미끄러지지 않는다고 가정하고, 속도와 조향각만으로 차량의 움직임을 계산한다.
>
> **줄임말**: RK4(4차 Runge-Kutta, 만든 두 사람의 이름을 딴 적분법) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: 없음 · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 01_vehicle_models/01_kinematic_bicycle/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/kinematic_bicycle/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/01_vehicle_models/01_kinematic_bicycle/README.md)

![Kinematic bicycle model](../../assets/figures/kinematic_bicycle.svg)

## 1. 직관

자전거를 천천히 탈 때를 떠올려 보자. 핸들을 조금 꺾으면 크게 돌고, 많이 꺾으면 작게 돈다. 무게나 타이어의 성질은 몰라도 된다. 바퀴는 자신이 향한 방향으로만 굴러가기 때문이다.

자동차도 좌우 바퀴를 하나로 합치면 자전거와 같다. 이 레포의 모든 제어 실험은 이 모델 위에서 돌아간다. 그래서 먼저 확인해야 할 것이 있다. **시뮬레이션의 오차는 제어기의 것인가, 계산 방법의 것인가?**

![움직이는 예시](results/animation.gif)

같은 모델, 같은 시간 간격이다. 오일러 방법은 원 밖으로 밀려나고 중점법은 원 위에 남는다.

## 2. 문제 정의

- **입력**: 가속도 $a$, 조향 명령 $u$
- **출력**: 위치 $(x, y)$, 방향각 $\theta$, 속도 $v$, 실제 조향각 $\delta$의 변화
- **가정**: 바퀴가 옆으로 미끄러지지 않고, 도로가 평평하며, 좌우 바퀴를 하나로 볼 수 있다

| 기호 | 의미 |
| --- | --- |
| $(x, y)$ | 뒷바퀴 축 중심의 위치 |
| $L$ | 축간거리 (2.7 m) |
| $R$ | 회전 반지름 |
| $\omega$ | 차량의 회전 속도 $\dot{\theta}$ |
| $\tau$ | 조향 액추에이터의 시간 상수 (0.2 s) |
| $\dot{\delta}_{max}$ | 조향 속도 한계 (60 deg/s) |
| $\Delta t$ | 적분 간격 |

## 3. 수식 유도

**1단계. 뒷바퀴는 차량 방향으로만 움직인다.** 미끄러지지 않으므로 속도의 방향이 곧 $\theta$다.

$$
\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta \qquad (1)
$$

**2단계. 회전 중심을 찾는다.** 각 바퀴는 자신의 방향과 수직인 선 위의 점을 중심으로 돈다. 앞뒤 바퀴의 수직선이 만나는 점이 회전 중심이고, 두 바퀴와 회전 중심은 직각삼각형을 이룬다.

$$
\tan\delta = \frac{L}{R} \qquad (2)
$$

**3단계. 회전 속도를 구한다.** 반지름 $R$인 원을 속도 $v$로 돌면 회전 속도는 $v/R$이다.

$$
\dot{\theta} = \frac{v}{R} = \frac{v}{L}\tan\delta, \qquad \dot{v} = a \qquad (3)
$$

**4단계. 조향 지연을 더한다.** 실제 핸들은 명령을 즉시 따라가지 못하고, 돌아가는 속도에도 한계가 있다.

$$
\dot{\delta} = \text{clip}\left(\frac{u - \delta}{\tau}, -\dot{\delta}_{max}, \dot{\delta}_{max}\right) \qquad (4)
$$

## 4. 분석과 예측

컴퓨터는 식 (1)과 (3)을 짧은 시간 $\Delta t$로 잘라서 계산한다. 반지름 $R$인 원을 도는 동안 생기는 오차를 미리 구할 수 있다.

**오일러 방법**은 구간이 **시작할 때**의 방향으로 $\Delta t$ 동안 직진한다. 실제 이동 방향은 시작과 끝의 중간이므로, 매번 $\omega\Delta t/2$만큼 방향이 어긋난다. 결과적으로 원 전체가 출발점을 중심으로 그만큼 돌아간다. 출발점에서 가장 먼 점까지의 거리가 $2R$이므로

$$
E_{Euler} = 2R \cdot \frac{\omega\Delta t}{2} = v\Delta t \qquad (5)
$$

**중점법**은 구간 중간의 방향을 쓴다. 방향은 맞지만, 호의 길이를 직선으로 나아가므로 현보다 조금 길다. 그 비율은 $1 + (\omega\Delta t)^2/24$다.

$$
E_{mid} = 2R \cdot \frac{(\omega\Delta t)^2}{24} \qquad (6)
$$

**조향 지연**은 식 (4)에서 명령과의 차이가 $\tau\dot{\delta}_{max}$를 넘으면 속도 한계에 걸린다. 여기서는 0.2 s × 60 deg/s = 12 deg다.

> **예측**
> 1. 오일러의 오차는 $\Delta t$에, 중점법의 오차는 $\Delta t^2$에 비례하며 값은 식 (5), (6)과 같다.
> 2. 12 deg 이하의 명령은 크기와 관계없이 0.2 s에 63%에 도달하고, 더 큰 명령은 더 오래 걸린다.

## 5. 구현

적분 방법은 [integrators.py](integrators.py)에 있다. 오일러와 중점법은 한 줄 차이다.

```python
# 오일러
return pose + dt * derivative(pose, v, steer, wheelbase)

# 중점법: 반 걸음 가서 방향을 확인하고, 처음부터 다시 한 걸음
half = pose + 0.5 * dt * derivative(pose, v, steer, wheelbase)
return pose + dt * derivative(half, v, steer, wheelbase)
```

제어 장이 쓰는 공용 모델은 [adlab/vehicle.py](../../adlab/vehicle.py)에 있다. 식 (4)를 포함하며, 위치와 방향은 중점법과 같은 방식으로 적분한다.

## 6. 실험

전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 적분 방법이 만드는 오차

![적분 오차](results/integration.png)

**조건**: R = 25 m, v = 10 m/s, 한 바퀴를 도는 동안의 최대 위치 오차

| $\Delta t$ [s] | 오일러 예측 / 측정 [m] | 중점법 예측 / 측정 [m] | RK4 측정 [m] |
| ---: | ---: | ---: | ---: |
| 0.005 | 0.050 / 0.050 | 8.3e-06 / 8.3e-06 | 1.5e-11 |
| 0.05 | 0.500 / 0.500 | 8.3e-04 / 8.3e-04 | 2.8e-09 |
| 0.5 | 5.000 / 5.001 | 8.3e-02 / 8.3e-02 | 2.8e-05 |

예측 1이 맞다. 왼쪽 그림에서 오일러의 궤적은 커진 것이 아니라 **돌아간** 것이 보인다.

이 차이는 실제로 문제가 됐다. 제어 장의 실험은 처음에 오일러로 돌렸는데, 곡선에서 측정한 정상 오차가 예측과 계속 조금씩 어긋났다. 제어기가 아니라 적분이 만든 편향이었다. 중점법으로 바꾼 뒤 모든 결과를 다시 측정했다.

RK4는 훨씬 정확하지만 공용 모델에는 쓰지 않았다. 0.005 s 간격의 중점법 오차가 이미 0.01 mm 수준이어서, 제어 오차에 비해 무시할 수 있다.

### 6.2 조향 액추에이터

![조향 응답](results/steering.png)

명령을 한 번에 바꾸고, 실제 조향각이 명령의 63%에 도달하는 시간을 쟀다.

| 조향 명령 [deg] | 예측 [s] | 측정 [s] |
| ---: | ---: | ---: |
| 5 | 0.200 | 0.200 |
| 12 | 0.200 | 0.200 |
| 30 | 0.317 | 0.317 |

예측 2가 맞다. 명령이 커지면 액추에이터가 느려진다. 제어 장에서 큰 초기 오차가 제어기를 불안정하게 만드는 원인이 이것이다.

**정리**: 예측과 실험이 다를 때는 제어기를 의심하기 전에 시뮬레이터부터 확인한다. 정답을 아는 원 하나면 충분하다.

## 7. 한계

- **빠르면 틀린다**: 속도가 높아지면 타이어가 미끄러져 식 (2)의 기하가 성립하지 않는다. 언제부터, 얼마나 틀리는지는 [Dynamic Bicycle Model](../02_dynamic_bicycle/README.md)에서 확인한다.
- **마찰을 모른다**: 이 모델에서는 아무리 빠른 속도로 급커브를 돌아도 차가 미끄러지지 않는다.
- **좌우 바퀴가 없다**: 실제 차량의 안쪽 앞바퀴는 바깥쪽보다 더 꺾인다. 좁은 주차장에서는 이 차이를 고려해야 한다.

## 8. 확인 문제

1. 이 차량의 조향 한계는 35 deg다. 최소 회전 반지름은 얼마인가?

<details><summary>답</summary>

식 (2)에서 $R = L/\tan\delta = 2.7/\tan 35^\circ \approx 3.9$ m다. 뒷바퀴 축 중심의 반지름이므로, 차체 바깥쪽 모서리는 더 큰 원을 그린다.

</details>

2. 오일러 방법으로 직선 도로를 달리면 오차가 얼마인가?

<details><summary>답</summary>

0이다. $\omega = 0$이면 구간의 시작과 중간의 방향이 같다. 그래서 직선에서만 시험하면 적분 방법의 문제를 발견할 수 없다.

</details>

## 참고 자료

**논문**

1. R. Rajamani, [Vehicle Dynamics and Control, 2nd ed.](https://doi.org/10.1007/978-1-4614-1433-9), Springer, 2012<br>모델의 표준 유도와 미끄러지지 않는다는 가정.
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>두 모델의 예측 오차와 이산화 주기의 영향.
3. P. Polack, F. Altché, B. d'Andréa-Novel, A. de La Fortelle, [The Kinematic Bicycle Model: A Consistent Model for Planning Feasible Trajectories for Autonomous Vehicles?](https://doi.org/10.1109/IVS.2017.7995816), IEEE Intelligent Vehicles Symposium, 2017 ([무료 공개본](https://polytechnique.hal.science/hal-01520869))<br>횡가속도가 얼마까지일 때 이 모델을 믿을 수 있는가.

**더 볼 것**

- [chhRobotics](https://github.com/CHH3213/chhRobotics)의 차량 모델 정리
