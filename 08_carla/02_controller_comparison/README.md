# CARLA에서 제어기 비교

> **한 줄 요약**: 02장의 제어기 5종을 게인 그대로 CARLA에 옮긴다. 차가 비스듬히 도는 만큼 모두 경로에서 밀려나고, 그 거리는 미리 계산할 수 있다.
>
> **줄임말**: CARLA(Car Learning to Act, 자율주행 시뮬레이터) · PID(Proportional-Integral-Derivative, 비례-적분-미분) · LQR(Linear Quadratic Regulator, 선형 이차 조절기) · MPC(Model Predictive Control, 모델 예측 제어) · RMS(Root Mean Square, 제곱평균제곱근)
>
> **먼저 읽기**: [CARLA 차량 측정](../01_vehicle_measurement/README.md), [제어기 종합 비교](../../02_control/06_comparison/README.md) · **실행**: CARLA 0.9.16 서버를 켜고 `python 08_carla/02_controller_comparison/run.py --port 2000` (약 3분). 서버가 없으면 `--replot`으로 저장된 주행 기록에서 표와 그림만 다시 만든다

![경로에서 밀려난 차](../../assets/figures/carla_controllers.svg)

![CARLA 화면](results/carla.gif)

초기 오차 없이 튜닝한 두 제어기를 경로에서 3 m 떨어뜨려 출발시켰다. 흰 선이 경로다. 왼쪽 LQR은 경로를 계속 가로지르고, 오른쪽 MPC는 바로 돌아온다. 이 화면은 [film.py](../film.py)로 찍었다.

## 1. 직관

[02장의 비교](../../02_control/06_comparison/README.md)에는 숨은 이점이 있었다. 제어기가 믿는 차와 실제로 움직이는 차가 **같은 식**이었다. LQR의 횡오차가 0.2 mm였던 것은 그 덕이다.

CARLA의 차는 타이어가 미끄러진다. 커브를 돌 때 차체가 진행 방향보다 살짝 안쪽을 본다. 제어기는 이것을 방향각 오차로 여기고 고치려 한다. 하지만 이 차는 그렇게 비스듬해야만 커브를 돌 수 있다. 고치려는 힘과 횡오차를 줄이려는 힘이 비기는 곳, 즉 **경로에서 조금 밀려난 곳**에서 멈춘다.

![움직이는 예시](results/animation.gif)

CARLA에서 기록한 주행이다. 초기 오차 없이 튜닝한 게인으로 3 m 벗어나 출발했다.

## 2. 문제 정의

- **제어기**: 02장의 5종. 게인은 02장에서 고른 **nominal**(초기 오차 없이 튜닝)과 **robust**(1 m 초기 오차를 넣어 튜닝)를 그대로 쓴다. CARLA에서 다시 튜닝하지 않는다
- **설계에 쓰는 차량 값**: 두 가지를 비교한다

| | 축거 | 지연 | 조향 속도 한계 |
| --- | ---: | ---: | ---: |
| 가정값 (02장) | 2.7 m | 0.2 s | 60 deg/s |
| 측정값 | 3.005 m | 0.057 s | 146 deg/s |

- **속도**: 10 m/s. 속도 유지는 페달 표와 비례 제어가 맡는다
- **도로**: 02장의 차선 변경과 S자, 그리고 반지름 50 m의 원
- **예측**: [측정한 값으로 만든 모델](../twin.py)에서 같은 주행을 먼저 해 본다

## 3. 수식 유도

**1단계. 커브에서 필요한 방향각 오차.** [앞 문서](../01_vehicle_measurement/README.md#3-수식-유도)의 결과다.

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (1)
$$

반지름 50 m, 10 m/s에서 0.83도다.

**2단계. 일정하게 돌려면 조향각은 $\delta = \arctan(L\kappa)$여야 한다.** 이 차의 정상 선회는 운동학 모델과 같기 때문이다. 제어기가 정확히 이 값을 내는 횡오차 $e$를 찾으면 그곳이 차가 자리 잡는 곳이다.

**3단계. 제어기마다 푼다.** LQR은 곡률 피드포워드가 이미 필요한 조향각을 준다. 그래서 나머지 피드백의 합이 0이어야 한다.

$$
k_e e + k_\theta\theta_e = 0 \quad\Rightarrow\quad e = -\frac{k_\theta}{k_e}\theta_e \qquad (2)
$$

Pure Pursuit은 목표점을 보는 각도가 $\theta_e + e/l_d$만큼 바뀌므로

$$
e = -l_d\theta_e \qquad (3)
$$

PID는 피드포워드가 없어서 조향각 전체를 오차로 만들어야 한다.

$$
e = -\frac{\arctan(L\kappa) + k_d v\theta_e}{k_p} \qquad (4)
$$

Stanley는 앞바퀴의 오차가 $-(v/k)\theta_e$인 곳에서 멈춘다. 뒷바퀴 축으로 옮기면 다음과 같다.

$$
e = -\left(\frac{v}{k} + L\right)\theta_e + \frac{L^2\kappa}{2} \qquad (5)
$$

모든 식이 같은 말을 한다. **방향각을 횡오차보다 중요하게 보는 제어기일수록 더 많이 밀려난다.**

## 4. 분석과 예측

MPC는 식으로 풀지 않고 모델로만 예측했다.

> **예측**
> 1. 원에서 자리 잡는 횡오차는 식 (2)~(5)와 같다. 모두 커브의 바깥쪽이다.
> 2. 측정값으로 만든 모델은 CARLA의 횡오차 RMS를 맞힌다.
> 3. 측정값으로 설계하면 가정값으로 설계할 때보다 정확하다.
> 4. CARLA의 바퀴는 02장보다 빨리 돈다. 그래서 조향 속도 한계 때문에 실패했던 PID와 Pure Pursuit은 3 m에서도 돌아온다.

## 5. 구현

제어기 코드는 02장의 것을 한 줄도 고치지 않고 불러온다. 바뀌는 것은 생성할 때 넘기는 차량 값뿐이다.

```python
ASSUMED, MEASURED = VehicleParams(), TwinParams().as_vehicle_params(SPEED)
```

제어기가 받는 조향각 `state.steer`에는 바퀴의 각도 대신 **차가 실제로 돌고 있는 만큼의 각도** $\arctan(L r / v)$를 넣는다. 이 차에서 늦는 것은 바퀴가 아니라 차체이므로, 이래야 LQR과 MPC의 1차 지연 모델과 맞는다.

결과는 세 가지로 나눈다. 출발할 때보다 1 m 넘게 더 벗어나면 **이탈**, 마지막 1초에도 0.5 m 넘게 떨어져 있으면 **미복귀**, 나머지는 복귀다.

## 6. 실험

전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 원에서 밀려나는 거리

**조건**: 반지름 50 m, 10 m/s, 마지막 1초의 평균 [cm]

| 제어기 | nominal 식 | nominal CARLA | robust 식 | robust CARLA |
| --- | ---: | ---: | ---: | ---: |
| PID | -16.2 | -15.9 | -23.7 | -23.4 |
| Pure Pursuit | -5.8 | -5.8 | -8.7 | -8.6 |
| Stanley | -140.2 | -62.5 | -2.6 | -2.0 |
| LQR | -1.3 | -1.2 | -7.5 | -7.2 |
| MPC | - | -2.1 | - | -7.4 |

MPC는 식 대신 모델로 예측했다. nominal -2.0, robust -7.5 cm다.

**예측 1은 맞다.** 손으로 푼 식과 CARLA의 차이가 몇 mm다. 예외는 둘이다.

- nominal Stanley는 게인이 0.1로 작아 아직 밀려나는 중이다. 오차가 줄어드는 데 걸리는 시간이 $1/k$ = 10초라서, 원을 도는 7초 안에는 자리를 잡지 못한다.
- nominal LQR은 달릴 때마다 결과가 다르다. 6.4절에서 따로 다룬다.

### 6.2 S자 도로

값은 횡오차 RMS [m]이다.

**robust 게인**

| 제어기 | 02장 모델 | CARLA, 가정값 설계 | 예측 | CARLA, 측정값 설계 |
| --- | ---: | ---: | ---: | ---: |
| PID | 0.0525 | 0.0918 | 0.0918 | 0.0915 |
| Pure Pursuit | 0.0122 | 0.0554 | 0.0380 | 0.0392 |
| Stanley | 0.0273 | 0.0267 | 0.0107 | 0.0116 |
| LQR | 0.0121 | 0.0530 | 0.0302 | 0.0313 |
| MPC | 0.0053 | 0.0539 | 0.0301 | 0.0312 |

**nominal 게인**

| 제어기 | 02장 모델 | CARLA, 가정값 설계 | 예측 | CARLA, 측정값 설계 |
| --- | ---: | ---: | ---: | ---: |
| PID | 0.0252 | 0.0613 | 0.0613 | 0.0612 |
| Pure Pursuit | 0.0090 | 0.0320 | 0.0238 | 0.0240 |
| Stanley | 0.0257 | 0.1348 | 0.0941 | 0.0949 |
| LQR | 0.0002 | **이탈** (4.49) | 0.0051 | 0.0052 |
| MPC | 0.0003 | 0.0136 | 0.0084 | 0.0086 |

![robust 게인](results/robust.png)

점선이 예측, 실선이 CARLA다.

- **예측 2는 맞다.** 전체 70번의 주행 중 복귀, 미복귀, 이탈을 69번 맞혔다. 둘 다 복귀한 63번에서 RMS의 차이는 중앙값 2.2%, 최대 9.3%다. 틀린 한 번은 가정값으로 설계한 nominal LQR이다.
- **예측 3도 맞다.** 피드백에 모델을 쓰지 않는 PID만 그대로다.
- **순위가 바뀌었다.** robust 게인에서 02장의 1등은 MPC였고 Stanley는 4등이었다. CARLA에서는 Stanley가 1등이다. 식 (5)의 둘째 항이 밀려나는 방향과 반대라서 서로 지우기 때문이다. Stanley가 똑똑해서가 아니라 이 속도와 축거에서 두 항의 크기가 비슷한 덕이다.
- **LQR과 MPC는 거의 같다.** MPC는 앞을 내다보고 한계를 알지만, 미끄럼을 모르는 것은 LQR과 같다. 모델에 없는 것은 내다볼 수 없다.

### 6.3 벗어난 출발

![nominal 게인](results/nominal.png)

3 m 벗어나 출발한 S자 도로, 횡오차 RMS [m]

| 제어기 | nominal, 02장 | nominal, CARLA | robust, 02장 | robust, CARLA |
| --- | ---: | ---: | ---: | ---: |
| PID | **이탈** (5.43) | 0.5320 | **이탈** (4.84) | 0.5386 |
| Pure Pursuit | **이탈** (18.70) | 0.5369 | 0.5282 | 0.5533 |
| Stanley | **미복귀** (1.57) | **미복귀** (1.57) | 0.5343 | 0.5633 |
| LQR | **이탈** (7.84) | **이탈** (5.98) | 0.5261 | 0.5400 |
| MPC | 0.5195 | 0.5442 | 0.5326 | 0.5478 |

**예측 4는 맞다.** 02장에서 이탈했던 PID와 Pure Pursuit이 CARLA에서는 돌아온다. 다만 이것을 "CARLA에서는 더 안전하다"로 읽으면 안 된다. 바퀴가 실제 차보다 빠르게 돌고 타이어도 미끄러지지 않아서 생긴 여유다.

nominal LQR은 CARLA에서도 이탈한다. 게인이 너무 커서 02장보다 빠른 이 바퀴로도 따라가지 못한다.

### 6.4 같은 주행을 반복하면

nominal LQR은 위 표에서 원을 잘 돌았다. 그런데 전체 실험을 다시 돌리자 이탈한 적이 있었다. 그래서 같은 주행을 8번씩 반복했다.

| 제어기 | 측정 모델이 견디는 시작 오차 [cm] | CARLA의 시작 오차 [cm] | CARLA에서 이탈한 횟수 |
| --- | ---: | ---: | ---: |
| LQR | 2.1 | -1.2 ~ 1.1 | 7 / 8 |
| MPC | 300 이상 | -0.7 ~ 0.8 | 0 / 8 |

모델에 따르면 이 LQR은 출발할 때 2 cm만 어긋나도 이탈한다. CARLA에서는 출발선에 설 때마다 위치와 속도가 조금씩 다르고, 그 차이가 결과를 가른다. 위 표의 한 번만 보았다면 "가장 정확한 제어기"라고 적었을 것이다.

## 7. 한계

- **속도가 하나다**: 식 (1)은 속도의 제곱으로 커진다. 20 m/s에서는 같은 커브의 방향각 오차가 네 배가 된다.
- **상태를 정확히 안다**: 센서가 아니라 시뮬레이터의 참값을 썼다. 추정값을 쓰면 어떻게 되는지는 [위치 추정](../03_estimation/README.md#63-추정값으로-조향하면)에 있다.
- **미끄러지지 않는 차다**: [앞 문서](../01_vehicle_measurement/README.md#63-한계와-페달)에서 보았듯 CARLA의 기본 타이어는 실제보다 훨씬 강하다.
- **고치는 방법을 시험하지 않았다**: 기준 방향각에 식 (1)을 더하면 밀려남이 없어져야 한다. 확인하지 않은 예측이다.

## 8. 확인 문제

1. robust Pure Pursuit의 $l_d$를 6 m에서 12 m로 늘리면 같은 원에서 얼마나 밀려나는가?

<details><summary>답</summary>

식 (3)에서 12 × 0.0145 rad ≈ 17 cm다. 두 배로 늘어난다.

</details>

2. LQR의 횡오차 가중치를 키우면 식 (2)의 밀려남이 줄어든다. 그런데 왜 계속 키우면 안 되는가?

<details><summary>답</summary>

게인이 커져서 조향 속도 한계에 걸린다. 6.4절의 nominal LQR이 그렇게 만든 제어기다. 밀려남은 1 cm대로 작지만 몇 cm의 초기 오차에도 이탈한다.

</details>

## 참고 자료

**논문**

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>제어기들을 타이어가 있는 시뮬레이터에서 비교했다. 속도가 오르면 운동학 기반 제어기가 밀려나는 것도 보인다.
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>운동학 모델로 만든 MPC를 실제 차에서 시험했다.
3. A. Dosovitskiy, G. Ros, F. Codevilla, A. López, V. Koltun, [CARLA: An Open Urban Driving Simulator](https://proceedings.mlr.press/v78/dosovitskiy17a.html), Conference on Robot Learning, 2017 ([무료 공개본](https://arxiv.org/abs/1711.03938))<br>CARLA의 원전.
