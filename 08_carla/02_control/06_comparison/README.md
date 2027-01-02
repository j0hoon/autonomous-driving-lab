<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 제어기 종합 비교: CARLA 실험

> **한 줄 요약**: 02장의 제어기 5종을 그대로 옮기면 CARLA의 커브에서 모두 밀려난다(최대 24 cm). 순위는 믿을 수 없다. 이 차가 비스듬히 도는 각을 알려 주고 다시 튜닝하면 다섯 모두 가운데로 돌아오고, 차이는 커브의 입구에서만 난다.
>
> **줄임말**: CARLA(Car Learning to Act, 자율주행 시뮬레이터) · PID(Proportional-Integral-Derivative, 비례-적분-미분) · LQR(Linear Quadratic Regulator, 선형 이차 조절기) · MPC(Model Predictive Control, 모델 예측 제어) · RMS(Root Mean Square, 제곱평균제곱근)
>
> **원래 문서**: [제어기 종합 비교](../../../02_control/06_comparison/README.md) · **실행**: CARLA 0.9.16 서버를 켜고 `python 08_carla/02_control/06_comparison/run.py --port 2000` (약 2분). 서버 없이 `--replot`은 저장된 기록에서 표와 그림을, `--tune`은 튜닝을 다시 한다

![CARLA 화면](results/carla.gif)

도심(Town10HD)의 첫 커브를 10 m/s로 도는 PID를 위에서 보았다. 차의 앞뒤로 보이는 흰 선이 기준 경로다. 왼쪽은 02장 그대로라 선이 차의 가운데에서 벗어나 있고, 오른쪽은 커브를 알려 준 뒤라 선 위를 달린다. [film_drives.py](film_drives.py)로 찍었다.

제어기마다의 실험은 [PID](../01_pid/README.md), [Pure Pursuit](../02_pure_pursuit/README.md), [Stanley](../03_stanley/README.md), [LQR](../04_lqr/README.md), [MPC](../05_mpc/README.md)에 있다. 여기서는 다섯을 같은 도로에 세운다.

## 1. 확인할 것

| 원래 결론 | 원래 실험의 값 (S자 도로, 횡오차 RMS) | CARLA에서 달라질 이유 |
| --- | --- | --- |
| robust 튜닝에서 MPC가 가장 정확하다 | MPC 0.5 cm, LQR과 Pure Pursuit 1.2 cm | 제어기가 믿는 차와 실제 차가 더는 같은 식이 아니다 |
| PID가 가장 부정확하다 | 5.3 cm | PID는 커브를 모르는데, 실제 도로의 커브는 길다 |
| 1 m 벗어나도 다섯 모두 돌아온다 | RMS 15~17 cm | 바퀴가 더 빠르고, 지연의 종류가 다르다 |

## 2. 시험 조건

| 도로 | 지도 | 길이 | 속도 | 첫 긴 커브 |
| --- | --- | ---: | ---: | ---: |
| 도심 | Town10HD | 340 m | 5, 10 m/s | 끝쪽의 반지름 51 m |
| 고속도로 | Town04 | 530 m | 15 m/s | 반지름 약 90 m |

- **차**: Tesla Model 3. 어느 구성이든 설계에는 [측정한 값](../../00_vehicle_measurement/README.md)을 쓴다. 제어기 코드는 02장의 것을 고치지 않는다
- **재는 것**: 뒷바퀴 축의 횡오차. 경로 위에서 출발한 주행과 1 m 왼쪽에서 출발한 주행
- **원래 실험과 다른 점**: 도로가 실제 지도이고, 차가 미끄러진다. 다른 차는 없고 신호등은 모두 초록이다

| 구성 | 게인 | 커브에서 필요한 방향각 오차 | PID의 커브 조향 |
| --- | --- | --- | --- |
| 02장 그대로 | 02장의 robust 튜닝 | 모른다 | 없다 |
| 보정과 튜닝 | 이 차의 모델에서 속도마다 다시 고른 값 | 식 (1)로 뺀다 | $\arctan(L\kappa)$를 더한다 |

튜닝은 [측정한 값으로 만든 모델](../../twin.py)에서 차선 변경과 반지름 60 m의 커브로 했다. 시험하는 두 도로는 넣지 않았고, 점수는 02장과 같다.

## 3. 예측

타이어가 미끄러지므로 차는 커브에서 안쪽을 비스듬히 봐야 한다([유도](../../00_vehicle_measurement/README.md#3-수식-유도)).

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (1)
$$

![경로에서 밀려난 차](../../../assets/figures/carla_controllers.svg)

제어기는 이것을 고쳐야 할 오차로 본다. 고치려는 힘과 횡오차를 줄이려는 힘이 비기는 곳, 즉 경로에서 조금 밀려난 곳에 차가 자리 잡는다. 그곳은 제어기마다 손으로 풀 수 있다. 유도는 각 문서에 있다.

| 제어기 | 커브에서 자리 잡는 횡오차 | 식 |
| --- | --- | ---: |
| [LQR](../04_lqr/README.md) | $e = -\dfrac{k_\theta}{k_e}\theta_e$ | (2) |
| [Pure Pursuit](../02_pure_pursuit/README.md) | $e = -l_d\theta_e$ | (3) |
| [PID](../01_pid/README.md) | $e = -\dfrac{\arctan(L\kappa) + k_d v\theta_e}{k_p}$ | (4) |
| [Stanley](../03_stanley/README.md) | $e = -\left(\dfrac{v}{k} + L\right)\theta_e + \dfrac{L^2\kappa}{2}$ | (5) |
| 보정: 제어기에 넘기는 방향각 | $\theta_e \leftarrow \theta_e - \dfrac{\kappa v^2}{cg}$ | (6) |
| 보정한 뒤의 Stanley | $e = \dfrac{L^2\kappa}{2} - L\theta_e$ | (7) |

**방향각을 횡오차보다 중요하게 보는 제어기일수록 더 많이 밀려난다.** 식 (6)의 곡률은 경로에서 읽는다. 측정한 회전 속도로 계산하면 차의 움직임이 다시 입력으로 들어가 흔들림을 줄이는 힘이 약해진다.

> **예측**
> 1. 02장 그대로면 식 (2)~(5)만큼 밀려난다.
> 2. 식 (6)으로 보정하면 Stanley를 뺀 넷은 0에, Stanley는 식 (7)에 자리 잡는다.
> 3. 측정한 모델은 CARLA의 횡오차 RMS를 맞힌다.

MPC는 식으로 풀지 않고 모델로만 예측했다. 식 (1)~(5)는 평지의 원에서 먼저 확인했고 두 도로는 그 뒤에 처음 달렸다. 식 (7)은 예외다. 처음 만든 보정이 Stanley의 앞바퀴 위치까지 옮겨 버린 것을 도로의 결과에서 보고, 고친 뒤에 세웠다.

## 4. 결과

전체 표는 [results/tables.md](results/tables.md)에 있다.

### 4.1 커브 안에서 자리 잡는 곳

첫 긴 커브의 마지막 4분의 1에서 평균한 횡오차 [cm]다. 양수는 커브 안쪽이다.

| 제어기 | 10 m/s 그대로, 예측 | CARLA | 15 m/s 그대로, 예측 | CARLA | 10 m/s 보정, 예측 | CARLA | 15 m/s 보정, 예측 | CARLA |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | -23.1 | -22.9 | -24.5 | -23.9 | 0.0 | -0.2 | 0.0 | 0.6 |
| Pure Pursuit | -8.5 | -8.3 | -10.8 | -10.5 | 0.0 | 0.1 | 0.0 | 0.4 |
| Stanley | -2.5 | -2.4 | -13.9 | -13.2 | 4.6 | 4.7 | -0.4 | 0.1 |
| LQR | -7.3 | -7.5 | -10.5 | -10.1 | 0.0 | -0.2 | 0.0 | 0.4 |
| MPC | - | -7.5 | - | -10.3 | - | -0.2 | - | 0.5 |

**예측 1과 2가 맞다.** 손으로 푼 식과 CARLA가 1 cm 안에서 맞는다.

### 4.2 도로 전체

![두 구성의 횡오차](results/comparison.png)

실선이 CARLA, 점선이 모델이다. 왼쪽과 오른쪽의 세로축이 다르다. 표는 횡오차 RMS [cm]다.

| 제어기 | 원래 실험: S자, 10 m/s | 5 m/s 그대로 | 5 m/s 보정 | 10 m/s 그대로 | 10 m/s 보정 | 15 m/s 그대로 | 15 m/s 보정 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | 5.3 | 10.7 | 0.4 | 14.6 | 1.5 | 14.0 | 1.2 |
| Pure Pursuit | 1.2 | 2.5 | 0.6 | 5.5 | **0.3** | 6.4 | 0.6 |
| Stanley | 2.7 | 4.6 | 5.1 | 1.4 | 3.0 | 7.7 | 0.6 |
| LQR | 1.2 | 1.2 | 0.4 | 4.8 | 1.3 | 6.2 | 1.2 |
| MPC | **0.5** | 1.1 | **0.3** | 4.8 | 0.7 | 6.2 | 0.8 |

- **예측 3이 맞다.** 60번의 주행에서 모델과 CARLA의 차이는 중앙값 0.15 cm(2.2%), 최대 0.53 cm다.
- **"MPC가 가장 정확하다"는 결론은 그대로 옮기면 사라진다.** 10 m/s에서 LQR과 MPC가 똑같이 4.8 cm다. 밀려남이 더 커서 둘의 차이를 덮는다.
- **Stanley가 10 m/s에서 1등인 것은 우연이다.** 식 (5)의 두 항이 이 속도에서 서로 지워진다. 5 m/s에서는 안쪽, 15 m/s에서는 바깥쪽으로 밀려난다. 보정하면 앞바퀴를 경로에 맞추는 본래 모습대로 식 (7)만큼 안쪽을 돈다.
- **PID가 꼴찌인 것은 커브를 몰랐기 때문이다.** 곡률 항을 받으면 LQR과 비슷해진다.
- **보정한 뒤의 차이는 커브의 입구에 있다.** 지도의 커브는 완화 구간이 거의 없이 시작된다. 미리 보고 꺾는 Pure Pursuit과 MPC는 최대 2~4 cm, 지금 곡률만 보는 PID와 LQR은 7~8 cm다(10 m/s).

### 4.3 1 m 벗어난 출발

횡오차가 10 cm 안에 들어와 2초 동안 머물 때까지의 시간이다.

| 제어기 | 10 m/s 그대로 [s] | 넘어간 거리 [cm] | 10 m/s 보정 [s] | 넘어간 거리 [cm] | 15 m/s 보정 [s] | 넘어간 거리 [cm] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | 1.1 | 1 | 1.0 | 6 | 0.9 | 1 |
| Pure Pursuit | 1.8 | 11 | 1.6 | 13 | 1.9 | 21 |
| Stanley | 1.5 | 0 | 1.5 | 0 | 0.9 | 4 |
| LQR | 1.6 | 11 | 0.9 | 10 | 1.5 | 19 |
| MPC | 1.5 | 10 | 1.6 | 11 | 1.5 | 24 |

다섯 모두 2초 안에 돌아온다. 원래 결론과 같다. 02장 그대로 15 m/s로 달리면 10초가 넘게 걸리는데, 출발하자마자 커브라서 커브가 끝날 때까지 10 cm 넘게 밀려나 있기 때문이다.

## 5. 달라진 이유

차이의 원인은 미끄럼각 하나였다. 식 (6) 한 줄을 더하면 밀려남이 사라진다. 제어기 코드는 그대로 두고 [twin.py](../../twin.py)의 `Compensated`가 바깥에서 감싼다.

```python
curvature = path.curvature[path.nearest_index(state)]
yaw = state.yaw - self.params.slip(curvature, state.v)             # 식 (6)
accel, steer = self.controller(replace(state, yaw=yaw), path)
```

밀려남은 게인을 키워도 줄어들지만 그 길은 위험하다. 02장에서 횡오차가 가장 작았던 LQR은 도심의 첫 커브에서 네 번 모두 길을 벗어났다. 까닭은 [LQR의 5절](../04_lqr/README.md#5-달라진-이유)에서 확인했다.

원래 코드에 넣는 값도 두 가지를 바꿔야 했다.

- **조향각**: 제어기가 받는 `state.steer`에 바퀴의 각도 대신 차가 실제로 돌고 있는 만큼의 각도 $\arctan(Lr/v)$를 넣는다. $r$은 차가 도는 속도다. 이 차에서 늦는 것은 바퀴가 아니라 차체다
- **MPC의 제약**: 02장의 MPC는 한 번에 바꿀 수 있는 조향각을 지연으로 계산한다. 이 차에서는 바퀴의 속도가 정하므로 그 값을 넣었다

보정하고 나면 다섯이 모두 쓸 만하다. 이 정도의 차이보다 [센서의 잡음](../../04_estimation/02_ekf_ukf/README.md)이 훨씬 크다.

## 6. 한계

- **상태를 정확히 안다**: 시뮬레이터의 참값을 썼다.
- **미끄러지지 않는 차다**: CARLA의 기본 타이어는 [실제보다 훨씬 강하다](../../00_vehicle_measurement/README.md#63-한계와-페달).
- **$c$를 안다**: 식 (6)은 측정한 타이어 강성을 쓴다. 실제 차에서는 타이어와 노면에 따라 바뀐다.
- **조건마다 한 번 달렸다**: 잡음이 없어 반복해도 거의 같지만, 순위의 작은 차이에 의미를 두지 않는다.

## 참고 자료

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>제어기들을 타이어가 있는 시뮬레이터에서 비교했다. 속도가 오르면 운동학 기반 제어기가 밀려나는 것도 보인다.
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>운동학 모델로 만든 MPC를 실제 차에서 시험했다.
