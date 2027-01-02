<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# ESKF

> **한 줄 요약**: 자세는 회전 행렬로 그대로 적분하고, Kalman filter는 그 옆의 작은 오차만 추정한다.
>
> **이름 풀이**: ESKF = Error-State Kalman Filter, 오차 상태 칼만 필터
>
> **줄임말**: IMU(Inertial Measurement Unit, 관성 측정 장치) · GPS(Global Positioning System, 위성 측위 시스템) · NEES(Normalized Estimation Error Squared, 정규화 추정 오차 제곱) · RMSE(Root Mean Square Error, 오차의 제곱평균제곱근) · LiDAR(Light Detection and Ranging, 레이저 거리 센서) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [Kalman Filter](../01_kalman_filter/README.md), [EKF와 UKF](../02_ekf_ukf/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 04_estimation/04_eskf/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/eskf/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/04_estimation/04_eskf/README.md)

![ESKF의 흐름](../../assets/figures/eskf_loop.svg)

## 1. 직관

IMU는 1초에 100번 가속도와 각속도를 알려 준다. 매끄럽지만 적분할수록 틀어진다. GPS는 1초에 한 번뿐이고 1 m씩 튀지만 틀어지지 않는다. 서로의 약점을 메운다.

문제는 3차원 자세다. 회전 행렬은 숫자가 9개지만 자유도는 3이라, 더하고 평균 내면 더는 회전이 아니다. Error-State Kalman Filter(ESKF)는 자세를 직접 추정하지 않는다. IMU로 적분한 자세를 기준으로 두고, **기준에서 얼마나 틀렸는지**만 추정한다. 오차는 작으므로 숫자 3개짜리 보통의 벡터로 다룰 수 있다.

GPS는 위치만 준다. 핵심 질문은 이것이다. **위치만 재는데 방향각과 센서 편향은 어떻게 알아내며, 언제 알아낼 수 없는가?**

![움직이는 예시](results/animation.gif)

60초에 GPS가 끊긴다. 오차가 커지는 만큼 필터가 믿는 불확실성(원과 점선)도 함께 커진다.

## 2. 문제 정의

- **입력**: IMU의 가속도와 각속도 (100 Hz), GPS 위치 (1 Hz)
- **출력**: 위치, 속도, 자세, 두 센서의 편향과 15차원 오차 공분산
- **가정**: 중력의 방향과 크기를 알고, GPS 안테나는 IMU와 같은 자리에 있다

| 기호 | 의미 |
| --- | --- |
| $p, v, R$ | 기준 위치, 속도, 자세 (차량 → 세계) |
| $b_a, b_g$ | 가속도계와 자이로의 편향 |
| $\delta x$ | 오차 $(\delta p, \delta v, \delta\theta, \delta b_a, \delta b_g)$ |
| $a_m, \omega_m$ | IMU가 잰 가속도와 각속도 |
| $[a]_\times$ | $[a]_\times b = a \times b$인 행렬 |
| $\mathbf{g}, g$ | 아래를 향하는 중력 벡터와 그 크기 (9.81 m/s²) |
| $T$ | IMU의 시간 간격 (0.01 s) |

## 3. 수식 유도

**1단계. 기준을 적분한다.** 가속도계는 중력에 버티는 힘까지 재므로, 세계 좌표로 돌린 뒤 중력을 더한다.

$$
\dot{p} = v, \qquad \dot{v} = R(a_m - b_a) + \mathbf{g}, \qquad \dot{R} = R[\omega_m - b_g]_\times \qquad (1)
$$

**2단계. 오차를 정의한다.** 자세의 오차만 덧셈이 아니라 곱셈이다.

$$
R_{true} = R \exp([\delta\theta]_\times) \approx R(I + [\delta\theta]_\times) \qquad (2)
$$

**3단계. 오차의 운동을 구한다.** 식 (2)를 식 (1)에 넣고, 외적의 순서를 바꾸면 부호가 바뀐다는 성질 $\delta\theta \times a = -a \times \delta\theta$를 쓴다. 오차끼리의 곱은 버린다. $a = a_m - b_a$, $\omega = \omega_m - b_g$라고 하면

$$
\dot{\delta p} = \delta v, \qquad \dot{\delta v} = -R[a]_\times \delta\theta - R \delta b_a, \qquad \dot{\delta\theta} = -[\omega]_\times \delta\theta - \delta b_g \qquad (3)
$$

이다. 오차에 대해 선형이므로 공분산은 Kalman filter의 예측 식으로 계산한다.

**4단계. GPS로 고치고 주입한다.** 측정은 위치 오차만 본다. 얻은 $\delta x$를 기준에 넣고 오차는 0으로 되돌린다. 자세는 곱하고 나머지는 더한다.

$$
\delta x = K(z - p), \qquad R \leftarrow R \exp([\delta\theta]_\times) \qquad (4)
$$

기준이 바뀌었으므로 자세 오차의 공분산도 $I - [\delta\theta]_\times/2$로 옮겨 준다.

## 4. 분석과 예측

**IMU만 쓰면 얼마나 가는가.** 식 (3)을 적분한다. 기울기 오차 $\alpha$는 중력의 일부를 가속도로 착각하게 하고, 자이로 편향은 그 기울기를 계속 키운다.

$$
e_{tilt} = \frac{g\alpha t^2}{2}, \qquad e_{accel} = \frac{b_a t^2}{2}, \qquad e_{gyro} = \frac{g b_g t^3}{6} \qquad (5)
$$

**무엇이 보이는가.** 가속도계가 재는 힘은 수평 가속도와, 중력에 버티는 연직 성분으로 나뉜다. 연직축 둘레로 $\delta\psi$만큼 방향을 잘못 알면 수평 성분만 엉뚱한 쪽으로 돌아간다. 이때 생기는 속도 오차의 변화율은

$$
|\dot{\delta v}| = a_h |\delta\psi| \qquad (6)
$$

이다. $a_h$는 수평 가속도다. 등속 직진이면 0이므로 방향각이 틀려도 위치에 아무 흔적이 없다.

기울기는 중력 때문에 늘 흔적을 남기지만, 가속도 편향도 똑같은 흔적을 남긴다. 직진만 하면 둘의 합만 알 수 있어 기울기 오차는 편향의 초기 불확실성에 해당하는 $0.05/9.81$ rad, 즉 $0.29^\circ$ 근처에 머문다.

> **예측**
> 1. 60초 동안 GPS가 없으면 0.01 deg/s의 자이로 편향만으로 62 m가 틀어진다.
> 2. 등속 직진에서는 방향각 오차가 줄지 않고 자이로 편향 때문에 커지며, 기울기 오차는 $0.29^\circ$ 근처에서 멈춘다. S자로 달리면 둘 다 줄어든다.
> 3. 방향각을 모르더라도 필터는 모른다고 정확히 말한다. NEES의 평균은 15다.

## 5. 구현

[eskf.py](eskf.py)에서 식 (3)을 이산화한 부분이다.

```python
F = np.eye(15)
F[P, V] = dt * np.eye(3)
F[V, TH] = -self.R @ skew(a) * dt
F[V, BA] = -self.R * dt
F[TH, TH] = turn.T
F[TH, BG] = -dt * np.eye(3)
```

`P`, `V`, `TH`, `BA`, `BG`는 15차원 벡터의 세 칸씩을 가리키는 `slice`다. 수식의 블록과 코드의 줄이 하나씩 대응한다.

부호를 틀리기 쉬우므로 검증할 수 있게 실험을 짰다. IMU 값은 이산 적분으로 참 궤적이 정확히 나오도록 만들었다. 그래서 잡음을 끄면 남는 오차는 모두 일부러 넣은 오차의 결과이고, 식 (5)와 바로 비교할 수 있다.

## 6. 실험

**조건**: 10 m/s, GPS 잡음 1 m. 초기 표준편차는 위치 1 m, 속도 0.5 m/s, 자세 $3^\circ$, 가속도 편향 0.05 m/s², 자이로 편향 0.1 deg/s다. 6.1은 잡음 없이 한 번, 나머지는 60회 돌렸다. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 IMU만으로 달리기

![표류](results/drift.png)

오차를 하나씩만 켰다. 칸의 값은 예측 / 측정이다.

| 오차의 원인 | 10초 [m] | 30초 [m] | 60초 [m] |
| --- | ---: | ---: | ---: |
| 기울기 0.1 deg | 0.86 / 0.86 | 7.70 / 7.70 | 30.82 / 30.82 |
| 가속도 편향 0.01 m/s² | 0.50 / 0.50 | 4.50 / 4.50 | 18.00 / 18.00 |
| 자이로 편향 0.01 deg/s | 0.29 / 0.28 | 7.70 / 7.70 | 61.64 / 61.62 |

예측 1이 맞다. 이 크기에서는 30초까지 기울기가, 그 뒤로는 자이로 편향이 가장 큰 원인이다.

### 6.2 직진하면 방향을 모른다

![관측 가능성](results/observability.png)

60초 주행의 마지막 10초다.

| 주행 | 위치 RMSE (축별) [m] | 방향각 RMSE [deg] | 필터가 믿는 값 [deg] | 기울기 RMSE [deg] | NEES (10초 이후) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 등속 직진 | 0.50 | 6.11 | 6.07 | 0.283 | 16.3 |
| S자 | 0.52 | 1.18 | 1.18 | 0.173 | 16.3 |

예측 2가 맞다. 직진에서 방향각 오차는 $3^\circ$ 근처에서 시작해 $6^\circ$를 넘었고, 기울기 오차는 $0.283^\circ$였다. 그런데도 **두 주행의 위치 오차는 거의 같다.** 위치만 보고 필터가 잘 돈다고 판단하면 방향각이 $6^\circ$ 틀린 것을 놓친다.

예측 3은 절반만 맞다. 방향각은 모르는 만큼 모른다고 말한다. 그러나 NEES는 15가 아니라 16.3이다. 40초짜리 S자를 80회 돌린 별도의 시험에서도 $16.4 \pm 0.6$이어서 우연만으로 보기는 어렵다. 식 (2)와 (3)에서 버린 2차 항 때문에 조금 과신하는 것으로 의심되지만, 따로 떼어 확인하지는 않았다.

### 6.3 GPS가 끊기면

S자로 60초를 달린 뒤 GPS를 껐다.

| 끊긴 시간 [s] | 수평 위치 RMSE [m] | 필터가 믿는 값 [m] |
| ---: | ---: | ---: |
| 0 | 0.70 | 0.79 |
| 5 | 1.62 | 1.73 |
| 10 | 3.18 | 3.21 |
| 30 | 18.02 | 17.53 |
| 60 | 83.91 | 82.87 |

필터는 60초 뒤에도 자기 오차의 크기를 1% 남짓한 차이로 맞혔다. 이 조건에서 오차는 5초 만에 차선 폭 3.5 m의 절반에 가까워진다. 터널을 지나려면 바퀴 속도나 LiDAR 같은 다른 센서가 필요하다.

**정리**: ESKF로 무엇을 알 수 있는지는 센서뿐 아니라 **차가 어떻게 움직였는가**로 정해진다.

## 7. 한계

- **초기 자세가 어느 정도 맞아야 한다**: 오차가 작다는 가정 위에 있다. 방향을 전혀 모르면 먼저 [Particle Filter](../03_particle_filter/README.md)처럼 넓게 찾는 방법이 필요하다.
- **이상치를 거르지 않는다**: 건물에 반사된 GPS가 들어오면 끌려간다. 실제로는 측정과 예측의 차이가 공분산에 비해 너무 크면 버린다.
- **실험이 이상적이다**: 센서의 시간 지연, 안테나와 IMU 사이의 거리, 차체의 진동이 없다.

## 8. 확인 문제

1. 직선 도로에서 차선을 바꾸지 않고 방향각을 알아내려면 어떻게 해야 하는가?

<details><summary>답</summary>

가속하거나 브레이크를 밟으면 된다. 식 (6)의 $a_h$는 수평 가속도이기만 하면 되므로 종방향이어도 된다. 회전만 정보를 주는 것이 아니다.

</details>

2. 자이로를 편향이 10배 작은 것으로 바꾸면 GPS 없이 버티는 시간은 10배가 되는가? 자이로 편향만 있다고 하자.

<details><summary>답</summary>

아니다. 식 (5)에서 오차는 $t^3$에 비례하므로 같은 오차에 이르는 시간은 $10^{1/3} \approx 2.2$배가 된다.

</details>

## 참고 자료

**논문**

1. S. I. Roumeliotis, G. S. Sukhatme, G. A. Bekey, [Circumventing Dynamic Modeling: Evaluation of the Error-State Kalman Filter Applied to Mobile Robot Localization](https://doi.org/10.1109/ROBOT.1999.772597), ICRA, 1999<br>관성 센서로 나아가고 오차만 추정하는 까닭. 로봇 분야의 대표 논문.
2. S. Hong, M. H. Lee, H.-H. Chun, S.-H. Kwon, J. L. Speyer, [Observability of Error States in GPS/INS Integration](https://doi.org/10.1109/TVT.2004.841540), IEEE Transactions on Vehicular Technology, 2005<br>차의 움직임에 따라 어떤 오차를 알 수 있게 되는가. 6.2절과 바로 이어진다.
3. J. Solà, [Quaternion Kinematics for the Error-State Kalman Filter](https://arxiv.org/abs/1711.02508), arXiv, 2017<br>모든 식을 처음부터 유도하는 튜토리얼.

**더 볼 것**

- [SLAM in Autonomous Driving](https://github.com/gaoxiang12/slam_in_autonomous_driving): ESKF와 LiDAR SLAM 책의 C++ 코드
