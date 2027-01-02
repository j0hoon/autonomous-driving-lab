<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Pure Pursuit

> **한 줄 요약**: 경로 위 앞쪽의 한 점을 정하고, 그 점을 지나는 원호를 따라가도록 조향한다.
>
> **이름 풀이**: Pure Pursuit = 순수 추적. 앞의 목표점을 뒤쫓는다는 뜻
>
> **줄임말**: RMS(Root Mean Square, 제곱평균제곱근) · MPC(Model Predictive Control, 모델 예측 제어) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 02_control/02_pure_pursuit/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/pure_pursuit/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/02_control/02_pure_pursuit/README.md)

![Pure Pursuit 기하](../../assets/figures/pure_pursuit_geometry.svg)

## 1. 직관

운전할 때 우리는 바퀴 바로 앞이 아니라 조금 먼 곳을 보고 핸들을 돌린다. Pure Pursuit도 같다. 거리 $l_d$만큼 앞에 있는 경로 위의 점을 목표점으로 잡고, 현재 위치에서 목표점까지 부드럽게 이어지는 원호를 그린다.

- 가까이 보면 경로에 빠르게 붙지만 핸들이 흔들린다.
- 멀리 보면 부드럽지만 코너를 가로지른다.

![전방 주시 거리에 따른 주행](results/animation.gif)

10 m/s로 같은 S자 도로를 달린 실제 시간의 기록이다. 주황색 점이 목표점, 주황색 선이 따라갈 원호다.

이 주제의 핵심 질문은 하나다. **얼마나 앞을 봐야 하는가?**

## 2. 문제 정의

- **입력**: 차량 상태 $(x, y, \theta)$, 기준 경로
- **출력**: 조향각 $\delta$
- **가정**: 타이어가 미끄러지지 않는다 ([kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.md))

| 기호 | 의미 |
| --- | --- |
| $l_d$ | 전방 주시 거리 (lookahead) |
| $\alpha$ | 차량 방향과 목표점 방향 사이의 각 |
| $R, \kappa$ | 원호의 반지름과 곡률, $\kappa = 1/R$ |
| $L$ | 축간거리 |
| $e, \theta_e$ | 횡방향 오차, 방향각 오차 |
| $\tau$ | 조향 액추에이터의 시간 상수 |

## 3. 수식 유도

**1단계. 원호의 반지름을 구한다.** 원호는 뒷바퀴 축에서 차량 방향에 접하므로, 현(chord) $l_d$에 대한 중심각은 $2\alpha$다. 현의 길이 공식에서

$$
l_d = 2R \sin\alpha \quad\Rightarrow\quad \kappa = \frac{1}{R} = \frac{2\sin\alpha}{l_d} \qquad (1)
$$

**2단계. 곡률을 조향각으로 바꾼다.** Kinematic bicycle model에서 $\tan\delta = L\kappa$이므로

$$
\delta = \arctan\left(\frac{2L\sin\alpha}{l_d}\right) \qquad (2)
$$

이것이 Pure Pursuit의 전부다.

## 4. 분석과 예측

직선 도로에서 오차가 작다고 하면 $\alpha \approx -\theta_e - e/l_d$이다. 식 (1)에 넣으면

$$
\dot{e} = v\theta_e, \qquad \dot{\theta}_e = v\kappa = -\frac{2v}{l_d}\theta_e - \frac{2v}{l_d^2}e
$$

두 식을 합치면 2차 시스템이 된다.

$$
\ddot{e} + \frac{2v}{l_d}\dot{e} + \frac{2v^2}{l_d^2}e = 0, \qquad \omega_n = \frac{\sqrt{2} v}{l_d}, \quad \zeta = \frac{1}{\sqrt{2}} \qquad (3)
$$

감쇠비가 $l_d$와 무관하게 항상 0.707이다. 즉 **이상적인 차량에서는 아무리 가까이 봐도 불안정해지지 않는다.** 그렇다면 실제로 핸들이 흔들리는 이유는 무엇일까?

답은 조향 지연이다. 조향각이 명령을 시간 상수 $\tau$로 따라간다면 특성방정식은 3차가 된다.

$$
\tau s^3 + s^2 + \frac{2v}{l_d}s + \frac{2v^2}{l_d^2} = 0
$$

Routh 판정법을 적용하면 안정 조건은 다음과 같다.

$$
l_d > \tau v \qquad (4)
$$

제어 명령은 주기 $T_c$ 동안 유지되므로 평균 $T_c/2$의 지연이 더해진다. 이를 포함한 경계는 닫힌 식이 아니지만 수치로 풀 수 있고, $\tau = 0.2$ s, $T_c = 0.05$ s에서는 $l_d > 0.27v$가 된다.

> **예측**
> 1. 안정 경계는 속도에 비례한다.
> 2. 그 기울기는 $\tau = 0.2$가 아니라 제어 주기를 포함한 $0.27$이다.
> 3. $l_d$를 키우면 안정해지는 대신 추종 오차가 커진다.

## 5. 구현

핵심은 [pure_pursuit.py](pure_pursuit.py)의 네 줄이다.

```python
dx, dy = goal_x - state.x, goal_y - state.y
alpha = np.arctan2(dy, dx) - state.yaw
curvature = 2.0 * np.sin(alpha) / np.hypot(dx, dy)          # 식 (1)
return 0.0, float(np.arctan(self.wheelbase * curvature))    # 식 (2)
```

목표점은 차량과 가장 가까운 경로점에서 시작해 앞으로 가면서, 거리가 처음으로 $l_d$ 이상이 되는 점이다. 가장 가까운 점부터 찾아야 이미 지나온 뒤쪽 점을 고르지 않는다.

## 6. 실험

**조건**: 축간거리 2.7 m, $\tau$ = 0.2 s, 제어 주기 0.05 s, 일정한 속도. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 안정 경계

![안정 경계](results/stability.png)

왼쪽은 0.5 m 벗어난 상태에서 출발한 결과다. $l_d$ = 1.5 m에서는 발산하다가 조향 속도와 조향각의 한계 때문에 큰 진동으로 남는다.

| v [m/s] | 예측: 조향 지연만 [m] | 예측: 제어 주기 포함 [m] | 측정 [m] |
| ---: | ---: | ---: | ---: |
| 5 | 1.00 | 1.35 | 1.31 |
| 10 | 2.00 | 2.70 | 2.61 |
| 15 | 3.00 | 4.06 | 4.01 |
| 20 | 4.00 | 5.41 | 5.31 |

예측 1과 2가 모두 맞다. 제어 주기를 포함한 예측은 측정값과 약 4% 이내로 일치한다. 0.05초의 제어 주기를 무시하면 필요한 거리를 약 26% 작게 잡게 된다.

### 6.2 추종 성능

![추종 성능](results/tracking.png)

v = 10 m/s에서의 결과다.

| 시나리오 | $l_d$ [m] | 횡오차 RMS [m] | 횡오차 최대 [m] | 조향 속도 RMS [deg/s] |
| --- | ---: | ---: | ---: | ---: |
| 차선 변경 | 3 | 0.007 | 0.020 | 1.86 |
| 차선 변경 | 5 | 0.007 | 0.021 | 1.19 |
| 차선 변경 | 20 | 0.181 | 0.500 | 0.33 |
| S자 도로 | 3 | 0.010 | 0.036 | 2.45 |
| S자 도로 | 5 | 0.010 | 0.055 | 1.34 |
| S자 도로 | 20 | 0.389 | 0.580 | 0.94 |

예측 3은 $l_d$ = 5 m 이상에서 맞다. 반면 3 m에서는 5 m보다 RMS 오차가 줄지 않고 조향 속도만 1.6~1.8배로 커진다. 안정 경계(2.6 m)에 가까워 진동이 늘어난 만큼 이득이 사라지기 때문이다.

**정리**: 안정 경계가 속도에 비례하므로 $l_d$도 속도에 비례해 키워야 한다. 이 조건에서는 경계의 약 2배인 $l_d \approx 0.5v$가 좋은 출발점이다.

## 7. 한계

- **코너를 가로지른다**: 목표점 하나만 보고 그 사이의 경로 모양은 무시한다.
- **고속에서 부정확하다**: 타이어 미끄러짐을 고려하지 않는다. 이 실험의 차량도 미끄러지지 않으므로, 실제 고속 주행 성능은 여기서 확인할 수 없다.
- **제약을 모른다**: 조향 한계나 승차감을 직접 다루지 못한다. 이 문제는 이후 MPC에서 다룬다.

## 8. 확인 문제

1. 조향 지연이 $\tau$ = 0.4 s인 차량이 20 m/s로 달린다. 제어 주기를 무시할 때 $l_d$는 최소 얼마여야 하는가?

<details><summary>답</summary>

식 (4)에서 $l_d > \tau v = 8$ m. 제어 주기 지연이 있으면 더 커야 한다.

</details>

2. 식 (3)에서 $\zeta$가 $l_d$와 무관한데, 왜 $l_d$를 키우면 더 부드러워지는가?

<details><summary>답</summary>

$\omega_n = \sqrt{2}v/l_d$가 작아져 반응 자체가 느려지기 때문이다. 또한 느린 반응일수록 조향 지연의 영향도 작아진다.

</details>

## 참고 자료

**논문**

1. R. C. Coulter, [Implementation of the Pure Pursuit Path Tracking Algorithm](https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/), CMU-RI-TR-92-01, 1992<br>기하학적 유도와 전방 주시 거리의 효과를 짧게 정리한 표준 문헌.
2. A. Ollero, G. Heredia, [Stability Analysis of Mobile Robot Path Tracking](https://doi.org/10.1109/IROS.1995.525925), IROS, 1995<br>전방 주시 거리, 속도, 지연에 따른 안정 경계. 6.1절과 바로 이어진다.
3. S. Macenski, S. Singh, F. Martín, J. Ginés, [Regulated Pure Pursuit for Robot Path Tracking](https://doi.org/10.1007/s10514-023-10097-6), Autonomous Robots, 2023 ([무료 공개본](https://arxiv.org/abs/2305.20026))<br>곡률과 장애물에 따라 속도를 조절하는 확장.

**더 볼 것**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)의 Pure Pursuit 예제
