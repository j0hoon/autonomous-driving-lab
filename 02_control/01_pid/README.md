<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PID

> **한 줄 요약**: 경로에서 벗어난 거리, 그 누적, 그 변화율에 각각 게인을 곱해 조향한다.
>
> **이름 풀이**: PID = Proportional-Integral-Derivative, 비례-적분-미분
>
> **줄임말**: LQR(Linear Quadratic Regulator, 선형 이차 조절기) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 02_control/01_pid/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/pid/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/02_control/01_pid/README.md)

![PID 횡방향 제어](../../assets/figures/pid_lateral.svg)

## 1. 직관

차가 차선 왼쪽으로 벗어났다면 오른쪽으로 핸들을 돌린다. PID는 이 행동을 세 가지로 나눈다.

- **P (현재)**: 많이 벗어날수록 많이 돌린다.
- **D (미래)**: 이미 돌아오는 중이면 미리 핸들을 푼다.
- **I (과거)**: 오차가 계속 남아 있으면 조금씩 더 돌린다.

이 주제의 핵심 질문은 하나다. **P만으로는 왜 안 되는가?**

![움직이는 예시](results/animation.gif)

위는 미분 항이 없어 점점 크게 흔들리다 경로를 떠난다. 미분 게인을 키우면 빠르게 가라앉는다.

## 2. 문제 정의

- **입력**: 횡방향 오차 $e$, 방향각 오차 $\theta_e$
- **출력**: 조향각 $\delta$
- **가정**: 타이어가 미끄러지지 않는다 ([kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.md))

| 기호 | 의미 |
| --- | --- |
| $e, \theta_e$ | 횡방향 오차, 방향각 오차 |
| $k_p, k_i, k_d$ | 비례, 적분, 미분 게인 |
| $L, v$ | 축간거리, 속도 |
| $\tau$ | 조향 액추에이터의 시간 상수 |
| $R$ | 도로의 곡률 반지름 |

## 3. 수식 유도

**1단계. 세 항을 더한다.** 왼쪽으로 벗어나면($e > 0$) 오른쪽으로 돌려야($\delta < 0$) 하므로 음의 부호를 붙인다.

$$
\delta = -\left(k_p e + k_i \int e dt + k_d \dot{e}\right) \qquad (1)
$$

**2단계. 미분을 직접 계산하지 않는다.** 측정값을 수치로 미분하면 잡음이 커진다. 횡방향 오차의 변화율은 기하에서 바로 나온다.

$$
\dot{e} = v \sin\theta_e \qquad (2)
$$

## 4. 분석과 예측

직선 도로에서 오차가 작으면 $\ddot{e} = v\dot{\theta}_e = (v^2/L)\delta$다. $k_i = 0$으로 두고 식 (1)을 넣으면

$$
\ddot{e} + \frac{v^2}{L}k_d \dot{e} + \frac{v^2}{L}k_p e = 0 \qquad (3)
$$

$k_d = 0$이면 감쇠항이 사라진다. 스프링에 매달린 추처럼 영원히 흔들린다. **P만으로 경로를 추종할 수 없는 이유다.**

조향 지연 $\tau$를 포함하면 특성방정식은 3차가 된다.

$$
\tau s^3 + s^2 + \frac{v^2}{L}k_d s + \frac{v^2}{L}k_p = 0
$$

Routh 판정법을 적용하면 안정 조건은 다음과 같다.

$$
k_d > \tau k_p \qquad (4)
$$

곡선 도로에서는 다른 문제가 생긴다. 반지름 $R$인 원을 돌려면 조향각 $\arctan(L/R)$을 계속 유지해야 한다. $k_i = 0$이면 이 조향각은 오차에서만 나올 수 있으므로 정상 오차가 남는다.

$$
e_{ss} = -\frac{\arctan(L/R)}{k_p} \qquad (5)
$$

> **예측**
> 1. $k_d = 0$이면 $k_p$와 관계없이 불안정하다.
> 2. 필요한 $k_d$의 최솟값은 $k_p$에 비례하고, 제어 주기 때문에 식 (4)보다 크다.
> 3. 곡선에서는 식 (5)만큼 바깥쪽으로 밀려나고, I항을 넣으면 사라진다.

제어 주기를 포함한 경계는 이산 시간 모델의 고윳값 크기가 1이 되는 지점을 수치로 구한다.

## 5. 구현

핵심은 [pid.py](pid.py)의 네 줄이다.

```python
lateral_error, heading_error = path.errors(state)
self.integral += lateral_error * CONTROL_DT
error_rate = state.v * np.sin(heading_error)                                                   # 식 (2)
return 0.0, -(self.kp * lateral_error + self.ki * self.integral + self.kd * error_rate)        # 식 (1)
```

## 6. 실험

**조건**: 축간거리 2.7 m, $\tau$ = 0.2 s, 제어 주기 0.05 s, v = 10 m/s. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 안정 경계

![안정 경계](results/stability.png)

왼쪽은 0.5 m 벗어난 상태에서 출발한 결과다. $k_d$ = 0에서는 진동이 계속 커진다.

| $k_p$ | 예측: 조향 지연만 | 예측: 제어 주기 포함 | 측정 |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.020 | 0.023 | 0.025 |
| 0.2 | 0.040 | 0.047 | 0.049 |
| 0.4 | 0.080 | 0.098 | 0.100 |
| 0.6 | 0.120 | 0.155 | 0.156 |

예측 1과 2가 모두 맞다. 측정한 경계가 항상 0보다 크고, 제어 주기를 포함한 예측과의 차이는 0.003 이하다.

### 6.2 곡선에서의 정상 오차

![정상 오차](results/steady_error.png)

반지름 50 m인 원을 도는 결과다. 음수는 바깥쪽으로 밀려난 것을 뜻한다.

| $k_p$ | $k_i$ | 예측 [m] | 측정 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0 | -0.539 | -0.534 |
| 0.2 | 0 | -0.270 | -0.268 |
| 0.4 | 0 | -0.135 | -0.134 |
| 0.2 | 0.05 | 0 | -0.008 |

예측 3은 약 1% 이내로 맞다. I항을 넣은 경우에 남은 0.008 m는 아직 수렴하는 중인 값이다.

**정리**: D항은 선택이 아니라 필수이며, $k_d$는 경계인 $0.25k_p$보다 충분히 크게 잡아야 한다.

## 7. 한계

- **도로 곡률을 모른다**: 오차가 생긴 뒤에야 반응한다. 곡률을 미리 반영하는 피드포워드는 [LQR](../04_lqr/README.md)에서 다룬다.
- **게인의 의미가 직관적이지 않다**: 경로의 기하를 이용하는 [Pure Pursuit](../02_pure_pursuit/README.md)은 파라미터가 하나뿐이다.
- **큰 오차에 약하다**: 게인이 크면 조향 한계에 걸려 추종에 실패한다. [종합 비교](../06_comparison/README.md)에서 확인한다.

## 8. 확인 문제

1. $k_p$ = 0.5, $\tau$ = 0.3 s일 때 제어 주기를 무시하면 $k_d$는 최소 얼마여야 하는가?

<details><summary>답</summary>

식 (4)에서 $k_d > 0.3 \times 0.5 = 0.15$. 제어 주기 지연이 있으면 더 커야 한다.

</details>

2. 식 (4)에는 속도가 없다. 그렇다면 속도가 바뀌어도 같은 게인을 써도 되는가?

<details><summary>답</summary>

안정 여부만 보면 지연이 $\tau$뿐일 때 그렇다. 하지만 식 (3)의 계수가 $v^2$에 비례하므로 반응 속도와 감쇠가 달라진다. 또한 빠를수록 반응이 빨라져 제어 주기 지연의 영향이 커지므로, 실제로는 속도에 따라 게인을 바꾼다.

</details>

## 참고 자료

**논문**

1. N. Minorsky, [Directional Stability of Automatically Steered Bodies](https://doi.org/10.1111/j.1559-3584.1922.tb04958.x), Journal of the American Society for Naval Engineers, 1922<br>배의 자동 조타에서 출발한 PID의 원전.
2. R. Marino, S. Scalzi, M. Netto, [Nested PID Steering Control for Lane Keeping in Autonomous Vehicles](https://doi.org/10.1016/j.conengprac.2011.08.005), Control Engineering Practice, 2011<br>차선 유지에 PID를 겹쳐 쓴 예.
3. K. H. Ang, G. Chong, Y. Li, [PID Control System Analysis, Design, and Technology](https://doi.org/10.1109/TCST.2005.847331), IEEE Transactions on Control Systems Technology, 2005 ([무료 공개본](https://eprints.gla.ac.uk/3817/))<br>각 항의 역할, 튜닝, 적분 와인드업 정리.

**더 볼 것**

- K. J. Åström, R. M. Murray, *Feedback Systems*, Princeton University Press
- [Algorithms for Automated Driving](https://github.com/thomasfermi/Algorithms-for-Automated-Driving)의 제어 장
