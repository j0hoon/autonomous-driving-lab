<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Frenet Lattice Planner

> **한 줄 요약**: 도로를 기준으로 부드러운 궤적 후보를 많이 만들고, 안전한 것 중 가장 싼 하나를 고른다.
>
> **이름 풀이**: Frenet = 곡선을 따라 움직이는 좌표계를 만든 수학자 Jean Frédéric Frenet의 이름 · Lattice = 격자. 규칙적으로 늘어놓은 궤적 후보를 뜻한다
>
> **줄임말**: CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [Frenet 좌표계](../../00_foundations/01_frenet/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 03_planning/04_frenet_lattice/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/frenet_lattice/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/03_planning/04_frenet_lattice/README.md)

![Frenet lattice](../../assets/figures/frenet_lattice.svg)

## 1. 직관

도로에서는 지도 전체를 뒤질 필요가 없다. 할 일은 대부분 "차선을 따라가되 조금 왼쪽이나 오른쪽으로 비켜가기"다. 도로를 따라 펼친 Frenet 좌표에서는 이것이 $d$를 얼마로 바꿀지의 문제가 된다.

그래서 도착할 $d$와 걸리는 시간을 몇 가지씩 정해 놓고, 각각을 부드러운 곡선으로 이은 뒤, 부딪히는 것을 버리고 가장 좋은 것을 고른다. 이 과정을 0.2초마다 반복한다.

핵심 질문은 이것이다. **후보를 많이 만들수록 주행이 좋아지는가?**

![움직이는 예시](results/animation.gif)

0.2초마다 후보 81개를 다시 만든다. 빨강은 버린 후보, 초록은 가능한 후보, 주황은 고른 궤적이다.

## 2. 문제 정의

- **입력**: 기준 경로, 현재 상태 $(s, \dot{s}, \ddot{s}, d, \dot{d}, \ddot{d})$, 장애물
- **출력**: 시간에 따른 궤적 $s(t), d(t)$
- **가정**: 장애물은 움직이지 않고, 계획한 궤적을 차가 정확히 따라간다

| 기호 | 의미 |
| --- | --- |
| $T$ | 궤적의 길이 (시간) |
| $d_f$ | 끝에서의 횡위치 |
| $v_f$ | 끝에서의 속도 |
| $D$ | 차선 변경의 폭 |
| $\tau$ | 정규화한 시간 $t/T$ |
| $\kappa$ | 도로의 곡률 |

## 3. 수식 유도

**1단계. 횡방향은 5차 다항식이다.** 승차감을 해치는 jerk의 제곱 적분을 최소로 하자.

$$
\min \int_0^T \dddot{d}(t)^2 dt \qquad (1)
$$

변분법을 쓰면 최적해는 여섯 번 미분한 값이 0이어야 한다. 즉 5차 다항식이고, 계수 6개는 양 끝의 위치, 속도, 가속도로 정해진다.

**2단계. 계수를 구한다.** 시작 상태를 빼고 남은 차이를 $h$, $\Delta v$, $\Delta a$라고 하면 $t^3, t^4, t^5$의 계수는

$$
h = d_f - d_0 - \dot{d}_0 T - \frac{1}{2}\ddot{d}_0 T^2, \qquad \Delta v = \dot{d}_f - \dot{d}_0 - \ddot{d}_0 T, \qquad \Delta a = \ddot{d}_f - \ddot{d}_0 \qquad (2)
$$

$$
c_3 = \frac{20h - 8\Delta v T + \Delta a T^2}{2T^3}, \qquad c_4 = \frac{-15h + 7\Delta v T - \Delta a T^2}{T^4}, \qquad c_5 = \frac{12h - 6\Delta v T + \Delta a T^2}{2T^5} \qquad (3)
$$

**3단계. 종방향은 4차 다항식이다.** 속도만 맞추고 어디까지 갈지는 정하지 않으면 조건이 하나 줄어 4차가 된다.

**4단계. 비용으로 고른다.**

$$
J = w_j \int_0^T (\dddot{d}^2 + \dddot{s}^2) dt + w_t T + w_d d_f^2 + w_v (v_f - v_{ref})^2 \qquad (4)
$$

**5단계. 안 되는 것을 버린다.** 후보를 직교 좌표로 바꾸어 곡률, 횡가속도, 장애물까지의 여유를 검사한다.

## 4. 분석과 예측

정지 상태에서 시작해 폭 $D$만큼 옮기는 차선 변경은 $d(t) = D(10\tau^3 - 15\tau^4 + 6\tau^5)$이다. 두 번 미분해 최댓값을 찾고, 세 번 미분해 적분하면

$$
\max|\ddot{d}| = \frac{10}{\sqrt{3}}\frac{D}{T^2} \approx 5.77\frac{D}{T^2}, \qquad \int_0^T \dddot{d}^2 dt = \frac{720D^2}{T^5} \qquad (5)
$$

곡선 도로에서는 도로를 따라가는 데 필요한 $v^2\kappa$가 더해진다.

$$
a_{max} \approx v^2\kappa + \frac{10}{\sqrt{3}}\frac{D}{T^2} \qquad (6)
$$

> **예측**
> 1. 차선 변경 시간을 두 배로 늘리면 횡가속도는 1/4, jerk 비용은 1/32이 된다.
> 2. 곡선에서는 같은 차선 변경도 $v^2\kappa$만큼 더 힘들다.
> 3. 후보를 늘리면 계산 시간은 비례해 늘고, 주행은 점점 부드러워진다.

## 5. 구현

[lattice.py](lattice.py)는 후보 전체를 배열 하나로 묶어 한꺼번에 계산한다.

```python
s = quartic(s_state, self.speed, self.duration)
d = quintic(d_state, (self.offset, 0.0, 0.0), self.duration)                          # 식 (2), (3)
x, y, yaw, curvature, speed = to_cartesian(self.road, t, evaluate(s, t), evaluate(d, t))
feasible = np.abs(curvature).max(axis=1) < MAX_CURVATURE
feasible &= np.abs(speed**2 * curvature).max(axis=1) < MAX_LATERAL_ACCEL
feasible &= self.road.car_clearance(x, y, yaw).min(axis=1) > self.margin
```

`drive`는 0.2초마다 다시 계획한다. 새 해가 없으면 **직전 궤적을 계속 따라간다.** 이 한 줄이 왜 필요한지는 6.2에서 확인한다.

## 6. 실험

**조건**: v = 10 m/s. 회피 실험은 S자 도로에 장애물 3개를 두고, 끝나는 시간 3가지(3, 4, 5초)와 속도 3가지를 조합했다. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 차선 변경 시간

![차선 변경](results/lane_change.png)

폭 3.5 m, 곡선은 반지름 50 m인 왼쪽 커브다. 값은 최대 횡가속도 [m/s²]이다.

| $T$ [s] | 직선: 예측 | 직선: 측정 | 곡선: 예측 | 곡선: 측정 | jerk² 적분: 예측 | 측정 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 5.05 | 4.96 | 7.05 | 7.00 | 275.62 | 275.64 |
| 3 | 2.25 | 2.21 | 4.25 | 4.23 | 36.30 | 36.30 |
| 4 | 1.26 | 1.25 | 3.26 | 3.25 | 8.61 | 8.61 |
| 6 | 0.56 | 0.56 | 2.56 | 2.55 | 1.13 | 1.13 |

예측 1과 2가 2% 이내로 맞다. 승차감의 기준을 2.5 m/s²로 잡으면 직선에서는 3초면 되지만, 이 커브에서는 6초로도 부족하다.

### 6.2 후보가 많으면 좋은가

![회피](results/avoidance.png)

위 그림의 초록색은 통과한 후보, 분홍색은 버린 후보다.

| 횡방향 후보 | 전체 후보 | 계획 시간 [ms] | 직전 궤적을 안 쓸 때 | jerk² 적분 | 최소 여유 [m] |
| ---: | ---: | ---: | --- | ---: | ---: |
| 3 | 27 | 1.0 | 완주 | 20.2 | 0.33 |
| 5 | 45 | 1.4 | 완주 | 16.4 | 0.30 |
| 9 | 81 | 2.1 | **실패** | 28.7 | 0.29 |
| 17 | 153 | 3.5 | **실패** | 11.9 | 0.29 |
| 33 | 297 | 6.3 | **실패** | 13.0 | 0.29 |
| 65 | 585 | 12.4 | 완주 | 23.7 | 0.28 |

**예측 3은 절반만 맞다.** 시간은 후보의 수에 거의 비례했지만, 주행은 일관되게 좋아지지 않았다. 더 놀라운 것은 후보를 늘리자 **해가 없다며 멈추는 경우**가 생긴 점이다.

실패한 순간을 조사하니 직전 궤적의 여유가 0.292 m였다. 허용 한계 0.3 m보다 8 mm 부족하다.

1. 후보가 촘촘하면 비용이 가장 낮은 궤적은 한계에 거의 붙어 지나간다.
2. 충돌은 약 0.1초 간격의 점에서만 검사한다. 0.2초 뒤 다시 계획하면 검사하는 점이 달라져, 방금 통과한 궤적이 이번에는 한계를 넘은 것으로 나온다.
3. 이미 장애물 옆이라 더 멀리 비켜갈 시간도 없으므로 모든 후보가 탈락한다.

직전 궤적을 계속 쓰게 하자 모든 경우에 완주했다. 주행이 일관되게 부드러워지지 않는 이유도 비슷하다. 식 (4)는 계획 **하나**의 비용이고, 계획을 바꿔 가며 달린 전체 주행의 비용이 아니다.

**정리**: lattice의 품질은 후보의 수보다, 연속된 계획이 서로 모순되지 않게 만드는 데 달려 있다.

## 7. 한계

- **정해 둔 모양만 만든다**: 한 번에 한 방향으로만 비켜가므로, 한 궤적 안에서 S자로 피하는 경로는 만들지 못한다. [최적화 기반 궤적](../05_path_optimization/README.md)은 이 제약이 없다.
- **저속에서는 맞지 않는다**: $d$를 시간의 함수로 두면 거의 멈춘 차가 옆으로 움직이는 궤적이 나올 수 있다. 저속에서는 $d(s)$를 쓴다.
- **큰 여유가 필요하다**: 여유를 강제 조건으로만 두면 한계에 붙는다. 장애물까지의 거리를 비용에도 넣는 것이 일반적이다.

## 8. 확인 문제

1. 폭 3.5 m인 차선 변경에서 횡가속도를 1 m/s² 아래로 유지하려면 직선에서 최소 몇 초가 필요한가?

<details><summary>답</summary>

식 (5)에서 $T \ge \sqrt{5.77 \times 3.5 / 1} \approx 4.5$초다.

</details>

2. 다시 계획할 때 시작 상태로 위치만 쓰고 속도와 가속도를 0으로 두면 어떻게 되는가?

<details><summary>답</summary>

계획이 바뀔 때마다 횡속도와 횡가속도가 끊긴다. 옮겨 가던 차가 매번 처음부터 다시 출발하는 셈이라 차선 변경이 느려지고 핸들이 떨린다.

</details>

## 참고 자료

**논문**

1. M. Werling, J. Ziegler, S. Kammel, S. Thrun, [Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame](https://doi.org/10.1109/ROBOT.2010.5509799), ICRA, 2010<br>종방향과 횡방향의 다항식 후보를 비용으로 고르는 방식의 원전.
2. M. Werling, S. Kammel, J. Ziegler, L. Gröll, [Optimal Trajectories for Time-Critical Street Scenarios Using Discretized Terminal Manifolds](https://doi.org/10.1177/0278364911423042), International Journal of Robotics Research, 2012<br>도착 상태를 몇 개로 나누는 것이 결과에 주는 영향.
3. M. McNaughton, C. Urmson, J. M. Dolan, J.-W. Lee, [Motion Planning for Autonomous Driving with a Conformal Spatiotemporal Lattice](https://doi.org/10.1109/ICRA.2011.5980223), ICRA, 2011 ([무료 공개본](https://www.ri.cmu.edu/publications/motion-planning-for-autonomous-driving-with-a-conformal-spatiotemporal-lattice/))<br>도로 모양에 맞춘 시공간 격자를 탐색하는 다른 계열의 lattice.

**더 볼 것**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)의 Frenet Optimal Trajectory 예제
