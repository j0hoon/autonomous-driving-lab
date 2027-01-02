<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Hybrid A\*

> **한 줄 요약**: A\*의 탐색에 차량의 움직임을 넣어, 처음부터 차가 따라갈 수 있는 경로만 찾는다.
>
> **이름 풀이**: Hybrid A\* = 격자 탐색(A\*)과 연속적인 차량 움직임을 섞었다는 뜻
>
> **줄임말**: RMS(Root Mean Square, 제곱평균제곱근) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [A\*](../01_astar/README.md), [Kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 03_planning/02_hybrid_astar/run.py` (약 20초)
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/hybrid_astar/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/03_planning/02_hybrid_astar/README.md)

![A\*와 Hybrid A\*](../../assets/figures/hybrid_astar.svg)

## 1. 직관

A\*의 경로는 칸의 중심을 잇는다. 자동차는 제자리에서 돌 수 없으므로 $90^\circ$로 꺾인 경로를 따라갈 수 없다.

Hybrid A\*는 칸 대신 **차량의 움직임**으로 나아간다. 핸들을 왼쪽, 가운데, 오른쪽으로 두고 조금씩 굴려 본 뒤, 도착한 연속적인 자세를 그대로 저장한다. 격자는 "비슷한 자세를 이미 보았는가"를 판단할 때만 쓴다.

대신 상태에 방향각이 더해져 탐색할 양이 크게 늘어난다. 핵심 질문은 이것이다. **차량의 제약을 지키면서도 탐색을 감당할 수 있는가?**

![움직이는 예시](results/animation.gif)

두 휴리스틱이 같은 빠르기로 탐색한다. 벽을 아는 오른쪽은 5분의 1만 살펴보고 길을 찾아 먼저 출발한다.

## 2. 문제 정의

- **입력**: 장애물 지도, 출발 자세 $(x, y, \theta)$, 목표 자세
- **출력**: 회전 반지름 제한을 지키고 충돌하지 않는 자세의 열
- **가정**: 장애물은 움직이지 않고, 저속이라 타이어가 미끄러지지 않는다

차량은 반지름 1.3 m인 원판 3개로 덮어 충돌을 검사한다.

| 기호 | 의미 |
| --- | --- |
| $R$ | 계획에 쓰는 최소 회전 반지름 |
| $L$ | 축간거리 (2.7 m) |
| $\delta_{p}$ | 계획에 쓰는 최대 조향각 ($30^\circ$) |
| $\sigma$ | 움직임 하나의 부호 있는 길이 (후진은 음수) |
| $\kappa$ | 곡률: $-1/R$, $0$, $1/R$ 중 하나 |
| $r_c$ | 차량을 덮는 원판의 반지름 (1.3 m) |

## 3. 수식 유도

**1단계. 회전 반지름을 정한다.** Bicycle model에서 $\kappa = \tan\delta / L$이므로

$$
R = \frac{L}{\tan\delta_p} = 4.68 \text{ m} \qquad (1)
$$

차량의 조향 한계는 $35^\circ$다. 계획에서 $30^\circ$까지만 쓰고 $5^\circ$는 제어기가 오차를 고칠 여유로 남긴다.

**2단계. 움직임 하나를 정확히 계산한다.** 곡률이 일정하면 차는 원호를 그린다. 시작과 끝을 잇는 현의 방향은 두 방향각의 중간이다.

$$
x' = x + c\cos\left(\theta + \frac{\kappa\sigma}{2}\right), \qquad y' = y + c\sin\left(\theta + \frac{\kappa\sigma}{2}\right), \qquad \theta' = \theta + \kappa\sigma \qquad (2)
$$

$$
c = \sigma\frac{\sin(\kappa\sigma/2)}{\kappa\sigma/2} \qquad (3)
$$

**3단계. 비용을 정한다.** 후진과 잦은 핸들 조작을 피하도록 벌점을 준다.

$$
\Delta g = \lvert\sigma\rvert \cdot (1 \text{ 또는 } 2) + 0.3 \cdot [\text{조향이나 방향이 바뀌면}] \qquad (4)
$$

후진의 계수가 2다.

**4단계. 벽을 아는 휴리스틱을 쓴다.** 방향각과 회전 반지름을 무시하고, 목표에서 거꾸로 푼 2차원 Dijkstra의 거리표 $h_{2D}$를 미리 만든다.

$$
h = \max(h_{euclid}, h_{2D}) \qquad (5)
$$

격자 경로는 실제보다 최대 8.2% 길 수 있으므로([A\*](../01_astar/README.md)의 식 (5)), 구현에서는 표를 1.082로 나누고 한 칸만큼 빼서 과대평가를 줄인다.

**5단계. 목표에 정확히 닿는다.** 정해진 길이로만 움직이면 목표 자세에 정확히 도착하지 못한다. 그래서 확장 도중 가끔 목표까지 **Dubins 곡선**(원호-직선-원호)을 그어 보고, 충돌이 없으면 바로 끝낸다.

## 4. 분석과 예측

전진만으로 돌아 나오려면 얼마나 넓어야 할까? 벽을 정면으로 보고 최대로 꺾으면 뒷바퀴 축은 반지름 $R$인 원을 그리고, 앞바퀴 축은 그보다 바깥의 원을 그린다. 벽까지 필요한 거리는

$$
d_{min} = \sqrt{R^2 + L^2} + r_c = 5.40 + 1.30 = 6.70 \text{ m} \qquad (6)
$$

> **예측**
> 1. 벽을 아는 휴리스틱은 확장하는 노드의 수를 크게 줄인다.
> 2. 벽까지의 거리가 6.70 m보다 짧으면 전진만으로는 해가 없고, 후진을 허용하면 해가 생긴다.
> 3. Hybrid A\*의 경로는 A\*의 경로보다 추종 오차가 작다.

## 5. 구현

[hybrid_astar.py](hybrid_astar.py)에서 이웃을 만드는 부분이 A\*와 다르다.

```python
for direction, turn in primitives:
    s = direction * np.array([0.5, 1.0, ARC])
    x, y, yaw = advance(pose, turn / RADIUS, s)                            # 식 (2), (3)
    arc = np.column_stack([x, y, np.broadcast_to(yaw, s.shape)])
    if world.car_clearance(*arc.T).min() <= 0.0:
        continue
    new = cost + ARC * (1.0 if direction > 0 else REVERSE_COST)            # 식 (4)
```

노드를 구분하는 격자는 1 m × 1 m × $15^\circ$다. 같은 칸에 든 자세 중 하나만 남기므로 **최적성은 보장되지 않는다.** 이것이 "hybrid"의 대가다.

Dubins 곡선은 [dubins.py](dubins.py)에 있다. 무작위 자세 500쌍에서 끝점 오차가 $10^{-13}$ 이하임을 확인했다.

## 6. 실험

**조건**: [A\*](../01_astar/README.md)와 같은 지도, 움직임의 길이 1.5 m. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 벽을 아는 휴리스틱

![탐색](results/search.png)

| 조건 | 확장한 노드 | 경로 길이 [m] | 시간 [s] |
| --- | ---: | ---: | ---: |
| 직선거리 휴리스틱 | 10696 | 90.6 | 9.1 |
| 벽을 아는 휴리스틱 | 2071 | 88.0 | 1.8 |

예측 1이 맞다. 노드가 1/5로 줄었다. 직선거리는 벽 뒤의 막다른 구석까지 모두 살펴보게 만든다.

### 6.2 돌아 나올 공간

출발점을 옮겨 가며 벽을 정면으로 보고 출발했다.

| 벽까지의 거리 [m] | 6.0 | 6.2 | 6.4 | 6.6 | 6.8 | 7.0 |
| --- | --- | --- | --- | --- | --- | --- |
| 전진만으로 찾은 해 | 없음 | 없음 | 없음 | 없음 | 있음 | 있음 |

경계가 6.6 m와 6.8 m 사이에 있어 식 (6)의 6.70 m와 일치한다. 거리가 5 m일 때 후진을 허용하면 살짝 물러났다가 돌아 나오는 경로를 찾는다 (위 그림의 오른쪽).

### 6.3 차가 실제로 따라갈 수 있는가

![추종](results/tracking.png)

두 경로를 [Pure Pursuit](../../02_control/02_pure_pursuit/README.md)으로 3 m/s에서 추종했다.

| 경로 | 횡오차 RMS [m] | 최대 횡오차 [m] | 주행 중 최소 여유 [m] |
| --- | ---: | ---: | ---: |
| A\* | 0.480 | 1.924 | **-0.10 (충돌)** |
| Hybrid A\* | 0.126 | 0.278 | 0.59 |

예측 3이 맞다. A\*는 장애물을 2 m나 키우고 계획했는데도 충돌했다. 차가 경로의 모서리를 따라가지 못해 바깥으로 1.9 m 밀려났기 때문이다. **충돌 없는 경로와 충돌 없는 주행은 다르다.**

**정리**: 차량 모델을 탐색에 넣으면 비용이 늘지만, 좋은 휴리스틱이 그 비용을 상당 부분 되돌려 준다.

## 7. 한계

- **경로가 구불거린다**: 조향이 세 가지뿐이라 직선 구간에서도 좌우로 흔들린다. 실제로는 [최적화](../05_path_optimization/README.md)로 다듬어 쓴다.
- **곡률이 불연속이다**: 직선에서 원호로 바뀔 때 핸들이 순간적으로 돌아야 한다. 저속에서만 괜찮다.
- **시간을 다루지 않는다**: 움직이는 장애물은 피할 수 없다.

## 8. 확인 문제

1. 계획에서 조향 한계 $35^\circ$를 모두 쓰면 어떤 문제가 생기는가?

<details><summary>답</summary>

가장 급한 구간에서 제어기가 더 꺾을 여유가 없다. 바깥으로 밀려났을 때 돌아올 수 없으므로 계획의 안전 여유가 사라진다.

</details>

2. 마지막에 잇는 곡선을 Dubins 대신 Reeds-Shepp으로 바꾸면 무엇이 달라지는가?

<details><summary>답</summary>

Reeds-Shepp 곡선은 후진도 포함한다. 주차처럼 마지막에 후진이 필요한 목표에서 더 빨리 끝난다.

</details>

## 참고 자료

**논문**

1. D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, [Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments](https://doi.org/10.1177/0278364909359210), International Journal of Robotics Research, 2010 ([무료 공개본](https://ai.stanford.edu/~ddolgov/papers/dolgov_gpp_stair08.pdf))<br>두 휴리스틱의 결합을 설명하는 핵심 논문 (무료 링크는 2008년 선행 논문).
2. J. A. Reeds, L. A. Shepp, [Optimal Paths for a Car that Goes Both Forwards and Backwards](https://doi.org/10.2140/pjm.1990.145.367), Pacific Journal of Mathematics, 1990<br>후진을 허용한 최단 경로의 원전.
3. L. E. Dubins, [On Curves of Minimal Length with a Constraint on Average Curvature, and with Prescribed Initial and Terminal Positions and Tangents](https://doi.org/10.2307/2372560), American Journal of Mathematics, 1957<br>전진만 할 때의 최단 경로가 원호와 직선으로 이루어진다는 결과의 원전.

**더 볼 것**

- D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, *Practical Search Techniques in Path Planning for Autonomous Driving*, AAAI Workshop, 2008
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)의 Hybrid A\* 예제
