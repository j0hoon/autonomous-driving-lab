<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# RRT와 RRT\*

> **한 줄 요약**: 무작위로 찍은 점을 향해 나무를 키우고, RRT\*는 새 점이 생길 때마다 주변 가지를 더 짧게 다시 잇는다.
>
> **이름 풀이**: RRT = Rapidly-exploring Random Tree, 빠르게 퍼지는 무작위 나무
>
> **줄임말**: CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [A\*](../01_astar/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 03_planning/03_rrt_star/run.py` (약 1~3분)
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/rrt_star/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/03_planning/03_rrt_star/README.md)

![RRT\* 재연결](../../assets/figures/rrt_rewire.svg)

## 1. 직관

A\*는 공간을 격자로 빠짐없이 나눈다. 차원이 늘면 칸이 너무 많아진다. RRT는 격자를 버리고 무작위로 점을 찍어, 가장 가까운 가지를 그쪽으로 조금씩 뻗는다. 빈 공간이 넓은 쪽으로 가지가 빠르게 퍼진다.

그런데 먼저 찾은 길이 좋은 길이라는 보장은 없다. **표본을 계속 늘리면 경로도 계속 좋아지는가?** RRT와 RRT\*는 이 질문에서 갈린다.

![움직이는 예시](results/animation.gif)

같은 난수로 두 나무를 키운다. RRT는 처음 찾은 길에서 멈추고, RRT\*는 가지를 다시 이으며 계속 줄인다.

## 2. 문제 정의

- **입력**: 장애물 지도, 출발점, 목표점, 표본의 수
- **출력**: 충돌하지 않는 경로
- **가정**: 장애물은 움직이지 않고, 차량은 점이며, 두 점은 직선으로 이을 수 있다

| 기호 | 의미 |
| --- | --- |
| $x_{rand}$ | 무작위로 찍은 점 |
| $x_{new}$ | 나무에 새로 더하는 점 |
| $c(x)$ | 출발점에서 가지를 따라 $x$까지 온 비용 |
| $\eta$ | 한 번에 뻗는 최대 길이 (5 m) |
| $r_n$ | 점이 $n$개일 때 이웃을 찾는 반지름 |
| $A$ | 빈 공간의 넓이 |

## 3. 수식 유도

**1단계. 가지를 뻗는다 (RRT).** 가장 가까운 점 $x_{near}$에서 $x_{rand}$ 쪽으로 최대 $\eta$만큼 간다.

$$
x_{new} = x_{near} + \min\left(1, \frac{\eta}{\lVert x_{rand} - x_{near} \rVert}\right)(x_{rand} - x_{near}) \qquad (1)
$$

RRT는 여기서 끝난다. 한 번 정한 부모는 바뀌지 않는다.

**2단계. 가장 좋은 부모를 고른다 (RRT\*).** 반지름 $r_n$ 안의 이웃 중 충돌 없이 이을 수 있고 비용이 가장 낮은 점을 부모로 삼는다.

$$
c(x_{new}) = \min_{x \in X_{near}} \left( c(x) + \lVert x_{new} - x \rVert \right) \qquad (2)
$$

**3단계. 주변을 다시 잇는다 (RRT\*).** 반대로 $x_{new}$를 거치면 더 짧아지는 이웃은 부모를 $x_{new}$로 바꾼다.

$$
c(x_{new}) + \lVert x - x_{new} \rVert < c(x) \qquad (3)
$$

**4단계. 이웃의 범위를 정한다.** 점이 늘수록 반지름을 줄여 계산량을 억제하되, 너무 빨리 줄이면 좋은 연결을 놓친다. 2차원에서 최적성을 보장하는 범위는 다음과 같다 (Karaman과 Frazzoli, 2011).

$$
r_n = \min\left(\eta, \gamma\sqrt{\frac{\ln n}{n}}\right), \qquad \gamma > 2\sqrt{\frac{3}{2}}\sqrt{\frac{A}{\pi}} \qquad (4)
$$

이 범위에 드는 점은 평균 $\ln n$에 비례하므로, 표본이 늘어도 한 번에 볼 이웃은 천천히 늘어난다.

## 4. 분석과 예측

**RRT**: 목표로 가는 가지가 한 번 생기면 부모가 바뀌지 않는다. 더 짧은 가지가 있어야 할 자리는 이미 다른 가지가 차지하고 있다. 최적이 아닌 값에 머물 확률이 1이라는 것이 증명되어 있다.

**RRT\***: 표본이 무한히 늘면 최단 경로로 수렴한다.

**좁은 통로**: 폭 $w$인 통로를 지나려면 그 안을 겨냥한 표본이 필요하다. 확률은 통로의 넓이, 즉 $w$에 비례하므로 필요한 표본은 대략

$$
N \propto \frac{1}{w} \qquad (5)
$$

> **예측**
> 1. RRT의 경로 길이는 표본을 늘려도 최적보다 긴 값에 머문다.
> 2. RRT\*의 경로 길이는 최적에 가까워진다.
> 3. 통로의 폭을 반으로 줄이면 필요한 표본은 약 2배가 된다.

## 5. 구현

두 방법은 [rrt_star.py](rrt_star.py)의 함수 하나이며 `star`로 나뉜다. RRT\*에서 더해지는 부분은 다음과 같다.

```python
radius = min(STEP, gamma * np.sqrt(np.log(count + 1) / (count + 1)))                  # 식 (4)
candidate = near[np.argmin(cost[near] + gap[near])]                                   # 식 (2)
...
shorter = cost[index] + gap[other]
if shorter < cost[other] - 1e-9:                                                      # 식 (3)
    parent[other] = index
    _shift(cost, children, other, shorter - cost[other])
```

부모를 바꾸면 그 아래 모든 가지의 비용도 달라진다. `_shift`가 이를 전파한다. 이 부분을 빼면 비용이 실제보다 크게 남아 잘못된 판단을 하게 된다.

비교 기준인 정확한 최단 거리는 `shortest_path`로 구한다. 상자 장애물 사이의 최단 경로는 항상 상자의 모서리에서만 꺾이므로, 모서리끼리 이은 그래프에서 찾으면 된다.

## 6. 실험

**조건**: [A\*](../01_astar/README.md)와 같은 지도(장애물을 2 m 키움), $\eta$ = 5 m, 5% 확률로 목표를 직접 겨냥, 시드 15개. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 표본을 늘리면 좋아지는가

![수렴](results/convergence.png)

최단 거리는 83.35 m다. 값은 최단 대비 비율의 중앙값이다.

| 방법 | 표본 500 | 1000 | 2000 | 3000 |
| --- | ---: | ---: | ---: | ---: |
| RRT | 1.439 | 1.439 | 1.439 | 1.439 |
| RRT\* | 1.108 | 1.043 | 1.025 | 1.019 |

예측 1과 2가 맞다. RRT는 표본을 6배로 늘려도 중앙값이 44% 긴 채로 멈춰 있다. RRT\*는 같은 표본으로 1.9%까지 줄였다.

RRT\*의 결과는 같은 지도의 A\*보다 짧다. A\*의 경로는 87.91 m로 최단보다 5.5% 길다. 격자의 방향 제한이 없기 때문이다.

### 6.2 좁은 통로

![좁은 통로](results/passage.png)

두께 4 m인 벽 가운데에 틈을 내고, 첫 경로를 찾을 때까지의 표본 수를 쟀다. RRT를 쓰고 시드는 40개다.

| 통로의 폭 [m] | 표본 수 (중앙값) | 90 백분위 |
| ---: | ---: | ---: |
| 8 | 49 | 161 |
| 4 | 62 | 309 |
| 2 | 190 | 954 |
| 1 | 758 | 4258 |
| 0.5 | 2286 | 16826 |

**예측 3은 방향만 맞고 크기는 틀렸다.** 로그-로그 기울기는 -1이 아니라 -1.47이고, 좁은 쪽에서는 폭이 반이 될 때 표본이 3~4배로 늘었다. 식 (5)는 통로 안에 점 하나만 찍으면 된다고 보았다. 실제로는 그 점을 향해 뻗는 **선분도** 벽에 닿지 않아야 하는데, 통로가 좁을수록 통과할 수 있는 방향의 범위도 함께 줄어든다. 두 조건이 겹쳐 기울기가 -1보다 가팔라진 것으로 보인다.

평균적인 성능뿐 아니라 편차도 문제다. 폭 0.5 m에서는 열 번 중 한 번은 16,000개가 넘는 표본이 필요했다.

**정리**: RRT\*의 재연결은 "찾았다"를 "점점 좋아진다"로 바꾼다. 그러나 좁은 길을 찾는 능력은 바꾸지 못한다.

## 7. 한계

- **결과가 매번 다르다**: 같은 상황에서 다른 경로가 나올 수 있어 도로 주행에서는 검증이 어렵다.
- **최적은 무한한 표본에서만 보장된다**: 정해진 시간 안의 품질은 보장이 없다.
- **차량의 회전 한계를 모른다**: 직선 대신 Dubins 곡선으로 이으면 해결할 수 있다. [Hybrid A\*](../02_hybrid_astar/README.md)의 `dubins.py`가 그 재료다.

## 8. 확인 문제

1. 목표를 직접 겨냥하는 확률을 5%에서 100%로 올리면 어떻게 되는가?

<details><summary>답</summary>

나무가 목표 쪽으로만 뻗다가 벽에 막히면 더 나아가지 못한다. 무작위 표본이 벽을 돌아갈 방법을 찾아 주는 역할을 한다.

</details>

2. 식 (4)에서 반지름을 줄이지 않고 $\eta$로 고정하면 최적성은 어떻게 되는가?

<details><summary>답</summary>

최적성은 유지된다. 대신 반지름 안의 점이 $n$에 비례해 늘어나 점 하나를 더할 때마다 계산이 점점 느려진다.

</details>

## 참고 자료

**논문**

1. S. M. LaValle, [Rapidly-Exploring Random Trees: A New Tool for Path Planning](https://lavalle.pl/papers/Lav98c.pdf), TR 98-11, Iowa State University, 1998<br>RRT의 원전.
2. S. Karaman, E. Frazzoli, [Sampling-based Algorithms for Optimal Motion Planning](https://doi.org/10.1177/0278364911406761), International Journal of Robotics Research, 2011 ([무료 공개본](https://arxiv.org/abs/1105.1186))<br>RRT는 최적해로 수렴하지 않고 RRT\*는 수렴한다는 분석.
3. Y. Kuwata, S. Karaman, J. Teo, E. Frazzoli, J. P. How, G. Fiore, [Real-Time Motion Planning With Applications to Autonomous Urban Driving](https://doi.org/10.1109/TCST.2008.2012116), IEEE Transactions on Control Systems Technology, 2009<br>RRT를 실제 도심 주행에 쓴 예.

**더 볼 것**

- [PathPlanning](https://github.com/zhm-real/PathPlanning): 샘플링 기반 플래너 구현 모음
