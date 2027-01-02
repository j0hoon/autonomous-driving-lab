<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# A\*

> **한 줄 요약**: 지금까지 온 거리와 남은 거리의 추정값을 더해, 가장 유망한 칸부터 살펴본다.
>
> **이름 풀이**: A\* = 에이 스타. 최적임을 뜻하는 별표를 붙인 이름
>
> **줄임말**: RRT(Rapidly-exploring Random Tree, 빠르게 퍼지는 무작위 나무) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: 없음 · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 03_planning/01_astar/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/astar/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/03_planning/01_astar/README.md)

![A\* 탐색](../../assets/figures/astar_search.svg)

## 1. 직관

지도를 격자로 나누면 길 찾기는 "어느 칸을 다음에 볼 것인가"라는 문제가 된다. Dijkstra는 출발점에서 가까운 칸부터 모든 방향으로 퍼져 나간다. A\*는 여기에 목표까지 남은 거리의 추정값을 더해 목표 쪽을 먼저 본다.

추정은 틀릴 수 있다. 그래서 핵심 질문은 이것이다. **남은 거리를 어떻게 추정해야 빠르면서도 최단 경로를 놓치지 않는가?**

![움직이는 예시](results/animation.gif)

세 탐색이 같은 빠르기로 칸을 살펴본다. 휴리스틱이 클수록 먼저 닿지만 경로는 조금 길어진다.

## 2. 문제 정의

- **입력**: 장애물 지도, 출발점, 목표점
- **출력**: 충돌하지 않는 가장 짧은 격자 경로
- **가정**: 장애물은 움직이지 않고, 차량은 점이며, 어느 방향으로든 바로 꺾을 수 있다

차량의 크기는 장애물을 2 m 키워서 대신 반영한다.

| 기호 | 의미 |
| --- | --- |
| $n$ | 격자의 칸 (노드) |
| $g(n)$ | 출발점에서 $n$까지 온 비용 |
| $h(n)$ | $n$에서 목표까지 남은 비용의 추정값 (휴리스틱) |
| $h^\ast(n)$ | 남은 비용의 참값 |
| $w$ | 휴리스틱의 가중치 |
| $\varphi$ | 격자축에서 잰 목표의 방향 |

## 3. 수식 유도

**1단계. 우선순위를 정한다.** 다음 값이 가장 작은 칸부터 확장한다.

$$
f(n) = g(n) + w h(n) \qquad (1)
$$

$h = 0$이면 Dijkstra, $w = 1$이면 A\*, $w > 1$이면 가중 A\*다.

**2단계. 최적성의 조건을 찾는다.** 추정값이 참값을 넘지 않으면 허용적(admissible)이라고 한다.

$$
h(n) \le h^\ast(n) \qquad (2)
$$

$w = 1$일 때, 최적 비용이 $C^\ast$인 경로 위에는 아직 확장하지 않은 칸 $n$이 항상 있고, 그 칸은 $f(n) \le g(n) + h^\ast(n) = C^\ast$를 만족한다. 따라서 비용이 $C^\ast$보다 큰 목표가 그 칸보다 먼저 선택될 수 없다.

**3단계. 가중치의 대가를 구한다.** 같은 논리로 $w \ge 1$이면 $f(n) \le g(n) + w h^\ast(n) \le w C^\ast$이므로, 찾은 경로의 비용 $C$는 다음을 넘지 않는다.

$$
C \le w C^\ast \qquad (3)
$$

**4단계. 8방향 격자에 맞는 추정값을 만든다.** 장애물이 없을 때 8방향 격자에서 실제로 걸리는 거리가 octile 거리다.

$$
h_{oct} = \max(|\Delta x|, |\Delta y|) + (\sqrt{2} - 1)\min(|\Delta x|, |\Delta y|) \qquad (4)
$$

직선거리(Euclidean)보다 항상 크거나 같고 참값은 넘지 않으므로, 더 정확한 추정이다.

구현에서는 한 번 확장한 칸을 다시 열지 않는다. 직선거리와 octile 거리는 이웃한 칸 사이에서 이동 비용보다 많이 줄지 않으므로(consistent) 이렇게 해도 위의 결론이 유지된다.

## 4. 분석과 예측

격자 경로는 정해진 방향으로만 움직인다. 방향 $\varphi$ $(0 \le \varphi \le 45^\circ)$로 거리 1만큼 가려면 $\Delta x = \cos\varphi$, $\Delta y = \sin\varphi$이므로, 직선 대비 길이의 비율은

$$
\rho_4 = \cos\varphi + \sin\varphi, \qquad \rho_8 = \cos\varphi + (\sqrt{2} - 1)\sin\varphi \qquad (5)
$$

8방향에서 최댓값은 $\varphi = 22.5^\circ$일 때 1.082다. 이 식에는 **격자의 크기가 없다.**

> **예측**
> 1. 추정이 정확할수록 확장하는 칸이 줄고, $w = 1$인 경우의 비용은 모두 같다.
> 2. 가중 A\*의 비용은 최적의 $w$배를 넘지 않는다.
> 3. 격자를 촘촘히 해도 경로는 직선보다 최대 8.2% 길다.

## 5. 구현

[astar.py](astar.py)의 핵심은 우선순위 큐 하나다.

```python
new = cost[node] + length
if new < cost.get((i, j), np.inf) - 1e-12:
    cost[i, j], parent[i, j] = new, node
    count -= 1
    heapq.heappush(queue, (new + weight * heuristic(goal[0] - i, goal[1] - j), count, (i, j)))   # 식 (1)
```

`count`를 줄여 가며 넣으면 $f$가 같은 칸 중 최근에 넣은 칸을 먼저 꺼낸다. 대각선 이동은 양옆의 두 칸이 모두 비어 있을 때만 허용해 모서리를 뚫고 지나가지 않게 했다.

지도와 충돌 검사는 [adlab/world.py](../../adlab/world.py)에 있으며 이 장의 다른 플래너와 함께 쓴다.

## 6. 실험

**조건**: 60 m × 40 m 공간에 벽 2개, 격자 0.5 m, 8방향. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 추정이 탐색량을 결정한다

![휴리스틱](results/heuristics.png)

하늘색은 확장한 칸이다.

| 휴리스틱 | 확장한 칸 | 최적 대비 비용 | 상한 $w$ |
| --- | ---: | ---: | ---: |
| Dijkstra ($h = 0$) | 6906 | 1.000 | 1 |
| Euclidean | 4611 | 1.000 | 1 |
| Octile | 4464 | 1.000 | 1 |
| Octile, $w = 1.5$ | 3726 | 1.019 | 1.5 |
| Octile, $w = 3$ | 1555 | 1.032 | 3 |
| Octile, $w = 10$ | 1203 | 1.170 | 10 |

예측 1과 2가 맞다. 실제 손해는 상한보다 훨씬 작아서, $w = 3$이면 탐색량이 약 1/3이 되고 길이는 3.2%만 늘었다.

허용적인 추정값끼리는 차이가 작다. 벽이 길을 막는 지도에서는 직선거리도 octile 거리도 **벽을 모르기** 때문이다.

### 6.2 촘촘한 격자도 해결하지 못하는 오차

![방향별 길이](results/directions.png)

장애물이 없는 공간에서 방향 $22.6^\circ$의 목표까지 간 결과다.

| 격자 크기 [m] | 예측 비율 | 측정 비율 | Dijkstra가 확장한 칸 |
| ---: | ---: | ---: | ---: |
| 2 | 1.0824 | 1.0824 | 589 |
| 1 | 1.0824 | 1.0824 | 2297 |
| 0.5 | 1.0824 | 1.0824 | 9073 |
| 0.25 | 1.0824 | 1.0824 | 36067 |

예측 3도 맞다. 칸을 반으로 줄이면 계산은 4배가 되지만 길이는 그대로다. 문제는 해상도가 아니라 **움직일 수 있는 방향의 수**에 있다.

**정리**: 휴리스틱은 속도를, 이동 방향의 집합은 경로의 품질을 결정한다.

## 7. 한계

- **차량이 따라갈 수 없다**: 경로가 $45^\circ$나 $90^\circ$로 꺾인다. [Hybrid A\*](../02_hybrid_astar/README.md)가 이 문제를 다룬다.
- **차원이 늘면 느려진다**: 칸의 수가 차원에 대해 지수적으로 늘어난다. [RRT\*](../03_rrt_star/README.md)는 격자 대신 표본을 쓴다.
- **지도가 바뀌면 처음부터 다시 푼다**: D\* Lite 같은 방법은 바뀐 부분만 다시 계산한다.

## 8. 확인 문제

1. 8방향 격자에서 맨해튼 거리 $|\Delta x| + |\Delta y|$를 휴리스틱으로 쓰면 어떻게 되는가?

<details><summary>답</summary>

대각선으로 한 칸 가는 실제 비용은 $\sqrt{2}$인데 추정값은 2이므로 식 (2)를 어긴다. 최단 경로를 놓칠 수 있다. 추정값이 참값의 $\sqrt{2}$배를 넘지는 않으므로 손해는 최대 $\sqrt{2}$배다.

</details>

2. $h = h^\ast$라면 A\*는 몇 칸을 확장하는가?

<details><summary>답</summary>

최단 경로가 하나뿐이면 그 경로 위의 칸만 확장한다. 다른 칸은 $f$가 $C^\ast$보다 크기 때문이다. 좋은 휴리스틱을 만드는 일은 문제를 미리 푸는 일과 같다.

</details>

## 참고 자료

**논문**

1. P. E. Hart, N. J. Nilsson, B. Raphael, [A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://doi.org/10.1109/TSSC.1968.300136), IEEE Transactions on Systems Science and Cybernetics, 1968<br>A\*의 원전. 최적성의 조건과 증명.
2. E. W. Dijkstra, [A Note on Two Problems in Connexion with Graphs](https://doi.org/10.1007/BF01386390), Numerische Mathematik, 1959<br>휴리스틱이 0일 때의 기준 알고리즘.
3. R. Dechter, J. Pearl, [Generalized Best-First Search Strategies and the Optimality of A\*](https://doi.org/10.1145/3828.3830), Journal of the ACM, 1985<br>휴리스틱이 살펴보는 노드의 수를 어떻게 정하는가.

**더 볼 것**

- [PathPlanning](https://github.com/zhm-real/PathPlanning): 탐색 기반 플래너 구현 모음
