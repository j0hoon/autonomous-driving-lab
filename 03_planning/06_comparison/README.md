<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 플래너 종합 비교

> **한 줄 요약**: 플래너 5종의 경로를 같은 차량과 같은 제어기로 실제로 달려 보고 비교한다.
>
> **줄임말**: RRT(Rapidly-exploring Random Tree, 빠르게 퍼지는 무작위 나무) · QP(Quadratic Programming, 이차 계획법) · LQR(Linear Quadratic Regulator, 선형 이차 조절기) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [A\*](../01_astar/README.md), [Hybrid A\*](../02_hybrid_astar/README.md), [RRT\*](../03_rrt_star/README.md), [Frenet Lattice](../04_frenet_lattice/README.md), [최적화 기반 경로](../05_path_optimization/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 03_planning/06_comparison/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/planning_comparison/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/03_planning/06_comparison/README.md)

## 1. 무엇을 비교하는가

| 플래너 | 탐색 방식 | 차량의 회전 한계 | 최적성 | 맞는 환경 |
| --- | --- | --- | --- | --- |
| A\* | 격자 | 모름 | 격자 안에서 최적 | 열린 공간, 대략적인 길 |
| RRT\* | 무작위 표본 | 모름 | 표본이 무한할 때 최적 | 차원이 높은 공간 |
| Hybrid A\* | 움직임 단위 격자 | 지킴 | 보장 없음 | 주차장, 저속 |
| Frenet Lattice | 정해 둔 후보 | 검사해서 거름 | 후보 안에서 최적 | 도로 |
| QP | 연속 최적화 | 2차 미분으로 제한 | 통로 안에서 최적 | 도로 |

![움직이는 예시](results/animation.gif)

점선은 계획, 실선은 Pure Pursuit으로 실제로 달린 길이다. A\*의 꺾인 길에서 차가 크게 벗어난다.

## 2. 공정한 비교 방법

계획한 경로의 길이만 비교하면 차가 따라갈 수 없는 경로가 이긴다. 그래서 모든 경로를 **실제로 추종한 결과**로 평가한다.

- 환경이 다른 플래너를 억지로 한 줄에 세우지 않고, 열린 공간과 도로로 나눈다.
- 제어기는 [Pure Pursuit](../../02_control/02_pure_pursuit/README.md)과 [LQR](../../02_control/04_lqr/README.md) 두 가지를 쓴다. 한 제어기에만 유리한 경로를 가려내기 위해서다.
- 차량은 조향 지연과 한계가 있는 공통 모델이고, 경로의 시작 방향을 보고 출발한다.

전체 표는 [results/tables.md](results/tables.md)에 있다.

## 3. 열린 공간

![열린 공간](results/open_space.png)

벽 2개, 3 m/s. A\*와 RRT\*는 장애물을 2 m 키워서 계획했다.

| 플래너 | 계획 시간 [ms] | 길이 [m] | Pure Pursuit 최대 횡오차 [m] | LQR 최대 횡오차 [m] | 최소 여유 (Pure Pursuit / LQR) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| A\* | 48 | 87.9 | 1.924 | 5.397 | **-0.10 / -1.86 (충돌)** |
| RRT\* | 550 | 84.5 | 0.432 | 2.909 | 1.02 / 1.54 |
| Hybrid A\* | 916 | 85.4 | **0.278** | **2.031** | 0.59 / 0.60 |

- **가장 빠른 A\*의 경로는 두 제어기 모두에서 충돌했다.** $90^\circ$로 꺾인 모서리 때문이다.
- RRT\*의 경로도 꺾이지만 각도가 완만해, Pure Pursuit이 모서리를 둥글게 깎으며 잘 지나간다. 이 결과는 시드 하나의 값이라 표본에 따라 달라진다.
- LQR의 오차는 Pure Pursuit보다 훨씬 크다. LQR은 **현재 위치의 곡률**만 보므로 급한 곡선에 늦게 반응하고, 그 뒤 조향 한계 $35^\circ$에 걸려 만회하지 못한다. 앞을 보는 Pure Pursuit은 미리 꺾기 시작한다.

Hybrid A\*는 여기서 전진만 허용했다. 이 실험의 제어기가 전진 주행만 지원하기 때문이다.

## 4. 도로

![도로](results/road.png)

장애물 3개, 10 m/s.

| 플래너 | 계획 시간 [ms] | 최대 곡률 [1/m] | Pure Pursuit 최대 횡오차 [m] | LQR 최대 횡오차 [m] | 최소 여유 (Pure Pursuit / LQR) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| Lattice | 581 (주행 전체) | 0.015 | **0.057** | **0.293** | 0.28 / 0.16 |
| QP | 124 (QP 8개) | 0.040 | 0.120 | 0.539 | **0.54 / 0.37** |

두 플래너 모두 두 제어기로 안전하게 완주했다. 성격은 다르다.

- **Lattice**는 완만하지만 장애물에 가까이 붙는다. 여유를 0.3 m로 계획했는데 추종 오차가 더해져 LQR에서는 0.16 m까지 줄었다.
- **QP**는 기준 경로로 빨리 돌아오려 해서 곡률이 크지만 여유는 더 넓다. 통로를 직사각형으로 잡아 장애물의 둥근 모서리까지 비워 두기 때문이다.

계획 시간은 직접 비교하기 어렵다. Lattice는 0.2초마다 다시 계획한 시간의 합이고(한 번에 약 6 ms), QP는 도로 전체를 한 번 계획한 시간이다.

## 5. 결론

1. **계획의 여유는 추종 오차보다 커야 한다.** A\*는 이를 지키지 못해 충돌했고, Lattice는 여유의 절반 가까이를 추종 오차로 잃었다.
2. **플래너와 제어기는 따로 고를 수 없다.** 같은 경로에서도 제어기에 따라 최대 횡오차가 3~7배 달라졌다.
3. **차량 모델은 어디선가 반드시 들어가야 한다.** 탐색에 넣거나(Hybrid A\*), 후보를 거르거나(Lattice), 제약으로 넣는다(QP). 넣지 않으면 제어기가 그 대가를 치른다.

| 상황 | 추천 |
| --- | --- |
| 주차장처럼 구조가 없는 저속 공간 | Hybrid A\* 후 QP로 다듬기 |
| 차선이 있는 도로, 빠른 반응 | Frenet Lattice |
| 차선이 있는 도로, 좁은 통로 | 통로를 먼저 고르고 QP |
| 차원이 높거나 지도를 격자로 나누기 어려울 때 | RRT\* |

## 6. 이 비교의 한계

- 장애물이 움직이지 않는다. 움직이는 장애물은 예측과 시간 축의 계획이 필요하다.
- 시나리오가 환경마다 하나뿐이다. 수치의 작은 차이로 순위를 매길 수는 없다.
- 제어기는 이 실험에 맞춰 다시 튜닝하지 않았다. 튜닝하면 LQR의 오차는 줄어들 수 있지만, 조향 한계는 그대로 남는다.
- 차량의 위치를 정확히 안다고 가정한다.
- 계산 시간은 한 대의 PC에서 잰 Python 코드의 값이므로 상대적인 크기만 참고한다.

## 참고 자료

**논문**

1. B. Paden, M. Čáp, S. Z. Yong, D. Yershov, E. Frazzoli, [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([무료 공개본](https://arxiv.org/abs/1604.07446))<br>플래너의 완전성, 최적성, 계산량을 이론으로 비교한 서베이.
2. D. González, J. Pérez, V. Milanés, F. Nashashibi, [A Review of Motion Planning Techniques for Automated Vehicles](https://doi.org/10.1109/TITS.2015.2498841), IEEE Transactions on Intelligent Transportation Systems, 2016<br>탐색, 샘플링, 보간, 최적화로 나눈 분류.
3. M. Althoff, M. Koschi, S. Manzinger, [CommonRoad: Composable Benchmarks for Motion Planning on Roads](https://doi.org/10.1109/IVS.2017.7995802), IEEE Intelligent Vehicles Symposium, 2017<br>모델, 비용, 시나리오를 고정해 공정하게 비교하는 방법.
