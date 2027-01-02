<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 최적화 기반 경로 계획

> **한 줄 요약**: 경로를 점의 열로 두고, 지나갈 수 있는 범위 안에서 가장 부드러운 모양을 QP로 한 번에 구한다.
>
> **줄임말**: QP(Quadratic Programming, 이차 계획법) · OSQP(Operator Splitting Quadratic Program, QP를 푸는 공개 라이브러리) · ST(Station-Time, 경로를 따라 잰 거리와 시간) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [최소제곱과 QP](../../00_foundations/02_least_squares_qp/README.md), [Frenet Lattice Planner](../04_frenet_lattice/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 03_planning/05_path_optimization/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/path_optimization/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/03_planning/05_path_optimization/README.md)

![통로와 경로](../../assets/figures/path_corridor.svg)

## 1. 직관

Lattice는 정해 둔 모양 중에서 골랐다. 이번에는 모양을 정하지 않는다. 도로를 따라 일정한 간격으로 점을 놓고, 각 점이 좌우로 움직일 수 있는 범위를 정한 뒤, 가장 부드럽게 이어지는 위치를 한꺼번에 구한다. 양쪽 벽 사이에 탄력 있는 자를 넣고 놓는 것과 비슷하다.

이 문제는 QP라서 하나뿐인 최적해를 빠르게 찾는다. 단, 장애물을 왼쪽으로 피할지 오른쪽으로 피할지는 먼저 정해야 한다. 핵심 질문은 이것이다. **최적화는 무엇을 풀어 주고, 무엇을 사람이 정해야 하는가?**

![움직이는 예시](results/animation.gif)

가운데 장애물이 옆으로 움직인다. 경로는 조금씩 변하다가 어느 순간 반대쪽으로 통째로 뛴다.

## 2. 문제 정의

- **입력**: 기준 경로, 점마다의 하한과 상한 $l_i, u_i$, 목표 횡위치 $r_i$
- **출력**: 점마다의 횡위치 $d_i$
- **가정**: 기준 경로에서 벗어나는 각도가 작고, 장애물은 움직이지 않는다

| 기호 | 의미 |
| --- | --- |
| $h$ | 점 사이의 간격 (0.5 m) |
| $N$ | 점의 수 |
| $w_0, w_2, w_3$ | 횡위치, 2차 미분, 3차 미분의 가중치 |
| $D_k$ | $k$차 미분을 만드는 차분 행렬 |
| $\omega$ | 기준 경로를 따라 잰 공간 주파수 (rad/m) |
| $\lambda$ | 파장 $2\pi/\omega$ |

## 3. 수식 유도

**1단계. 부드러움을 미분으로 표현한다.** 벗어난 각도가 작으면 경로의 곡률은 도로의 곡률에 $d$의 2차 미분을 더한 값이다.

$$
\kappa \approx \kappa_r + d'' \qquad (1)
$$

따라서 $d''$이 작으면 핸들을 적게 쓰고, $d'''$이 작으면 핸들을 천천히 돌린다.

**2단계. 비용을 쓴다.** 점 사이의 미분은 차분으로 근사한다. $d''$은 $(d_{i-1} - 2d_i + d_{i+1})/h^2$이다.

$$
J = h\left( w_0 \lVert d - r \rVert^2 + w_2 \lVert D_2 d \rVert^2 + w_3 \lVert D_3 d \rVert^2 \right) \qquad (2)
$$

**3단계. 제약을 쓴다.**

$$
l_i \le d_i \le u_i, \qquad |(D_2 d)_i| \le d''_{max} \qquad (3)
$$

**4단계. QP로 정리한다.** 식 (2)를 전개하면 $\frac{1}{2}d^T P d + q^T d$이고

$$
P = 2h(w_0 I + w_2 D_2^T D_2 + w_3 D_3^T D_3), \qquad q = -2h w_0 r \qquad (4)
$$

$w_0 > 0$이면 $P$는 양의 정부호이므로, 제약을 만족하는 점이 있는 한 최적해는 하나뿐이다. 또 각 점은 가까운 점과만 얽히므로 $P$는 대각선 근처만 채워진 행렬이 된다.

## 4. 분석과 예측

**평활화는 저역 통과 필터다.** 제약이 없고 $w_3 = 0$이면 최적 조건은 $w_0(d - r) + w_2 d'''' = 0$이다. 목표로 $r = \sin(\omega s)$를 넣으면 진폭이 다음 배로 줄어든다.

$$
G(\omega) = \frac{1}{1 + (w_2/w_0)\omega^4} \qquad (5)
$$

진폭이 절반이 되는 파장은 $\lambda_{1/2} = 2\pi(w_2/w_0)^{1/4}$이다. 가중치를 16배로 키워야 이 파장이 2배가 된다. 점의 간격이 유한하므로 정확히 비교할 때는 $\omega$ 대신 $2\sin(\omega h/2)/h$를 쓴다.

**좌우 선택은 볼록하지 않다.** 장애물의 왼쪽으로 가는 경로와 오른쪽으로 가는 경로의 평균은 장애물을 뚫고 지나간다. 그래서 장애물이 $k$개면 $2^k$개의 QP를 따로 풀어야 한다.

> **예측**
> 1. 이득은 식 (5)를 따른다. $w_2/w_0 = 200$이면 파장 23.6 m에서 절반이 된다.
> 2. 계산 시간은 점의 수에 비례한다. 행렬이 띠 모양이기 때문이다.
> 3. 좌우 선택에 따라 비용이 크게 달라진다.

## 5. 구현

[path_qp.py](path_qp.py)에서 차분 행렬을 희소 행렬로 만들어 OSQP에 넘긴다.

```python
hessian = 2.0 * h * (weights.offset * sparse.eye(n) + weights.second * second.T @ second
                     + weights.third * third.T @ third)                               # 식 (4)
constraints = sparse.vstack([sparse.eye(n), h**2 * second], format="csc")             # 식 (3)
```

두 번째 제약에 $h^2$을 곱한 것은 모든 행의 크기를 비슷하게 맞추기 위해서다. OSQP 같은 1차 방법은 행마다 크기가 크게 다르면 느리게 수렴한다.

차량의 길이는 통로를 앞으로 2.7 m 늘려 반영한다. 뒷바퀴 축이 장애물보다 2.7 m 앞에 있을 때 차의 앞부분은 이미 장애물 옆에 있기 때문이다.

## 6. 실험

**조건**: 간격 0.5 m, $(w_0, w_2, w_3) = (1, 200, 2000)$, $d''_{max}$ = 0.1 1/m. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 평활화의 정체

![평활화](results/smoothing.png)

제약 없이 $w_3 = 0$으로 두고 사인파를 넣었다.

| 파장 [m] | 예측 이득 | 측정 이득 |
| ---: | ---: | ---: |
| 10 | 0.0316 | 0.0316 |
| 20 | 0.3401 | 0.3401 |
| 25 | 0.5568 | 0.5568 |
| 40 | 0.8916 | 0.8916 |
| 80 | 0.9924 | 0.9924 |

예측 1이 네 자리까지 맞다. 이 식을 쓰면 가중치를 감으로 고르지 않아도 된다. 지우고 싶은 흔들림의 파장을 먼저 정하고 $w_2/w_0$를 거꾸로 계산하면 된다.

### 6.2 좌우 선택

![좌우 선택](results/sides.png)

[Lattice](../04_frenet_lattice/README.md)와 같은 도로에서 8가지 조합을 모두 풀었다.

| 통과 방향 | 비용 | 최대 횡위치 [m] |
| --- | ---: | ---: |
| 우-좌-우 | **161.5** | 2.14 |
| 좌-좌-우 | 242.6 | 3.26 |
| 우-좌-좌 | 259.0 | 3.37 |
| 우-우-우 | 290.6 | 3.60 |
| 좌-좌-좌 | 340.1 | 3.37 |
| 좌-우-우 | 374.4 | 3.60 |
| 우-우-좌 | 390.8 | 3.60 |
| 좌-우-좌 | 474.6 | 3.60 |

예측 3이 맞다. 가장 나쁜 선택의 비용은 가장 좋은 선택의 2.9배다. 8개 모두 각자의 QP에서는 **최적해**다. 솔버가 "최적"이라고 답해도 그것은 정해 준 통로 안에서의 이야기다.

이 도로에서는 장애물마다 덜 비켜가도 되는 쪽을 고른 것이 전체에서도 가장 좋았다. 장애물 사이가 약 40 m로 멀기 때문이다. 가까우면 앞의 선택이 뒤의 비용을 바꾸므로 이 방법이 통하지 않을 수 있다.

### 6.3 계산 시간

| 점의 수 | 시간 [ms] |
| ---: | ---: |
| 200 | 6.9 |
| 400 | 7.8 |
| 800 | 9.3 |
| 1600 | 12.8 |
| 3200 | 19.8 |

예측 2는 고정 비용을 더하면 맞다. 결과는 약 $6 + 0.0043N$ ms의 직선에 가깝다. 점이 수백 개인 보통의 문제에서는 푸는 시간보다 솔버를 준비하는 고정 시간이 더 크다.

**정리**: QP는 정해진 통로 안의 부드러움을 완벽하게 풀어 준다. 어느 통로로 갈지는 풀어 주지 않는다.

## 7. 한계

- **조합이 지수적으로 늘어난다**: 장애물이 10개면 1024개다. 실제 시스템은 동적 계획법이나 lattice로 통로를 먼저 고른다.
- **경로만 다루고 속도는 다루지 않는다**: 같은 방식으로 $s(t)$를 푸는 속도 최적화를 이어 붙이는 것이 일반적이다.
- **식 (1)은 근사다**: 많이 벗어나거나 도로의 곡률이 크면 오차가 커진다.
- **시간을 모른다**: 장애물이 움직이면 언제 지나갈지도 정해야 한다. [ST 그래프 속도 계획](../07_speed_planning/README.md)이 같은 구조를 시간에 적용한다.

## 8. 확인 문제

1. 파장 10 m의 흔들림을 1/10 이하로 줄이려면 $w_2/w_0$는 얼마 이상이어야 하는가?

<details><summary>답</summary>

$1 + (w_2/w_0)\omega^4 \ge 10$이어야 한다. $\omega = 2\pi/10 = 0.628$이므로 $w_2/w_0 \ge 9/0.156 \approx 58$이다.

</details>

2. $w_0 = 0$으로 두면 무엇이 문제인가?

<details><summary>답</summary>

직선 $d = a + bs$는 2차와 3차 미분이 모두 0이라 비용이 0이다. 제약에 걸리지 않는 한 모든 직선이 똑같이 좋으므로 해가 하나로 정해지지 않는다.

</details>

## 참고 자료

**논문**

1. Y. Zhang, H. Sun, J. Zhou, J. Pan, J. Hu, J. Miao, [Optimal Vehicle Path Planning Using Quadratic Optimization for Baidu Apollo Open Platform](https://doi.org/10.1109/IV47402.2020.9304787), IEEE Intelligent Vehicles Symposium, 2020 ([무료 공개본](https://arxiv.org/abs/2112.02132))<br>통로 안에서 경로를 QP로 푸는 방식의 핵심 논문.
2. P. Bender, Ö. Ş. Taş, J. Ziegler, C. Stiller, [The Combinatorial Aspect of Motion Planning: Maneuver Variants in Structured Environments](https://doi.org/10.1109/IVS.2015.7225909), IEEE Intelligent Vehicles Symposium, 2015 ([무료 공개본](https://publikationen.bibliothek.kit.edu/1000135905))<br>왼쪽과 오른쪽의 선택이 왜 별도의 문제인가.
3. H. Fan et al., [Baidu Apollo EM Motion Planner](https://arxiv.org/abs/1807.08048), arXiv, 2018<br>어느 쪽으로 갈지 먼저 정하고 QP로 다듬는 두 단계 구조.

**더 볼 것**

- B. Stellato 외, *OSQP: An Operator Splitting Solver for Quadratic Programs*, Mathematical Programming Computation, 2020
