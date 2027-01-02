<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 최소제곱과 QP

> **한 줄 요약**: 2차식 비용이 가장 작은 지점을 찾는다. 제약이 없으면 최소제곱, 1차식 제약이 있으면 QP다.
>
> **이름 풀이**: QP = Quadratic Programming, 이차 계획법
>
> **줄임말**: MPC(Model Predictive Control, 모델 예측 제어) · KKT(Karush-Kuhn-Tucker, 제약이 있는 최적해의 조건을 만든 세 사람의 이름) · QR(행렬을 직교 행렬 Q와 위삼각 행렬 R의 곱으로 나누는 분해) · OSQP(Operator Splitting Quadratic Program, QP를 푸는 공개 라이브러리)
>
> **먼저 읽기**: 없음 · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 00_foundations/02_least_squares_qp/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/least_squares_qp/)

![QP의 기하](../../assets/figures/qp_geometry.svg)

## 1. 직관

자율주행의 많은 문제가 같은 모양을 하고 있다.

- **경로 피팅**: 측정한 점들과 곡선의 차이를 가장 작게 한다.
- **MPC**: 미래의 오차를 가장 작게 하되, 조향 한계를 지킨다.
- **상태 추정**: 모든 센서 값과 가장 잘 맞는 위치를 찾는다.

비용이 2차식이면 지형은 그릇 모양이고 바닥은 하나뿐이다. 그림의 파란 타원이 그릇의 등고선이다. 제약이 있으면 주황색 상자 안에서 가장 낮은 곳을 찾아야 한다. 여기서 자주 하는 실수가 있다. **바닥을 찾은 다음 상자 안으로 잘라내면 안 되는가?**

![움직이는 예시](results/animation.gif)

투영 경사하강법은 상자의 변을 따라 미끄러져 최적해에 닿는다. 빨간 사각형은 제약 없는 최적해를 잘라낸 점이다.

## 2. 문제 정의

- **입력**: 행렬 $A$와 벡터 $\mathbf{b}$ (최소제곱), 또는 $P, \mathbf{g}$와 상하한 (QP)
- **출력**: 비용을 최소로 만드는 $\mathbf{u}$
- **가정**: $A$의 열이 서로 독립이고, $P$는 대칭이며 양의 정부호다

| 기호 | 의미 |
| --- | --- |
| $\mathbf{u}$ | 찾으려는 값 (다항식 계수, 조향 입력 등) |
| $P, \mathbf{g}$ | 비용의 2차항 행렬, 1차항 벡터 |
| $\mathbf u_{\min}$, $\mathbf u_{\max}$ | 각 성분의 하한과 상한 |
| $c$ | 조건수. 가장 큰 방향과 가장 작은 방향의 크기 비율 |
| $\epsilon$ | 배정밀도 실수의 상대 오차, 약 $2.2 \times 10^{-16}$ |

## 3. 수식 유도

**1단계. 최소제곱을 쓴다.** 식의 개수가 미지수보다 많으면 모두 만족할 수 없으므로 차이의 제곱합을 줄인다.

$$
\min_{\mathbf{u}} \lVert A\mathbf{u} - \mathbf{b} \rVert^2 \qquad (1)
$$

**2단계. 미분해서 0으로 둔다.** 그릇의 바닥에서는 기울기가 0이다.

$$
A^T A\mathbf{u} = A^T\mathbf{b} \qquad (2)
$$

이것이 정규방정식이다. 더 안전한 방법은 $A = QR$로 분해하는 것이다. $Q$는 길이를 바꾸지 않으므로 문제가 작은 삼각 방정식으로 줄어든다.

$$
R\mathbf{u} = Q^T\mathbf{b} \qquad (3)
$$

**3단계. 제약을 더하면 QP가 된다.** 식 (1)을 전개하면 2차식이고, $P = 2A^T A$, $\mathbf{g} = -2A^T\mathbf{b}$에 해당한다.

$$
\min_{\mathbf{u}} \frac{1}{2}\mathbf{u}^T P\mathbf{u} + \mathbf{g}^T\mathbf{u}
\quad \text{subject to} \quad \mathbf{u}_{\min} \leq \mathbf{u} \leq \mathbf{u}_{\max} \qquad (4)
$$

**4단계. 답의 조건을 구한다.** 기울기를 $\mathbf{q} = P\mathbf{u} + \mathbf{g}$라고 하면, 성분마다 다음 중 하나가 성립해야 한다.

- 상자 안쪽에 있다: $q_i = 0$. 더 내려갈 곳이 없다.
- 상한에 닿았다: $q_i \leq 0$. 더 내려가려면 상자를 나가야 한다.
- 하한에 닿았다: $q_i \geq 0$. 마찬가지다.

이것이 상자 제약에 대한 KKT 조건이다. 기하학적으로는 그림처럼 **등고선이 상자의 변에 접하는 점**이다.

**5단계. 반복해서 찾는다.** 내리막으로 한 걸음 가고, 상자를 벗어나면 가장 가까운 상자 안의 점으로 되돌린다.

$$
\mathbf{u} \leftarrow \text{clip}\left(\mathbf{u} - \alpha(P\mathbf{u} + \mathbf{g})\right), \qquad \alpha = \frac{2}{\lambda_{min} + \lambda_{max}} \qquad (5)
$$

$\lambda$는 $P$의 고윳값이다. 마지막에 한 번만 자르는 것과 달리, 매번 자르고 다시 내려가므로 식 (4)의 답에 도달한다.

## 4. 분석과 예측

**정규방정식은 조건수를 제곱한다.** $A^T A$의 조건수는 $c^2$이므로, 계산 오차의 규모는 다음과 같다.

$$
\text{정규방정식: } \epsilon c^2, \qquad \text{QR: } \epsilon c \quad \text{(잔차가 작을 때)} \qquad (6)
$$

**잘라낸 답은 결합을 무시한다.** 변수가 둘이고 바닥이 $(m_1, m_2)$인데 $u_1$만 상한 $\bar{u}_1$에 걸린다면, 남은 $u_2$의 최적값은

$$
u_2 = m_2 + \frac{P_{21}}{P_{22}}(m_1 - \bar{u}_1) \qquad (7)
$$

$P_{21} \neq 0$이면 $u_1$이 막혔을 때 $u_2$도 바뀌어야 한다. 단순히 자르면 이 보정이 빠진다.

**경사하강은 길쭉한 그릇에서 느리다.** 한 번에 줄어드는 비율의 상한은

$$
\rho = \frac{c - 1}{c + 1} \qquad (8)
$$

> **예측**
> 1. 정규방정식의 오차는 $c^2$에, QR의 오차는 $c$에 비례해 커진다.
> 2. 그릇이 길쭉하고 기울어질수록 잘라낸 답의 비용이 커진다. 원형이면 차이가 없다.
> 3. 경사하강의 수렴 비율은 식 (8)을 따른다.

## 5. 구현

핵심은 [qp.py](qp.py)에 있다.

```python
np.linalg.solve(a.T @ a, a.T @ b)                    # 식 (2)

q, r = np.linalg.qr(a)
np.linalg.solve(r, q.T @ b)                          # 식 (3)

u = np.clip(u - step * (p @ u + g), lower, upper)    # 식 (5), 반복
```

직접 구현한 식 (5)가 맞는지는 오픈소스 솔버 [OSQP](https://osqp.org)와 비교해 확인했다.

## 6. 실험

전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 같은 수식, 다른 정확도

![조건수와 오차](results/conditioning.png)

**조건**: 100 m 도로를 $x$를 0~1로 정규화한 다항식으로 피팅. 정답 계수는 모두 1, 잡음 없음

| 차수 | $c$ | 정규방정식 예측 / 측정 | QR 예측 / 측정 |
| ---: | ---: | ---: | ---: |
| 2 | 2.3e+01 | 1e-13 / 1e-13 | 5e-15 / 3e-15 |
| 4 | 6.8e+02 | 1e-10 / 3e-11 | 2e-13 / 1e-13 |
| 6 | 2.1e+04 | 1e-07 / 4e-08 | 5e-12 / 3e-12 |
| 8 | 6.8e+05 | 1e-04 / 2e-05 | 2e-10 / 3e-11 |

예측 1의 기울기가 맞다. 식 (6)은 정확한 값이 아니라 규모이므로 측정값은 대체로 그보다 조금 작다. 8차에서는 두 방법의 정확도가 약 100만 배 차이 난다.

더 쉬운 해결책도 있다. $x$의 범위를 0~1 대신 -1~1로 옮기면 8차의 조건수가 6.8e+05에서 5.4e+02로 줄고, 정규방정식의 오차도 2e-05에서 2e-11이 된다. **알고리즘보다 변수를 잘 정하는 것이 먼저다.**

### 6.2 잘라내면 안 되는 이유

**조건**: 바닥 (2.0, 1.2), 상자 $[-1, 1]^2$, 그릇의 축을 35 deg 기울이고 조건수를 변경

| $c$ | 잘라낸 답 | QP의 답 | 비용 비율 |
| ---: | ---: | ---: | ---: |
| 1 | (1.00, 1.00) | (1.00, 1.00) | 1.00 |
| 3 | (1.00, 1.00) | (1.00, 0.80) | 1.07 |
| 10 | (1.00, 1.00) | (1.00, 0.60) | 1.80 |
| 30 | (1.00, 1.00) | (1.00, 0.53) | 4.03 |

예측 2가 맞고, QP의 $u_2$는 식 (7)의 값과 같다. 비용은 바닥과의 차이로 비교했다. 그릇이 원형일 때만 잘라낸 답이 옳고, $c = 30$에서는 비용이 4배다. 직접 구현한 해와 OSQP의 차이는 모든 경우에 3e-12 이하였다.

제어 장의 [MPC](../../02_control/05_mpc/README.md)가 조향을 마지막에 자르지 않고 제약으로 넣는 이유가 이것이다.

### 6.3 조건수와 반복 횟수

![경사하강 수렴](results/convergence.png)

| $c$ | 예측 $\rho$ | 측정 $\rho$ |
| ---: | ---: | ---: |
| 3 | 0.500 | 0.500 |
| 10 | 0.818 | 0.818 |
| 100 | 0.980 | 0.980 |

예측 3이 맞다. $c = 100$이면 오차를 10분의 1로 줄이는 데 약 115번이 걸린다. 제어 주기마다 풀어야 하는 MPC에서 전용 솔버를 쓰는 이유다.

**정리**: 잘라내기는 변수들이 서로 영향을 주지 않을 때만 옳다. 그리고 조건수 하나가 정확도와 속도를 모두 좌우한다.

## 7. 한계

- **이상치에 약하다**: 오차를 제곱하므로 크게 틀린 측정 하나가 전체를 끌고 간다. Huber 비용 같은 강건한 비용을 쓰거나 이상치를 먼저 제거한다.
- **볼록할 때만 바닥이 하나다**: 장애물 회피처럼 "왼쪽 또는 오른쪽"을 골라야 하는 문제는 QP 하나로 쓸 수 없다.
- **비선형 모델은 바로 풀 수 없다**: 현재 해 주변에서 선형화하고 푸는 과정을 반복해야 한다.

## 8. 확인 문제

1. $P$가 대각 행렬이면 잘라낸 답은 항상 QP의 답과 같은가?

<details><summary>답</summary>

같다. $P$가 대각이면 비용이 성분별로 나뉘어 각 변수를 따로 풀 수 있다. 식 (7)에서도 $P_{21} = 0$이므로 보정이 사라진다. 그릇이 길쭉해도 상자의 변과 나란하면 문제가 없다.

</details>

2. 조건수가 $10^8$인 문제를 정규방정식으로 풀면 어떻게 되는가?

<details><summary>답</summary>

식 (6)에서 오차의 규모가 $2.2 \times 10^{-16} \times 10^{16} \approx 2$이므로, 유효 숫자를 모두 잃을 수 있다. QR이라면 오차의 규모가 약 $2 \times 10^{-8}$이다.

</details>

## 참고 자료

**논문**

1. P. Businger, G. H. Golub, [Linear Least Squares Solutions by Householder Transformations](https://doi.org/10.1007/BF01436084), Numerische Mathematik, 1965<br>정규방정식을 만들지 않고 QR로 푸는 방법의 초기 원전.
2. B. Stellato, G. Banjac, P. Goulart, A. Bemporad, S. Boyd, [OSQP: An Operator Splitting Solver for Quadratic Programs](https://doi.org/10.1007/s12532-020-00179-2), Mathematical Programming Computation, 2020 ([무료 공개본](https://arxiv.org/abs/1711.08013))<br>이 레포가 쓰는 QP 풀이기의 반복식과 종료 조건.
3. S. Boyd, L. Vandenberghe, [Convex Optimization](https://doi.org/10.1017/CBO9780511804441), Cambridge University Press, 2004 ([무료 공개본](https://web.stanford.edu/~boyd/cvxbook/))<br>제약이 있을 때의 최적 조건과 수렴 속도를 다루는 표준 교재.

**더 볼 것**

- L. N. Trefethen, D. Bau, *Numerical Linear Algebra*, SIAM, 1997
