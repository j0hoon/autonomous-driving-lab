<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# MPC

> **한 줄 요약**: 앞으로의 움직임을 예측해 한계를 지키는 가장 좋은 조향 계획을 세우고, 첫 번째 명령만 실행한 뒤 다시 계획한다.
>
> **이름 풀이**: MPC = Model Predictive Control, 모델 예측 제어
>
> **줄임말**: LQR(Linear Quadratic Regulator, 선형 이차 조절기) · QP(Quadratic Programming, 이차 계획법) · OSQP(Operator Splitting Quadratic Program, QP를 푸는 공개 라이브러리) · RMS(Root Mean Square, 제곱평균제곱근) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [LQR](../04_lqr/README.md), [최소제곱과 QP](../../00_foundations/02_least_squares_qp/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 02_control/05_mpc/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/mpc/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/02_control/05_mpc/README.md)

![MPC 예측 구간](../../assets/figures/mpc_horizon.svg)

## 1. 직관

체스를 둘 때는 몇 수 앞을 내다보고, 한 수를 둔 뒤, 상대의 반응을 보고 다시 생각한다. Model Predictive Control(MPC)도 같다.

1. 앞으로 1.5초 동안의 조향 계획을 세운다.
2. 첫 0.05초만 실행한다.
3. 새로 측정한 상태에서 다시 계획한다.

LQR도 비용을 최소화했다. 이 주제의 핵심 질문은 하나다. **매번 다시 계산하는 비용을 치르고 무엇을 얻는가?**

![움직이는 예시](results/animation.gif)

3 m 벗어나 출발한다. 조향 속도의 한계까지 아는 MPC만 경로로 돌아온다.

## 2. 문제 정의

- **입력**: 오차 상태 $\mathbf{x} = [e, \theta_e, \delta]^T$, **앞쪽 경로의 곡률** $\kappa_0, \dots, \kappa_{N-1}$
- **출력**: 조향 명령 $u_0$
- **가정**: 오차가 작아 선형 모델이 성립하고, 속도가 일정하다

| 기호 | 의미 |
| --- | --- |
| $N$ | 예측 구간의 단계 수 (한 단계는 제어 주기 0.05 s) |
| $u_k$ | $k$번째 조향 명령 |
| $\mathbf{U}, \mathbf{X}$ | 구간 전체의 명령과 예측 상태를 쌓은 벡터 |
| $A, B, D$ | 상태, 입력, 곡률에 대한 이산 시간 행렬 |
| $q, r$ | 횡방향 오차와 입력의 가중치 |
| $\delta_{ff}$ | 곡률에 필요한 조향각 $\arctan(L\kappa)$ |
| $\tau, \dot{\delta}_{max}$ | 조향 시간 상수, 조향 속도 한계 |

## 3. 수식 유도

**1단계. 미래를 예측한다.** LQR과 같은 모델에 곡률을 더한다.

$$
\mathbf{x}_{k+1} = A\mathbf{x}_k + Bu_k + D\kappa_k \qquad (1)
$$

이 식을 $N$번 반복해 쌓으면, 미래 전체가 현재 상태와 명령의 1차식이 된다.

$$
\mathbf{X} = F\mathbf{x}_0 + G\mathbf{U} + H\boldsymbol{\kappa} \qquad (2)
$$

**2단계. 비용을 정한다.** LQR과 같은 비용을 유한한 구간에서 계산한다. 조향은 0이 아니라 도로에 필요한 값 $\delta_{ff}$에 가까울수록 좋다.

$$
J = \sum_{k=1}^{N} \left(q e_k^2 + \theta_{e,k}^2\right) + r\sum_{k=0}^{N-1} \left(u_k - \delta_{ff,k}\right)^2 \qquad (3)
$$

**3단계. 한계를 제약으로 넣는다.** 조향각은 $\delta_{max}$를 넘을 수 없다. 또한 액추에이터의 속도는 $(u - \delta)/\tau$이므로, 조향 속도 한계는 명령이 현재 조향각보다 얼마나 앞서갈 수 있는지를 제한한다.

$$
|u_k| \le \delta_{max}, \qquad |u_k - \delta_k| \le \tau\dot{\delta}_{max} \qquad (4)
$$

**4단계. QP로 푼다.** 식 (2)를 (3)에 넣으면 비용은 $\mathbf{U}$의 2차식, 제약은 1차식이다. 이런 문제를 [quadratic program(QP)](../../00_foundations/02_least_squares_qp/README.md)이라고 하며, 항상 전역 최적해를 빠르게 찾을 수 있다.

$$
\min_{\mathbf{U}} \frac{1}{2}\mathbf{U}^T P \mathbf{U} + \mathbf{g}^T\mathbf{U} \quad \text{s.t.} \quad \mathbf{l} \le C\mathbf{U} \le \mathbf{h} \qquad (5)
$$

## 4. 분석과 예측

식 (4)의 제약이 걸리지 않으면 MPC는 유한한 구간의 LQR이다. 구간을 늘리면 식 (3)이 LQR의 무한 구간 비용에 가까워지므로, **첫 명령의 게인은 LQR의 게인으로 수렴한다.**

그렇다면 차이는 두 곳에서만 생긴다.

- **곡률 예견**: LQR은 현재의 곡률만, MPC는 앞쪽의 곡률까지 안다.
- **제약**: 한계에 걸릴 것을 미리 알면, 핸들을 되돌릴 시간을 계획에 넣을 수 있다.

> **예측**
> 1. $N$을 늘리면 MPC의 게인은 LQR 게인으로 수렴한다.
> 2. 게인이 같아도 곡선에서는 MPC의 오차가 더 작다.
> 3. LQR이 실패하는 큰 초기 오차에서도, 조향 속도 제약을 넣은 MPC는 복귀한다.

## 5. 구현

핵심은 [mpc.py](mpc.py)에 있다. QP는 오픈소스 솔버 [OSQP](https://osqp.org)로 푼다. 변하지 않는 행렬은 처음에 한 번만 만들고, 주행 중에는 벡터만 갱신한다.

```python
drift = self.free @ x + self.from_curvature @ curvature                            # 식 (2)에서 U = 0인 부분
steer_ref = np.arctan(self.params.wheelbase * curvature)
lower, upper = self.bounds(state.steer)                                            # 식 (4)
self.solver.update(q=self.weighted_input @ drift - self.r * steer_ref, l=lower, u=upper)
result = self.solver.solve()                                                       # 식 (5)
```

마지막에 `result.x[0]`, 즉 첫 번째 명령만 돌려준다.

## 6. 실험

**조건**: 축간거리 2.7 m, $\tau$ = 0.2 s, 조향각 한계 35 deg, 조향 속도 한계 60 deg/s, 제어 주기 0.05 s, v = 10 m/s. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 얼마나 멀리 봐야 하는가

![예측 구간](results/horizon.png)

$q = r = 1$에서 $N$만 바꾸었다. 최대 고윳값 크기가 1에 가까울수록 오차가 천천히 줄어든다.

| N | 예측 시간 [s] | LQR 게인과의 차이 [%] | 최대 고윳값 크기 | S자 횡오차 RMS [m] | 평균 계산 시간 [ms] |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 0.15 | 92.21 | 0.992 | 0.0529 | 0.14 |
| 5 | 0.25 | 70.55 | 0.971 | 0.0112 | 0.15 |
| 10 | 0.5 | 8.24 | 0.865 | 0.0021 | 0.15 |
| 30 | 1.5 | 0.02 | 0.845 | 0.0018 | 0.19 |
| 50 | 2.5 | 0.00 | 0.845 | 0.0018 | 0.28 |
| LQR | - | 0 | 0.845 | 0.0045 | 0.04 |

예측 1이 맞다. 1.5초 앞을 보면 게인 차이가 0.02%로 줄어든다. 예측 2도 맞다. 게인이 사실상 같은 $N$ = 30에서도 S자 도로의 오차는 LQR의 40%다. 이 차이는 모두 곡률 예견에서 나온다.

반대로 0.15초만 보면 조향이 차를 움직이는 효과가 나타나기도 전에 계획이 끝나, 제어기가 거의 아무것도 하지 않는다.

### 6.2 제약을 알면 무엇이 달라지는가

![제약의 효과](results/constraints.png)

세 제어기의 가중치를 $q$ = 10, $r$ = 1로 같게 두고, 직선 도로에서 초기 오차를 키웠다. 표의 값은 횡오차 RMS [m]이다.

| 초기 오차 [m] | LQR | MPC, 조향각 제약만 | MPC, 조향각과 조향 속도 제약 |
| ---: | ---: | ---: | ---: |
| 0.5 | 0.071 | 0.071 | 0.068 |
| 1 | 실패 | 실패 | 0.150 |
| 2 | 실패 | 실패 | 0.336 |
| 3 | 실패 | 실패 | 0.536 |

예측 3이 맞다. 오른쪽 그림에서 차이가 보인다. 제약을 아는 MPC(파랑)는 조향각이 16 deg일 때 핸들을 되돌리기 시작한다. 나머지 둘은 더 꺾다가 되돌릴 시기를 놓친다.

가운데 열이 특히 중요하다. **MPC를 썼다는 사실만으로는 안전해지지 않는다.** 실제로 걸리는 한계를 모델에 넣어야 효과가 있다. 이 레포의 첫 MPC도 조향 속도 제약이 없어서 같은 방식으로 실패했다.

**정리**: 계산 시간은 LQR의 약 5배지만 0.2 ms로, 제어 주기 50 ms에 비하면 아주 작다. 그 대가로 예견과 제약을 얻는다.

## 7. 한계

- **모델만큼만 똑똑하다**: 모델에 없는 한계나 지연은 피할 수 없다. 6.2의 가운데 열이 그 예다.
- **선형 모델이다**: 오차가 아주 크거나 속도가 변하면 비선형 MPC나 매번 다시 선형화하는 방법이 필요하다.
- **해가 없을 수 있다**: 장애물 회피처럼 상태에 제약을 넣으면 QP의 해가 없는 상황이 생긴다. 여기서는 입력 제약만 있어 현재 조향을 유지하는 해가 항상 존재한다.
- **충돌을 모른다**: 앞에 벽이 있어도 따라간다. 늦기 전에 대신 멈추는 일은 [안전 필터](../07_safety_filter/README.md)가 맡는다.

## 8. 확인 문제

1. 조향 속도 한계가 60 deg/s, $\tau$ = 0.2 s일 때, 조향 명령은 현재 조향각보다 최대 몇 도 앞설 수 있는가?

<details><summary>답</summary>

식 (4)에서 $\tau\dot{\delta}_{max} = 0.2 \times 60 = 12$ deg.

</details>

2. 이미 구간 전체의 계획이 있는데, 왜 첫 명령만 쓰고 나머지는 버리는가?

<details><summary>답</summary>

모델은 실제와 조금씩 다르고 외란도 있다. 매번 새로 측정한 상태에서 다시 계획해야 오차가 쌓이지 않는다. 이 반복이 계획을 피드백 제어로 만든다.

</details>

## 참고 자료

**논문**

1. J. Richalet, A. Rault, J. L. Testud, J. Papon, [Model Predictive Heuristic Control](https://doi.org/10.1016/0005-1098%2878%2990001-8), Automatica, 1978<br>예측 모델과 움직이는 구간이라는 발상의 초기 원전.
2. P. Falcone, F. Borrelli, J. Asgari, H. E. Tseng, D. Hrovat, [Predictive Active Steering Control for Autonomous Vehicle Systems](https://doi.org/10.1109/TCST.2007.894653), IEEE Transactions on Control Systems Technology, 2007<br>조향각과 조향 속도 제약을 넣은 차량 MPC의 대표 논문.
3. J. B. Rawlings, D. Q. Mayne, M. M. Diehl, [Model Predictive Control: Theory, Computation, and Design, 2nd ed.](https://sites.engineering.ucsb.edu/~jbraw/mpc/), Nob Hill Publishing, 2017<br>예측 구간, 안정성, QP 구성을 다루는 표준 교재 (무료 공개).

**더 볼 것**

- B. Stellato et al., *OSQP: An Operator Splitting Solver for Quadratic Programs*, Mathematical Programming Computation, 2020
- [MPCC](https://github.com/alexliniger/MPCC): 레이싱용 비선형 MPC로 확장한 예
