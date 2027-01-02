<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# LQR

> **한 줄 요약**: 오차와 조향에 각각 비용을 매기고, 총비용이 가장 작은 피드백 게인을 계산한다.
>
> **이름 풀이**: LQR = Linear Quadratic Regulator, 선형 이차 조절기
>
> **줄임말**: PID(Proportional-Integral-Derivative, 비례-적분-미분) · DARE(Discrete Algebraic Riccati Equation, 이산 대수 리카티 방정식) · MPC(Model Predictive Control, 모델 예측 제어) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [PID](../01_pid/README.md), [Frenet 좌표계](../../00_foundations/01_frenet/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 02_control/04_lqr/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/lqr/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/02_control/04_lqr/README.md)

![LQR 오차 상태](../../assets/figures/lqr_error_state.svg)

## 1. 직관

PID에서는 게인을 직접 골랐다. LQR은 질문을 바꾼다. "게인이 얼마여야 하는가?" 대신 **"무엇을 얼마나 싫어하는가?"** 를 정한다.

- 경로에서 벗어나는 것이 싫으면 오차의 가중치 $q$를 키운다.
- 핸들을 많이 쓰는 것이 싫으면 조향의 가중치 $r$을 키운다.

그러면 가장 좋은 게인은 수학이 계산해 준다. 이 주제의 핵심 질문은 하나다. **"최적"이라는 말은 어디까지 믿을 수 있는가?**

![움직이는 예시](results/animation.gif)

2 m 벗어나 출발한다. 조향을 싸게 매긴 맨 위는 조향 장치가 따라오지 못할 만큼 빠른 명령을 내다가 경로를 떠난다.

## 2. 문제 정의

- **입력**: 오차 상태 $\mathbf{x} = [e, \theta_e, \delta]^T$, 경로의 곡률 $\kappa$
- **출력**: 조향 명령 $u$
- **가정**: 오차가 작아 선형 모델이 성립하고, 속도가 일정하며, **조향에 한계가 없다**

| 기호 | 의미 |
| --- | --- |
| $u$ | 조향 명령 (실제 조향각 $\delta$는 이를 늦게 따라간다) |
| $A, B$ | 이산 시간 상태 행렬, 입력 행렬 |
| $Q, r$ | 상태 가중치 행렬, 입력 가중치 |
| $K = [K_1, K_2, K_3]$ | 피드백 게인 |
| $\kappa$ | 경로의 곡률 |
| $\tau$ | 조향 액추에이터의 시간 상수 |

## 3. 수식 유도

**1단계. 오차의 움직임을 선형 모델로 쓴다.** 앞의 두 식은 [Frenet 좌표계](../../00_foundations/01_frenet/README.md)의 식 (5)를 작은 오차에서 선형화한 것이다. 조향 지연을 상태에 포함하는 것이 중요하다.

$$
\dot{e} = v\theta_e, \qquad \dot{\theta}_e = \frac{v}{L}\delta - v\kappa, \qquad \dot{\delta} = \frac{u - \delta}{\tau} \qquad (1)
$$

제어 주기 동안 $u$가 유지된다고 보고 정확히 이산화하면 $\mathbf{x}_{k+1} = A\mathbf{x}_k + Bu_k$가 된다 (직선 도로 기준).

**2단계. 비용을 정한다.**

$$
J = \sum_{k=0}^{\infty} \left(\mathbf{x}_k^T Q \mathbf{x}_k + r u_k^2\right) \qquad (2)
$$

**3단계. 남은 비용을 2차식으로 놓는다.** 상태 $\mathbf{x}$에서 시작할 때의 최소 비용을 $\mathbf{x}^T P \mathbf{x}$라고 하면, 지금 한 단계의 비용과 그다음의 최소 비용을 더한 값이 최소여야 한다. $u$로 미분해 0으로 두면 최적 입력이 나온다.

$$
u = -K\mathbf{x}, \qquad K = (r + B^T P B)^{-1} B^T P A \qquad (3)
$$

이를 다시 대입하면 $P$에 대한 이산 대수 리카티 방정식(DARE)이 된다.

$$
P = Q + A^T P A - A^T P B (r + B^T P B)^{-1} B^T P A \qquad (4)
$$

**4단계. 곡률을 미리 반영한다.** 곡선에서는 오차가 0이어도 조향각이 필요하다. 이 값을 피드포워드로 더하고, 상태의 $\delta$도 여기서 벗어난 양으로 바꾼다.

$$
u = \delta_{ff} - K \begin{bmatrix} e \\
\theta_e \\
\delta - \delta_{ff} \end{bmatrix}, \qquad \delta_{ff} = \arctan(L\kappa) \qquad (5)
$$

## 4. 분석과 예측

**피드포워드가 없으면** 반지름 $R$인 원에서 $\delta = u = \arctan(L/R)$을 오차로 만들어야 한다. $\theta_e = 0$이므로

$$
e_{ss} = -\frac{(1 + K_3)\arctan(L/R)}{K_1} \qquad (6)
$$

**조향에는 속도 한계가 있다.** 액추에이터는 $(u - \delta)/\tau$의 속도로 움직이려 하므로, 한계 $\dot{\delta}_{max}$에 걸리기 시작하는 초기 오차는

$$
e_{sat} = \frac{\tau \dot{\delta}_{max}}{K_1} \qquad (7)
$$

이보다 큰 오차에서는 식 (1)의 모델이 틀리고, LQR의 최적성과 안정성도 보장되지 않는다.

> **예측**
> 1. 피드포워드가 없으면 식 (6)만큼 밀려나고, 있으면 오차가 사라진다.
> 2. $r$을 줄여 게인을 키울수록 더 작은 초기 오차에서 포화가 시작된다.
> 3. 따라서 게인이 클수록 더 작은 초기 오차에서 복귀에 실패한다.

## 5. 구현

핵심은 [lqr.py](lqr.py)에 있다. 식 (4)는 SciPy가 풀어 준다.

```python
p = solve_discrete_are(a, b, np.diag([q_lateral, q_heading, 0.0]), np.array([[r]]))   # 식 (4)
self.gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)[0]                          # 식 (3)
```

주행 중에는 행렬 곱 한 번이면 된다.

```python
x = np.array([lateral_error, heading_error, state.steer - feedforward])
return 0.0, float(feedforward - self.gain @ x)                                        # 식 (5)
```

모델은 [adlab/lateral_model.py](../../adlab/lateral_model.py)에 있으며 MPC와 함께 쓴다.

## 6. 실험

**조건**: 축간거리 2.7 m, $\tau$ = 0.2 s, 조향 속도 한계 60 deg/s, 제어 주기 0.05 s, v = 10 m/s, $Q$의 대각 성분은 $(1, 1, 0)$. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 피드포워드의 효과

![피드포워드](results/feedforward.png)

반지름 50 m인 원을 도는 결과다.

| r | $K_1$ | 예측: 피드백만 [m] | 측정: 피드백만 [m] | 측정: 피드포워드 포함 [m] |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 0.819 | -0.161 | -0.161 | 0.000 |
| 10 | 0.281 | -0.360 | -0.357 | 0.001 |
| 100 | 0.094 | -0.875 | -0.861 | 0.003 |

예측 1은 2% 이내로 맞다. 비용 함수를 아무리 잘 정해도 **곡률을 알려 주지 않으면 오차가 남는다.**

### 6.2 게인이 크면 왜 위험한가

![포화](results/saturation.png)

직선 도로에서 초기 오차를 0.1 m씩 늘리며, 처음으로 경로에 복귀하지 못한 지점을 찾았다.

| r | $K_1$ | 예측: 포화 시작 [m] | 측정: 복귀 실패 시작 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 2.259 | 0.09 | 0.7 |
| 1 | 0.819 | 0.26 | 2.1 |
| 10 | 0.281 | 0.74 | 10까지 없음 |
| 100 | 0.094 | 2.24 | 10까지 없음 |

예측 2와 3의 방향이 맞다. 다만 식 (7)은 포화가 **시작**되는 지점일 뿐이다. 이 실험에서 실제 실패는 그보다 약 8배 큰 오차에서 나타났다. 잠깐의 포화는 견디지만, 포화가 길어지면 핸들이 반대로 돌아올 시간이 부족해 진동이 커진다.

**정리**: LQR의 "최적"은 조향에 한계가 없는 세계에서의 최적이다. $r$은 승차감뿐 아니라 안전 여유도 결정한다.

## 7. 한계

- **제약을 모른다**: 6.2의 실패가 바로 이 문제다. [MPC](../05_mpc/README.md)는 한계를 식에 직접 넣어 해결한다.
- **앞을 보지 않는다**: 피드포워드는 현재 위치의 곡률만 사용하므로 조향 지연만큼 늦다.
- **속도마다 게인이 다르다**: $A$와 $B$가 $v$에 따라 달라지므로, 실제로는 속도별 게인 표를 만들어 쓴다.

## 8. 확인 문제

1. 상태 가중치 $Q$와 입력 가중치 $r$을 모두 10배로 키우면 게인은 어떻게 변하는가?

<details><summary>답</summary>

변하지 않는다. 식 (2)의 비용이 전체적으로 10배가 될 뿐, 비용을 최소로 만드는 입력은 같다. 중요한 것은 두 가중치의 비율이다.

</details>

2. 상태에서 $\delta$를 빼고 $[e, \theta_e]$만 쓰면 어떤 문제가 생기는가?

<details><summary>답</summary>

모델이 조향 명령이 즉시 실현된다고 믿게 된다. 그 모델에서 구한 큰 게인을 지연이 있는 실제 차량에 쓰면 진동하거나 불안정해질 수 있다.

</details>

## 참고 자료

**논문**

1. R. E. Kalman, [Contributions to the Theory of Optimal Control](https://doi.org/10.1109/9780470544334.ch8), Boletín de la Sociedad Matemática Mexicana, 1960<br>LQR과 Riccati 방정식의 원전 (링크는 IEEE 재수록본).
2. H. Peng, M. Tomizuka, [Preview Control for Vehicle Lateral Guidance in Highway Automation](https://doi.org/10.1115/1.2899196), Journal of Dynamic Systems, Measurement, and Control, 1993<br>앞쪽 도로의 곡률을 피드포워드로 쓰는 횡방향 제어.
3. N. R. Kapania, J. C. Gerdes, [Design of a Feedback-Feedforward Steering Controller for Accurate Path Tracking and Stability at the Limits of Handling](https://doi.org/10.1080/00423114.2015.1055279), Vehicle System Dynamics, 2015<br>피드백과 피드포워드의 역할 분담, 정상 오차와 안정성의 절충.

**더 볼 것**

- B. D. O. Anderson, J. B. Moore, *Optimal Control: Linear Quadratic Methods*, Prentice Hall, 1990
- J. M. Snider, *Automatic Steering Methods for Autonomous Automobile Path Tracking*, CMU-RI-TR-09-08, 2009
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)의 LQR 조향 제어 예제
