<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kalman Filter

> **한 줄 요약**: 예측과 측정을 각자의 불확실성에 반비례하게 섞고, 섞은 결과가 얼마나 확실한지도 함께 계산한다.
>
> **이름 풀이**: Kalman Filter = 칼만 필터. 만든 사람 Rudolf E. Kálmán의 이름
>
> **줄임말**: GPS(Global Positioning System, 위성 측위 시스템) · NEES(Normalized Estimation Error Squared, 정규화 추정 오차 제곱) · RMSE(Root Mean Square Error, 오차의 제곱평균제곱근) · EKF(Extended Kalman Filter, 확장 칼만 필터) · UKF(Unscented Kalman Filter, 무향 칼만 필터) · NIS(Normalized Innovation Squared, 정규화 측정 잔차 제곱) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [최소제곱과 QP](../../00_foundations/02_least_squares_qp/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 04_estimation/01_kalman_filter/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/kalman_filter/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/04_estimation/01_kalman_filter/README.md)

![예측과 측정의 결합](../../assets/figures/kalman_update.svg)

## 1. 직관

GPS는 1.5 m씩 튄다. 반면 "1초 전에 여기서 10 m/s로 달리고 있었다"는 예측은 매끄럽지만 시간이 갈수록 틀어진다. 둘 다 믿을 만하지만 둘 다 틀렸다.

Kalman filter는 둘을 가중 평균한다. 더 확실한 쪽에 큰 가중치를 준다. 결과는 둘 중 어느 것보다도 확실하다.

여기에는 조건이 있다. 각각이 얼마나 확실한지를 **사람이 알려 주어야** 한다. 핵심 질문은 이것이다. **불확실성을 잘못 알려 주면 무슨 일이 생기고, 그것을 어떻게 알아챌 수 있는가?**

![움직이는 예시](results/animation.gif)

같은 주행을 세 필터가 본다. 세로선이 실제 위치다. 맨 위는 좁은 분포로 확신하지만 자주 크게 틀린다.

## 2. 문제 정의

- **입력**: 이전 추정과 공분산, 새 측정 $z$, 잡음의 크기 $Q, R$
- **출력**: 새 추정 $\hat{x}$와 공분산 $P$
- **가정**: 모델이 선형이고, 잡음은 평균이 0인 정규분포이며 서로 독립이다

| 기호 | 의미 |
| --- | --- |
| $x$ | 상태: 위치와 속도 |
| $F, Q$ | 운동 모델과 그 잡음의 공분산 |
| $H, R$ | 측정 모델과 그 잡음의 공분산 |
| $P$ | 추정 오차의 공분산 (필터가 믿는 값) |
| $K$ | Kalman 이득 |
| $T$ | 시간 간격 (0.1 s) |
| $\sigma_a, \sigma_z$ | 가속도 잡음 (1 m/s²), GPS 잡음 (1.5 m) |

## 3. 수식 유도

**1단계. 예측한다.** 모델로 한 걸음 나아가면 오차도 $F$를 따라 퍼지고, 새 잡음이 더해진다.

$$
x^- = F\hat{x}, \qquad P^- = FPF^T + Q \qquad (1)
$$

**2단계. 측정과 섞는다.** 이득 $K$로 측정과 예측의 차이만큼 고친다.

$$
\hat{x} = x^- + K(z - Hx^-) \qquad (2)
$$

새 오차는 $(I - KH)$배로 줄어든 예측 오차와 $K$배가 된 측정 잡음의 합이다. 둘은 독립이므로

$$
P = (I - KH)P^-(I - KH)^T + KRK^T \qquad (3)
$$

**3단계. 이득을 고른다.** $P$의 대각합, 즉 오차 제곱의 기댓값을 $K$로 미분해 0으로 놓으면

$$
K = P^-H^T(HP^-H^T + R)^{-1} \qquad (4)
$$

식 (3)은 $K$가 최적이 아니어도 성립한다. 이 성질을 4절에서 쓴다.

**4단계. 차량에 적용한다.** 한 걸음 동안 가속도가 일정하고 걸음마다 무작위로 바뀐다고 하면

$$
F = \begin{bmatrix} 1 & T \\
0 & 1 \end{bmatrix}, \qquad Q = \sigma_a^2 \begin{bmatrix} T^4/4 & T^3/2 \\
T^3/2 & T^2 \end{bmatrix} \qquad (5)
$$

## 4. 분석과 예측

**이득은 데이터를 보지 않고 정해진다.** 식 (1), (3), (4)에는 측정값 $z$가 없다. 그래서 $K$는 잡음의 비율만으로 정해지는 상수로 수렴한다. 이 모델에서는 닫힌 식이 있다.

$$
\Lambda = \frac{\sigma_a T^2}{\sigma_z}, \qquad \rho = \frac{4 + \Lambda - \sqrt{8\Lambda + \Lambda^2}}{4}, \qquad \alpha = 1 - \rho^2, \qquad \beta = 2(2 - \alpha) - 4\sqrt{1 - \alpha} \qquad (6)
$$

위치 이득은 $\alpha$, 속도 이득은 $\beta/T$이고, 위치 오차의 표준편차는 $\sigma_z\sqrt{\alpha}$다.

**일관성은 NEES로 잰다.** 오차 $e$를 필터가 믿는 공분산으로 나눈 값이다.

$$
\epsilon = e^T P^{-1} e, \qquad E[\epsilon] = \text{tr}(P^{-1}P_{real}) \qquad (7)
$$

필터가 믿는 $P$와 실제 오차의 공분산 $P_{real}$이 같으면 평균은 상태의 차원 $n$이다. 이보다 크면 **과신**, 작으면 **자신 부족**이다. $Q$를 잘못 넣었을 때의 $P_{real}$은 그때의 $K$와 진짜 $Q$를 식 (1), (3)에 넣어 반복하면 나온다.

> **예측**
> 1. 위치 이득은 0.109, 위치 오차는 0.495 m로 수렴한다. GPS만 쓸 때의 1/3이다.
> 2. 잡음을 크게 잘못 가정하는 것보다 작게 잘못 가정하는 것이 훨씬 위험하다.
> 3. 잡음을 0.3배로 가정하면 RMSE는 1.4배가 되지만, NEES는 6배가 된다.

## 5. 구현

[kalman.py](kalman.py)의 전부에 가까운 부분이다.

```python
def predict(x, P, F, Q):
    return F @ x, F @ P @ F.T + Q                                   # 식 (1)

def update(x, P, z, H, R):
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T                                 # 식 (4)
    residual = np.eye(len(P)) - K @ H
    return x + K @ (z - H @ x), residual @ P @ residual.T + K @ R @ K.T    # 식 (2), (3)
```

공분산을 짧은 식 $(I - KH)P^-$로 쓰는 코드가 많다. 식 (3)의 긴 형태는 반올림 오차가 쌓여도 대칭과 양의 정부호를 잘 유지한다.

## 6. 실험

**조건**: 60초 주행 200회, 처음 20초는 통계에서 뺐다. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 이득은 정말 정해져 있는가

![이득](results/gain.png)

| 값 | 예측 | 측정 |
| --- | ---: | ---: |
| 위치 이득 | 0.1090 | 0.1090 |
| 속도 이득 [1/s] | 0.0629 | 0.0629 |
| 위치 오차의 표준편차 [m] | 0.495 | 0.496 |
| $2\sigma$ 안에 든 비율 | 0.954 | 0.953 |

예측 1이 맞다. 필터가 말하는 불확실성도 실제와 같다.

### 6.2 잡음을 잘못 알려 주면

![일관성](results/consistency.png)

GPS 잡음은 정확히 알려 주고 가속도 잡음만 틀리게 넣었다.

| 가정 / 실제 | 예측 RMSE [m] | 측정 RMSE [m] | 예측 NEES | 측정 NEES |
| ---: | ---: | ---: | ---: | ---: |
| 0.03 | 3.505 | 3.722 | 1109 | 1204 |
| 0.1 | 1.429 | 1.495 | 100.6 | 106.6 |
| 0.3 | 0.690 | 0.705 | 12.03 | 12.28 |
| **1** | **0.495** | **0.496** | **2.00** | **1.99** |
| 3 | 0.571 | 0.569 | 1.13 | 1.12 |
| 10 | 0.740 | 0.738 | 1.06 | 1.05 |
| 30 | 0.930 | 0.930 | 1.08 | 1.08 |

예측 2와 3이 맞다. 잡음을 3배로 크게 잡으면 RMSE가 15% 나빠질 뿐이지만, 0.1배로 작게 잡으면 필터를 쓰지 않고 GPS를 그대로 쓰는 것과 같아진다. 0.03배에서 측정이 예측보다 6% 큰 것은 이득이 너무 작아 초기 속도 오차가 20초 뒤에도 남아 있기 때문으로 보인다.

두 그림의 모양이 다르다는 점이 중요하다. RMSE는 완만하지만 NEES는 급하게 변한다. 0.3배일 때 오차는 0.7 m로 그럴듯해 보인다. NEES는 그 필터가 **자기 오차를 2.5배 작게 믿고 있다**고 알려 준다. 이런 추정을 받는 플래너는 안전 여유를 너무 작게 잡는다.

**정리**: 필터의 출력은 추정값 하나가 아니라 추정값과 불확실성의 쌍이다. RMSE는 앞의 것만, NEES는 둘을 함께 검사한다.

## 7. 한계

- **선형이어야 한다**: 방향각이 들어가는 순간 깨진다. [EKF와 UKF](../02_ekf_ukf/README.md)가 이 문제를 다룬다.
- **이상치에 약하다**: 정규분포에서는 10 m 튄 GPS가 나올 수 없으므로, 나오면 그대로 믿고 끌려간다.
- **NEES에는 참값이 필요하다**: 실제 차에서는 참값이 없으므로 측정과 예측의 차이를 같은 방법으로 검사하는 NIS를 쓴다.
- **움직임을 하나만 안다**: 직진하던 차가 돌면 크게 뒤처진다. 모델 여러 개를 함께 쓰는 방법은 [다른 차량의 추적](../../06_prediction/01_imm/README.md)에서 다룬다.

## 8. 확인 문제

1. GPS의 잡음과 가속도 잡음을 둘 다 2배로 잘못 가정하면 추정값은 어떻게 되는가?

<details><summary>답</summary>

식 (6)의 $\Lambda$는 비율이므로 그대로다. 이득과 추정값은 바뀌지 않는다. 대신 $P$가 4배가 되어 NEES가 1/4이 된다.

</details>

2. NEES의 평균이 정확히 2이면 필터가 정확하다고 말할 수 있는가?

<details><summary>답</summary>

아니다. 정직하다는 뜻일 뿐이다. 오차가 크더라도 크다고 말하면 NEES는 2가 된다. 정확도는 RMSE로 따로 봐야 한다.

</details>

## 참고 자료

**논문**

1. R. E. Kalman, [A New Approach to Linear Filtering and Prediction Problems](https://doi.org/10.1115/1.3662552), Journal of Basic Engineering, 1960<br>Kalman filter의 원전.
2. Y. Bar-Shalom, X.-R. Li, T. Kirubarajan, [Estimation with Applications to Tracking and Navigation](https://doi.org/10.1002/0471221279), Wiley, 2001<br>정상 상태 이득과 NEES, NIS 검정의 표준 참고서.
3. Z. Chen, C. Heckman, S. Julier, N. Ahmed, [Weak in the NEES?: Auto-Tuning Kalman Filters with Bayesian Optimization](https://doi.org/10.23919/ICIF.2018.8454982), FUSION, 2018 ([무료 공개본](https://arxiv.org/abs/1807.08855))<br>잘못 정한 잡음을 NEES로 찾아 고치는 방법.

**더 볼 것**

- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python): 직관부터 쌓아 가는 칼만 필터 책
