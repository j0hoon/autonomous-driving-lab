<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# IMM 추적과 단기 예측

> **한 줄 요약**: 움직임마다 필터를 하나씩 두고, 측정을 잘 맞히는 필터의 말을 더 믿는다.
>
> **이름 풀이**: IMM = Interacting Multiple Model, 상호작용 다중 모델
>
> **줄임말**: RMSE(Root Mean Square Error, 오차의 제곱평균제곱근) · NEES(Normalized Estimation Error Squared, 정규화 추정 오차 제곱) · IDM(Intelligent Driver Model, 지능형 운전자 모델) · MOBIL(Minimizing Overall Braking Induced by Lane changes, 차선 변경이 일으키는 전체 제동을 최소로) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [Kalman Filter](../../04_estimation/01_kalman_filter/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 06_prediction/01_imm/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/imm/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/06_prediction/01_imm/README.md)

![IMM의 한 걸음](../../assets/figures/imm_cycle.svg)

## 1. 직관

04장의 필터는 내 차의 위치를 추정했다. 내 차는 핸들과 바퀴를 직접 잴 수 있다. 다른 차는 그렇지 않다. 보이는 것은 흐릿한 위치뿐이고, 운전자가 무엇을 하려는지는 모른다.

직진한다고 가정하면 직진하는 동안은 아주 잘 맞는다. 차가 돌기 시작하면 크게 틀린다. 그렇다고 아무 움직임이나 가능하다고 하면 직진할 때도 흔들린다. IMM은 고르지 않는다. **직진, 좌회전, 우회전 필터를 모두 돌리고**, 누가 측정을 잘 맞히는지로 확률을 매긴다.

이 확률은 상대의 의도이기도 하다. 그래서 질문은 둘이다. **회전을 얼마나 빨리 알아채는가? 그리고 그것으로 몇 초 뒤를 맞힐 수 있는가?**

![움직이는 예시](results/animation.gif)

회색 선은 직진만 아는 필터가, 파란 선은 IMM이 내다본 2초다. 차가 돌기 시작하면 막대의 확률이 옮겨 가고 파란 선이 함께 휜다.

## 2. 문제 정의

- **입력**: 0.1초마다 들어오는 상대 차의 위치 (잡음 0.4 m)
- **출력**: 위치와 속도, 각 움직임의 확률, 몇 초 뒤의 위치
- **가정**: 회전 속도의 후보를 미리 안다. 측정이 어느 차의 것인지도 안다

| 기호 | 의미 | 값 |
| --- | --- | --- |
| $x$ | 상태: 위치 2개와 속도 2개 | |
| $F_j$ | 모델 $j$의 운동. 회전 속도 0, 0.4, -0.4 rad/s | |
| $\mu_j$ | 모델 $j$의 확률 | |
| $p_{ij}$ | 한 걸음에 모델 $i$에서 $j$로 바뀔 확률 | 바뀔 확률의 합 0.02 |
| $z$ | 측정한 위치 | |
| $S_j$ | 모델 $j$가 예상하는 측정의 공분산 | |
| $T$ | 시간 간격 | 0.1 s |

## 3. 수식 유도

**1단계. 움직임마다 선형 모델을 만든다.** 회전 속도 $\omega$를 안다고 하면 원운동도 선형이다.

$$
F = \begin{bmatrix} 1 & 0 & \frac{\sin\omega T}{\omega} & -\frac{1-\cos\omega T}{\omega} \\
0 & 1 & \frac{1-\cos\omega T}{\omega} & \frac{\sin\omega T}{\omega} \\
0 & 0 & \cos\omega T & -\sin\omega T \\
0 & 0 & \sin\omega T & \cos\omega T \end{bmatrix} \qquad (1)
$$

**2단계. 섞는다.** 지금 회전 중이라면 방금까지는 직진이었을 수도 있다. 그래서 필터 $j$는 "지금 $j$라면 이전에는 무엇이었을까"의 확률로 섞은 상태에서 출발한다.

$$
c_j = \sum_i p_{ij}\mu_i, \qquad \mu_{i|j} = \frac{p_{ij}\mu_i}{c_j}, \qquad \bar{x}_j = \sum_i \mu_{i|j} x_i \qquad (2)
$$

공분산은 각각의 공분산에 평균끼리의 차이를 더해 섞는다.

**3단계. 따로 거르고 점수를 매긴다.** 각자 칼만 필터를 한 걸음 돌린다. 예상과 측정의 차이 $\nu_j$가 작을수록 확률이 커진다.

$$
\mu_j \propto c_j \frac{1}{\sqrt{|S_j|}} \exp\left(-\frac{1}{2}\nu_j^T S_j^{-1}\nu_j\right) \qquad (3)
$$

**4단계. 합친다.** 출력은 확률로 가중한 평균이고, 예측은 모델마다 식 (1)로 앞으로 보낸 위치의 가중 평균이다.

$$
\hat{x} = \sum_j \mu_j x_j \qquad (4)
$$

필터끼리 서로 섞는 2단계가 이름의 "상호작용"이다. 이 단계가 없으면 오래 직진한 동안 회전 필터가 엉뚱한 곳으로 가 버려, 정작 회전할 때 쓸 수 없다.

## 4. 분석과 예측

**직진 필터는 회전에서 일정하게 뒤처진다.** 옆으로 $a = v\omega$의 가속도가 계속 있는데 모델은 모른다. 정상 상태 이득이 $\alpha, \beta$인 필터([Kalman Filter](../../04_estimation/01_kalman_filter/README.md)의 식 (6))의 쏠림은

$$
e = \frac{(1 - \alpha)T^2 a}{\beta} \qquad (5)
$$

이다. 가정한 잡음을 키우면 쏠림이 줄고, 대신 직진할 때의 흔들림 $\sigma_z\sqrt{\alpha}$가 커진다.

**알아채는 시간은 증거가 쌓이는 시간이다.** 회전을 시작하고 $t$초가 지나면 직진 모델의 예상은 $at^2/2$만큼 빗나간다. 식 (3)의 지수를 $t$까지 더하면 두 모델의 로그 확률 차이는 $a^2t^5/(40TS)$다. 이것이 처음의 불리함 $\ln(1/p)$을 넘는 순간 뒤집힌다.

$$
t^\ast = \left(\frac{40 T S \ln(1/p)}{a^2}\right)^{1/5} \qquad (6)
$$

여기서 $p$는 직진에서 좌회전으로 바뀔 확률이다. **5제곱근**이므로 거의 모든 값에 둔감하다.

> **예측**
> 1. 직진 필터 하나로는 잡음을 어떻게 잡아도 직진과 회전 둘 다 잘할 수 없다.
> 2. 0.4 rad/s의 회전은 약 0.7~0.9초 만에 알아챈다. 바뀔 확률을 1만 배 낮춰도 0.2초쯤 늦어질 뿐이다.
> 3. IMM의 예측은 "지금의 움직임이 계속된다"는 가정이다. 계속 도는 차에는 맞지만, 차선을 바꾸는 차에는 직진 가정보다 나쁘다.

## 5. 구현

[imm.py](imm.py)의 `step`에서 섞고 점수를 매기는 부분이다.

```python
expected = self.weights @ self.stay                                     # 식 (2)의 c_j
mixing = self.stay * self.weights[:, None] / expected
mean = mixing.T @ self.x
...
likelihood[j] = -0.5 * (gap @ np.linalg.solve(S, gap) + np.log(np.linalg.det(S)))
...
weights = expected * np.exp(likelihood - likelihood.max())              # 식 (3)
self.weights = weights / weights.sum()
```

가장 큰 값을 먼저 빼는 것은 계산을 위해서다. 세 모델이 모두 크게 빗나가면 지수가 모두 0으로 내려가 0으로 나누게 된다.

## 6. 실험

**조건**: 10 m/s, 회전 0.4 rad/s(횡가속도 4 m/s²). 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 하나의 값으로는 안 된다

완만하게 계속 도는 차(0.05 rad/s)를 직진 필터로 본다.

| 가정한 가속도 잡음 [m/s²] | 예측: 회전 중의 쏠림 [m] | 측정 [m] | 직진 중의 흔들림 [m] |
| ---: | ---: | ---: | ---: |
| 0.3 | 0.627 | 0.627 | 0.136 |
| 1 | 0.179 | 0.179 | 0.179 |
| 4 | 0.040 | 0.040 | 0.240 |

식 (5)가 그대로 맞다. 한쪽을 줄이면 다른 쪽이 커진다.

![정확도](results/accuracy.png)

직진 6초, 회전 4초, 직진 6초를 200번 반복했다. 오차는 처음 적응하는 구간을 뺀 값이다.

| 필터 | 직진 중 RMSE [m] | 회전 중 RMSE [m] | 직진 중 NEES | 회전 중 NEES |
| --- | ---: | ---: | ---: | ---: |
| 직진 모델, 작은 잡음 | 0.174 | 3.434 | 2.1 | **2343** |
| 직진 모델, 큰 잡음 | 0.301 | 0.441 | 2.1 | 6.3 |
| IMM | 0.201 | **0.243** | 1.9 | 2.6 |

예측 1이 맞다. IMM은 직진에서 차분한 필터에 가깝고, 회전에서는 둘 다보다 낫다. 상태가 4개이므로 정직한 필터의 NEES는 4다. 잡음이 작은 직진 필터는 회전 중에 3.4 m를 틀리면서도 확신한다. 공짜는 아니다. 그림에서 회전이 시작되고 끝나는 순간마다 IMM의 오차가 잠깐 솟는다.

### 6.2 얼마나 빨리 알아채는가

![알아채는 시간](results/delay.png)

| 한 걸음에 모델이 바뀔 확률 | 예측 [s] | 측정 평균 [s] | 표준편차 [s] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.67 | 0.58 | 0.22 |
| 0.01 | 0.75 | 0.79 | 0.11 |
| 0.001 | 0.81 | 0.86 | 0.09 |
| 0.00001 | 0.89 | 0.98 | 0.08 |

예측 2가 맞다. 확률을 1만 배 낮췄는데 0.4초가 늘었다. 예측한 0.2초보다는 크지만 여전히 작다. 확률이 0.1일 때 더 빨라 보이는 것은 좋은 일이 아니다. 측정이 우연히 왼쪽으로 튀기만 해도 회전이라고 하므로, 일찍 맞힌 것에 헛경보가 섞였다. 표준편차가 두 배인 이유다.

1초 가까운 지연은 줄이기 어렵다. 이 시간에 상대는 10 m를 간다. 안전거리에 상대의 의도를 알아채는 시간까지 넣어야 하는 까닭이다.

### 6.3 몇 초 뒤를 맞힐 수 있는가

| 장면 | 필터 | 1초 뒤 [m] | 2초 뒤 [m] | 3초 뒤 [m] |
| --- | --- | ---: | ---: | ---: |
| 계속 도는 차 | 직진 모델, 작은 잡음 | 11.79 | 22.75 | 36.32 |
| 계속 도는 차 | 직진 모델, 큰 잡음 | 3.94 | 11.29 | 22.02 |
| 계속 도는 차 | IMM | **0.52** | **1.31** | **2.47** |
| 차선을 바꾸는 차 | 직진 모델, 작은 잡음 | 2.28 | 2.38 | **2.13** |
| 차선을 바꾸는 차 | 직진 모델, 큰 잡음 | **1.16** | **1.79** | 2.74 |
| 차선을 바꾸는 차 | IMM | 2.11 | 5.73 | 11.12 |

예측 3이 맞다. 계속 도는 차에서는 IMM이 3초 뒤를 2.5 m 안으로 맞힌다. 차선을 바꾸는 차에서는 정반대다. 잠깐 꺾은 핸들을 보고 앞으로도 계속 돌 것이라고 내다봐 11 m를 틀린다. 가장 둔한 필터가 가장 잘 맞힌다.

**정리**: IMM은 "지금 무엇을 하는가"에 답한다. "앞으로 무엇을 할 것인가"는 다른 질문이고, 1초가 넘으면 차선과 다른 차를 함께 봐야 한다.

## 7. 한계

- **후보에 없는 움직임은 모른다**: 회전 속도가 후보와 다르면 예측이 벗어난다. 뷰어에서 0.15로 바꿔 볼 수 있다.
- **도로를 모른다**: 차선 변경에서 실패한 이유다. 상대가 차선을 따라간다고 가정하거나, [IDM과 MOBIL](../02_idm_mobil/README.md)처럼 운전자의 규칙을 넣어야 한다. 앞의 방법은 [통합 주행](../../07_integration/01_full_stack/README.md)에서 쓴다.
- **차가 한 대다**: 여러 대라면 어느 측정이 어느 차의 것인지부터 정해야 한다.

## 8. 확인 문제

1. 측정 잡음을 2배로 키우면 회전을 알아채는 시간은 약 몇 배가 되는가?

<details><summary>답</summary>

$S$가 거의 4배가 되므로 식 (6)에서 $4^{1/5} \approx 1.32$배다.

</details>

2. 바뀔 확률을 0으로 두면 무슨 일이 생기는가?

<details><summary>답</summary>

섞는 단계가 사라져 세 필터가 따로 돈다. 오래 직진하면 회전 필터의 확률이 계산할 수 없을 만큼 작아지고, 상태도 실제와 멀어진다. 회전을 시작해도 되살아나지 못한다.

</details>

## 참고 자료

**논문**

1. H. A. P. Blom, Y. Bar-Shalom, [The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients](https://doi.org/10.1109/9.1299), IEEE Transactions on Automatic Control, 1988<br>IMM의 원전. 식 (2)의 섞는 단계를 제안했다.
2. N. Kaempchen, K. Weiss, M. Schaefer, K. C. J. Dietmayer, [IMM Object Tracking for High Dynamic Driving Maneuvers](https://doi.org/10.1109/IVS.2004.1336491), IEEE Intelligent Vehicles Symposium, 2004<br>급한 움직임을 하는 앞차를 추적하는 데 쓴 예.
3. E. Mazor, A. Averbuch, Y. Bar-Shalom, J. Dayan, [Interacting Multiple Model Methods in Target Tracking: A Survey](https://doi.org/10.1109/7.640267), IEEE Transactions on Aerospace and Electronic Systems, 1998<br>모델을 고르는 방법과 변형을 정리한 글.
