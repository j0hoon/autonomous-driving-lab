<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# EKF와 UKF

> **한 줄 요약**: 비선형 모델을 EKF는 접선으로 바꾸고, UKF는 대표점 몇 개를 직접 통과시켜 본다.
>
> **이름 풀이**: EKF = Extended Kalman Filter, 확장 칼만 필터 · UKF = Unscented Kalman Filter, 무향 칼만 필터
>
> **줄임말**: NEES(Normalized Estimation Error Squared, 정규화 추정 오차 제곱) · ESKF(Error-State Kalman Filter, 오차 상태 칼만 필터) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [Kalman Filter](../01_kalman_filter/README.md), [Kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 04_estimation/02_ekf_ukf/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/ekf_ukf/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/04_estimation/02_ekf_ukf/README.md)

![비선형 변환](../../assets/figures/unscented_transform.svg)

## 1. 직관

차량의 운동에는 $\cos\theta$가 있고, 표지까지의 거리에는 제곱근이 있다. 정규분포를 이런 함수에 통과시키면 바나나처럼 휘어 더는 정규분포가 아니다.

두 가지 타협이 있다. **EKF**는 현재 추정에서 접선을 긋고 그 직선이 진짜인 것처럼 계산한다. **UKF**는 분포를 대표하는 점을 몇 개 골라 진짜 함수에 통과시킨 뒤, 나온 점들의 평균과 공분산을 잰다.

핵심 질문은 이것이다. **접선으로 충분한 때와 부족한 때는 무엇으로 갈리는가?**

![움직이는 예시](results/animation.gif)

같은 틀린 위치에서 출발한다. 회색이 실제 차다. EKF는 몇 m 틀렸을 때도 확신해서 NEES가 크게 치솟는다.

## 2. 문제 정의

- **입력**: 속도와 조향각 명령, 위치를 아는 표지까지의 거리와 방위각
- **출력**: 차량 자세 $(x, y, \theta)$의 추정과 공분산
- **가정**: 잡음은 정규분포이고, 어느 표지를 보고 있는지 안다

| 기호 | 의미 |
| --- | --- |
| $f, h$ | 비선형 운동 모델과 측정 모델 |
| $F, H$ | $f$와 $h$를 추정값에서 미분한 행렬 |
| $\mathcal{X}_i, W_i$ | $i$번째 sigma point와 가중치 |
| $n, \kappa$ | 상태의 차원, 점을 퍼뜨리는 정도 |
| $r$ | 표지까지의 거리 |
| $\sigma_p$ | 차량 위치의 표준편차 |
| $\sigma_r, \sigma_b$ | 거리 잡음 (0.3 m), 방위각 잡음 ($2^\circ$) |

## 3. 수식 유도

**1단계. 모델을 쓴다.** 운동은 bicycle model이고, 측정은 표지 $(m_x, m_y)$까지의 거리와 방위각이다.

$$
h(x) = \begin{bmatrix} \sqrt{(m_x - x)^2 + (m_y - y)^2} \\
\text{atan2}(m_y - y, m_x - x) - \theta \end{bmatrix} \qquad (1)
$$

**2단계. EKF: 접선으로 바꾼다.** $\Delta x = m_x - x$, $\Delta y = m_y - y$라고 하면

$$
H = \begin{bmatrix} -\Delta x/r & -\Delta y/r & 0 \\
\Delta y/r^2 & -\Delta x/r^2 & -1 \end{bmatrix} \qquad (2)
$$

평균은 진짜 함수 $f, h$로 계산하고, 공분산과 이득에만 $F$와 $H$를 쓴다. 나머지는 Kalman filter와 같다.

**3단계. UKF: 대표점을 고른다.** 평균과, 공분산의 제곱근을 따라 양쪽으로 벌린 $2n$개의 점이다.

$$
\mathcal{X}_0 = \hat{x}, \qquad \mathcal{X}_{\pm i} = \hat{x} \pm \left(\sqrt{(n + \kappa)P}\right)_i, \qquad W_0 = \frac{\kappa}{n + \kappa}, \qquad W_i = \frac{1}{2(n + \kappa)} \qquad (3)
$$

이 점들의 가중 평균과 공분산은 정확히 $\hat{x}$와 $P$다.

**4단계. 통과시키고 다시 잰다.** 점을 모두 $h$에 넣고, 결과의 평균 $\bar{z}$, 공분산 $S$, 상태와의 교차 공분산 $C$를 구한다.

$$
K = CS^{-1}, \qquad \hat{x}^+ = \hat{x} + K(z - \bar{z}), \qquad P^+ = P - KSK^T \qquad (4)
$$

미분이 필요 없다.

## 4. 분석과 예측

**변환 하나의 오차.** 거리 $r$, 방위각의 표준편차 $\sigma$일 때 $r\cos\theta$의 평균은 정확히 구할 수 있다.

$$
E[r\cos\theta] = r e^{-\sigma^2/2} \approx r\left(1 - \frac{\sigma^2}{2} + \frac{\sigma^4}{8}\right) \qquad (5)
$$

EKF의 답은 $\sigma$와 관계없이 $r$이다. UKF에서 $n + \kappa = 3$으로 두면 $r(2 + \cos(\sqrt{3}\sigma))/3$이고, 전개하면 식 (5)의 세 항과 모두 같다.

**접선이 깨지는 경계.** 위치가 $\sigma_p$만큼 불확실할 때 접선이 버린 2차 항의 크기는 거리에서 $\sigma_p^2/2r$, 방위각에서 $(\sigma_p/r)^2$ 정도다. 이것이 센서의 잡음보다 커지면 필터는 없는 정보를 있다고 믿는다. 따라서 안전한 범위는

$$
\sigma_p < \sqrt{2r\sigma_r}, \qquad \sigma_p < r\sqrt{\sigma_b} \qquad (6)
$$

이다. 방향각 $\theta$는 식 (1)에 그대로 더해지므로 이 조건에 나오지 않는다.

> **예측**
> 1. 방위각이 $30^\circ$만큼 불확실하면 EKF의 평균은 15% 틀리고, UKF는 0.1%도 틀리지 않는다.
> 2. 첫 표지까지 25 m이므로 EKF는 초기 위치 오차가 약 3.9 m를 넘으면 과신하기 시작한다.
> 3. 위치를 0.1 m까지 알아도, 표지 0.5 m 안쪽을 지나면 EKF는 다시 과신한다.

## 5. 구현

[filters.py](filters.py)에 두 필터가 있다. UKF의 갱신은 다음과 같다.

```python
points, weights = sigma_points(x, P)                                # 식 (3)
offsets = measure(points, landmark) - center
offsets[:, 1] = wrap_angle(offsets[:, 1])
mean = weights @ offsets
spread = offsets - mean
S = (weights * spread.T) @ spread + R
cross = (weights * (points - x).T) @ spread                         # 식 (4)의 C
```

각도는 그냥 평균 내면 안 된다. $179^\circ$와 $-179^\circ$의 평균이 $0^\circ$가 되어 버린다. 그래서 기준 측정 `center`와의 차이를 먼저 접은 뒤 평균을 낸다.

## 6. 실험

**조건**: 3 m/s로 30초 주행, 표지 3개를 0.1초마다 하나씩 번갈아 관측, 초기 방향각 표준편차 $30^\circ$, 100회. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 변환 하나

![변환](results/transform.png)

| 방위각 표준편차 [deg] | 정확한 평균 [m] | EKF [m] | UKF [m] |
| ---: | ---: | ---: | ---: |
| 5 | 19.924 | 20.000 | 19.924 |
| 10 | 19.698 | 20.000 | 19.698 |
| 30 | 17.438 | 20.000 | 17.441 |
| 60 | 11.558 | 20.000 | 11.729 |

예측 1이 맞다.

### 6.2 주행 중의 일관성

![NEES](results/nees.png)

NEES가 3이면 일관된 것이고, 중앙값으로는 2.37이다.

| 초기 위치 표준편차 [m] | EKF: 처음 2초 중앙값 | EKF: 평균 | UKF: 처음 2초 중앙값 | UKF: 평균 |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 2.22 | 2.8 | 2.22 | 2.7 |
| 2 | 2.23 | 2.8 | 2.22 | 2.8 |
| 5 | 2.53 | 5.7 | 2.20 | 3.3 |
| 10 | 4.52 | 79.9 | 2.27 | 4.5 |
| 20 | 29.01 | 6900.8 | 2.55 | 64.5 |

예측 2가 맞다. EKF의 평균은 2 m와 5 m 사이에서 커지기 시작했고, 식 (6)의 경계는 3.9 m다. UKF도 20 m에서는 무너진다. 점 7개로 대표하기에는 분포가 너무 휘었다.

**갑자기 튀는 24초.** 그림에서 EKF의 NEES는 24초에 갑자기 78까지 오른다. 잡음이 없다면 차가 세 번째 표지에서 0.29 m 떨어진 곳을 지나는 순간이다. 위치를 0.1 m까지 알고 있었지만 $\sigma_p/r$이 커져 접선이 깨졌다. 예측 3이 맞다. UKF는 같은 순간에 거의 흔들리지 않았다.

이 현상은 평균에서만 보이고 중앙값에서는 보이지 않는다. 100번 중 몇 번만 크게 틀리기 때문이다. 이런 실패는 시험 주행 몇 번으로는 발견하기 어렵다.

### 6.3 그러면 항상 UKF인가

마지막 5초의 위치 오차 중앙값은 두 필터 모두 0.098 m로 같다. 계산 시간은 EKF 0.11 ms, UKF 0.18 ms다. 식 (6)을 지키는 범위에서는 UKF를 써서 얻는 것이 없다.

**정리**: 접선으로 충분한지는 비선형 함수의 모양이 아니라 **불확실성이 곡률에 비해 얼마나 큰가**로 갈린다.

## 7. 한계

- **둘 다 봉우리가 하나다**: 가능한 위치가 두 곳이면 그 사이를 답으로 낸다. [Particle Filter](../03_particle_filter/README.md)가 필요하다.
- **방향각을 보통의 숫자처럼 다룬다**: 3차원 자세에서는 이 방법이 통하지 않는다. [ESKF](../04_eskf/README.md)가 이를 해결한다.
- **과신은 스스로 낫지 않는다**: EKF는 한 번 공분산을 너무 줄이면 새 측정을 무시한다. 10 m 실험에서 정상으로 돌아오는 데 10초가 걸렸다.

## 8. 확인 문제

1. 표지가 200 m 떨어져 있으면 EKF가 견디는 초기 위치 오차는 얼마인가?

<details><summary>답</summary>

식 (6)에서 거리 조건은 $\sqrt{2 \times 200 \times 0.3} \approx 11$ m, 방위각 조건은 $200\sqrt{0.035} \approx 37$ m다. 작은 쪽인 11 m가 한계다. 멀수록 접선이 잘 맞는다.

</details>

2. 거리 센서를 10배 정밀한 것으로 바꾸면 EKF는 더 안전해지는가?

<details><summary>답</summary>

아니다. $\sigma_r$이 작아지면 식 (6)의 한계도 $\sqrt{10}$배 좁아진다. 정밀한 센서일수록 선형화 오차를 잡음으로 덮을 수 없다.

</details>

## 참고 자료

**논문**

1. G. L. Smith, S. F. Schmidt, L. A. McGee, [Application of Statistical Filter Theory to the Optimal Estimation of Position and Velocity on Board a Circumlunar Vehicle](https://ntrs.nasa.gov/citations/19620006857), NASA TR R-135, 1962<br>달 탐사 항법에서 나온 EKF의 초기 원전.
2. S. J. Julier, J. K. Uhlmann, [New Extension of the Kalman Filter to Nonlinear Systems](https://doi.org/10.1117/12.280797), SPIE Proceedings 3068, 1997<br>접선 대신 대표점을 쓰는 UKF의 초기 원전.
3. S. J. Julier, J. K. Uhlmann, [Unscented Filtering and Nonlinear Estimation](https://doi.org/10.1109/JPROC.2003.823141), Proceedings of the IEEE, 2004<br>극좌표 변환의 예로 접선의 편향을 설명한다. 6.1절과 바로 이어진다.

**더 볼 것**

- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)의 Localization 예제
