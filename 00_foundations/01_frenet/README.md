<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 좌표 변환과 Frenet 좌표계

> **한 줄 요약**: 차량의 위치를 지도의 $(x, y)$ 대신 "길을 따라 얼마나 갔고, 길에서 얼마나 벗어났는가"로 표현한다.
>
> **이름 풀이**: Frenet = 곡선을 따라 움직이는 좌표계를 만든 수학자 Jean Frédéric Frenet의 이름
>
> **줄임말**: LQR(Linear Quadratic Regulator, 선형 이차 조절기) · MPC(Model Predictive Control, 모델 예측 제어)
>
> **먼저 읽기**: 없음 · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 00_foundations/01_frenet/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/frenet/)

![Frenet 좌표계](../../assets/figures/frenet_frame.svg)

## 1. 직관

"좌표 (132.4, 58.1)에 있다"는 말만으로는 운전을 잘하고 있는지 알 수 없다. "출발점에서 80 m 왔고, 차선 중앙에서 왼쪽으로 0.3 m 벗어났다"는 말은 바로 이해된다. 두 번째 표현이 Frenet 좌표다.

- $s$: 길을 따라 이동한 거리
- $d$: 길에서 옆으로 벗어난 거리 (왼쪽이 양수)

굽은 길도 $(s, d)$로 보면 곧은 길이 된다. 그래서 제어와 계획이 훨씬 쉬워진다. 대신 확인할 것이 있다. **길을 펴는 대가로 무엇을 잃는가?**

![움직이는 예시](results/animation.gif)

같은 속도로 나란히 달려도 커브 안쪽 차의 $s$가 가장 빨리 늘어난다.

## 2. 문제 정의

- **입력**: 차량 위치 $\mathbf{p} = (x, y)$, 방향각 $\theta$, 기준 경로 $\mathbf{r}(s)$
- **출력**: $s$, $d$, 방향각 오차 $\theta_e$
- **가정**: 경로가 매끄럽고, 차량이 경로의 곡률 중심보다 경로에 가까이 있다 ($\kappa d < 1$)

| 기호 | 의미 |
| --- | --- |
| $\mathbf{r}(s)$ | 경로 위의 점 |
| $\theta_r$ | 경로의 방향각 |
| $\mathbf{t}, \mathbf{n}$ | 경로의 접선 방향, 왼쪽 법선 방향의 단위 벡터 |
| $\kappa$ | 경로의 곡률, 왼쪽 회전이 양수 |
| $\theta_e$ | 방향각 오차, $\theta - \theta_r$ |
| $h$ | 경로점 사이의 간격 |

제어 장의 횡방향 오차 $e$는 여기의 $d$와 같은 값이다.

## 3. 수식 유도

**1단계. 좌표축을 길 위에 놓는다.** 접선과 법선은 경로의 방향각으로 정해진다.

$$
\mathbf{t} = \begin{bmatrix} \cos\theta_r \\
\sin\theta_r \end{bmatrix}, \qquad
\mathbf{n} = \begin{bmatrix} -\sin\theta_r \\
\cos\theta_r \end{bmatrix} \qquad (1)
$$

**2단계. 위치를 분해한다.** 차량에서 가장 가까운 경로점에서는 차량까지의 벡터가 접선과 수직이다. 따라서 법선 성분만 남는다.

$$
\mathbf{p} = \mathbf{r}(s) + d\mathbf{n}(s), \qquad d = \mathbf{n}^T(\mathbf{p} - \mathbf{r}(s)) \qquad (2)
$$

왼쪽 식은 $(s, d)$를 $(x, y)$로 바꾸는 식이기도 하다.

**3단계. 가장 가까운 점을 찾는다.** 수직 조건을 방정식으로 쓰고 Newton 방법으로 푼다.

$$
f(s) = \mathbf{t}^T(\mathbf{p} - \mathbf{r}(s)) = 0, \qquad s \leftarrow s + \frac{f(s)}{1 - \kappa d} \qquad (3)
$$

분모는 $f$를 미분하면 나온다. 길을 따라가면 축도 함께 돌기 때문에 $\mathbf{t}' = \kappa\mathbf{n}$, $\mathbf{n}' = -\kappa\mathbf{t}$이고, $f'(s) = -(1 - \kappa d)$가 된다.

**4단계. 속도를 바꾼다.** 식 (2)를 시간으로 미분한다.

$$
\dot{\mathbf{p}} = (1 - \kappa d)\dot{s}\mathbf{t} + \dot{d}\mathbf{n} \qquad (4)
$$

차량의 속도는 경로에 대해 $\theta_e$만큼 기울어 있으므로 접선 성분은 $v\cos\theta_e$, 법선 성분은 $v\sin\theta_e$다.

$$
\dot{s} = \frac{v\cos\theta_e}{1 - \kappa d}, \qquad
\dot{d} = v\sin\theta_e, \qquad
\dot{\theta}_e = \frac{v}{L}\tan\delta - \kappa\dot{s} \qquad (5)
$$

마지막 식은 [차량의 회전 속도](../../01_vehicle_models/01_kinematic_bicycle/README.md)에서 경로의 회전 속도를 뺀 것이다. $d$, $\theta_e$, $\delta$가 작으면 식 (5)는 $\dot{d} = v\theta_e$, $\dot{\theta}_e = v\delta/L - v\kappa$가 된다. [LQR](../../02_control/04_lqr/README.md)과 [MPC](../../02_control/05_mpc/README.md)가 쓰는 모델이 바로 이것이다.

## 4. 분석과 예측

실제 경로는 간격이 $h$인 점들의 목록이다. 반지름 $R$인 원을 예로 들면, 계산 방법에 따라 $s$의 최대 오차가 달라진다.

$$
\text{최근접점: } \frac{h}{2}, \qquad \text{현 투영: } \frac{|d|h}{2R} \qquad (6)
$$

최근접점은 점 사이의 위치를 무시한다. 현 투영은 점들을 이은 선분에 투영하는 방법인데, 선분의 방향이 실제 접선과 최대 $h/(2R)$만큼 다르고, 그 차이가 거리 $d$만큼 확대된다.

또한 식 (3)과 (5)에는 모두 $1 - \kappa d$가 있다. 차량이 곡률 중심에 다가가면 이 값이 0에 가까워진다.

$$
\Delta s = \frac{\Delta p}{1 - \kappa d} \qquad (7)
$$

> **예측**
> 1. $s$의 최대 오차는 최근접점에서 $h/2$, 현 투영에서 $|d|h/(2R)$이다.
> 2. 커브 안쪽에서 나란히 달리면 $s$는 실제 속도보다 빠르게 증가한다.
> 3. 곡률 중심에 가까워지면 위치의 작은 잡음이 $s$에서 식 (7)만큼 커진다.

## 5. 구현

핵심은 [frenet.py](frenet.py)에 있다. 최근접점에서 시작해 식 (3)을 반복한다.

```python
along = np.cos(yaw) * (x - rx) + np.sin(yaw) * (y - ry)                  # f(s)
d = -np.sin(yaw) * (x - rx) + np.cos(yaw) * (y - ry)                     # 식 (2)
s += along / (1.0 - np.interp(s, path.s, path.curvature) * d)            # 식 (3)
```

반대 방향은 식 (2)의 왼쪽을 그대로 쓴다.

```python
return float(x - d * np.sin(yaw)), float(y + d * np.cos(yaw))
```

## 6. 실험

정답을 정확히 아는 원 경로를 사용했다. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 어떤 투영을 써야 하는가

![경로점 간격과 오차](results/spacing.png)

**조건**: R = 50 m, d = 5 m, 무작위 위치 2000곳에서의 최대 오차

| h [m] | 최근접점 예측 / 측정 [m] | 현 투영 예측 / 측정 [m] | Newton 측정 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.050 / 0.050 | 0.005 / 0.005 | 7.1e-09 |
| 0.5 | 0.250 / 0.250 | 0.025 / 0.025 | 8.9e-07 |
| 2 | 1.000 / 1.000 | 0.100 / 0.100 | 5.7e-05 |

예측 1이 맞다. 제어 장의 코드는 가장 단순한 최근접점을 쓴다. 경로점 간격이 0.1 m여서 $s$의 오차가 5 cm 이하이고, 제어기가 쓰는 $d$는 $s$의 오차에 훨씬 둔감하기 때문이다.

### 6.2 안쪽 차선이 더 빠르다

**조건**: R = 20 m인 좌회전, v = 10 m/s, 경로와 나란히 주행

| d [m] | 예측 $\dot{s}$ [m/s] | 측정 $\dot{s}$ [m/s] |
| ---: | ---: | ---: |
| -10 | 6.67 | 6.67 |
| 0 | 10.00 | 10.00 |
| 10 | 20.00 | 20.00 |
| 15 | 40.00 | 40.00 |

예측 2가 맞다. 속도계는 모두 10 m/s지만, $s$는 4배까지 빨라진다. Frenet 좌표에서 계획할 때 $\dot{s}$를 차량의 속도로 착각하면 안 된다.

### 6.3 곡률 중심에서 좌표가 무너진다

**조건**: R = 20 m, h = 0.1 m, 위치를 모든 방향으로 1 cm 옮겼을 때 $s$의 최대 변화

| d [m] | 예측 [m] | Newton 측정 [m] | 현 투영 측정 [m] |
| ---: | ---: | ---: | ---: |
| 0 | 0.010 | 0.010 | 0.010 |
| 10 | 0.020 | 0.020 | 0.060 |
| 18 | 0.100 | 0.100 | 0.190 |
| 19.9 | 2.000 | 2.003 | 2.100 |

Newton은 예측 3과 일치한다. 중심에서 10 cm 떨어진 곳에서는 1 cm의 측위 잡음이 $s$에서 2 m가 된다.

현 투영의 변화가 더 큰 이유는 선분이 꺾이는 점에 있다. 커브 안쪽에서는 이웃한 두 선분의 투영이 이어지지 않아, 꺾이는 점을 지날 때 $s$가 약 $|d|h/R$만큼 건너뛴다. d = 10 m에서는 0.05 m다. 잡음이 아니라 **계산 방법이 만든 점프**이므로, $s$를 미분해 속도를 구할 때 특히 위험하다.

**정리**: 길을 펴는 대가는 $1 - \kappa d$다. 경로 가까이에서는 거의 공짜지만, 급커브 안쪽으로 깊이 들어갈수록 비싸진다.

## 7. 한계

- **곡률 중심 너머에서는 쓸 수 없다**: $\kappa d \geq 1$이면 식 (3)의 해가 더는 가장 가까운 점이 아니다.
- **스스로 가까워지는 경로**: U자 도로나 교차로에서는 가까운 점이 여러 개다. 실제로는 직전의 $s$ 근처에서만 찾는다.
- **경로가 거칠면 결과도 거칠다**: $\theta_r$과 $\kappa$는 경로의 1차, 2차 미분이다. 지도의 점이 튀면 $\kappa$는 훨씬 크게 튄다. 경로를 매끄럽게 만드는 데는 [최소제곱](../02_least_squares_qp/README.md)이 쓰인다.

## 8. 확인 문제

1. 반지름 30 m인 우회전 경로에서 차량이 경로의 왼쪽으로 3 m 벗어나 나란히 달린다. $\dot{s}$는 차량의 속도보다 빠른가, 느린가?

<details><summary>답</summary>

느리다. 우회전이므로 $\kappa = -1/30$이고 $d = 3$이다. $1 - \kappa d = 1.1$이므로 $\dot{s} = v/1.1$이다. 바깥쪽 차선에서는 같은 구간을 지나는 데 더 먼 거리를 달려야 한다.

</details>

2. 직선 도로에서는 세 투영 방법 중 무엇을 써야 하는가?

<details><summary>답</summary>

현 투영이면 충분하다. 직선에서는 $R \to \infty$이므로 식 (6)의 오차가 0이다. 최근접점은 직선에서도 $h/2$의 오차가 남는다.

</details>

## 참고 자료

**논문**

1. A. Micaelli, C. Samson, [Trajectory Tracking for Unicycle-Type and Two-Steering-Wheels Mobile Robots](https://inria.hal.science/inria-00074575), INRIA RR-2097, 1993<br>투영점을 기준으로 한 운동식에서 $1 - \kappa d$가 나오는 과정.
2. M. Werling, J. Ziegler, S. Kammel, S. Thrun, [Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame](https://doi.org/10.1109/ROBOT.2010.5509799), ICRA, 2010<br>Frenet 좌표를 도로 주행 계획에 쓴 대표 논문. 직교 좌표로 되돌리는 식도 있다.
3. R. Reiter, A. Nurkanović, J. Frey, M. Diehl, [Frenet-Cartesian Model Representations for Automotive Obstacle Avoidance within Nonlinear MPC](https://doi.org/10.1016/j.ejcon.2023.100847), European Journal of Control, 2023 ([무료 공개본](https://arxiv.org/abs/2212.13115))<br>두 좌표계의 장단점 비교.

**더 볼 것**

- [chhRobotics](https://github.com/CHH3213/chhRobotics)의 좌표 변환 정리
