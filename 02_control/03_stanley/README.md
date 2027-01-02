<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Stanley

> **한 줄 요약**: 앞바퀴를 경로와 나란히 맞추고, 앞바퀴가 벗어난 만큼 경로 쪽으로 더 꺾는다.
>
> **이름 풀이**: Stanley = 2005년 사막 무인차 대회(DARPA Grand Challenge)에서 우승한 스탠퍼드 대학교 차량의 이름
>
> **줄임말**: DARPA(Defense Advanced Research Projects Agency, 미국 방위고등연구계획국) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [Pure Pursuit](../02_pure_pursuit/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 02_control/03_stanley/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/stanley/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/02_control/03_stanley/README.md)

![Stanley 기하](../../assets/figures/stanley_geometry.svg)

## 1. 직관

Pure Pursuit은 앞쪽의 한 점을 보고, Stanley는 **앞바퀴 바로 아래의 경로**를 본다. 하는 일은 두 가지다.

- 앞바퀴를 경로와 같은 방향으로 돌린다.
- 앞바퀴가 경로에서 벗어났다면 경로 쪽으로 더 꺾는다. 속도가 빠르면 조금만 꺾는다.

2005년 DARPA Grand Challenge에서 우승한 차량 Stanley가 사용한 방법이다.

이 주제의 핵심 질문은 하나다. **왜 속도로 나누는가?**

![움직이는 예시](results/animation.gif)

속도가 3배 달라도 오차가 줄어드는 데 걸리는 시간은 비슷하다.

## 2. 문제 정의

- **입력**: 앞바퀴 축의 횡방향 오차 $e_f$, 방향각 오차 $\theta_e$, 속도 $v$
- **출력**: 조향각 $\delta$
- **가정**: 타이어가 미끄러지지 않는다 ([kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.md))

| 기호 | 의미 |
| --- | --- |
| $e_f$ | 앞바퀴 축 중심의 횡방향 오차 |
| $e$ | 뒷바퀴 축 중심의 횡방향 오차 |
| $\theta_e$ | 방향각 오차 (차량 - 경로) |
| $k$ | 게인 [1/s] |
| $L, v$ | 축간거리, 속도 |
| $\tau$ | 조향 액추에이터의 시간 상수 |

## 3. 수식 유도

**1단계. 앞바퀴가 움직이는 방향을 구한다.** 앞바퀴의 진행 방향은 경로에 대해 $\theta_e + \delta$만큼 기울어 있다. 조향각이 작으면 앞바퀴의 속력은 $v$와 같으므로

$$
\dot{e}_f = v \sin(\theta_e + \delta) \qquad (1)
$$

**2단계. 오차가 지수적으로 줄어들게 만든다.** $\dot{e}_f = -k e_f$가 되려면 작은 각에서 $\theta_e + \delta = -k e_f / v$여야 한다. 오차가 커도 90도를 넘지 않도록 arctan을 씌운다.

$$
\delta = -\theta_e - \arctan\left(\frac{k e_f}{v}\right) \qquad (2)
$$

속도로 나누는 이유가 여기에 있다. 빠를수록 같은 각도에서 더 빨리 경로에 접근하므로, 나누어야 접근 속도가 일정해진다.

## 4. 분석과 예측

식 (2)를 식 (1)에 넣으면

$$
\dot{e}_f = -\frac{k e_f}{\sqrt{1 + (k e_f / v)^2}} \approx -k e_f \qquad (3)
$$

오차가 작으면 $e_f$는 속도와 관계없이 시간 상수 $1/k$로 줄어든다.

조향 지연 $\tau$를 포함해 선형화하면 특성방정식은 다음과 같다.

$$
\tau s^3 + s^2 + \left(\frac{v}{L} + k\right)s + \frac{kv}{L} = 0
$$

Routh 판정법을 적용하면, $v \le L/\tau$에서는 항상 안정하고 그보다 빠르면 게인에 상한이 생긴다.

$$
k < \frac{v}{\tau v - L} \qquad (4)
$$

곡선에서는 앞바퀴가 경로 위에 있어도 뒷바퀴는 안쪽으로 들어온다. 앞바퀴가 반지름 $R$인 원을 돌면 뒷바퀴는 반지름 $\sqrt{R^2 - L^2}$인 원을 돈다.

$$
e = R - \sqrt{R^2 - L^2} \approx \frac{L^2}{2R} \qquad (5)
$$

> **예측**
> 1. 수렴 시간은 속도와 무관하게 $1/k$다.
> 2. 빠를수록 쓸 수 있는 게인이 작아진다.
> 3. 곡선에서 뒷바퀴는 식 (5)만큼 안쪽으로 들어온다.

## 5. 구현

핵심은 [stanley.py](stanley.py)의 두 부분이다. 뒷바퀴 축 기준인 상태를 앞바퀴 축으로 옮긴 뒤 식 (2)를 적용한다.

```python
front = replace(state, x=state.x + self.wheelbase * np.cos(state.yaw),
                y=state.y + self.wheelbase * np.sin(state.yaw))
front_error, heading_error = path.errors(front)
return 0.0, float(-heading_error - np.arctan2(self.gain * front_error, state.v))   # 식 (2)
```

`arctan2`를 쓰면 정지 상태($v = 0$)에서도 0으로 나누지 않는다.

## 6. 실험

**조건**: 축간거리 2.7 m, $\tau$ = 0.2 s, 제어 주기 0.05 s. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 수렴 시간과 안정 경계

![수렴과 안정 경계](results/stability.png)

왼쪽은 $k$ = 0.5 /s로 0.5 m 오차에서 출발한 결과다. 오차가 처음의 $1/e$로 줄어드는 시간을 측정했다.

| v [m/s] | 예측 시간 상수 [s] | 측정 [s] |
| ---: | ---: | ---: |
| 5 | 2.00 | 1.90 |
| 10 | 2.00 | 2.00 |
| 15 | 2.00 | 1.95 |

예측 1이 맞다. 세 속도의 곡선이 거의 겹친다.

| v [m/s] | 예측: 조향 지연만 [1/s] | 예측: 제어 주기 포함 [1/s] | 측정 [1/s] |
| ---: | ---: | ---: | ---: |
| 5 | 항상 안정 | 24.41 | 23.95 |
| 10 | 항상 안정 | 12.09 | 12.61 |
| 15 | 50.0 | 7.25 | 7.48 |
| 20 | 15.4 | 5.45 | 5.61 |
| 25 | 10.9 | 4.54 | 4.66 |

예측 2도 맞다. 그러나 조향 지연만 고려한 식 (4)는 실제 한계를 크게 넘겨 잡는다. 식 (4)는 10 m/s에서 항상 안정하다고 하지만 실제로는 $k$ = 12.6에서 불안정해진다. **제어 주기를 빼놓으면 결론 자체가 틀린다.**

### 6.2 곡선에서의 뒷바퀴 오차

![곡선 추종](results/curve.png)

| R [m] | 예측 [m] | 측정 [m] |
| ---: | ---: | ---: |
| 25 | 0.146 | 0.144 |
| 50 | 0.073 | 0.069 |
| 100 | 0.036 | 0.033 |

예측 3은 4 mm 이내로 맞다. 이 오차는 게인을 바꿔도 사라지지 않는다. 앞바퀴를 기준으로 삼은 결과이기 때문이다.

**정리**: 안정 한계보다 훨씬 작은 $k$ = 1~2 /s가 좋은 출발점이다.

## 7. 한계

- **뒷바퀴 기준으로는 안쪽으로 치우친다**: 급한 곡선일수록 식 (5)가 커진다.
- **앞을 보지 않는다**: 경로의 현재 방향만 사용하므로, 곡률이 바뀌면 조향 지연만큼 늦게 반응한다.
- **경로의 방향에 민감하다**: $\theta_e$를 그대로 조향에 더하므로 경로가 거칠면 핸들도 떨린다.
- **고속에서 부정확하다**: 타이어 미끄러짐을 고려하지 않는다.

## 8. 확인 문제

1. 축간거리 3 m인 차량이 반지름 20 m인 원을 돈다. 뒷바퀴는 얼마나 안쪽으로 들어오는가?

<details><summary>답</summary>

식 (5)에서 $L^2/(2R) = 9/40 = 0.225$ m. 정확한 값은 0.226 m다.

</details>

2. 오차가 매우 크면($k e_f \gg v$) 차량은 어떻게 움직이는가?

<details><summary>답</summary>

arctan이 90도에 가까워지고 식 (3)은 $\dot{e}_f \approx -v$가 된다. 앞바퀴가 경로를 향해 수직으로 다가가며, 오차는 지수가 아니라 일정한 속도로 줄어든다. 실제로는 조향각 한계 때문에 그보다 느리다.

</details>

## 참고 자료

**논문**

1. G. M. Hoffmann, C. J. Tomlin, M. Montemerlo, S. Thrun, [Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing](https://doi.org/10.1109/ACC.2007.4282788), American Control Conference, 2007 ([무료 공개본](https://ai.stanford.edu/~gabeh/papers/hoffmann_stanley_control07.pdf))<br>제어 법칙의 유도와 수렴 분석.
2. S. Thrun et al., [Stanley: The Robot that Won the DARPA Grand Challenge](https://doi.org/10.1002/rob.20147), Journal of Field Robotics, 2006 ([무료 공개본](https://ai.stanford.edu/~gabeh/papers/thrun.stanley05.pdf))<br>제어기가 전체 차량 시스템에서 쓰인 모습.
3. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>게인, 속도, 경로 모양에 따른 거동을 다른 제어기와 나란히 비교.

**더 볼 것**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)의 Stanley 예제
