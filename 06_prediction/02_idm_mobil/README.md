<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# IDM과 MOBIL

> **한 줄 요약**: 앞차와의 간격으로 가속도를 정하고(IDM), 나의 이득과 남의 손해를 비교해 차선을 바꾼다(MOBIL).
>
> **이름 풀이**: IDM = Intelligent Driver Model, 지능형 운전자 모델 · MOBIL = Minimizing Overall Braking Induced by Lane changes, 차선 변경이 일으키는 전체 제동을 최소로
>
> **줄임말**: CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [IMM 추적과 단기 예측](../01_imm/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 06_prediction/02_idm_mobil/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/idm_mobil/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/06_prediction/02_idm_mobil/README.md)

![IDM과 MOBIL이 보는 것](../../assets/figures/idm_mobil.svg)

## 1. 직관

앞 문서의 상대 차는 정해진 대로 움직였다. 실제 운전자는 **반응한다**. 내가 끼어들면 브레이크를 밟고, 앞이 비면 속도를 낸다. 상대를 이렇게 다루려면 운전자의 규칙이 필요하다.

IDM은 두 가지 마음의 합이다. 바라는 속도까지 가고 싶고, 앞차와는 떨어져 있고 싶다. 식은 한 줄이고 값도 다섯 개뿐이다. 그런데 이 단순한 규칙에서 현실의 정체가 나온다. 사고도 공사도 없는데 길이 막히는 현상이다.

질문은 이것이다. **모두가 같은 규칙을 지키는데 왜 정체가 생기고, 무엇이 그것을 없애는가?**

![움직이는 예시](results/animation.gif)

같은 도로에 같은 수의 차가 돈다. 왼쪽 운전자들은 느긋하고 오른쪽은 민첩하다. 처음에는 한 대만 살짝 앞으로 나와 있었다. 붉은 점은 멈춘 차다.

## 2. 문제 정의

- **입력**: 내 속도 $v$, 앞차와의 간격 $s$, 앞차의 속도 $v_l$. 차선 변경에는 옆 차선의 앞뒤 차도 쓴다
- **출력**: 가속도, 차선을 바꿀지 여부
- **가정**: 반응 지연이 없다. 차선 변경은 한순간에 끝난다

| 기호 | 의미 | 값 |
| --- | --- | --- |
| $v_0$ | 바라는 속도 | 30 m/s |
| $T$ | 앞차와의 시간 간격 | 1.2 s |
| $a$ | 가속도. 작을수록 느긋하다 | 0.6~2.5 m/s² |
| $b$ | 편안한 감속 | 1.5 m/s² |
| $s_0$ | 멈췄을 때의 간격 | 2 m |
| $p$ | 배려. 남의 손해를 내 손해의 몇 배로 치는가 | 0~1 |
| $b_{safe}$ | 새 뒤차에 허용하는 감속 | 3 m/s² |

## 3. 수식 유도

**1단계. 바라는 간격을 정한다.** 멈췄을 때의 간격에 시간 간격을 더하고, 앞차에 다가가고 있으면 제동에 필요한 거리를 더한다.

$$
s^\ast = s_0 + vT + \frac{v(v - v_l)}{2\sqrt{ab}} \qquad (1)
$$

**2단계. 두 마음을 합친다.** 바라는 속도에 가까울수록, 간격이 바라는 것보다 좁을수록 가속이 준다.

$$
\dot{v} = a\left[1 - \left(\frac{v}{v_0}\right)^4 - \left(\frac{s^\ast}{s}\right)^2\right] \qquad (2)
$$

모두 같은 속도로 달리면 $\dot{v} = 0$이므로 간격이 정해진다.

$$
s_e(v) = \frac{s_0 + vT}{\sqrt{1 - (v/v_0)^4}} \qquad (3)
$$

**3단계. 작은 흔들림을 따라간다.** 식 (3) 근처에서 식 (2)를 직선으로 근사한다. 간격, 내 속도, 다가가는 속도에 대한 기울기를 $f_s > 0$, $f_v < 0$, $f_\Delta < 0$라고 하자. 앞차의 속도가 각주파수 $\omega$로 흔들리면 내 속도는 다음 배율로 흔들린다.

$$
|G(\omega)|^2 = \frac{f_s^2 + f_\Delta^2\omega^2}{(f_s - \omega^2)^2 + (f_v + f_\Delta)^2\omega^2} \qquad (4)
$$

**4단계. 차선을 바꿀 조건을 정한다.** 먼저 안전해야 한다. 내가 들어간 뒤 새 뒤차의 가속도 $\tilde{a}_n$이

$$
\tilde{a}_n \ge -b_{safe} \qquad (5)
$$

이어야 한다. 그다음 이득이 있어야 한다. $c$는 나, $n$은 새 뒤차, $o$는 지금 뒤차이고, 물결은 차선을 바꾼 뒤의 값이다.

$$
(\tilde{a}_c - a_c) + p\left[(\tilde{a}_n - a_n) + (\tilde{a}_o - a_o)\right] > 0.2 \qquad (6)
$$

가속도만 비교하므로 어떤 추종 모델과도 함께 쓸 수 있다.

## 4. 분석과 예측

**배율이 1보다 크면 정체가 자란다.** 배율이 1.04면 사소해 보이지만, 차 40대를 지나면 $1.04^{40} \approx 4.8$배다. 식 (4)를 $\omega$가 작은 쪽에서 풀면, 모든 흔들림이 줄어드는 조건은

$$
f_v^2 + 2f_vf_\Delta \ge 2f_s \qquad (7)
$$

이다. 간격에 대한 반응 $f_s$보다 속도에 대한 반응이 충분히 커야 한다는 뜻이다. $a$를 키우면 왼쪽은 제곱에 가깝게, 오른쪽은 비례해서 커지므로 **민첩할수록 안정하다**.

**MOBIL의 안전은 식 (5)가 그대로 보장한다.** 바꾸는 순간 뒤차가 밟는 감속은 $b_{safe}$를 넘을 수 없다.

> **예측**
> 1. 10 m/s에서는 $a$가 1.40 m/s²보다 작으면 흔들림이 자란다. 빠를수록 이 경계가 낮아진다.
> 2. $a = 0.6$이면 22대의 고리에서 저절로 정체가 생기고, 평균 속도가 고르게 달릴 때보다 낮아진다. $a = 2.5$면 생기지 않는다.
> 3. 배려 $p$를 키우면 차선 변경이 줄고, 전체의 평균 속도는 오른다.

## 5. 구현

[idm.py](idm.py)는 식 두 개가 전부다.

```python
def idm(v, gap, v_lead, p=Driver()):
    wanted_gap = p.min_gap + np.maximum(0.0, v * p.headway + v * (v - v_lead) / (2.0 * np.sqrt(p.accel * p.brake)))  # 식 (1)
    return p.accel * (1.0 - (v / p.wanted_speed) ** 4 - (wanted_gap / gap) ** 2)                                     # 식 (2)
```

[mobil.py](mobil.py)는 차마다 네 이웃의 가속도를 "그대로일 때"와 "바꿨을 때"로 두 번 계산한다.

```python
pushed = self.accel(new_follower, i)
if pushed < -rule.safe_brake:                                                        # 식 (5)
    return False, pushed
gain = self.accel(i, new_lead) - self.accel(i, lead)
others = pushed - self.accel(new_follower, new_lead) + self.accel(follower, lead) - self.accel(follower, i)
return gain + rule.politeness * others > rule.threshold, pushed                      # 식 (6)
```

## 6. 실험

전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 한 대마다 몇 배가 되는가

![흔들림의 배율](results/gain.png)

10 m/s, $a = 0.6$이다. 맨 앞차의 속도를 0.05 m/s만큼 흔들고 이웃한 두 차를 비교했다.

| 흔들림의 주기 [s] | 예측한 배율 | 측정 |
| ---: | ---: | ---: |
| 10 | 0.629 | 0.636 |
| 20 | 0.942 | 0.946 |
| 30 | 1.029 | 1.031 |
| 45 | 1.042 | 1.043 |
| 90 | 1.018 | 1.019 |

식 (4)가 맞다. 빠른 흔들림은 사라지고 **느린 흔들림만 살아남아 자란다**. 오른쪽 그림에서는 앞차가 1 m/s 늦췄다가 돌아온다. 처음 몇 대에서는 거의 그대로지만 20번째 차에서 1.31 m/s, 40번째 차에서 1.86 m/s로 커진다. 맨 앞 운전자는 자기가 무엇을 일으켰는지 모른다.

### 6.2 얼마나 민첩해야 하는가

![안정 경계](results/stability.png)

100대의 고리를 살짝 건드리고 40분 뒤 흔들림이 커졌는지 보았다.

| 속도 [m/s] | 예측: 안정해지는 $a$ [m/s²] | 측정 [m/s²] |
| ---: | ---: | ---: |
| 5 | 1.45 | 1.41 |
| 10 | 1.40 | 1.35 |
| 15 | 1.19 | 1.14 |
| 20 | 0.77 | 0.74 |
| 25 | 0.31 | 0.30 |

예측 1이 맞다. 측정이 3~5% 낮은 것은 고리의 길이가 유한해서다. 식 (7)은 끝없이 긴 파장을 기준으로 하는데, 그런 파장은 고리에 들어가지 못한다.

### 6.3 이유 없는 정체

![원형 도로](results/ring.png)

둘레 260 m에 22대다. 한 대를 1 m 앞으로 옮겨 놓고 시작했다.

| $a$ [m/s²] | 고르게 달릴 때 [m/s] | 실제 평균 속도 [m/s] | 속도의 범위 [m/s] | 정체가 움직이는 속도 [m/s] |
| ---: | ---: | ---: | ---: | ---: |
| 0.6 | 4.43 | **2.58** | 0.00 ~ 9.14 | -2.8 |
| 2.5 | 4.43 | 4.43 | 4.43 ~ 4.43 | - |

예측 2가 맞다. 느긋한 쪽은 평균 속도를 42% 잃는다. 정체는 차와 반대로 뒤로 움직인다. 앞에서 빠져나가는 동안 뒤에서 새로 붙기 때문이다. 2008년 일본의 실험에서 실제 차 22대를 원형 도로에 돌렸을 때도 같은 일이 일어났다.

### 6.4 차선 변경

두 차로에 24대, 그중 6대는 18 m/s로 가려는 트럭이다. 서로 다른 배치 20가지를 평균했다. $\pm$는 평균의 표준오차다.

| 규칙 | 평균 속도 [m/s] | 차선 변경 횟수 | 변경 순간 뒤차의 최대 감속 [m/s²] | 최소 간격 [m] |
| --- | ---: | ---: | ---: | ---: |
| 차선 변경 없음 | 17.89 ± 0.01 | 0 | - | 24.7 |
| $p = 0$ | 19.56 ± 0.51 | 98 | 3.00 | 1.4 |
| $p = 0.2$ | 19.53 ± 0.53 | 62 | 3.00 | 1.5 |
| $p = 1$ | **22.20 ± 0.32** | 80 | 1.79 | 1.8 |
| $p = 0$, $b_{safe} = 9$ | 20.22 ± 0.56 | 201 | 9.00 | 0.8 |

속도에 대한 예측 3은 $p = 1$에서 맞다. 남의 손해를 내 손해처럼 여기면 **전체 평균이** 13% 빨라진다. 그러나 차선 변경이 계속 줄 것이라는 예측은 틀렸다. $p = 0.2$에서 줄었다가 $p = 1$에서 다시 늘었다. 식 (6)에서 남의 이득도 함께 세기 때문으로 보인다. 뒤차가 빨리 가고 싶어 하면 비켜 주는 것이다. $p = 0.2$는 이기적인 경우와 속도 차이가 없다.

안전 조건을 느슨하게 하면 뒤차가 9 m/s²로 급제동하고 차선 변경이 두 배가 되지만, 속도는 오차 범위 안에서 그대로다. 식 (5)의 한계는 정확히 지켜졌고 충돌은 없었다.

**정리**: 교통은 운전자의 합이 아니다. 한 대 한 대는 얌전한데 줄 전체는 불안정할 수 있고, 남을 배려하는 규칙이 나에게도 이롭다.

## 7. 한계

- **지연이 없다**: 사람의 반응 시간을 넣으면 경계가 더 높아진다. 안전거리와 지연의 관계는 [안전 필터](../../02_control/07_safety_filter/README.md)에서 다룬다.
- **모두 같은 사람이다**: 실제로는 민첩한 운전자와 느긋한 운전자가 섞여 있다. 상대마다 값을 추정해야 한다.
- **차선 변경이 순간 이동이다**: 실제로는 3~5초가 걸리고, 그동안 두 차선을 모두 막는다.

## 8. 확인 문제

1. 자율주행차가 앞차보다 더 앞의 차까지 본다면 정체에 도움이 되는가?

<details><summary>답</summary>

된다. 식 (4)의 배율은 앞차만 볼 때의 값이다. 몇 대 앞의 속도에 미리 반응하면 그 사이에서 커진 흔들림을 받지 않는다.

</details>

2. 260 m의 고리에서 차를 22대에서 12대로 줄이면 $a = 0.6$에서도 정체가 생기지 않는다. 그런데 이때의 속도 12.4 m/s에서 식 (7)의 경계는 1.33 m/s²다. 모순인가?

<details><summary>답</summary>

아니다. 식 (7)은 끝없이 긴 줄의 조건이다. 12대짜리 고리에 들어가는 가장 긴 흔들림도 배율이 1보다 작은 짧은 흔들림이라 사라진다. 뷰어에서 차를 한 대씩 늘리면 14대부터 정체가 자란다.

</details>

## 참고 자료

**논문**

1. M. Treiber, A. Hennecke, D. Helbing, [Congested Traffic States in Empirical Observations and Microscopic Simulations](https://doi.org/10.1103/PhysRevE.62.1805), Physical Review E, 2000 ([무료 공개본](https://arxiv.org/abs/cond-mat/0002177))<br>IDM의 원전. 실제 고속도로의 정체와 비교한다.
2. A. Kesting, M. Treiber, D. Helbing, [General Lane-Changing Model MOBIL for Car-Following Models](https://doi.org/10.3141/1999-10), Transportation Research Record, 2007<br>MOBIL의 원전. 식 (5)와 (6).
3. R. E. Wilson, J. A. Ward, [Car-Following Models: Fifty Years of Linear Stability Analysis](https://doi.org/10.1080/03081060.2011.530826), Transportation Planning and Technology, 2011<br>식 (7)과 같은 안정 조건을 여러 모델에 대해 정리한 글.

**더 볼 것**

- Y. Sugiyama 외, [Traffic Jams without Bottlenecks](https://doi.org/10.1088/1367-2630/10/3/033001), New Journal of Physics, 2008: 실제 차 22대로 정체를 만든 실험
- [HighwayEnv](https://github.com/Farama-Foundation/HighwayEnv): 주변 차량을 IDM과 MOBIL로 움직이는 강화학습 환경
