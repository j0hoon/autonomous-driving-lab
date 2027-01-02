<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Dynamic Bicycle Model과 타이어

> **한 줄 요약**: 타이어가 미끄러지면서 힘을 만든다는 사실을 넣어, 빠른 속도에서의 움직임을 계산한다.
>
> **줄임말**: CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [Kinematic Bicycle Model](../01_kinematic_bicycle/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 01_vehicle_models/02_dynamic_bicycle/run.py`
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/dynamic_bicycle/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/01_vehicle_models/02_dynamic_bicycle/README.md)

![Dynamic bicycle model](../../assets/figures/dynamic_bicycle.svg)

그림의 각도와 벡터 길이는 알아보기 쉽게 과장했다.

## 1. 직관

차가 커브를 돌려면 옆으로 미는 힘이 필요하고, 그 힘은 타이어에서만 나온다. 그런데 타이어는 고무여서 **조금 비틀려야 힘을 낸다**. 바퀴가 향한 방향과 실제로 움직이는 방향이 살짝 달라지는 것이다. 이 각도를 슬립각이라고 한다.

천천히 달릴 때는 필요한 힘이 작아 슬립각도 거의 없다. 빠르게 달리면 힘이 커지고, 슬립각이 커지고, 결국 타이어가 더는 힘을 내지 못하는 한계에 이른다. 여기서 알고 싶은 것은 하나다. **Kinematic 모델은 언제까지 믿을 수 있는가?**

![움직이는 예시](results/animation.gif)

같은 속도와 조향각이다. Kinematic 모델은 마찰 한계보다 큰 힘이 필요한 원을 그리고, 타이어를 넣은 모델은 훨씬 크게 돈다.

## 2. 문제 정의

- **입력**: 앞바퀴 조향각 $\delta$, 종방향 속도 $v_x$ (일정)
- **출력**: 횡방향 속도 $v_y$, 요 각속도 $r$의 변화
- **가정**: 종방향 속도가 일정하고, 앞뒤 하중이 정지 상태와 같으며, 좌우 하중 이동이 없다

| 기호 | 의미 | 값 |
| --- | --- | ---: |
| $m$ | 질량 | 1500 kg |
| $I_z$ | 요 관성 모멘트 | 2500 kg m² |
| $l_f, l_r$ | 무게중심에서 앞, 뒤 차축까지의 거리 | 1.2, 1.5 m |
| $C_f, C_r$ | 앞, 뒤 차축의 코너링 강성 | 90, 100 kN/rad |
| $\mu$ | 마찰 계수 | 0.9 |
| $\alpha_f, \alpha_r$ | 슬립각, 바퀴 방향에서 속도 방향까지의 각 | |
| $F_{yf}, F_{yr}$ | 앞, 뒤 타이어의 횡력, 왼쪽이 양수 | |
| $r$ | 요 각속도 $\dot{\theta}$ | |

기준점이 뒷바퀴 축이 아니라 **무게중심**이라는 점이 kinematic 모델과 다르다.

## 3. 수식 유도

**1단계. 힘과 회전의 운동 방정식을 쓴다.** 차체와 함께 도는 좌표계에서 보므로 $v_x r$ 항이 추가된다.

$$
m(\dot{v}_y + v_x r) = F_{yf}\cos\delta + F_{yr}, \qquad
I_z\dot{r} = l_f F_{yf}\cos\delta - l_r F_{yr} \qquad (1)
$$

**2단계. 슬립각을 구한다.** 차가 회전하므로 앞바퀴는 $l_f r$만큼 왼쪽으로, 뒷바퀴는 $l_r r$만큼 오른쪽으로 더 움직인다.

$$
\alpha_f = \arctan\frac{v_y + l_f r}{v_x} - \delta, \qquad
\alpha_r = \arctan\frac{v_y - l_r r}{v_x} \qquad (2)
$$

**3단계. 슬립각을 힘으로 바꾼다.** 작은 각도에서는 비례한다.

$$
F_y = -C\alpha \qquad (3)
$$

좌회전에서는 슬립각이 음수이므로 힘은 왼쪽을 향한다.

**4단계. 마찰 한계를 넣는다.** 실제 타이어의 힘은 마찰 계수와 수직 하중 $F_z$의 곱을 넘지 못한다. 단순화한 magic formula는 시작 기울기가 식 (3)과 같고 최댓값이 $\mu F_z$인 곡선이다.

$$
F_y = -D\sin\left(c_s\arctan\left(\frac{C}{c_s D}\alpha\right)\right), \qquad D = \mu F_z, \quad c_s = 1.3 \qquad (4)
$$

## 4. 분석과 예측

**정상 선회**에서는 $\dot{v}_y = \dot{r} = 0$이다. 식 (1)에서 앞뒤 타이어가 나눠 내는 힘이 정해지고, 식 (2)와 (3)에 넣으면 필요한 조향각이 나온다.

$$
\delta = \frac{L}{v_x}r + K v_x r, \qquad K = \frac{m}{L}\left(\frac{l_r}{C_f} - \frac{l_f}{C_r}\right) \qquad (5)
$$

첫 항은 kinematic 모델이고, 둘째 항이 타이어의 몫이다. $K$를 언더스티어 계수라고 한다. 정리하면

$$
r = \frac{v_x\delta}{L + K v_x^2}, \qquad \frac{r_{kin}}{r} = 1 + \frac{K v_x^2}{L} \qquad (6)
$$

즉 kinematic 모델은 회전 속도를 $K v_x^2/L$의 비율만큼 과대평가하며, 이 비율은 **속도의 제곱**으로 커진다. 이 차량은 $K = 0.00259$ s²/m이므로 10%를 넘는 속도는

$$
v_x = \sqrt{\frac{0.1L}{K}} \approx 10.2 \text{ m/s} \qquad (7)
$$

횡가속도에는 절대적인 한계도 있다. 두 타이어의 힘을 모두 합쳐도 $\mu mg$를 넘지 못하므로 $a_y \leq \mu g = 8.83$ m/s²다.

> **예측**
> 1. 작은 조향각에서 정상 요 각속도는 식 (6)을 따른다.
> 2. Kinematic 모델의 오차는 약 10 m/s에서 10%이고, 20 m/s에서는 그 4배다.
> 3. 조향각을 키워도 횡가속도는 8.83 m/s²를 넘지 못한다. 선형 타이어 모델은 이 한계를 모른다.

## 5. 구현

핵심은 [dynamic_bicycle.py](dynamic_bicycle.py)에 있다. 타이어 모델을 함수로 넘겨 바꿔 끼울 수 있다.

```python
front_slip = np.arctan2(vy + params.front * yaw_rate, vx) - steer          # 식 (2)
rear_slip = np.arctan2(vy - params.rear * yaw_rate, vx)

peak = params.friction * load                                              # 식 (4)
return -peak * np.sin(params.shape * np.arctan(stiffness / (params.shape * peak) * slip))
```

적분은 [앞 주제](../01_kinematic_bicycle/README.md)에서 검증한 중점법을 0.001 s 간격으로 쓴다.

## 6. 실험

조향각을 고정하고 8초 뒤의 정상 상태를 측정했다. 전체 표는 [results/tables.md](results/tables.md)에 있다.

### 6.1 속도와 kinematic 모델의 오차

![속도의 영향](results/speed.png)

**조건**: 조향각 0.5 deg, magic formula

| v [m/s] | Kinematic [deg/s] | 예측 [deg/s] | 측정 [deg/s] | Kinematic의 과대평가 [%] |
| ---: | ---: | ---: | ---: | ---: |
| 5 | 0.93 | 0.90 | 0.90 | 2.4 |
| 10 | 1.85 | 1.69 | 1.69 | 9.6 |
| 20 | 3.70 | 2.68 | 2.67 | 38.6 |
| 30 | 5.56 | 2.98 | 2.96 | 87.4 |

예측 1과 2가 맞다. 30 m/s에서 측정값이 약간 작은 것은 힘이 커지면서 magic formula가 직선에서 벗어나기 때문이다.

오른쪽 그림은 또 다른 차이를 보여 준다. Kinematic 모델은 핸들을 돌리는 즉시 회전하지만, 실제로는 힘이 생기고 차체가 돌기까지 시간이 걸린다. 30 m/s에서는 정상값을 넘었다가 돌아온다.

### 6.2 마찰 한계

![마찰 한계](results/grip.png)

**조건**: v = 15 m/s, 조향각을 1~10 deg로 변경

| 조향각 [deg] | Kinematic [m/s²] | 선형 타이어 [m/s²] | Magic formula [m/s²] |
| ---: | ---: | ---: | ---: |
| 2 | 2.91 | 2.39 | 2.38 |
| 4 | 5.83 | 4.78 | 4.67 |
| 6 | 8.76 | 7.15 | 6.72 |
| 10 | 14.69 | 11.86 | 8.49 |

예측 3이 맞다. 10 deg에서 kinematic 모델과 선형 타이어는 모두 물리적으로 불가능한 값을 낸다. 4 deg까지는 선형 타이어로도 3% 이내로 맞으므로, 일상적인 주행에는 선형 모델이면 충분하다.

### 6.3 제어 장의 결과는 어디까지 유효한가

제어 장의 기본 속도는 10 m/s다. 식 (7)에 따르면 이 차량에서 kinematic 모델의 오차가 10%가 되는 경계다.

- 기본 속도까지의 결론은 대체로 유지된다. 부족한 조향은 피드백이 메우지만, 곡률로 계산한 피드포워드는 약 10% 부족해진다.
- 그보다 빠른 실험은 **타이어가 미끄러지지 않는 세계에서의 비교**로 읽어야 한다.

이는 계산에 근거한 판단이며, 제어기를 dynamic 모델에 직접 연결한 실험은 아직 하지 않았다.

**정리**: Kinematic 모델을 믿을 수 있는지는 속도와 횡가속도로 판단한다. 느리고 완만하면 충분하고, 빠르면 식 (6)만큼, 급하면 마찰 한계만큼 틀린다.

## 7. 한계

- **저속에서 쓸 수 없다**: 식 (2)는 $v_x$로 나누므로 정지 상태에서 계산이 불안정하다. 저속에서는 kinematic 모델로 바꿔 쓴다.
- **가감속이 없다**: 타이어의 마찰은 종방향과 횡방향이 나눠 쓴다. 커브에서 브레이크를 밟으면 횡력의 한계가 줄어든다.
- **값을 알기 어렵다**: 코너링 강성과 마찰 계수는 타이어, 온도, 노면에 따라 달라진다. 실제로는 주행 데이터로 추정한다.

## 8. 확인 문제

1. 짐을 트렁크에 가득 실어 무게중심이 뒤로 이동했다. $K$는 어떻게 변하고, 음수가 되면 무슨 일이 생기는가?

<details><summary>답</summary>

$l_r$이 줄고 $l_f$가 늘어 식 (5)의 $K$가 작아진다. $K < 0$이면 오버스티어다. $v_x = \sqrt{-L/K}$에서 식 (6)의 분모가 0이 되어 회전 속도가 발산하고, 그 이상의 속도에서는 직진도 불안정하다.

</details>

2. 마른 노면($\mu$ = 0.9)에서 반지름 50 m인 커브를 돌 수 있는 최고 속도는 얼마인가? 빙판($\mu$ = 0.1)에서는?

<details><summary>답</summary>

$v^2/R \leq \mu g$이므로 마른 노면에서는 $\sqrt{0.9 \times 9.81 \times 50} \approx 21$ m/s, 빙판에서는 $\sqrt{0.1 \times 9.81 \times 50} \approx 7$ m/s다. Kinematic 모델만 쓰는 계획기는 이 차이를 알지 못하므로, 횡가속도 제한을 따로 넣어야 한다.

</details>

## 참고 자료

**논문**

1. P. Riekert, T. E. Schunck, [Zur Fahrmechanik des gummibereiften Kraftfahrzeugs](https://doi.org/10.1007/BF02086921), Ingenieur-Archiv, 1940<br>횡방향 동역학 자전거 모델의 원전 (독일어).
2. E. Bakker, L. Nyborg, H. B. Pacejka, [Tyre Modelling for Use in Vehicle Dynamics Studies](https://doi.org/10.4271/870421), SAE Technical Paper 870421, 1987<br>Magic formula의 초기 원전. 계수의 물리적 의미.
3. H. B. Pacejka, [Tire and Vehicle Dynamics, 3rd ed.](https://doi.org/10.1016/C2010-0-68548-8), Butterworth-Heinemann, 2012<br>언더스티어와 타이어 포화를 한 체계로 읽는 표준 교재.

**더 볼 것**

- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012
- J. Kong et al., *Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design*, IEEE Intelligent Vehicles Symposium, 2015
