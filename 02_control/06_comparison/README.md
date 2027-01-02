<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 제어기 종합 비교

> **한 줄 요약**: 제어기 5종을 같은 차량, 같은 도로, 같은 튜닝 절차로 비교한다.
>
> **줄임말**: PID(Proportional-Integral-Derivative, 비례-적분-미분) · LQR(Linear Quadratic Regulator, 선형 이차 조절기) · MPC(Model Predictive Control, 모델 예측 제어) · RMS(Root Mean Square, 제곱평균제곱근) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [PID](../01_pid/README.md), [Pure Pursuit](../02_pure_pursuit/README.md), [Stanley](../03_stanley/README.md), [LQR](../04_lqr/README.md), [MPC](../05_mpc/README.md) · **실행**: 저장소 루트에서 `pip install -e .` 후 `python 02_control/06_comparison/run.py` (약 1~2분)
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/control_comparison/)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/02_control/06_comparison/README.md)

## 1. 무엇을 비교하는가

| 제어기 | 사용하는 정보 | 곡률 반영 | 한계 인식 | 튜닝 대상 |
| --- | --- | --- | --- | --- |
| PID | 횡방향 오차 | 없음 | 없음 | $k_p, k_i, k_d$ |
| Pure Pursuit | 앞쪽의 한 점 | 간접 | 없음 | $l_d$ |
| Stanley | 앞바퀴의 오차와 방향 | 간접 | 없음 | $k$ |
| LQR | 오차 상태 | 현재 위치 | 없음 | $q, r$ |
| MPC | 오차 상태, 미래 예측 | 앞쪽 1.5초 | 조향각, 조향 속도 | $q, r$ |

![움직이는 예시](results/animation.gif)

처음 오차가 없는 상황에서만 튜닝한 뒤 3 m 벗어나 출발한 모습이다. PID, Pure Pursuit, LQR은 경로를 떠나고, Stanley는 천천히, MPC는 빠르게 돌아온다.

## 2. 공정한 비교 방법

제어기 비교는 튜닝에 따라 결론이 쉽게 뒤집힌다. 그래서 절차를 고정했다.

- 모든 제어기를 **차선 변경** 도로에서만 튜닝하고, 처음 보는 **S자 도로**에서 평가한다.
- 정해진 후보 중 다음 점수가 가장 낮은 값을 고른다. 정확도와 부드러움을 함께 본다.

$$
\text{점수} = \text{횡오차 RMS [m]} + 0.005 \times \text{조향 속도 RMS [deg/s]}
$$

튜닝은 두 가지로 했다.

| 이름 | 튜닝에 쓴 초기 횡오차 |
| --- | --- |
| **nominal** | 0 m |
| **robust** | 0 m와 1 m |

속도는 10 m/s다. 선택된 파라미터와 전체 지표는 [results/tables.md](results/tables.md)에 있다.

## 3. nominal 튜닝: 정확하지만 위험하다

값은 횡오차 RMS [m]이다.

| 제어기 | S자 | S자, 1 m 벗어난 출발 | S자, 3 m 벗어난 출발 |
| --- | ---: | ---: | ---: |
| PID | 0.0252 | **실패** (5.30) | **실패** (5.43) |
| Pure Pursuit | 0.0090 | 0.156 | **실패** (18.70) |
| Stanley | 0.0257 | 0.514 | 1.575 |
| LQR | 0.0002 | **실패** (9.47) | **실패** (7.84) |
| MPC | 0.0003 | 0.144 | 0.520 |

![nominal 튜닝 결과](results/nominal.png)

첫 열만 보면 LQR이 가장 정확하다. 그러나 1 m만 벗어나 출발해도 경로에 돌아오지 못한다. 오차가 없는 상황에서만 튜닝하자 게인이 후보의 끝까지 커졌고, 큰 게인이 조향 속도 한계에 걸렸기 때문이다. 원리는 [LQR의 6.2절](../04_lqr/README.md#62-게인이-크면-왜-위험한가)에서 설명한다.

Stanley는 실패하지 않았지만 반대로 게인이 너무 작게 골라져 아주 느리게 복귀한다.

같은 튜닝에서 세 시나리오를 모두 잘 달린 것은 조향 속도 한계를 아는 MPC뿐이다.

## 4. robust 튜닝: 대부분 해결된다

| 제어기 | S자 | S자, 1 m 벗어난 출발 | S자, 3 m 벗어난 출발 | S자 조향 속도 RMS [deg/s] | 평균 계산 시간 [ms] |
| --- | ---: | ---: | ---: | ---: | ---: |
| PID | 0.0525 | 0.153 | **실패** (4.84) | 1.73 | 0.02 |
| Pure Pursuit | 0.0122 | 0.167 | 0.528 | 1.26 | 0.03 |
| Stanley | 0.0273 | 0.168 | 0.534 | 1.48 | 0.02 |
| LQR | 0.0121 | 0.160 | 0.526 | 1.39 | 0.04 |
| MPC | 0.0053 | 0.161 | 0.533 | 1.39 | 0.19 |

![robust 튜닝 결과](results/robust.png)

튜닝에 1 m 초기 오차를 하나 더한 것만으로 LQR과 Pure Pursuit은 3 m에서도 복귀한다. 큰 오차에서 복귀하는 성능은 PID를 빼면 거의 같다. 이때는 제어기보다 조향의 물리적 한계가 성능을 좌우하는 것으로 보인다.

평소 추종에서는 MPC의 오차가 다음으로 좋은 LQR의 절반 이하다.

## 5. 결론

1. **튜닝 조건이 알고리즘만큼 중요하다.** 같은 LQR이 튜닝 조건에 따라 가장 정확하기도 하고 완전히 실패하기도 한다.
2. **MPC의 장점은 정확도보다 튜닝 실수에 강하다는 점이다.** 한계를 모델에 넣었기 때문에 두 튜닝 모두에서 안전했다.
3. **Pure Pursuit은 단순함에 비해 아주 좋다.** 파라미터 하나로 robust 튜닝에서 LQR과 비슷한 정확도를 얻는다.

| 상황 | 추천 |
| --- | --- |
| 처음 구현하거나 저속 주행 | Pure Pursuit |
| 계산 자원이 적고 정확한 모델이 있을 때 | LQR (큰 초기 오차를 포함해 튜닝) |
| 한계 근처에서 주행하거나 제약이 중요할 때 | MPC |

## 6. 이 비교의 한계

- 속도는 10 m/s 하나뿐이고, 타이어가 미끄러지지 않는 모델이다.
- 상태를 정확히 안다고 가정한다. 측정 잡음과 추정 오차는 다루지 않는다.
- LQR과 MPC의 모델은 실제 시뮬레이션 차량의 파라미터를 그대로 안다. 실제 차량에서는 이 이점이 줄어든다.
- PID에는 곡률 피드포워드가 없다. 넣으면 S자 도로의 오차가 줄어들 수 있다.
- 계산 시간은 한 대의 PC에서 잰 Python 코드의 값이므로 상대적인 크기만 참고한다.

## 참고 자료

**논문**

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>Pure Pursuit, Stanley, LQR 계열을 같은 조건에서 비교한 보고서. 이 문서의 구성과 가장 비슷하다.
2. B. Paden, M. Čáp, S. Z. Yong, D. Yershov, E. Frazzoli, [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([무료 공개본](https://arxiv.org/abs/1604.07446))<br>제어기마다 가정하는 모델과 안정 조건을 표로 정리한 서베이.
3. A. Sorniotti, P. Barber, S. De Pinto, [Path Tracking for Automated Driving: A Tutorial on Control System Formulations and Ongoing Research](https://doi.org/10.1007/978-3-319-31895-0_5), Automated Driving, Springer, 2016<br>제어기의 수식을 단계별로 설명하는 튜토리얼.
