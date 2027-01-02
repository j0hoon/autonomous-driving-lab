<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PPO

> **한 줄 요약**: 해 본 행동 중 평균보다 나았던 것의 확률을 올리되, 한 번에 조금씩만 바꾼다.
>
> **이름 풀이**: PPO = Proximal Policy Optimization, 정책을 조금씩만 바꾸는 근접 정책 최적화
>
> **줄임말**: LQR(Linear Quadratic Regulator, 선형 이차 조절기) · MPC(Model Predictive Control, 모델 예측 제어) · QP(Quadratic Programming, 이차 계획법) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [LQR](../../02_control/04_lqr/README.md), [MPC](../../02_control/05_mpc/README.md), [DQN](../01_dqn/README.md) · **실행**: 저장소 루트에서 `pip install -e ".[learning]"` 후 `python 05_learning/02_ppo/run.py` (32코어에서 약 1분 30초)
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/learning/index.html?algo=ppo)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/05_learning/02_ppo/README.md)

![확률 비의 제한](../../assets/figures/ppo_clip.svg)

## 1. 직관

LQR은 차량 모델을 알고 식을 풀어 답을 구한다. 강화학습은 모델을 모른 채 직접 몰아 보고, 비용이 적었던 행동을 더 자주 한다.

강화학습의 결과는 좋은지 판단하기 어렵다. 점수가 더 오르지 않을 때 그것이 최선인지 학습이 막힌 것인지 알 수 없기 때문이다. 그래서 여기서는 LQR의 비용을 그대로 보상으로 쓴다. 비교할 기준이 생긴다.

핵심 질문은 이것이다. **모델을 모르는 PPO는 모델을 아는 LQR을 따라잡을 수 있는가?**

![움직이는 예시](results/animation.gif)

학습이 진행되는 모습이다(시드 0). 경로 근처에서는 LQR의 직선에 겹치고, 멀리서는 더 조심스럽게 꺾는다.

## 2. 문제 정의

- **입력**: 횡오차, 방향각 오차, 현재 조향각
- **출력**: 조향각 명령
- **가정**: 10 m/s로 직선 도로를 달리고, 상태를 잡음 없이 안다

| 기호 | 의미 |
| --- | --- |
| $s_t, a_t, r_t$ | 상태, 행동, 보상 |
| $\pi_\phi(a \mid s)$ | 정책: 상태에서 행동을 뽑는 정규분포 |
| $V(s)$ | 상태의 가치: 앞으로 받을 보상의 합 |
| $A_t$ | 이점: 그 행동이 평균보다 얼마나 나았는가 |
| $\gamma, \lambda$ | 할인율 (0.99), 이점 추정의 감쇠 (0.95) |
| $\epsilon$ | 정책을 바꾸는 폭의 제한 (0.2) |

보상은 LQR 비용의 음수다.

$$
r_t = -(e^2 + \theta_e^2 + 10 \delta_{cmd}^2) \qquad (1)
$$

## 3. 수식 유도

**1단계. 좋은 행동의 확률을 올린다.** 기대 보상 $J$를 정책의 파라미터로 미분하면, 확률의 로그 기울기에 이점을 곱한 것의 평균이 된다.

$$
\nabla J = E[A_t \nabla \log \pi_\phi(a_t \mid s_t)] \qquad (2)
$$

**2단계. 이점을 추정한다.** 한 걸음 뒤의 가치로 계산한 예상과의 차이 $d_t$를 구하고, 먼 미래일수록 작게 더한다.

$$
d_t = r_t + \gamma V(s_{t+1}) - V(s_t), \qquad A_t = \sum_k (\gamma\lambda)^k d_{t+k} \qquad (3)
$$

**3단계. 너무 많이 바꾸지 않는다.** 식 (2)는 데이터를 모은 정책 근처에서만 맞다. 새 정책과 옛 정책의 확률 비 $\rho_t$가 $1 \pm \epsilon$을 벗어나면 더 얻을 것이 없게 만든다.

$$
L = E[\min(\rho_t A_t, \text{clip}(\rho_t, 1 - \epsilon, 1 + \epsilon) A_t)] \qquad (4)
$$

## 4. 분석과 예측

차가 선형이고 제한에 걸리지 않으면 LQR이 최적이다. 이때 비용은 초기 오차의 제곱에 비례하므로, 초기 오차를 $c$배로 줄이고 비용을 $c^2$으로 나누면 값이 같아야 한다.

> **예측**
> 1. LQR이 최적이므로 PPO는 LQR에 가까워질 뿐 넘지 못한다.

## 5. 구현

[ppo.py](ppo.py)에서 식 (4)에 해당하는 부분이다.

```python
ratio = (dist.log_prob(actions[pick]) - log_probs[pick]).exp()
gain = torch.min(ratio * advantages[pick], ratio.clamp(1.0 - clip, 1.0 + clip) * advantages[pick])
```

5초가 지나 주행을 끊는 것은 실패가 아니다. 그래서 끊긴 순간에도 식 (3)의 $V(s_{t+1})$은 남기고, 그 뒤의 합만 끊는다. 가치를 0으로 두면 정책은 시간이 지나면 비용이 사라진다고 잘못 배운다.

## 6. 실험

이 장의 수치는 PyTorch 1.12.1에서 얻었다. 난수와 연산 순서가 달라 다른 버전에서는 조금 다르게 나온다.

**조건**: 20만 걸음 학습, 시드 5개, 초기 상태 200개에서 5초 동안의 평균 비용. 학습은 항상 배율 1에서 했다. 전체 표는 [results/tables.md](results/tables.md)에 있다.

![학습 곡선](results/learning.png)

| 조향 속도 제한 | 초기 오차 배율 | LQR | MPC | PPO | LQR을 이긴 시드 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 있음 (60 deg/s) | 1 | 12.65 | **11.48** | 11.66 ± 0.05 | 5/5 |
| 있음 (60 deg/s) | 0.1 | 10.66 | 10.66 | 11.33 ± 1.00 | 0/5 |
| 없음 | 1 | 10.63 | 10.63 | 10.96 ± 0.20 | 0/5 |
| 없음 | 0.1 | 10.66 | 10.66 | 17.02 ± 4.47 | 0/5 |

**예측 1은 틀렸다.** 처음 실험에서 PPO가 LQR보다 8% 낮은 비용을 냈다. 이 차에는 조향 속도 제한이 있는데 LQR은 그것을 모른다는 점을 의심했고, 제한을 없애고 다시 학습했다. 그러자 다섯 시드 모두 LQR이 이겼다. 오차가 작아 제한에 잘 걸리지 않을 때도 마찬가지다.

그렇다면 제한을 아는 제어기는 어떨까. [MPC](../../02_control/05_mpc/README.md)에 같은 비용을 주고 조향 속도 제한을 제약으로 넣었다. MPC는 모든 조건에서 PPO의 다섯 시드보다 비용이 낮았다. PPO가 20만 걸음을 달려 배운 것을 MPC는 제약 한 줄로 얻는다.

PPO의 약점도 보인다. 오차가 작은 곳에서는 비용의 차이도 작아 잘 배우지 못한다. 제한이 없는 차에서 배율 0.1의 비용은 LQR보다 평균 60% 크고 시드마다 크게 다르다.

**정리**: PPO가 LQR을 이긴 것은 더 똑똑해서가 아니라 **LQR의 모델에 없는 제한을 겪어 보았기 때문**이다. 모델에 쓸 수 있는 것이라면 쓰는 편이 낫다.

## 7. 한계

- **데이터가 많이 든다**: 20만 걸음은 실제 주행으로 2.8시간이다. LQR은 주행 없이 답을 구한다.
- **MPC에 유리한 문제다**: 차량 모델이 정확하고 도로가 직선이다. 모델을 쓰기 어려운 문제에서는 순서가 달라질 수 있다.
- **실행은 PPO가 가볍다**: PPO는 작은 신경망을 한 번 계산하면 되지만 MPC는 매번 QP를 푼다.
- **보장이 없다**: 학습에서 보지 못한 상태에서 무엇을 할지 알 수 없다.

## 8. 확인 문제

1. 강화학습이 기존 제어기를 이겼다는 결과를 보면 무엇을 먼저 물어야 하는가?

<details><summary>답</summary>

기존 제어기의 가정이 그 환경에서 성립했는지 물어야 한다. 여기서도 제한 하나를 없애자 승자가 바뀌었다.

</details>

## 참고 자료

**논문**

1. J. Schulman, F. Wolski, P. Dhariwal, A. Radford, O. Klimov, [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347), arXiv, 2017<br>확률 비를 자르는 목적함수의 원전.
2. J. Schulman, P. Moritz, S. Levine, M. Jordan, P. Abbeel, [High-Dimensional Continuous Control Using Generalized Advantage Estimation](https://arxiv.org/abs/1506.02438), ICLR, 2016<br>이점을 추정할 때 $\lambda$가 편향과 분산을 절충하는 방법.
3. L. Engstrom et al., [Implementation Matters in Deep Policy Gradients: A Case Study on PPO and TRPO](https://arxiv.org/abs/2005.12729), ICLR, 2020<br>성능이 구현의 세부에 크게 좌우된다는 분석.
