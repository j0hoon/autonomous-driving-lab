<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# SAC

> **한 줄 요약**: 지난 경험을 버리지 않고 여러 번 다시 쓰며, 일부러 조금은 무작위로 움직이도록 보상을 준다.
>
> **이름 풀이**: SAC = Soft Actor-Critic, 무작위성에도 보상을 주는 행위자-평가자
>
> **줄임말**: PPO(Proximal Policy Optimization, 정책을 조금씩만 바꾸는 근접 정책 최적화) · DQN(Deep Q-Network, 행동의 가치 Q를 예상하는 심층 신경망) · LQR(Linear Quadratic Regulator, 선형 이차 조절기) · CARLA(Car Learning to Act, 자율주행 시뮬레이터)
>
> **먼저 읽기**: [DQN](../01_dqn/README.md), [PPO](../02_ppo/README.md) · **실행**: 저장소 루트에서 `pip install -e ".[learning]"` 후 `python 05_learning/03_sac/run.py` (32코어에서 약 1분 30초)
>
> **직접 해 보기**: [브라우저에서 값을 바꿔 보는 뷰어](https://j0hoon.github.io/autonomous-driving-lab/learning/index.html?algo=sac)
>
> **CARLA 실험**: [같은 실험을 CARLA의 도시와 차로](../../08_carla/05_learning/03_sac/README.md)

![경험의 재사용](../../assets/figures/sac_replay.svg)

## 1. 직관

PPO는 정책을 조금 바꾸고 나면 그때까지 모은 데이터를 버린다. 옛 정책이 모은 데이터로는 새 정책의 기울기를 계산할 수 없기 때문이다. 시뮬레이터에서는 괜찮지만 실제 차에서는 비싼 낭비다.

SAC는 DQN처럼 행동의 가치를 배운다. 가치는 누가 그 행동을 했는지와 관계없으므로 옛 데이터도 쓸 수 있다. 다만 행동을 하나씩 비교하지 않고, 가치가 커지는 방향으로 정책을 밀어 연속적인 조향각을 낸다.

핵심 질문은 이것이다. **같은 데이터를 더 여러 번 쓰면 적은 주행으로 배울 수 있는가, 그 대가는 무엇인가?**

![움직이는 예시](results/animation.gif)

학습이 진행되는 모습이다(시드 0). 처음에는 비용이 오히려 치솟지만, 몇만 걸음 만에 LQR에 가까워진다.

## 2. 문제 정의

- **입력**: 횡오차, 방향각 오차, 현재 조향각
- **출력**: 조향각 명령
- **가정**: 10 m/s로 직선 도로를 달리고, 상태를 잡음 없이 안다. 보상은 [PPO](../02_ppo/README.md)의 식 (1)과 같다

| 기호 | 의미 |
| --- | --- |
| $\pi(a \mid s)$ | 정책: 정규분포에서 뽑아 tanh로 $[-1, 1]$에 넣는다 |
| $Q_1, Q_2$ | 따로 배우는 두 개의 가치 |
| $\bar{Q}_1, \bar{Q}_2$ | 천천히 따라오는 복사본 |
| $\alpha$ | 무작위성에 주는 보상의 크기 |
| $n$ | 갱신 한 번마다 새로 모으는 표본의 수 |
| $B$ | 갱신 한 번에 쓰는 표본의 수 (256) |

## 3. 수식 유도

**1단계. 무작위성에도 보상을 준다.** 한 행동에 확률이 몰리면 $-\log\pi$가 작아진다. 이 값을 보상에 더하면 확신이 없을 때 여러 행동을 시도한다.

$$
J = E\left[\sum_t \gamma^t (r_t - \alpha \log \pi(a_t \mid s_t))\right] \qquad (1)
$$

**2단계. 가치를 배운다.** DQN의 목표에서 최댓값을 정책이 뽑은 행동 $a'$로 바꾼다. 과대평가를 막기 위해 두 가치 중 작은 쪽을 쓴다.

$$
y_t = r_t + \gamma \left(\min_i \bar{Q}_i(s_{t+1}, a') - \alpha \log \pi(a' \mid s_{t+1})\right) \qquad (2)
$$

**3단계. 정책을 민다.** 가치가 크고 무작위성도 큰 쪽으로 정책을 고친다.

$$
\min_\pi E\left[\alpha \log \pi(a \mid s) - \min_i Q_i(s, a)\right] \qquad (3)
$$

**4단계. 무작위성을 자동으로 맞춘다.** 정책의 무작위성이 목표보다 크면 $\alpha$를 줄이고, 작으면 키운다.

## 4. 분석과 예측

갱신마다 새 표본을 $n$개 모으고 $B$개를 꺼내 쓰면, 표본 하나가 쓰이는 횟수는 평균

$$
\text{재사용} = \frac{B}{n} \qquad (4)
$$

이다. 배우는 데 필요한 것이 갱신의 횟수라면, 필요한 주행은 $n$에 비례한다. $n$을 16에서 1로 줄이면 주행은 1/16이 된다.

> **예측**
> 1. 목표 성능까지 필요한 주행은 $n$에 비례해 줄어든다.
> 2. 너무 줄이면 데이터가 모자라 최종 성능이 나빠진다.

## 5. 구현

[sac.py](sac.py)에서 식 (2)에 해당하는 부분이다.

```python
next_action, next_log_prob = sample(actor, later)
goal = gain + gamma * (lowest(targets, later, next_action) - alpha * next_log_prob)
```

tanh를 통과한 행동의 확률은 늘어나고 줄어든 만큼 보정해야 한다. `sample`의 `squash`가 그 항이다. 빠뜨리면 정책이 조향 한계에 붙어도 무작위성이 크다고 착각한다.

## 6. 실험

이 장의 수치는 PyTorch 1.12.1에서 얻었다. 난수와 연산 순서가 달라 다른 버전에서는 조금 다르게 나온다.

**조건**: 갱신은 모두 6000번으로 같고 $n$만 바꿨다. 시드 5개. 목표 비용은 15이며 LQR은 12.65다. 전체 표는 [results/tables.md](results/tables.md)에 있다.

![재사용](results/reuse.png)

| $n$ | 표본당 재사용 | 전체 주행 걸음 | 목표까지의 걸음 (중앙값) | 마지막 비용 |
| ---: | ---: | ---: | ---: | ---: |
| 16 | 16 | 96000 | 40000 | 14.6 ± 0.7 |
| 4 | 64 | 24000 | 11000 | 14.4 ± 1.6 |
| 1 | 256 | 6000 | 4750 | 13.9 ± 1.2 |

예측 1은 대체로 맞다. $n$이 1/16이 되자 필요한 주행은 약 1/8이 됐다. 정확히 비례하지 않는 이유의 하나는, 처음 2000걸음은 갱신 없이 데이터만 모으기 때문이다. 4750걸음은 실제 주행으로 **약 4분**이다.

**예측 2는 틀렸다.** 데이터를 1/16만 쓰고도 마지막 비용이 나빠지지 않았다. 상태가 3개뿐이라 6000걸음으로도 충분히 덮인 것으로 보인다. 더 복잡한 문제에서도 그렇다는 뜻은 아니다.

### PPO와 비교하면

| 방법 | 비용 15까지의 걸음 (중앙값) | 학습을 마친 뒤의 비용 |
| --- | ---: | ---: |
| PPO | 약 41000 | **11.66 ± 0.05** |
| SAC ($n = 1$) | **4750** | 13.9 ± 1.2 |

SAC는 주행이 훨씬 적게 들지만 마무리가 거칠다. LQR보다 비용이 높고 시드마다 다르다. 20만 걸음까지 늘린 별도의 시험에서도 마지막 비용은 12.4~16.5였고, 학습률을 줄여도 나아지지 않았다. DQN처럼 작은 가치 차이를 신경망이 구별하지 못하기 때문일 수 있으나 확인하지 않았다.

**정리**: 표본이 비싸면 SAC, 계산이 싸고 표본이 공짜면 PPO다. **표본 효율과 마지막 정밀도는 다른 성질**이다.

## 7. 한계

- **계산은 줄지 않는다**: 주행은 줄었지만 갱신 횟수는 같다.
- **조정을 거의 하지 않았다**: 신경망의 크기와 학습률은 한 값만 썼다. 잘 조정하면 PPO와의 차이는 달라질 수 있다.
- **학습 중에는 위험하다**: 적게 달린다고 안전하게 달리는 것은 아니다. 초반의 정책은 도로를 벗어난다.

## 8. 확인 문제

1. PPO에서도 같은 데이터를 수백 번 다시 쓰면 되지 않는가?

<details><summary>답</summary>

안 된다. PPO의 기울기는 데이터를 모은 정책 근처에서만 맞다. 여러 번 갱신하면 정책이 멀어지고, 확률 비가 잘려 더 배울 것이 없어진다. SAC의 가치는 데이터를 모은 정책과 관계없이 배울 수 있다.

</details>

2. 평가할 때도 정책에서 무작위로 행동을 뽑아야 하는가?

<details><summary>답</summary>

아니다. 무작위성은 배우기 위한 것이다. 여기서도 평가할 때는 분포의 가운데 값을 썼다.

</details>

## 참고 자료

**논문**

1. T. Haarnoja, A. Zhou, P. Abbeel, S. Levine, [Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning with a Stochastic Actor](https://proceedings.mlr.press/v80/haarnoja18b.html), ICML, 2018 ([무료 공개본](https://arxiv.org/abs/1801.01290))<br>무작위성에 보상을 주는 목적함수와 SAC의 원전.
2. T. Haarnoja et al., [Soft Actor-Critic Algorithms and Applications](https://arxiv.org/abs/1812.05905), arXiv, 2018<br>이 레포가 쓰는 자동 온도 조절의 유도.
3. T. Haarnoja, S. Ha, A. Zhou, J. Tan, G. Tucker, S. Levine, [Learning to Walk via Deep Reinforcement Learning](https://arxiv.org/abs/1812.11103), RSS, 2019<br>자동 온도 조절을 실제 로봇의 학습에 쓴 예.
