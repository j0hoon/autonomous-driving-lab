<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PPO

> **一言まとめ**: 試した行動のうち平均より良かったものの確率を上げつつ、一度に少しずつだけ更新する。
>
> **名称の解説**: PPO = Proximal Policy Optimization（方策を少しずつ更新する近接方策最適化）
>
> **略語**: LQR（Linear Quadratic Regulator、線形二次レギュレータ） · MPC（Model Predictive Control、モデル予測制御） · QP（Quadratic Programming、二次計画法） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**: [LQR](../../02_control/04_lqr/README.ja.md)、[MPC](../../02_control/05_mpc/README.ja.md)、[DQN](../01_dqn/README.ja.md) · **実行**: リポジトリルートで `pip install -e ".[learning]"` を実行後、`python 05_learning/02_ppo/run.py`（32 コアで約 1 分 30 秒）
>
> **実際に試す**: [ブラウザでパラメータを変更できるビューア](https://j0hoon.github.io/autonomous-driving-lab/learning/index.html?algo=ppo&lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/05_learning/02_ppo/README.md)

![確率比の制限](../../assets/figures/ppo_clip.svg)

## 1. 直感的理解

LQR は車両モデルを知っており、式を解いて答えを求める。強化学習はモデルを知らないまま実際に走らせてみて、コストが小さかった行動をより多く選ぶようになる。

強化学習の結果は、それが良い結果なのか判断しにくい。スコアが頭打ちになったとき、それが最適なのか学習が止まっているだけなのか分からないからである。そこでここでは LQR のコストをそのまま報酬として使う。これにより比較できる基準が生まれる。

核心となる問いはこうだ。**モデルを知らない PPO は、モデルを知る LQR に追いつけるのか？**

![動作例](results/animation.gif)

学習が進んでいく様子である（シード 0）。経路の近くでは LQR の直線と重なり、離れた位置ではより慎重に操舵する。

## 2. 問題設定

- **入力**: 横方向誤差、方位角誤差、現在の操舵角
- **出力**: 操舵角指令
- **仮定**: 10 m/s で直線道路を走行し、状態をノイズなしで観測できる

| 記号 | 意味 |
| --- | --- |
| $s_t, a_t, r_t$ | 状態、行動、報酬 |
| $\pi_\phi(a \mid s)$ | 方策: 状態から行動をサンプルする正規分布 |
| $V(s)$ | 状態価値: これから先で得られる報酬の和 |
| $A_t$ | アドバンテージ: その行動が平均よりどれだけ良かったか |
| $\gamma, \lambda$ | 割引率（0.99）、アドバンテージ推定の減衰率（0.95） |
| $\epsilon$ | 方策を更新する幅の制限（0.2） |

報酬は LQR コストの負の値である。

$$
r_t = -(e^2 + \theta_e^2 + 10 \delta_{cmd}^2) \qquad (1)
$$

## 3. 数式の導出

**ステップ 1. 良い行動の確率を上げる。** 期待報酬 $J$ を方策のパラメータで微分すると、確率の対数勾配にアドバンテージを掛けた値の平均になる。

$$
\nabla J = E[A_t \nabla \log \pi_\phi(a_t \mid s_t)] \qquad (2)
$$

**ステップ 2. アドバンテージを推定する。** 1 ステップ先の価値で計算した予測との差 $d_t$ を求め、遠い未来ほど小さく重みづけて足し合わせる。

$$
d_t = r_t + \gamma V(s_{t+1}) - V(s_t), \qquad A_t = \sum_k (\gamma\lambda)^k d_{t+k} \qquad (3)
$$

**ステップ 3. 一度に変えすぎない。** 式 (2) はデータを集めた方策の近くでのみ成り立つ。新しい方策と古い方策の確率比 $\rho_t$ が $1 \pm \epsilon$ を超えたら、それ以上利得が増えないように制限する。

$$
L = E[\min(\rho_t A_t, \text{clip}(\rho_t, 1 - \epsilon, 1 + \epsilon) A_t)] \qquad (4)
$$

## 4. 分析と予測

車両が線形で制限にかからなければ、LQR が最適となる。このときコストは初期誤差の 2 乗に比例するため、初期誤差を $c$ 倍にしてコストを $c^2$ で割れば同じ値になるはずである。

> **予測**
> 1. LQR が最適であるため、PPO は LQR に近づくだけでそれを超えることはできない。

## 5. 実装

[ppo.py](ppo.py) において式 (4) に該当する部分である。

```python
ratio = (dist.log_prob(actions[pick]) - log_probs[pick]).exp()
gain = torch.min(ratio * advantages[pick], ratio.clamp(1.0 - clip, 1.0 + clip) * advantages[pick])
```

5 秒経過して走行を打ち切ることは失敗ではない。そのため打ち切った瞬間でも式 (3) の $V(s_{t+1})$ は残し、その先の和だけを打ち切る。価値を 0 にすると、方策は時間が経てばコストが消えると誤って学習してしまう。

## 6. 実験

本章の数値は PyTorch 1.12.1 で得られたものである。乱数や演算順序が異なるため、他のバージョンでは少し違う値になる。

**条件**: 20 万ステップ学習、シード 5 個、初期状態 200 個における 5 秒間の平均コスト。学習は常に倍率 1 で行った。全体の表は [results/tables.md](results/tables.md) にある。

![学習曲線](results/learning.png)

| 操舵速度制限 | 初期誤差倍率 | LQR | MPC | PPO | LQR に勝ったシード |
| --- | ---: | ---: | ---: | ---: | ---: |
| あり（60 deg/s） | 1 | 12.65 | **11.48** | 11.66 ± 0.05 | 5/5 |
| あり（60 deg/s） | 0.1 | 10.66 | 10.66 | 11.33 ± 1.00 | 0/5 |
| なし | 1 | 10.63 | 10.63 | 10.96 ± 0.20 | 0/5 |
| なし | 0.1 | 10.66 | 10.66 | 17.02 ± 4.47 | 0/5 |

**予測 1 は外れた。** 最初の実験で PPO は LQR より 8% 低いコストを出した。この車両には操舵速度制限があるのに LQR はそれを知らない点を疑い、制限をなくして再学習した。すると 5 つのシードすべてで LQR が勝った。誤差が小さく制限にかかりにくい場合も同様である。

では制限を知っている制御器はどうだろうか。[MPC](../../02_control/05_mpc/README.ja.md) に同じコストを与え、操舵速度制限を制約として組み込んだ。MPC はすべての条件で PPO の 5 シードすべてより低いコストを出した。PPO が 20 万ステップ走って学んだことを、MPC は制約 1 行で手に入れる。

PPO の弱点も見えている。誤差が小さい領域ではコストの差も小さく、うまく学習できない。制限のない車両で倍率 0.1 のときのコストは LQR より平均 60% 大きく、シードごとのばらつきも大きい。

**まとめ**: PPO が LQR に勝ったのはより賢いからではなく、**LQR のモデルにない制限を経験したから**である。モデルに組み込める情報であれば、直接使う方がよい。

## 7. 限界

- **多くのデータが必要**: 20 万ステップは実走行で 2.8 時間に相当する。LQR は走行なしで答えを求める。
- **MPC に有利な問題設定**: 車両モデルが正確で道路も直線である。モデル化が難しい問題では順位が入れ替わり得る。
- **実行時は PPO が軽い**: PPO は小さなニューラルネットワークを 1 回計算するだけだが、MPC は毎回 QP を解く。
- **保証がない**: 学習時に見ていない状態でどのような振る舞いをするか分からない。

## 8. 確認問題

1. 強化学習が従来の制御器に勝ったという結果を見たら、まず何を問うべきか？

<details><summary>解答</summary>

従来の制御器の仮定がその環境で成り立っていたかを問うべきである。ここでも制限を一つ外しただけで勝者が入れ替わった。

</details>

## 参考文献

**論文**

1. J. Schulman, F. Wolski, P. Dhariwal, A. Radford, O. Klimov, [Proximal Policy Optimization Algorithms](https://arxiv.org/abs/1707.06347), arXiv, 2017<br>確率比をクリップする目的関数の原典。
2. J. Schulman, P. Moritz, S. Levine, M. Jordan, P. Abbeel, [High-Dimensional Continuous Control Using Generalized Advantage Estimation](https://arxiv.org/abs/1506.02438), ICLR, 2016<br>アドバンテージ推定において $\lambda$ がバイアスと分散をどうトレードオフするかを示した論文。
3. L. Engstrom et al., [Implementation Matters in Deep Policy Gradients: A Case Study on PPO and TRPO](https://arxiv.org/abs/2005.12729), ICLR, 2020<br>性能が実装の細部に大きく左右されることを示した分析。
