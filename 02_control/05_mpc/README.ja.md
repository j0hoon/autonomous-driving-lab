<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# MPC

> **一言まとめ**：将来の動きを予測して限界を守る最適な操舵計画を立て、最初の指令だけを実行したうえで再び計画する。
>
> **名称の解説**：MPC = Model Predictive Control、モデル予測制御
>
> **略語**：LQR（Linear Quadratic Regulator、線形二次レギュレータ）· QP（Quadratic Programming、二次計画法）· OSQP（Operator Splitting Quadratic Program、QP を解く公開ライブラリ）· RMS（Root Mean Square、二乗平均平方根） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[LQR](../04_lqr/README.ja.md)、[最小二乗法と QP](../../00_foundations/02_least_squares_qp/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` を実行後、`python 02_control/05_mpc/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/mpc/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/02_control/05_mpc/README.md)

![MPC 予測ホライゾン](../../assets/figures/mpc_horizon.svg)

## 1. 直感

チェスを指すときは数手先まで読み、一手指してから相手の応手を見て再び考える。Model Predictive Control（MPC）も同じである。

1. 先の 1.5 秒間の操舵計画を立てる。
2. 最初の 0.05 秒だけ実行する。
3. 新しく測定した状態から再び計画する。

LQR もコストを最小化していた。このトピックの核心となる問いは一つだ。**毎回再計算するコストを払って、何が得られるのか？**

![動くサンプル](results/animation.gif)

3 m 離れた位置から出発する。操舵速度の限界まで知っている MPC だけが経路に戻ってくる。

## 2. 問題設定

- **入力**：誤差状態 $\mathbf{x} = [e, \theta_e, \delta]^T$、**前方経路の曲率** $\kappa_0, \dots, \kappa_{N-1}$
- **出力**：操舵指令 $u_0$
- **仮定**：誤差が小さく線形モデルが成り立ち、速度が一定である

| 記号 | 意味 |
| --- | --- |
| $N$ | 予測ホライゾンのステップ数（1 ステップは制御周期 0.05 s） |
| $u_k$ | $k$ 番目の操舵指令 |
| $\mathbf{U}, \mathbf{X}$ | ホライゾン全体の指令と予測状態を積み上げたベクトル |
| $A, B, D$ | 状態、入力、曲率に対する離散時間行列 |
| $q, r$ | 横誤差と入力の重み |
| $\delta_{ff}$ | 曲率に必要な操舵角 $\arctan(L\kappa)$ |
| $\tau, \dot{\delta}_{max}$ | 操舵時定数、操舵速度の限界 |

## 3. 数式の導出

**ステップ 1. 将来を予測する。** LQR と同じモデルに曲率を加える。

$$
\mathbf{x}_{k+1} = A\mathbf{x}_k + Bu_k + D\kappa_k \qquad (1)
$$

この式を $N$ 回繰り返して積み上げると、将来全体が現在状態と指令の一次式になる。

$$
\mathbf{X} = F\mathbf{x}_0 + G\mathbf{U} + H\boldsymbol{\kappa} \qquad (2)
$$

**ステップ 2. コストを定める。** LQR と同じコストを有限ホライゾンで計算する。操舵は 0 ではなく道路に必要な値 $\delta_{ff}$ に近いほど望ましい。

$$
J = \sum_{k=1}^{N} \left(q e_k^2 + \theta_{e,k}^2\right) + r\sum_{k=0}^{N-1} \left(u_k - \delta_{ff,k}\right)^2 \qquad (3)
$$

**ステップ 3. 限界を制約として組み込む。** 操舵角は $\delta_{max}$ を超えられない。またアクチュエータの速度は $(u - \delta)/\tau$ であるため、操舵速度の限界は指令が現在の操舵角よりどれだけ先行できるかを制限する。

$$
|u_k| \le \delta_{max}, \qquad |u_k - \delta_k| \le \tau\dot{\delta}_{max} \qquad (4)
$$

**ステップ 4. QP として解く。** 式 (2) を (3) に代入すると、コストは $\mathbf{U}$ の二次式、制約は一次式になる。このような問題は [quadratic program（QP）](../../00_foundations/02_least_squares_qp/README.ja.md) と呼ばれ、常に大域的最適解を高速に求めることができる。

$$
\min_{\mathbf{U}} \frac{1}{2}\mathbf{U}^T P \mathbf{U} + \mathbf{g}^T\mathbf{U} \quad \text{s.t.} \quad \mathbf{l} \le C\mathbf{U} \le \mathbf{h} \qquad (5)
$$

## 4. 分析と予測

式 (4) の制約がかからなければ、MPC は有限ホライゾンの LQR である。ホライゾンを伸ばすと式 (3) は LQR の無限ホライゾンコストに近づくため、**最初の指令のゲインは LQR のゲインに収束する。**

したがって、違いが生じるのは次の 2 点だけである。

- **曲率の先読み**：LQR は現在の曲率しか知らないが、MPC は前方の曲率まで知っている。
- **制約**：限界に突き当たることをあらかじめ知っていれば、ハンドルを切り戻す時間を計画に織り込める。

> **予測**
> 1. $N$ を増やすと MPC のゲインは LQR ゲインに収束する。
> 2. ゲインが同じでも、カーブでは MPC の誤差のほうが小さい。
> 3. LQR が失敗する大きな初期誤差でも、操舵速度制約を入れた MPC は復帰する。

## 5. 実装

核心部分は [mpc.py](mpc.py) にある。QP はオープンソースソルバー [OSQP](https://osqp.org) で解く。変化しない行列は最初に一度だけ作成し、走行中はベクトルだけを更新する。

```python
drift = self.free @ x + self.from_curvature @ curvature                            # 式 (2) で U = 0 の部分
steer_ref = np.arctan(self.params.wheelbase * curvature)
lower, upper = self.bounds(state.steer)                                            # 式 (4)
self.solver.update(q=self.weighted_input @ drift - self.r * steer_ref, l=lower, u=upper)
result = self.solver.solve()                                                       # 式 (5)
```

最後に `result.x[0]`、すなわち最初の指令だけを返す。

## 6. 実験

**条件**：ホイールベース 2.7 m、 $\tau$ = 0.2 s、操舵角限界 35 deg、操舵速度限界 60 deg/s、制御周期 0.05 s、v = 10 m/s。全体の表は [results/tables.md](results/tables.md) にある。

### 6.1 どれだけ先を見るべきか

![予測ホライゾン](results/horizon.png)

$q = r = 1$ のもとで $N$ だけを変えた。最大固有値の大きさが 1 に近いほど、誤差はゆっくり減衰する。

| N | 予測時間 [s] | LQR ゲインとの差 [%] | 最大固有値の大きさ | S 字横誤差 RMS [m] | 平均計算時間 [ms] |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 3 | 0.15 | 92.21 | 0.992 | 0.0529 | 0.14 |
| 5 | 0.25 | 70.55 | 0.971 | 0.0112 | 0.15 |
| 10 | 0.5 | 8.24 | 0.865 | 0.0021 | 0.15 |
| 30 | 1.5 | 0.02 | 0.845 | 0.0018 | 0.19 |
| 50 | 2.5 | 0.00 | 0.845 | 0.0018 | 0.28 |
| LQR | - | 0 | 0.845 | 0.0045 | 0.04 |

予測 1 が当たっている。1.5 秒先を見るとゲイン差が 0.02% まで縮まる。予測 2 も当たっている。ゲインが事実上同じ $N$ = 30 でも、S 字道路の誤差は LQR の 40% だ。この差はすべて曲率の先読みから生じている。

逆に 0.15 秒先しか見ないと、操舵が車を動かす効果が現れる前に計画が終わってしまい、制御器がほとんど何もしない。

### 6.2 制約を知っていると何が変わるか

![制約の効果](results/constraints.png)

3 つの制御器の重みを $q$ = 10、 $r$ = 1 で揃え、直線道路で初期誤差を大きくした。表の値は横誤差 RMS [m] である。

| 初期誤差 [m] | LQR | MPC（操舵角制約のみ） | MPC（操舵角と操舵速度制約） |
| ---: | ---: | ---: | ---: |
| 0.5 | 0.071 | 0.071 | 0.068 |
| 1 | 失敗 | 失敗 | 0.150 |
| 2 | 失敗 | 失敗 | 0.336 |
| 3 | 失敗 | 失敗 | 0.536 |

予測 3 が当たっている。右の図に違いが表れている。制約を知る MPC（青）は操舵角が 16 deg の時点でハンドルを切り戻し始める。残りの 2 つはさらに切り増してしまい、切り戻すタイミングを逃す。

中央の列が特に重要だ。**MPC を使ったという事実だけでは安全にならない。** 実際に引っかかる限界をモデルに入れてこそ効果が出る。このリポジトリで最初に作った MPC も操舵速度制約がなかったため、同じように失敗した。

**まとめ**：計算時間は LQR の約 5 倍だが 0.2 ms であり、制御周期 50 ms に比べれば非常に小さい。その見返りとして先読みと制約処理が得られる。

## 7. 限界

- **モデルと同じだけしか賢くない**：モデルにない限界や遅れは避けられない。6.2 の中央の列がその例だ。
- **線形モデルである**：誤差が非常に大きかったり速度が変化したりする場合は、非線形 MPC や毎回線形化し直す手法が必要になる。
- **解が存在しない場合がある**：障害物回避のように状態に制約を入れると、QP の解が存在しない状況が生じる。ここでは入力制約のみのため、現在の操舵を保つ解が常に存在する。
- **衝突を知らない**：前方に壁があっても追従してしまう。手遅れになる前に代わりに停止する役割は [セーフティフィルタ](../07_safety_filter/README.ja.md) が担う。

## 8. 確認問題

1. 操舵速度限界が 60 deg/s、 $\tau$ = 0.2 s のとき、操舵指令は現在の操舵角より最大で何度先行できるか？

<details><summary>解答</summary>

式 (4) より $\tau\dot{\delta}_{max} = 0.2 \times 60 = 12$ deg。

</details>

2. すでにホライゾン全体の計画があるにもかかわらず、なぜ最初の指令だけを使って残りを捨てるのか？

<details><summary>解答</summary>

モデルは実際と少しずつ異なり、外乱も存在する。毎回新しく測定した状態から再計画してこそ誤差が蓄積しない。この繰り返しが計画をフィードバック制御にする。

</details>

## 参考文献

**論文**

1. J. Richalet, A. Rault, J. L. Testud, J. Papon, [Model Predictive Heuristic Control](https://doi.org/10.1016/0005-1098%2878%2990001-8), Automatica, 1978<br>予測モデルと移動ホライゾンという発想の初期の原典。
2. P. Falcone, F. Borrelli, J. Asgari, H. E. Tseng, D. Hrovat, [Predictive Active Steering Control for Autonomous Vehicle Systems](https://doi.org/10.1109/TCST.2007.894653), IEEE Transactions on Control Systems Technology, 2007<br>操舵角と操舵速度制約を組み込んだ車両 MPC の代表論文。
3. J. B. Rawlings, D. Q. Mayne, M. M. Diehl, [Model Predictive Control: Theory, Computation, and Design, 2nd ed.](https://sites.engineering.ucsb.edu/~jbraw/mpc/), Nob Hill Publishing, 2017<br>予測ホライゾン、安定性、QP の定式化を扱う標準教科書（無償公開）。

**さらに詳しく**

- B. Stellato et al., *OSQP: An Operator Splitting Solver for Quadratic Programs*, Mathematical Programming Computation, 2020
- [MPCC](https://github.com/alexliniger/MPCC)：レーシング用の非線形 MPC へ拡張した例
