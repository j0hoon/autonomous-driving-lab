<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# LQR

> **一言まとめ**: 誤差と操舵にそれぞれコストを割り当て、総コストが最小となるフィードバックゲインを計算する。
>
> **名称の解説**: LQR = Linear Quadratic Regulator（線形二次レギュレータ）
>
> **略語**: PID（Proportional-Integral-Derivative、比例・積分・微分） · DARE（Discrete Algebraic Riccati Equation、離散代数リカッチ方程式） · MPC（Model Predictive Control、モデル予測制御） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**: [PID](../01_pid/README.ja.md)、[Frenet 座標系](../../00_foundations/01_frenet/README.ja.md) · **実行**: リポジトリルートで `pip install -e .` を実行後、`python 02_control/04_lqr/run.py`
>
> **実際に試す**: [ブラウザでパラメータを変更できるビューア](https://j0hoon.github.io/autonomous-driving-lab/lqr/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/02_control/04_lqr/README.md)

![LQR 誤差状態](../../assets/figures/lqr_error_state.svg)

## 1. 直感的理解

PID ではゲインを直接選んでいたが、LQR は問い方を変える。「ゲインはいくらか？」ではなく、**「何をどれだけ嫌うか？」** を決める。

- 経路から外れるのを避けたければ、誤差の重み $q$ を大きくする。
- ステアリングを多く切るのを避けたければ、操舵の重み $r$ を大きくする。

すると最適なゲインは数学が計算してくれる。このテーマの核心となる問いはただ一つ。**「最適」という言葉はどこまで信じられるのか？**

![動作例](results/animation.gif)

経路から 2 m ずれた位置から出発する。操舵コストを小さく設定した一番上のケースでは、操舵アクチュエータが追従できないほど速い指令を出し続けて経路から逸脱する。

## 2. 問題設定

- **入力**: 誤差状態 $\mathbf{x} = [e, \theta_e, \delta]^T$、経路の曲率 $\kappa$
- **出力**: 操舵指令 $u$
- **仮定**: 誤差が小さく線形モデルが成り立つこと、車速が一定であること、**操舵に制限がないこと**

| 記号 | 意味 |
| --- | --- |
| $u$ | 操舵指令（実際の操舵角 $\delta$ は遅れて追従する） |
| $A, B$ | 離散時間状態行列、入力行列 |
| $Q, r$ | 状態重み行列、入力重み |
| $K = [K_1, K_2, K_3]$ | フィードバックゲイン |
| $\kappa$ | 経路の曲率 |
| $\tau$ | 操舵アクチュエータの時定数 |

## 3. 数式の導出

**ステップ 1. 誤差の動きを線形モデルで表す。** 最初の 2 式は [Frenet 座標系](../../00_foundations/01_frenet/README.ja.md)の式 (5) を微小誤差周りで線形化したものである。操舵遅れを状態に含めることが重要である。

$$
\dot{e} = v\theta_e, \qquad \dot{\theta}_e = \frac{v}{L}\delta - v\kappa, \qquad \dot{\delta} = \frac{u - \delta}{\tau} \qquad (1)
$$

制御周期のあいだ $u$ が一定に保たれるとみなして厳密に離散化すると、 $\mathbf{x}_{k+1} = A\mathbf{x}_k + Bu_k$ となる（直線道路基準）。

**ステップ 2. コストを定める。**

$$
J = \sum_{k=0}^{\infty} \left(\mathbf{x}_k^T Q \mathbf{x}_k + r u_k^2\right) \qquad (2)
$$

**ステップ 3. 残りのコストを二次形式でおく。** 状態 $\mathbf{x}$ から出発したときの最小コストを $\mathbf{x}^T P \mathbf{x}$ とおくと、現在の 1 ステップのコストと次の状態からの最小コストの和が最小にならなければならない。 $u$ で微分して 0 とおくと最適入力が得られる。

$$
u = -K\mathbf{x}, \qquad K = (r + B^T P B)^{-1} B^T P A \qquad (3)
$$

これを代入し直すと、 $P$ に関する離散代数リカッチ方程式（DARE）になる。

$$
P = Q + A^T P A - A^T P B (r + B^T P B)^{-1} B^T P A \qquad (4)
$$

**ステップ 4. 曲率をあらかじめ反映する。** カーブでは誤差が 0 でも操舵角が必要になる。この値をフィードフォワードとして加え、状態の $\delta$ もそこからの偏差に置き換える。

$$
u = \delta_{ff} - K \begin{bmatrix} e \\
\theta_e \\
\delta - \delta_{ff} \end{bmatrix}, \qquad \delta_{ff} = \arctan(L\kappa) \qquad (5)
$$

## 4. 分析と予測

**フィードフォワードがない場合**、半径 $R$ の円上で $\delta = u = \arctan(L/R)$ を誤差だけで作り出さなければならない。 $\theta_e = 0$ より

$$
e_{ss} = -\frac{(1 + K_3)\arctan(L/R)}{K_1} \qquad (6)
$$

**操舵には角速度の限界がある。** アクチュエータは $(u - \delta)/\tau$ の速度で動こうとするため、限界 $\dot{\delta}_{max}$ に掛かり始める初期誤差は

$$
e_{sat} = \frac{\tau \dot{\delta}_{max}}{K_1} \qquad (7)
$$

これより大きい誤差では式 (1) のモデルが成り立たなくなり、LQR の最適性も安定性も保証されなくなる。

> **予測**
> 1. フィードフォワードがなければ式 (6) だけ外側にずれ、あれば定常誤差が消える。
> 2. $r$ を小さくしてゲインを上げるほど、より小さな初期誤差で飽和が始まる。
> 3. したがって、ゲインが大きいほどより小さな初期誤差で復帰に失敗する。

## 5. 実装

核となる実装は [lqr.py](lqr.py) にある。式 (4) は SciPy が解いてくれる。

```python
p = solve_discrete_are(a, b, np.diag([q_lateral, q_heading, 0.0]), np.array([[r]]))   # 式 (4)
self.gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)[0]                          # 式 (3)
```

走行中は行列積を 1 回計算するだけでよい。

```python
x = np.array([lateral_error, heading_error, state.steer - feedforward])
return 0.0, float(feedforward - self.gain @ x)                                        # 式 (5)
```

車両モデルは [adlab/lateral_model.py](../../adlab/lateral_model.py) にあり、MPC と共用している。

## 6. 実験

**条件**: ホイールベース 2.7 m、 $\tau$ = 0.2 s、操舵速度限界 60 deg/s、制御周期 0.05 s、v = 10 m/s、 $Q$ の対角成分は $(1, 1, 0)$。全表は [results/tables.md](results/tables.md) にある。

### 6.1 フィードフォワードの効果

![フィードフォワード](results/feedforward.png)

半径 50 m の円を走行した結果である。

| r | $K_1$ | 予測: フィードバックのみ [m] | 実測: フィードバックのみ [m] | 実測: フィードフォワード込み [m] |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 0.819 | -0.161 | -0.161 | 0.000 |
| 10 | 0.281 | -0.360 | -0.357 | 0.001 |
| 100 | 0.094 | -0.875 | -0.861 | 0.003 |

予測 1 は 2% 以内で一致している。コスト関数をどれほどうまく設定しても、**曲率を与えなければ誤差が残る。**

### 6.2 ゲインが大きいとなぜ危険なのか

![飽和](results/saturation.png)

直線道路で初期誤差を 0.1 m ずつ増やしながら、初めて経路へ復帰できなくなる地点を調べた。

| r | $K_1$ | 予測: 飽和開始 [m] | 実測: 復帰失敗開始 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 2.259 | 0.09 | 0.7 |
| 1 | 0.819 | 0.26 | 2.1 |
| 10 | 0.281 | 0.74 | 10 までなし |
| 100 | 0.094 | 2.24 | 10 までなし |

予測 2 と 3 の傾向は一致している。ただし式 (7) は飽和が**始まる**地点にすぎない。この実験で実際の失敗はそれより約 8 倍大きい誤差で現れた。一時的な飽和には耐えられるものの、飽和が長引くとステアリングを反対側へ戻す時間が足りなくなり、振動が拡大する。

**まとめ**: LQR の「最適」は操舵に限界のない世界での最適である。 $r$ は乗り心地だけでなく安全余裕も決定する。

## 7. 限界

- **制約を知らない**: 6.2 の失敗はまさにこの問題による。[MPC](../05_mpc/README.ja.md) は限界を数式に直接組み込むことで解決する。
- **前方を見ない**: フィードフォワードは現在位置の曲率のみを使うため、操舵遅れの分だけ遅れる。
- **速度ごとにゲインが異なる**: $A$ と $B$ が $v$ に応じて変わるため、実用上は速度別のゲイン表を作って使い分ける。

## 8. 確認問題

1. 状態重み $Q$ と入力重み $r$ の両方を 10 倍にすると、ゲインはどう変化するか？

<details><summary>解答</summary>

変化しない。式 (2) のコスト全体が 10 倍になるだけで、コストを最小にする入力は同じである。重要なのは 2 つの重みの比率である。

</details>

2. 状態から $\delta$ を外し $[e, \theta_e]$ だけを使うと、どのような問題が起きるか？

<details><summary>解答</summary>

モデルが操舵指令は瞬時に実現されると思い込んでしまう。そのモデルから求めた大きなゲインを遅れのある実車に使うと、振動したり不安定になったりするおそれがある。

</details>

## 参考文献

**論文**

1. R. E. Kalman, [Contributions to the Theory of Optimal Control](https://doi.org/10.1109/9780470544334.ch8), Boletín de la Sociedad Matemática Mexicana, 1960<br>LQR とリカッチ方程式の原典（リンクは IEEE 再録版）。
2. H. Peng, M. Tomizuka, [Preview Control for Vehicle Lateral Guidance in Highway Automation](https://doi.org/10.1115/1.2899196), Journal of Dynamic Systems, Measurement, and Control, 1993<br>前方の道路曲率をフィードフォワードに用いる横方向制御。
3. N. R. Kapania, J. C. Gerdes, [Design of a Feedback-Feedforward Steering Controller for Accurate Path Tracking and Stability at the Limits of Handling](https://doi.org/10.1080/00423114.2015.1055279), Vehicle System Dynamics, 2015<br>フィードバックとフィードフォワードの役割分担、定常誤差と安定性のトレードオフ。

**関連資料**

- B. D. O. Anderson, J. B. Moore, *Optimal Control: Linear Quadratic Methods*, Prentice Hall, 1990
- J. M. Snider, *Automatic Steering Methods for Autonomous Automobile Path Tracking*, CMU-RI-TR-09-08, 2009
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) の LQR 操舵制御の例
