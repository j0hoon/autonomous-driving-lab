<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 制御器の総合比較

> **一言まとめ**：5 種類の制御器を同じ車両、同じ道路、同じチューニング手順で比較する。
>
> **略称**：PID（Proportional-Integral-Derivative、比例・積分・微分）· LQR（Linear Quadratic Regulator、線形二次レギュレータ）· MPC（Model Predictive Control、モデル予測制御）· RMS（Root Mean Square、二乗平均平方根） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[PID](../01_pid/README.ja.md)、[Pure Pursuit](../02_pure_pursuit/README.ja.md)、[Stanley](../03_stanley/README.ja.md)、[LQR](../04_lqr/README.ja.md)、[MPC](../05_mpc/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` を実行後、`python 02_control/06_comparison/run.py`（約 1〜2 分）
>
> **試してみる**：[ブラウザで値を変えられるビューア](https://j0hoon.github.io/autonomous-driving-lab/control_comparison/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/02_control/06_comparison/README.md)

## 1. 何を比較するか

| 制御器 | 使用する情報 | 曲率の反映 | 限界の認識 | チューニング対象 |
| --- | --- | --- | --- | --- |
| PID | 横方向誤差 | なし | なし | $k_p, k_i, k_d$ |
| Pure Pursuit | 前方の 1 点 | 間接的 | なし | $l_d$ |
| Stanley | 前輪の誤差と方位 | 間接的 | なし | $k$ |
| LQR | 誤差状態 | 現在位置 | なし | $q, r$ |
| MPC | 誤差状態、将来予測 | 前方 1.5 秒 | 操舵角、操舵速度 | $q, r$ |

![動きの例](results/animation.gif)

初期誤差のない条件だけでチューニングした後、3 m 外れて発進した様子である。PID、Pure Pursuit、LQR は経路を外れ、Stanley はゆっくり、MPC は速やかに復帰する。

## 2. 公平な比較方法

制御器の比較はチューニング次第で結論が簡単に覆る。そのため手順を固定した。

- すべての制御器を**車線変更**道路のみでチューニングし、未知の **S 字道路**で評価する。
- 定めた候補の中から次のスコアが最も低い値を選ぶ。精度と滑らかさをあわせて評価する。

$$
\text{スコア} = \text{横誤差 RMS [m]} + 0.005 \times \text{操舵速度 RMS [deg/s]}
$$

チューニングは 2 通りで行った。

| 名前 | チューニングに使った初期横誤差 |
| --- | --- |
| **nominal** | 0 m |
| **robust** | 0 m と 1 m |

車速は 10 m/s である。選ばれたパラメータと全指標は [results/tables.md](results/tables.md) にある。

## 3. nominal チューニング：高精度だが危険

値は横誤差 RMS [m] である。

| 制御器 | S 字 | S 字、1 m 外れて発進 | S 字、3 m 外れて発進 |
| --- | ---: | ---: | ---: |
| PID | 0.0252 | **失敗** (5.30) | **失敗** (5.43) |
| Pure Pursuit | 0.0090 | 0.156 | **失敗** (18.70) |
| Stanley | 0.0257 | 0.514 | 1.575 |
| LQR | 0.0002 | **失敗** (9.47) | **失敗** (7.84) |
| MPC | 0.0003 | 0.144 | 0.520 |

![nominal チューニング結果](results/nominal.png)

1 列目だけを見れば LQR が最も高精度である。しかしわずか 1 m 外れて発進しただけで経路に戻れなくなる。誤差のない状況だけでチューニングしたためゲインが候補の上限まで大きくなり、大きなゲインが操舵速度限界に引っかかったためである。原理は [LQR の 6.2 節](../04_lqr/README.ja.md#62-ゲインが大きいとなぜ危険なのか) で説明している。

Stanley は失敗しなかったものの、逆にゲインが小さすぎる値に選ばれ、非常にゆっくりとしか復帰しない。

同じチューニングで 3 つのシナリオすべてをうまく走れたのは、操舵速度限界を知っている MPC だけである。

## 4. robust チューニング：ほとんど解決する

| 制御器 | S 字 | S 字、1 m 外れて発進 | S 字、3 m 外れて発進 | S 字 操舵速度 RMS [deg/s] | 平均計算時間 [ms] |
| --- | ---: | ---: | ---: | ---: | ---: |
| PID | 0.0525 | 0.153 | **失敗** (4.84) | 1.73 | 0.02 |
| Pure Pursuit | 0.0122 | 0.167 | 0.528 | 1.26 | 0.03 |
| Stanley | 0.0273 | 0.168 | 0.534 | 1.48 | 0.02 |
| LQR | 0.0121 | 0.160 | 0.526 | 1.39 | 0.04 |
| MPC | 0.0053 | 0.161 | 0.533 | 1.39 | 0.19 |

![robust チューニング結果](results/robust.png)

チューニングに 1 m の初期誤差を 1 つ加えただけで、LQR と Pure Pursuit は 3 m からでも復帰する。大きな誤差から復帰する性能は、PID を除けばほぼ同じである。この領域では制御器よりも操舵の物理的限界が性能を左右していると考えられる。

通常追従では MPC の誤差は次点の LQR の半分以下である。

## 5. 結論

1. **チューニング条件はアルゴリズムと同じくらい重要である。** 同じ LQR でもチューニング条件によって最も高精度にもなり、完全に失敗もする。
2. **MPC の強みは精度以上にチューニングミスに対する頑健性にある。** 限界をモデルに組み込んでいるため、どちらのチューニングでも安全だった。
3. **Pure Pursuit は単純さの割に非常に優秀である。** パラメータ 1 つで、robust チューニングでは LQR に近い精度が得られる。

| 状況 | 推奨 |
| --- | --- |
| 初実装または低速走行 | Pure Pursuit |
| 計算資源が少なく正確なモデルがある場合 | LQR（大きな初期誤差を含めてチューニング） |
| 限界付近での走行や制約が重要な場合 | MPC |

## 6. 実験

- 速度は 10 m/s のみで、タイヤが滑らないモデルを用いている。
- 状態が正確に既知であると仮定しており、観測ノイズと推定誤差は扱っていない。
- LQR と MPC のモデルはシミュレーション車両のパラメータをそのまま知っている。実車ではこの利点は小さくなる。
- PID には曲率フィードフォワードがない。追加すれば S 字道路の誤差を減らせる可能性がある。
- 計算時間は 1 台の PC で計測した Python コードの値であるため、相対的な大きさのみ参考にする。

## 参考文献

**論文**

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>Pure Pursuit、Stanley、LQR 系を同じ条件で比較した報告書。本文書の構成に最も近い。
2. B. Paden, M. Čáp, S. Z. Yong, D. Yershov, E. Frazzoli, [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([無料公開版](https://arxiv.org/abs/1604.07446))<br>制御器ごとに仮定するモデルと安定条件を表にまとめたサーベイ。
3. A. Sorniotti, P. Barber, S. De Pinto, [Path Tracking for Automated Driving: A Tutorial on Control System Formulations and Ongoing Research](https://doi.org/10.1007/978-3-319-31895-0_5), Automated Driving, Springer, 2016<br>制御器の数式を段階的に解説するチュートリアル。
