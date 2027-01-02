<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kalman Filter

> **一言まとめ**: 予測と観測をそれぞれの不確実性に反比例するように混ぜ合わせ、その結果がどれだけ確実かもあわせて計算する。
>
> **名前の由来**: Kalman Filter = カルマンフィルタ。考案者である Rudolf E. Kálmán の名に由来
>
> **略語**: GPS（Global Positioning System、全地球測位システム）· NEES（Normalized Estimation Error Squared、正規化推定誤差二乗）· RMSE（Root Mean Square Error、二乗平均平方根誤差）· EKF（Extended Kalman Filter、拡張カルマンフィルタ）· UKF（Unscented Kalman Filter、アンセンテッドカルマンフィルタ）· NIS（Normalized Innovation Squared、正規化イノベーション二乗） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **先に読む**: [最小二乗法と QP](../../00_foundations/02_least_squares_qp/README.ja.md) · **実行**: リポジトリのルートで `pip install -e .` の後、`python 04_estimation/01_kalman_filter/run.py`
>
> **試してみる**: [ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/kalman_filter/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/04_estimation/01_kalman_filter/README.md)

![予測と観測の結合](../../assets/figures/kalman_update.svg)

## 1. 直感

GPS は 1.5 m ほどばらつく。一方、「1 秒前にここから 10 m/s で走っていた」という予測は滑らかだが、時間が経つにつれてずれていく。どちらもそれなりに信用できるが、どちらも完全ではない。

Kalman filter は両者の加重平均をとる。より確実な方に大きな重みを与えることで、結果はどちら単独よりも確実になる。

ただし条件がある。それぞれがどれだけ確実かを**人間が教えてやらなければならない**。核心となる問いはこうだ。**不確実性を間違えて与えると何が起き、それをどうやって見抜けるのか？**

![動きの例](results/animation.gif)

同じ走行を 3 つのフィルタが観測している。縦線が真の位置である。一番上のフィルタは狭い分布で自信を持っているが、しばしば大きく外している。

## 2. 問題設定

- **入力**: 前回の推定値と共分散、新しい観測値 $z$、雑音の大きさ $Q, R$
- **出力**: 新しい推定値 $\hat{x}$ と共分散 $P$
- **仮定**: モデルは線形であり、雑音は平均 0 の正規分布に従い互いに独立である

| 記号 | 意味 |
| --- | --- |
| $x$ | 状態：位置と速度 |
| $F, Q$ | 運動モデルとそのプロセス雑音の共分散 |
| $H, R$ | 観測モデルとその観測雑音の共分散 |
| $P$ | 推定誤差の共分散（フィルタが信じている値） |
| $K$ | Kalman ゲイン |
| $T$ | 時間刻み幅（0.1 s） |
| $\sigma_a, \sigma_z$ | 加速度雑音（1 m/s²）、GPS 雑音（1.5 m） |

## 3. 式の導出

**ステップ 1：予測する。** モデルで 1 ステップ進めると、既存の誤差も $F$ に従って広がり、新しい雑音が加わる。

$$
x^- = F\hat{x}, \qquad P^- = FPF^T + Q \qquad (1)
$$

**ステップ 2：観測と混ぜる。** ゲイン $K$ を使って、観測値と予測観測値の差の分だけ修正する。

$$
\hat{x} = x^- + K(z - Hx^-) \qquad (2)
$$

新しい誤差は、 $(I - KH)$ 倍に縮小した予測誤差と $K$ 倍になった観測雑音の和である。両者は独立なので、

$$
P = (I - KH)P^-(I - KH)^T + KRK^T \qquad (3)
$$

**ステップ 3：ゲインを選ぶ。** $P$ のトレース、すなわち誤差二乗の期待値を $K$ で微分して 0 とおくと、

$$
K = P^-H^T(HP^-H^T + R)^{-1} \qquad (4)
$$

式 (3) は $K$ が最適でなくても成り立つ。この性質を 4 節で使う。

**ステップ 4：車両に適用する。** 1 ステップの間は加速度が一定で、ステップごとにランダムに変化するとすると、

$$
F = \begin{bmatrix} 1 & T \\
0 & 1 \end{bmatrix}, \qquad Q = \sigma_a^2 \begin{bmatrix} T^4/4 & T^3/2 \\
T^3/2 & T^2 \end{bmatrix} \qquad (5)
$$

## 4. 解析と予測

**ゲインはデータを見ずに決まる。** 式 (1)・(3)・(4) には観測値 $z$ が含まれない。そのため $K$ は雑音の比率だけで決まる定数に収束する。このモデルでは閉じた式で表せる。

$$
\Lambda = \frac{\sigma_a T^2}{\sigma_z}, \qquad \rho = \frac{4 + \Lambda - \sqrt{8\Lambda + \Lambda^2}}{4}, \qquad \alpha = 1 - \rho^2, \qquad \beta = 2(2 - \alpha) - 4\sqrt{1 - \alpha} \qquad (6)
$$

位置ゲインは $\alpha$、速度ゲインは $\beta/T$ であり、位置誤差の標準偏差は $\sigma_z\sqrt{\alpha}$ となる。

**整合性は NEES で測る。** 誤差 $e$ をフィルタが信じている共分散で割った値である。

$$
\epsilon = e^T P^{-1} e, \qquad E[\epsilon] = \text{tr}(P^{-1}P_{real}) \qquad (7)
$$

フィルタが信じている $P$ と実際の誤差の共分散 $P_{real}$ が一致すれば、平均は状態の次元 $n$ になる。これより大きければ**過信**、小さければ**自信不足**である。 $Q$ を誤って設定したときの $P_{real}$ は、そのときの $K$ と真の $Q$ を式 (1)・(3) に代入して反復計算すれば求められる。

> **予測**
> 1. 位置ゲインは 0.109、位置誤差は 0.495 m に収束する。GPS のみを使う場合の 1/3 である。
> 2. 雑音を大きく見積もりすぎるよりも、小さく見積もりすぎる方がはるかに危険である。
> 3. 雑音を真値の 0.3 倍と仮定すると RMSE は 1.4 倍になるが、NEES は 6 倍になる。

## 5. 実装

[kalman.py](kalman.py) のほぼすべてに相当する部分である。

```python
def predict(x, P, F, Q):
    return F @ x, F @ P @ F.T + Q                                   # 式 (1)

def update(x, P, z, H, R):
    S = H @ P @ H.T + R
    K = np.linalg.solve(S, H @ P).T                                 # 式 (4)
    residual = np.eye(len(P)) - K @ H
    return x + K @ (z - H @ x), residual @ P @ residual.T + K @ R @ K.T    # 式 (2), (3)
```

共分散の更新を短い式 $(I - KH)P^-$ で書くコードも多い。式 (3) の長い形式は、丸め誤差が蓄積しても対称性と正定値性を保ちやすい。

## 6. 実験

**条件**: 60 秒間の走行を 200 回、最初の 20 秒は統計から除外した。全表は [results/tables.md](results/tables.md) にある。

### 6.1 ゲインは本当に一定になるか

![ゲイン](results/gain.png)

| 値 | 予測 | 実測 |
| --- | ---: | ---: |
| 位置ゲイン | 0.1090 | 0.1090 |
| 速度ゲイン [1/s] | 0.0629 | 0.0629 |
| 位置誤差の標準偏差 [m] | 0.495 | 0.496 |
| $2\sigma$ 以内に収まった割合 | 0.954 | 0.953 |

予測 1 は正しい。フィルタが示す不確実性も実際と一致している。

### 6.2 雑音を誤って与えると

![整合性](results/consistency.png)

GPS 雑音は正確に与え、加速度雑音だけを誤って設定した。

| 仮定 / 真値 | 予測 RMSE [m] | 実測 RMSE [m] | 予測 NEES | 実測 NEES |
| ---: | ---: | ---: | ---: | ---: |
| 0.03 | 3.505 | 3.722 | 1109 | 1204 |
| 0.1 | 1.429 | 1.495 | 100.6 | 106.6 |
| 0.3 | 0.690 | 0.705 | 12.03 | 12.28 |
| **1** | **0.495** | **0.496** | **2.00** | **1.99** |
| 3 | 0.571 | 0.569 | 1.13 | 1.12 |
| 10 | 0.740 | 0.738 | 1.06 | 1.05 |
| 30 | 0.930 | 0.930 | 1.08 | 1.08 |

予測 2 と 3 は正しい。雑音を 3 倍大きく設定しても RMSE は 15% 悪化するだけだが、0.1 倍に小さく設定するとフィルタを使わず GPS をそのまま使うのと変わらなくなる。0.03 倍で実測値が予測値より 6% 大きいのは、ゲインが小さすぎて初期速度誤差が 20 秒後にも残っているためと考えられる。

2 つのグラフの形が異なる点が重要である。RMSE は緩やかに変化するが、NEES は急激に跳ね上がる。0.3 倍のとき誤差は 0.7 m で一見もっともらしい。しかし NEES は、そのフィルタが**自分の誤差を実際より 2.5 倍小さく見積もっている**ことを教えてくれる。このような推定値を受け取るプランナは、安全マージンを過度に小さく設定してしまう。

**まとめ**: フィルタの出力は推定値 1 つではなく、推定値と不確実性のペアである。RMSE は前者だけを、NEES は両方をあわせて検査する。

## 7. 限界

- **線形でなければならない**: 方位角がモデルに入った瞬間に成り立たなくなる。[EKF と UKF](../02_ekf_ukf/README.ja.md) がこの問題を扱う。
- **外れ値に弱い**: 正規分布では 10 m 飛んだ GPS 値は起こり得ないため、実際に起きるとそのまま信じて引きずられてしまう。
- **NEES には真値が必要**: 実車には真値がないため、観測値と予測値の差を同じ方法で検査する NIS を用いる。
- **1 つの運動しか知らない**: 直進していた車が曲がると大きく遅れる。複数のモデルを併用する方法は[他車両の追跡](../../06_prediction/01_imm/README.ja.md)で扱う。

## 8. 確認問題

1. GPS の雑音と加速度雑音の両方を真値の 2 倍と誤って仮定すると、推定値はどうなるか？

<details><summary>解答</summary>

式 (6) の $\Lambda$ は比率なので変わらない。ゲインも推定値も変化しない。代わりに $P$ が 4 倍になり、NEES は 1/4 になる。

</details>

2. NEES の平均がちょうど 2 であれば、フィルタは正確だと言えるか？

<details><summary>解答</summary>

言えない。正直であるという意味にすぎない。誤差が大きくても、大きいと正直に報告すれば NEES は 2 になる。精度は RMSE で別途確認する必要がある。

</details>

## 参考文献

**論文**

1. R. E. Kalman, [A New Approach to Linear Filtering and Prediction Problems](https://doi.org/10.1115/1.3662552), Journal of Basic Engineering, 1960<br>Kalman filter の原論文。
2. Y. Bar-Shalom, X.-R. Li, T. Kirubarajan, [Estimation with Applications to Tracking and Navigation](https://doi.org/10.1002/0471221279), Wiley, 2001<br>定常ゲインおよび NEES・NIS 検定の標準的な参考書。
3. Z. Chen, C. Heckman, S. Julier, N. Ahmed, [Weak in the NEES?: Auto-Tuning Kalman Filters with Bayesian Optimization](https://doi.org/10.23919/ICIF.2018.8454982), FUSION, 2018 ([公開プレプリント](https://arxiv.org/abs/1807.08855))<br>誤って設定された雑音を NEES で見つけて修正する手法。

**さらに学ぶ**

- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python): 直感から積み上げていくカルマンフィルタの解説書
