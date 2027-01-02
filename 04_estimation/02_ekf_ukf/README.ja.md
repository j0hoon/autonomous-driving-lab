<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# EKF と UKF

> **一言で言うと**：非線形モデルに対して、EKF は接線で置き換え、UKF は代表的な数点をそのまま通してみる。
>
> **正式名称**：EKF = Extended Kalman Filter（拡張カルマンフィルタ） · UKF = Unscented Kalman Filter（アンセンテッドカルマンフィルタ）
>
> **略語**：NEES（Normalized Estimation Error Squared、正規化推定誤差二乗） · ESKF（Error-State Kalman Filter、誤差状態カルマンフィルタ） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[Kalman Filter](../01_kalman_filter/README.ja.md)、[Kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` の後、`python 04_estimation/02_ekf_ukf/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/ekf_ukf/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/04_estimation/02_ekf_ukf/README.md)

![非線形変換](../../assets/figures/unscented_transform.svg)

## 1. 直感

車両の運動には $\cos\theta$ が含まれ、ランドマークまでの距離には平方根が含まれる。正規分布をこのような関数に通すとバナナのように曲がり、もはや正規分布ではなくなる。

ここには2つの妥協策がある。**EKF** は現在の推定値で接線を引き、その直線が真の関数であるかのように計算する。**UKF** は分布を代表する点をいくつか選び、真の関数に通したあとで出力点群の平均と共分散を測る。

核心となる問いはこれである。**接線で十分な場合と不十分な場合は、何によって分かれるのか？**

![動く例](results/animation.gif)

同じ誤った位置から出発する。灰色が実際の車両である。EKF は数 m ずれているときでも確信してしまい、NEES が大きく跳ね上がる。

## 2. 問題設定

- **入力**：速度および操舵角指令、既知位置のランドマークまでの距離と方位角
- **出力**：車両姿勢 $(x, y, \theta)$ の推定値と共分散
- **仮定**：雑音は正規分布に従い、どのランドマークを観測しているかは既知である

| 記号 | 意味 |
| --- | --- |
| $f, h$ | 非線形運動モデルと観測モデル |
| $F, H$ | $f$ と $h$ を推定値で微分したヤコビ行列 |
| $\mathcal{X}_i, W_i$ | $i$ 番目のシグマポイントと重み |
| $n, \kappa$ | 状態の次元、点の広がり具合を決めるパラメータ |
| $r$ | ランドマークまでの距離 |
| $\sigma_p$ | 車両位置の標準偏差 |
| $\sigma_r, \sigma_b$ | 距離雑音（0.3 m）、方位角雑音（ $2^\circ$） |

## 3. 数式の導出

**ステップ 1. モデルを書く。** 運動は自転車モデル（bicycle model）であり、観測はランドマーク $(m_x, m_y)$ までの距離と方位角である。

$$
h(x) = \begin{bmatrix} \sqrt{(m_x - x)^2 + (m_y - y)^2} \\
\text{atan2}(m_y - y, m_x - x) - \theta \end{bmatrix} \qquad (1)
$$

**ステップ 2. EKF：接線で置き換える。** $\Delta x = m_x - x$、 $\Delta y = m_y - y$ とおくと、

$$
H = \begin{bmatrix} -\Delta x/r & -\Delta y/r & 0 \\
\Delta y/r^2 & -\Delta x/r^2 & -1 \end{bmatrix} \qquad (2)
$$

平均は真の関数 $f, h$ で計算し、共分散とゲインにのみ $F$ と $H$ を使う。残りはカルマンフィルタと同じである。

**ステップ 3. UKF：代表点を選ぶ。** 平均と、共分散の平方根に沿って両側に広げた $2n$ 個の点である。

$$
\mathcal{X}_0 = \hat{x}, \qquad \mathcal{X}_{\pm i} = \hat{x} \pm \left(\sqrt{(n + \kappa)P}\right)_i, \qquad W_0 = \frac{\kappa}{n + \kappa}, \qquad W_i = \frac{1}{2(n + \kappa)} \qquad (3)
$$

これらの点の重み付き平均と共分散は厳密に $\hat{x}$ と $P$ に一致する。

**ステップ 4. 変換に通して測り直す。** すべての点を $h$ に通し、結果の平均 $\bar{z}$、共分散 $S$、状態との相互共分散 $C$ を求める。

$$
K = CS^{-1}, \qquad \hat{x}^+ = \hat{x} + K(z - \bar{z}), \qquad P^+ = P - KSK^T \qquad (4)
$$

微分は必要ない。

## 4. 解析と予測

**1回の変換の誤差。** 距離 $r$、方位角の標準偏差 $\sigma$ のとき、 $r\cos\theta$ の平均は厳密に求められる。

$$
E[r\cos\theta] = r e^{-\sigma^2/2} \approx r\left(1 - \frac{\sigma^2}{2} + \frac{\sigma^4}{8}\right) \qquad (5)
$$

EKF の答えは $\sigma$ に関係なく $r$ である。UKF で $n + \kappa = 3$ とおくと $r(2 + \cos(\sqrt{3}\sigma))/3$ となり、展開すると式 (5) の3項すべてと一致する。

**接線が破綻する境界。** 位置に $\sigma_p$ だけの不確かさがあるとき、接線が切り捨てた2次項の大きさは距離で $\sigma_p^2/2r$、方位角で $(\sigma_p/r)^2$ 程度になる。これがセンサ雑音より大きくなると、フィルタは存在しない情報を得たと信じ込む。したがって安全な範囲は

$$
\sigma_p < \sqrt{2r\sigma_r}, \qquad \sigma_p < r\sqrt{\sigma_b} \qquad (6)
$$

である。方位角 $\theta$ は式 (1) にそのまま足されるだけなので、この条件には現れない。

> **予測**
> 1. 方位角に $30^\circ$ の不確かさがあると、EKF の平均は 15% ずれるが、UKF は 0.1% もずれない。
> 2. 最初のランドマークまで 25 m あるため、EKF は初期位置誤差が約 3.9 m を超えると過信し始める。
> 3. 位置を 0.1 m まで把握していても、ランドマークの 0.5 m 以内を通過すると EKF は再び過信する。

## 5. 実装

[filters.py](filters.py) に両方のフィルタがある。UKF の更新は次の通りである。

```python
points, weights = sigma_points(x, P)                                # 式 (3)
offsets = measure(points, landmark) - center
offsets[:, 1] = wrap_angle(offsets[:, 1])
mean = weights @ offsets
spread = offsets - mean
S = (weights * spread.T) @ spread + R
cross = (weights * (points - x).T) @ spread                         # 式 (4) の C
```

角度をそのまま平均してはいけない。 $179^\circ$ と $-179^\circ$ の平均が $0^\circ$ になってしまう。そのため基準観測 `center` との差を先に折り返してから平均を取っている。

## 6. 実験

**条件**：3 m/s で 30 秒走行、ランドマーク 3 個を 0.1 秒ごとに1つずつ交互に観測、初期方位角標準偏差 $30^\circ$、100 回試行。全表は [results/tables.md](results/tables.md) にある。

### 6.1 1回の変換

![変換](results/transform.png)

| 方位角標準偏差 [deg] | 厳密平均 [m] | EKF [m] | UKF [m] |
| ---: | ---: | ---: | ---: |
| 5 | 19.924 | 20.000 | 19.924 |
| 10 | 19.698 | 20.000 | 19.698 |
| 30 | 17.438 | 20.000 | 17.441 |
| 60 | 11.558 | 20.000 | 11.729 |

予測 1 の通りである。

### 6.2 走行中の一貫性

![NEES](results/nees.png)

NEES が 3 であれば一貫しており、中央値では 2.37 となる。

| 初期位置標準偏差 [m] | EKF：最初の 2 秒中央値 | EKF：平均 | UKF：最初の 2 秒中央値 | UKF：平均 |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 2.22 | 2.8 | 2.22 | 2.7 |
| 2 | 2.23 | 2.8 | 2.22 | 2.8 |
| 5 | 2.53 | 5.7 | 2.20 | 3.3 |
| 10 | 4.52 | 79.9 | 2.27 | 4.5 |
| 20 | 29.01 | 6900.8 | 2.55 | 64.5 |

予測 2 の通りである。EKF の平均は 2 m と 5 m の間で大きくなり始めており、式 (6) の境界は 3.9 m である。UKF も 20 m では破綻する。7 点で代表するには分布が曲がりすぎているためである。

**24 秒での急激な跳ね上がり。** 図で EKF の NEES は 24 秒に突然 78 まで跳ね上がる。雑音がなければ車両が 3 番目のランドマークから 0.29 m 離れた地点を通過する瞬間である。位置を 0.1 m まで把握していたにもかかわらず、 $\sigma_p/r$ が大きくなり接線が破綻した。予測 3 の通りである。UKF は同じ瞬間にほとんど揺らがなかった。

この現象は平均にのみ現れ、中央値には現れない。100 回のうち数回だけ大きく外れるためである。このような失敗は数回の試験走行だけでは見つけにくい。

### 6.3 それでは常に UKF を使うべきか

最後の 5 秒間の位置誤差の中央値は、どちらのフィルタも 0.098 m で同じである。計算時間は EKF が 0.11 ms、UKF が 0.18 ms である。式 (6) を満たす範囲では、UKF を使っても得られるものはない。

**まとめ**：接線で十分かどうかは、非線形関数の形ではなく**不確かさが曲率に比べてどれだけ大きいか**で決まる。

## 7. 限界

- **どちらも単峰性である**：あり得る位置が2箇所ある場合、その中間を答えとして出す。[Particle Filter](../03_particle_filter/README.ja.md) が必要になる。
- **方位角を普通の数のように扱う**：3次元姿勢ではこの方法は通用しない。[ESKF](../04_eskf/README.ja.md) がこれを解決する。
- **過信は自然には治らない**：EKF は一度共分散を小さくしすぎると新しい観測を無視する。10 m の実験では正常に戻るのに 10 秒かかった。

## 8. 確認問題

1. ランドマークが 200 m 離れているとき、EKF が耐えられる初期位置誤差はいくらか？

<details><summary>解答</summary>

式 (6) より、距離条件は $\sqrt{2 \times 200 \times 0.3} \approx 11$ m、方位角条件は $200\sqrt{0.035} \approx 37$ m である。小さい方の 11 m が限界となる。遠いほど接線がよく合う。

</details>

2. 距離センサを 10 倍高精度なものに交換すると、EKF はより安全になるか？

<details><summary>解答</summary>

ならない。 $\sigma_r$ が小さくなると、式 (6) の限界も $\sqrt{10}$ 分の 1 に狭まる。高精度なセンサほど、線形化誤差を雑音で覆い隠せなくなる。

</details>

## 参考文献

**論文**

1. G. L. Smith, S. F. Schmidt, L. A. McGee, [Application of Statistical Filter Theory to the Optimal Estimation of Position and Velocity on Board a Circumlunar Vehicle](https://ntrs.nasa.gov/citations/19620006857), NASA TR R-135, 1962<br>月探査航法から生まれた EKF の初期原典。
2. S. J. Julier, J. K. Uhlmann, [New Extension of the Kalman Filter to Nonlinear Systems](https://doi.org/10.1117/12.280797), SPIE Proceedings 3068, 1997<br>接線の代わりに代表点を用いる UKF の初期原典。
3. S. J. Julier, J. K. Uhlmann, [Unscented Filtering and Nonlinear Estimation](https://doi.org/10.1109/JPROC.2003.823141), Proceedings of the IEEE, 2004<br>極座標変換を例に接線のバイアスを説明している。6.1 節と直接つながる。

**さらに学ぶには**

- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) の Localization サンプル
