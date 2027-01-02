<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# ESKF

> **一言まとめ**：姿勢は回転行列のまま積分し、Kalman filter はその横の小さな誤差だけを推定する。
>
> **名称の由来**：ESKF = Error-State Kalman Filter、誤差状態カルマンフィルタ
>
> **略語**：IMU（Inertial Measurement Unit、慣性計測装置） · GPS（Global Positioning System、全地球測位システム） · NEES（Normalized Estimation Error Squared、正規化推定誤差二乗） · RMSE（Root Mean Square Error、二乗平均平方根誤差） · LiDAR（Light Detection and Ranging、レーザー距離センサ） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[Kalman Filter](../01_kalman_filter/README.ja.md)、[EKF と UKF](../02_ekf_ukf/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` を実行後、`python 04_estimation/04_eskf/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/eskf/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/04_estimation/04_eskf/README.md)

![ESKF の流れ](../../assets/figures/eskf_loop.svg)

## 1. 直感

IMU は 1 秒間に 100 回、加速度と角速度を教えてくれる。滑らかだが、積分するほどずれていく。GPS は 1 秒間に 1 回しか来ず、毎回 1 m ほど跳ねるが、大きくずれ続けることはない。互いの弱点を補い合う。

問題は 3 次元の姿勢である。回転行列は 9 個の数字からなるが自由度は 3 しかないため、足したり平均したりするともはや回転ではなくなる。Error-State Kalman Filter（ESKF）は姿勢を直接推定しない。IMU で積分した姿勢を基準に置き、**基準からどれだけずれているか**だけを推定する。誤差は小さいため、3 要素の普通のベクトルとして扱える。

GPS は位置しか与えない。核心の問いはこれである。**位置だけを測っているのに、方位角とセンサバイアスはどうやって分かり、いつ分からなくなるのか？**

![動きの例](results/animation.gif)

60 秒で GPS が途絶える。誤差が大きくなるのに合わせて、フィルタが想定している不確かさ（円と破線）も一緒に大きくなる。

## 2. 問題設定

- **入力**：IMU の加速度と角速度（100 Hz）、GPS 位置（1 Hz）
- **出力**：位置、速度、姿勢、両センサのバイアスと 15 次元の誤差共分散
- **仮定**：重力の向きと大きさが既知であり、GPS アンテナは IMU と同じ位置にある

| 記号 | 意味 |
| --- | --- |
| $p, v, R$ | 基準位置、速度、姿勢（車両 $\to$ 世界） |
| $b_a, b_g$ | 加速度計とジャイロのバイアス |
| $\delta x$ | 誤差 $(\delta p, \delta v, \delta\theta, \delta b_a, \delta b_g)$ |
| $a_m, \omega_m$ | IMU が計測した加速度と角速度 |
| $[a]_\times$ | $[a]_\times b = a \times b$ となる行列 |
| $\mathbf{g}, g$ | 下向きの重力ベクトルとその大きさ（9.81 m/s²） |
| $T$ | IMU の時間間隔（0.01 s） |

## 3. 数式導出

**ステップ 1. 基準を積分する。** 加速度計は重力に抗う力まで計測するため、世界座標系へ回転させてから重力を加える。

$$
\dot{p} = v, \qquad \dot{v} = R(a_m - b_a) + \mathbf{g}, \qquad \dot{R} = R[\omega_m - b_g]_\times \qquad (1)
$$

**ステップ 2. 誤差を定義する。** 姿勢の誤差だけは加算ではなく乗算で表す。

$$
R_{true} = R \exp([\delta\theta]_\times) \approx R(I + [\delta\theta]_\times) \qquad (2)
$$

**ステップ 3. 誤差の動きを求める。** 式 (2) を式 (1) に代入し、外積の順序を入れ替えると符号が反転する性質 $\delta\theta \times a = -a \times \delta\theta$ を用いる。誤差同士の積は切り捨てる。 $a = a_m - b_a$、 $\omega = \omega_m - b_g$ と置くと

$$
\dot{\delta p} = \delta v, \qquad \dot{\delta v} = -R[a]_\times \delta\theta - R \delta b_a, \qquad \dot{\delta\theta} = -[\omega]_\times \delta\theta - \delta b_g \qquad (3)
$$

となる。誤差に対して線形であるため、共分散は Kalman filter の予測式で計算できる。

**ステップ 4. GPS で補正して注入する。** 観測は位置誤差のみを見る。得られた $\delta x$ を基準に反映し、誤差は 0 に戻す。姿勢は乗算し、残りは加算する。

$$
\delta x = K(z - p), \qquad R \leftarrow R \exp([\delta\theta]_\times) \qquad (4)
$$

基準が変わったため、姿勢誤差の共分散も $I - [\delta\theta]_\times/2$ で移し替える。

## 4. 分析と予測

**IMU だけでどこまでいくか。** 式 (3) を積分する。傾き誤差 $\alpha$ は重力の一部を加速度と見誤らせ、ジャイロバイアスはその傾きを増やし続ける。

$$
e_{tilt} = \frac{g\alpha t^2}{2}, \qquad e_{accel} = \frac{b_a t^2}{2}, \qquad e_{gyro} = \frac{g b_g t^3}{6} \qquad (5)
$$

**何が観測できるか。** 加速度計が計測する力は、水平加速度と重力に抗う鉛直成分に分かれる。鉛直軸まわりに $\delta\psi$ だけ方位を見誤ると、水平成分だけが誤った向きに回転する。このとき生じる速度誤差の変化率は

$$
|\dot{\delta v}| = a_h |\delta\psi| \qquad (6)
$$

である。 $a_h$ は水平加速度である。等速直進なら 0 であるため、方位角がずれていても位置には何の痕跡も残らない。

傾きは重力によって常に痕跡を残すが、加速度バイアスもまったく同じ痕跡を残す。直進だけでは両者の和しか分からないため、傾き誤差はバイアスの初期不確かさに相当する $0.05/9.81$ rad、すなわち $0.29^\circ$ 付近にとどまる。

> **予測**
> 1. 60 秒間 GPS がないと、0.01 deg/s のジャイロバイアスだけで 62 m ずれる。
> 2. 等速直進では方位角誤差が減らずジャイロバイアスによって増大し、傾き誤差は $0.29^\circ$ 付近で止まる。S 字走行をすれば両方とも小さくなる。
> 3. 方位角が分からなくても、フィルタは分からないことを正確に申告する。NEES の平均は 15 である。

## 5. 実装

[eskf.py](eskf.py) において式 (3) を離散化した部分である。

```python
F = np.eye(15)
F[P, V] = dt * np.eye(3)
F[V, TH] = -self.R @ skew(a) * dt
F[V, BA] = -self.R * dt
F[TH, TH] = turn.T
F[TH, BG] = -dt * np.eye(3)
```

`P`、`V`、`TH`、`BA`、`BG` は 15 次元ベクトルの 3 要素ずつを指す `slice` である。数式のブロックとコードの行が 1 対 1 に対応している。

符号を間違えやすいため、検証できるように実験を組んだ。IMU の値は離散積分で真の軌道が厳密に再現されるように作ってある。そのため雑音を切れば残る誤差はすべて意図的に加えた誤差の結果となり、式 (5) と直接比較できる。

## 6. 実験

**条件**：10 m/s、GPS 雑音 1 m。初期標準偏差は位置 1 m、速度 0.5 m/s、姿勢 $3^\circ$、加速度バイアス 0.05 m/s²、ジャイロバイアス 0.1 deg/s である。6.1 は雑音なしで 1 回、残りは 60 回実行した。全表は [results/tables.md](results/tables.md) にある。

### 6.1 IMU だけで走る

![ドリフト](results/drift.png)

誤差を 1 つずつ有効にした。セルの値は 予測 / 実測 である。

| 誤差の原因 | 10 秒 [m] | 30 秒 [m] | 60 秒 [m] |
| --- | ---: | ---: | ---: |
| 傾き 0.1 deg | 0.86 / 0.86 | 7.70 / 7.70 | 30.82 / 30.82 |
| 加速度バイアス 0.01 m/s² | 0.50 / 0.50 | 4.50 / 4.50 | 18.00 / 18.00 |
| ジャイロバイアス 0.01 deg/s | 0.29 / 0.28 | 7.70 / 7.70 | 61.64 / 61.62 |

予測 1 が正しい。この大きさでは 30 秒まで傾きが、それ以降はジャイロバイアスが最大の原因となる。

### 6.2 直進すると方位が分からない

![可観測性](results/observability.png)

60 秒走行の最後の 10 秒間である。

| 走行 | 位置 RMSE（軸別）[m] | 方位角 RMSE [deg] | フィルタが想定する誤差 [deg] | 傾き RMSE [deg] | NEES（10 秒以降） |
| --- | ---: | ---: | ---: | ---: | ---: |
| 等速直進 | 0.50 | 6.11 | 6.07 | 0.283 | 16.3 |
| S 字 | 0.52 | 1.18 | 1.18 | 0.173 | 16.3 |

予測 2 が正しい。直進では方位角誤差が $3^\circ$ 付近から始まって $6^\circ$ を超え、傾き誤差は $0.283^\circ$ であった。それにもかかわらず、**2 つの走行で位置誤差はほぼ同じである。** 位置だけを見てフィルタがうまく動いていると判断すると、方位角が $6^\circ$ ずれていることを見逃す。

予測 3 は半分だけ正しい。方位角については分からない分だけ分からないと申告している。しかし NEES は 15 ではなく 16.3 である。40 秒の S 字を 80 回走らせた別の試験でも $16.4 \pm 0.6$ であり、偶然とは考えにくい。式 (2) と (3) で切り捨てた 2 次の項によってわずかに過信している疑いがあるが、切り分けて確認はしていない。

### 6.3 GPS が途絶えると

S 字で 60 秒走ったあと GPS を切った。

| 途絶時間 [s] | 水平位置 RMSE [m] | フィルタが想定する誤差 [m] |
| ---: | ---: | ---: |
| 0 | 0.70 | 0.79 |
| 5 | 1.62 | 1.73 |
| 10 | 3.18 | 3.21 |
| 30 | 18.02 | 17.53 |
| 60 | 83.91 | 82.87 |

フィルタは 60 秒後でも自身の誤差の大きさを約 1% 差で言い当てた。この条件では、誤差はわずか 5 秒で車線幅 3.5 m の半分に近づく。トンネルを抜けるには車輪速や LiDAR のような別のセンサが必要である。

**まとめ**：ESKF で何が分かるかは、センサだけでなく**車がどう動いたか**で決まる。

## 7. 限界

- **初期姿勢がある程度合っている必要がある**：誤差が小さいという仮定の上に成り立っている。向きがまったく分からない場合は、まず [Particle Filter](../03_particle_filter/README.ja.md) のように広く探索する手法が必要である。
- **外れ値を除外しない**：建物に反射した GPS が入ると引っ張られる。実際には観測と予測の差が共分散に対して大きすぎる場合に棄却する。
- **実験が理想的である**：センサの時間遅れ、アンテナと IMU 間の距離、車体の振動が含まれていない。

## 8. 確認問題

1. 直線道路で車線変更せずに方位角を知るにはどうすればよいか？

<details><summary>答え</summary>

加速するかブレーキを踏めばよい。式 (6) の $a_h$ は水平加速度であればよいので、前後方向の加減速でも成り立つ。旋回だけが情報を与えるわけではない。

</details>

2. ジャイロをバイアスが 10 分の 1 のものに替えると、GPS なしで耐えられる時間は 10 倍になるか？ジャイロバイアスだけがあると仮定する。

<details><summary>答え</summary>

ならない。式 (5) で誤差は $t^3$ に比例するため、同じ誤差に達する時間は $10^{1/3} \approx 2.2$ 倍になる。

</details>

## 参考文献

**論文**

1. S. I. Roumeliotis, G. S. Sukhatme, G. A. Bekey, [Circumventing Dynamic Modeling: Evaluation of the Error-State Kalman Filter Applied to Mobile Robot Localization](https://doi.org/10.1109/ROBOT.1999.772597), ICRA, 1999<br>慣性センサで状態を進め誤差だけを推定する理由を示した、ロボティクス分野の代表論文。
2. S. Hong, M. H. Lee, H.-H. Chun, S.-H. Kwon, J. L. Speyer, [Observability of Error States in GPS/INS Integration](https://doi.org/10.1109/TVT.2004.841540), IEEE Transactions on Vehicular Technology, 2005<br>車の動きによってどの誤差が観測可能になるかを論じた論文。6.2 節と直結する。
3. J. Solà, [Quaternion Kinematics for the Error-State Kalman Filter](https://arxiv.org/abs/1711.02508), arXiv, 2017<br>すべての式を最初から導出するチュートリアル。

**関連資料**

- [SLAM in Autonomous Driving](https://github.com/gaoxiang12/slam_in_autonomous_driving)：ESKF と LiDAR SLAM の書籍の C++ コード
