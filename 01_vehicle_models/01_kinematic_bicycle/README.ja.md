<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Kinematic Bicycle Model

> **一行要約**：タイヤが横滑りしないと仮定し、車速と操舵角だけから車両の動きを計算する。
>
> **略語**：RK4（4次 Runge-Kutta 法、考案者 2 人の名前に由来する数値積分法） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：なし · **実行**：リポジトリルートで `pip install -e .` の後、`python 01_vehicle_models/01_kinematic_bicycle/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/kinematic_bicycle/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/01_vehicle_models/01_kinematic_bicycle/README.md)

![Kinematic bicycle model](../../assets/figures/kinematic_bicycle.svg)

## 1. 直観

自転車にゆっくり乗るときのことを思い浮かべてみよう。ハンドルを少し切れば大きく回り、大きく切れば小さく回る。車重やタイヤの特性を知る必要はない。車輪は自分が向いた方向にしか転がらないからである。

自動車も左右の車輪を 1 つにまとめれば自転車と同じになる。このリポジトリのすべての制御実験はこのモデルの上で動作する。だからこそ最初に確認すべきことがある。**シミュレーションの誤差は制御器によるものか、計算手法によるものか？**

![動くサンプル](results/animation.gif)

同じモデル、同じ時間刻みである。オイラー法は円の外側へ押し出され、中点法は円周上に留まる。

## 2. 問題設定

- **入力**：加速度 $a$、操舵指令 $u$
- **出力**：位置 $(x, y)$、方位角 $\theta$、車速 $v$、実操舵角 $\delta$ の変化
- **仮定**：タイヤが横滑りせず、路面は平坦であり、左右の車輪を 1 本にまとめられる

| 記号 | 意味 |
| --- | --- |
| $(x, y)$ | 後輪軸中心の位置 |
| $L$ | ホイールベース（2.7 m） |
| $R$ | 旋回半径 |
| $\omega$ | 車両の角速度（ヨーレート） $\dot{\theta}$ |
| $\tau$ | 操舵アクチュエータの時定数（0.2 s） |
| $\dot{\delta}_{max}$ | 操舵角速度の上限（60 deg/s） |
| $\Delta t$ | 積分刻み幅 |

## 3. 数式の導出

**ステップ 1. 後輪は車両の向いている方向にしか進まない。** 横滑りしないため、速度の向きがそのまま $\theta$ になる。

$$
\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta \qquad (1)
$$

**ステップ 2. 旋回中心を求める。** 各車輪は自身の進行方向と垂直な直線上の点を中心にして回転する。前後輪の垂線が交わる点が旋回中心であり、2 つの車輪と旋回中心は直角三角形をなす。

$$
\tan\delta = \frac{L}{R} \qquad (2)
$$

**ステップ 3. ヨーレートを求める。** 半径 $R$ の円を速度 $v$ で回るときの回転速度は $v/R$ である。

$$
\dot{\theta} = \frac{v}{R} = \frac{v}{L}\tan\delta, \qquad \dot{v} = a \qquad (3)
$$

**ステップ 4. 操舵遅れを加える。** 実際のステアリングは指令に即座には追従できず、回転速度にも上限がある。

$$
\dot{\delta} = \text{clip}\left(\frac{u - \delta}{\tau}, -\dot{\delta}_{max}, \dot{\delta}_{max}\right) \qquad (4)
$$

## 4. 解析と予測

コンピュータは式 (1) と (3) を短い時間 $\Delta t$ ごとに区切って計算する。半径 $R$ の円を回る際に生じる誤差はあらかじめ求められる。

**オイラー法**は区間の**開始時点**の向きで $\Delta t$ のあいだ直進する。実際の移動方向は開始と終了の中間であるため、毎回 $\omega\Delta t/2$ だけ向きがずれる。その結果、円全体が出発点を中心としてその角度だけ回転する。出発点から最も遠い点までの距離は $2R$ なので、

$$
E_{Euler} = 2R \cdot \frac{\omega\Delta t}{2} = v\Delta t \qquad (5)
$$

**中点法**は区間の中間における向きを用いる。向きは正しいが、円弧の長さのまま直進するため弦よりもわずかに長くなる。その比率は $1 + (\omega\Delta t)^2/24$ である。

$$
E_{mid} = 2R \cdot \frac{(\omega\Delta t)^2}{24} \qquad (6)
$$

**操舵遅れ**は、式 (4) において指令との差が $\tau\dot{\delta}_{max}$ を超えると角速度上限に引っかかる。ここでは 0.2 s × 60 deg/s = 12 deg となる。

> **予測**
> 1. オイラー法の誤差は $\Delta t$ に、中点法の誤差は $\Delta t^2$ に比例し、その値は式 (5)、(6) に一致する。
> 2. 12 deg 以下の指令は大きさによらず 0.2 s で 63% に到達し、それより大きい指令はさらに時間がかかる。

## 5. 実装

積分手法は [integrators.py](integrators.py) にある。オイラー法と中点法は 1 行の違いしかない。

```python
# オイラー法
return pose + dt * derivative(pose, v, steer, wheelbase)

# 中点法：半歩進んで向きを確認し、最初からもう一度 1 歩進む
half = pose + 0.5 * dt * derivative(pose, v, steer, wheelbase)
return pose + dt * derivative(half, v, steer, wheelbase)
```

制御の章で使う共通車両モデルは [adlab/vehicle.py](../../adlab/vehicle.py) にある。式 (4) を含み、位置と方位角は中点法と同じ方式で積分する。

## 6. 実験

全一覧表は [results/tables.md](results/tables.md) にある。

### 6.1 積分手法が作る誤差

![積分誤差](results/integration.png)

**条件**：R = 25 m、v = 10 m/s、1 周する間の最大位置誤差

| $\Delta t$ [s] | オイラー法 予測 / 実測 [m] | 中点法 予測 / 実測 [m] | RK4 実測 [m] |
| ---: | ---: | ---: | ---: |
| 0.005 | 0.050 / 0.050 | 8.3e-06 / 8.3e-06 | 1.5e-11 |
| 0.05 | 0.500 / 0.500 | 8.3e-04 / 8.3e-04 | 2.8e-09 |
| 0.5 | 5.000 / 5.001 | 8.3e-02 / 8.3e-02 | 2.8e-05 |

予測 1 が正しい。左図を見ると、オイラー法の軌跡は拡大したのではなく**回転した**ことが分かる。

この違いは実際に問題を引き起こした。制御の章の実験は当初オイラー法で回していたが、カーブで測定した定常誤差が理論予測と少しずつずれ続けていた。原因は制御器ではなく積分によるバイアスだった。中点法に切り替えた後、すべての結果を測定し直した。

RK4 ははるかに高精度だが、共通モデルには採用しなかった。0.005 s 刻みの中点法でも誤差はすでに 0.01 mm 程度であり、制御誤差に比べれば無視できるからである。

### 6.2 操舵アクチュエータ

![操舵応答](results/steering.png)

指令値をステップ状に変化させ、実操舵角が指令値の 63% に達するまでの時間を計測した。

| 操舵指令 [deg] | 予測 [s] | 実測 [s] |
| ---: | ---: | ---: |
| 5 | 0.200 | 0.200 |
| 12 | 0.200 | 0.200 |
| 30 | 0.317 | 0.317 |

予測 2 が正しい。指令が大きくなるとアクチュエータの応答が遅くなる。制御の章において大きな初期誤差が制御器を不安定にする原因がこれである。

**まとめ**：予測と実験が食い違うときは、制御器を疑う前にシミュレータを確認する。真値が分かっている円を 1 周走らせるだけで十分である。

## 7. 限界

- **高速になると誤る**：車速が上がるとタイヤが横滑りし、式 (2) の幾何学が成り立たなくなる。いつから、どれだけ外れるかは [Dynamic Bicycle Model](../02_dynamic_bicycle/README.ja.md) で確認する。
- **摩擦を知らない**：このモデルではどれだけ高速で急カーブを曲がっても車が滑らない。
- **左右の車輪がない**：実際の車両では内側の前輪が外側より大きく切れる。狭い駐車場などではこの差を考慮する必要がある。

## 8. 確認問題

1. この車両の操舵角限界は 35 deg である。最小旋回半径はいくらか？

<details><summary>解答</summary>

式 (2) より $R = L/\tan\delta = 2.7/\tan 35^\circ \approx 3.9$ m である。これは後輪軸中心の半径であるため、車体の外側コーナーはより大きな円を描く。

</details>

2. オイラー法で直線道路を走行したときの誤差はいくらか？

<details><summary>解答</summary>

0 である。 $\omega = 0$ のとき、区間の開始時点と中間時点の向きは同じになる。そのため直線だけでテストしても積分手法の問題には気づけない。

</details>

## 参考文献

**論文**

1. R. Rajamani, [Vehicle Dynamics and Control, 2nd ed.](https://doi.org/10.1007/978-1-4614-1433-9), Springer, 2012<br>モデルの標準的な導出と横滑りなしの仮定。
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>両モデルの予測誤差と離散化周期の影響。
3. P. Polack, F. Altché, B. d'Andréa-Novel, A. de La Fortelle, [The Kinematic Bicycle Model: A Consistent Model for Planning Feasible Trajectories for Autonomous Vehicles?](https://doi.org/10.1109/IVS.2017.7995816), IEEE Intelligent Vehicles Symposium, 2017 ([無料公開版](https://polytechnique.hal.science/hal-01520869))<br>横加速度がいくつまでならこのモデルを信頼できるか。

**参考リンク**

- [chhRobotics](https://github.com/CHH3213/chhRobotics) の車両モデル解説
