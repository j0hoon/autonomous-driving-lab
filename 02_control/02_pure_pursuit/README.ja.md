<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Pure Pursuit

> **一言要約**：経路上の前方に目標点を設定し、その点を通る円弧に沿うように操舵する。
>
> **名称の由来**：Pure Pursuit = 純粋追跡。前方の目標点をそのまま追いかけるという意味。
>
> **略語**：RMS（Root Mean Square、二乗平均平方根）· MPC（Model Predictive Control、モデル予測制御） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[キネマティック自転車モデル](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` を実行後、`python 02_control/02_pure_pursuit/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/pure_pursuit/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/02_control/02_pure_pursuit/README.md)

![Pure Pursuit の幾何学](../../assets/figures/pure_pursuit_geometry.svg)

## 1. 直感

車を運転するとき、私たちはタイヤのすぐ前ではなく少し先を見ながらハンドルを切る。Pure Pursuit も同じだ。距離 $l_d$ だけ先にある経路上の点を目標点として選び、現在位置から目標点まで滑らかにつながる円弧を描く。

- 近くを見ると経路へ素早く戻るが、ハンドルがふらつく。
- 遠くを見ると滑らかだが、コーナーをショートカット（インカット）する。

![前方注視距離による走行の違い](results/animation.gif)

10 m/s で同じ S 字路を走行した実時間の記録である。オレンジの点が目標点、オレンジの線が追従すべき円弧だ。

このテーマの核心となる問いは一つだ。**どれだけ先を見るべきか？**

## 2. 問題設定

- **入力**：車両状態 $(x, y, \theta)$、基準経路
- **出力**：舵角 $\delta$
- **仮定**：タイヤが横滑りしない（[キネマティック自転車モデル](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md)）

| 記号 | 意味 |
| --- | --- |
| $l_d$ | 前方注視距離（lookahead distance） |
| $\alpha$ | 車両の向きと目標点方向のなす角 |
| $R, \kappa$ | 円弧の半径と曲率、 $\kappa = 1/R$ |
| $L$ | ホイールベース |
| $e, \theta_e$ | 横誤差、方位角誤差 |
| $\tau$ | ステアリングアクチュエータの時定数 |

## 3. 数式の導出

**第 1 段階：円弧の半径を求める。** 円弧は後輪軸において車両の向きに接するため、弦 $l_d$ に対する中心角は $2\alpha$ となる。弦の長さの公式より

$$
l_d = 2R \sin\alpha \quad\Rightarrow\quad \kappa = \frac{1}{R} = \frac{2\sin\alpha}{l_d} \qquad (1)
$$

**第 2 段階：曲率を舵角に変換する。** キネマティック自転車モデルでは $\tan\delta = L\kappa$ であるため、

$$
\delta = \arctan\left(\frac{2L\sin\alpha}{l_d}\right) \qquad (2)
$$

これが Pure Pursuit のすべてである。

## 4. 分析と予測

直線道路で誤差が小さいと仮定すると $\alpha \approx -\theta_e - e/l_d$ となる。式 (1) に代入すると

$$
\dot{e} = v\theta_e, \qquad \dot{\theta}_e = v\kappa = -\frac{2v}{l_d}\theta_e - \frac{2v}{l_d^2}e
$$

2 つの式をまとめると 2 次系になる。

$$
\ddot{e} + \frac{2v}{l_d}\dot{e} + \frac{2v^2}{l_d^2}e = 0, \qquad \omega_n = \frac{\sqrt{2} v}{l_d}, \quad \zeta = \frac{1}{\sqrt{2}} \qquad (3)
$$

減衰比は $l_d$ によらず常に 0.707 である。すなわち、**理想的な車両ではどれだけ近くを見ても不安定にならない。** では、実際にはなぜハンドルが振動するのだろうか？

答えは操舵遅れである。舵角が指令に対して時定数 $\tau$ で追従すると、特性方程式は 3 次になる。

$$
\tau s^3 + s^2 + \frac{2v}{l_d}s + \frac{2v^2}{l_d^2} = 0
$$

Routh の安定判別法を適用すると、安定条件は次のようになる。

$$
l_d > \tau v \qquad (4)
$$

制御指令は制御周期 $T_c$ のあいだ保持されるため、平均 $T_c/2$ の遅れが加わる。これを含めた安定境界は閉じた式で表せないが数値的に求めることができ、 $\tau = 0.2$ s、 $T_c = 0.05$ s では $l_d > 0.27v$ となる。

> **予測**
> 1. 安定境界は速度に比例する。
> 2. その傾きは $\tau = 0.2$ ではなく、制御周期を含めた $0.27$ である。
> 3. $l_d$ を大きくすると安定する代わりに、追従誤差が大きくなる。

## 5. 実装

核心は [pure_pursuit.py](pure_pursuit.py) の 4 行にある。

```python
dx, dy = goal_x - state.x, goal_y - state.y
alpha = np.arctan2(dy, dx) - state.yaw
curvature = 2.0 * np.sin(alpha) / np.hypot(dx, dy)          # 式 (1)
return 0.0, float(np.arctan(self.wheelbase * curvature))    # 式 (2)
```

目標点は、車両に最も近い経路上の点から前方に探索を進め、距離が初めて $l_d$ 以上になる点として選ぶ。最近傍点から探索を始めることで、すでに通過した後方の点を選んでしまうのを防ぐ。

## 6. 実験

**条件**：ホイールベース 2.7 m、 $\tau$ = 0.2 s、制御周期 0.05 s、一定速度。全データは [results/tables.md](results/tables.md) にある。

### 6.1 安定境界

![安定境界](results/stability.png)

左図は 0.5 m ずれた状態から発進した結果である。 $l_d$ = 1.5 m では発散し、操舵速度と舵角の限界によって大きな振動として残る。

| v [m/s] | 予測：操舵遅れのみ [m] | 予測：制御周期を含む [m] | 実測 [m] |
| ---: | ---: | ---: | ---: |
| 5 | 1.00 | 1.35 | 1.31 |
| 10 | 2.00 | 2.70 | 2.61 |
| 15 | 3.00 | 4.06 | 4.01 |
| 20 | 4.00 | 5.41 | 5.31 |

予測 1 と 2 はいずれも正しい。制御周期を含めた予測は実測値と約 4% 以内で一致する。0.05 秒の制御周期を無視すると、必要な距離を約 26% 小さく見積もることになる。

### 6.2 追従性能

![追従性能](results/tracking.png)

v = 10 m/s での結果である。

| シナリオ | $l_d$ [m] | 横誤差 RMS [m] | 横誤差最大 [m] | 操舵速度 RMS [deg/s] |
| --- | ---: | ---: | ---: | ---: |
| 車線変更 | 3 | 0.007 | 0.020 | 1.86 |
| 車線変更 | 5 | 0.007 | 0.021 | 1.19 |
| 車線変更 | 20 | 0.181 | 0.500 | 0.33 |
| S 字路 | 3 | 0.010 | 0.036 | 2.45 |
| S 字路 | 5 | 0.010 | 0.055 | 1.34 |
| S 字路 | 20 | 0.389 | 0.580 | 0.94 |

予測 3 は $l_d$ = 5 m 以上で成り立つ。一方 3 m では 5 m より RMS 誤差が減らず、操舵速度だけが 1.6〜1.8 倍に増えている。安定境界（2.6 m）に近く振動が増えるため、その分の利得が打ち消されるからだ。

**まとめ**：安定境界が速度に比例するため、 $l_d$ も速度に比例して大きくする必要がある。この条件では境界の約 2 倍にあたる $l_d \approx 0.5v$ が良い出発点となる。

## 7. 限界

- **コーナーをショートカットする**：目標点 1 点だけを見て、その間の経路形状を無視する。
- **高速では不正確になる**：タイヤの横滑りを考慮していない。この実験の車両モデルも横滑りしないため、実際の高速走行性能はここでは確認できない。
- **制約を扱えない**：操舵限界や乗り心地を直接扱うことができない。この問題は後の MPC で扱う。

## 8. 確認問題

1. 操舵遅れが $\tau$ = 0.4 s の車両が 20 m/s で走行している。制御周期を無視するとき、 $l_d$ は最小でいくら必要か？

<details><summary>解答</summary>

式 (4) より $l_d > \tau v = 8$ m。制御周期による遅れがある場合はさらに大きくする必要がある。

</details>

2. 式 (3) では $\zeta$ が $l_d$ と無関係であるにもかかわらず、なぜ $l_d$ を大きくすると動きが滑らかになるのか？

<details><summary>解答</summary>

$\omega_n = \sqrt{2}v/l_d$ が小さくなり、応答自体が遅くなるためである。また、応答が遅いほど操舵遅れの影響も小さくなる。

</details>

## 参考文献

**論文**

1. R. C. Coulter, [Implementation of the Pure Pursuit Path Tracking Algorithm](https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/), CMU-RI-TR-92-01, 1992<br>幾何学的導出と前方注視距離の効果を簡潔にまとめた標準的文献。
2. A. Ollero, G. Heredia, [Stability Analysis of Mobile Robot Path Tracking](https://doi.org/10.1109/IROS.1995.525925), IROS, 1995<br>前方注視距離・速度・遅れに対する安定境界を解析しており、6.1 節に直接つながる。
3. S. Macenski, S. Singh, F. Martín, J. Ginés, [Regulated Pure Pursuit for Robot Path Tracking](https://doi.org/10.1007/s10514-023-10097-6), Autonomous Robots, 2023（[無料公開版](https://arxiv.org/abs/2305.20026)）<br>曲率と障害物に応じて速度を調整する拡張手法。

**さらに学ぶ**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) の Pure Pursuit サンプル
