<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# PID

> **一言まとめ**：経路からの横方向誤差、その累積、その変化率にそれぞれゲインを掛けて操舵する。
>
> **名称の由来**：PID = Proportional-Integral-Derivative、比例・積分・微分
>
> **略称**：LQR（Linear Quadratic Regulator、線形二次レギュレータ） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` を実行後、`python 02_control/01_pid/run.py`
>
> **試してみる**：[ブラウザで値を変えられるビューア](https://j0hoon.github.io/autonomous-driving-lab/pid/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/02_control/01_pid/README.md)

![PID 横方向制御](../../assets/figures/pid_lateral.svg)

## 1. 直感

車が車線の左へ外れたら、ハンドルを右へ切る。PID はこの動きを 3 つに分ける。

- **P（現在）**：大きく外れるほど大きく切る。
- **D（未来）**：すでに元の車線へ戻りつつあるなら、あらかじめハンドルを戻す。
- **I（過去）**：誤差が残り続けるなら、少しずつさらに切る。

このテーマの核心となる問いは 1 つだ。**なぜ P だけではダメなのか？**

![動くサンプル](results/animation.gif)

上は微分項がないため振動が次第に大きくなり、経路から外れてしまう例である。微分ゲインを大きくすると素早く収束する。

## 2. 問題設定

- **入力**：横方向誤差 $e$、方位角誤差 $\theta_e$
- **出力**：操舵角 $\delta$
- **仮定**：タイヤが横滑りしない（[kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md)）

| 記号 | 意味 |
| --- | --- |
| $e, \theta_e$ | 横方向誤差、方位角誤差 |
| $k_p, k_i, k_d$ | 比例・積分・微分ゲイン |
| $L, v$ | ホイールベース、速度 |
| $\tau$ | ステアリングアクチュエータの時定数 |
| $R$ | 道路の曲率半径 |

## 3. 数式の導出

**ステップ 1. 3 つの項を足し合わせる。** 左へ外れたとき（ $e > 0$）は右へ操舵する（ $\delta < 0$）必要があるため、負号を付ける。

$$
\delta = -\left(k_p e + k_i \int e dt + k_d \dot{e}\right) \qquad (1)
$$

**ステップ 2. 微分を直接数値計算しない。** 測定値を数値微分するとノイズが大きくなる。横方向誤差の変化率は幾何学から直接求められる。

$$
\dot{e} = v \sin\theta_e \qquad (2)
$$

## 4. 分析と予測

直線道路で誤差が小さいとき、 $\ddot{e} = v\dot{\theta}_e = (v^2/L)\delta$ となる。 $k_i = 0$ として式 (1) を代入すると

$$
\ddot{e} + \frac{v^2}{L}k_d \dot{e} + \frac{v^2}{L}k_p e = 0 \qquad (3)
$$

$k_d = 0$ だと減衰項が消える。ばねに吊るされたおもりのように永遠に振動し続ける。**P だけでは経路に追従できない理由である。**

操舵遅れ $\tau$ を含めると、特性方程式は 3 次になる。

$$
\tau s^3 + s^2 + \frac{v^2}{L}k_d s + \frac{v^2}{L}k_p = 0
$$

Routh の安定判別法を適用すると、安定条件は次のようになる。

$$
k_d > \tau k_p \qquad (4)
$$

カーブした道路では別の問題が生じる。半径 $R$ の円を回るには、操舵角 $\arctan(L/R)$ を保ち続けなければならない。 $k_i = 0$ の場合、この操舵角は誤差からしか生み出せないため、定常誤差が残る。

$$
e_{ss} = -\frac{\arctan(L/R)}{k_p} \qquad (5)
$$

> **予測**
> 1. $k_d = 0$ であれば $k_p$ に関係なく不安定になる。
> 2. 必要な $k_d$ の最小値は $k_p$ に比例し、制御周期のために式 (4) より大きくなる。
> 3. カーブでは式 (5) の分だけ外側へ膨らみ、I 項を入れるとこのずれは消える。

制御周期を含めた境界は、離散時間モデルの固有値の大きさが 1 になる点を数値的に求める。

## 5. 実装

核となるのは [pid.py](pid.py) の 4 行である。

```python
lateral_error, heading_error = path.errors(state)
self.integral += lateral_error * CONTROL_DT
error_rate = state.v * np.sin(heading_error)                                                   # 式 (2)
return 0.0, -(self.kp * lateral_error + self.ki * self.integral + self.kd * error_rate)        # 式 (1)
```

## 6. 実験

**条件**：ホイールベース 2.7 m、 $\tau$ = 0.2 s、制御周期 0.05 s、v = 10 m/s。全体の表は [results/tables.md](results/tables.md) にある。

### 6.1 安定境界

![安定境界](results/stability.png)

左は 0.5 m 外れた状態から出発した結果である。 $k_d$ = 0 では振動が増大し続ける。

| $k_p$ | 予測：操舵遅れのみ | 予測：制御周期を含む | 実測 |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.020 | 0.023 | 0.025 |
| 0.2 | 0.040 | 0.047 | 0.049 |
| 0.4 | 0.080 | 0.098 | 0.100 |
| 0.6 | 0.120 | 0.155 | 0.156 |

予測 1 と 2 のいずれも正しい。実測した境界は常に 0 より大きく、制御周期を含めた予測との差は 0.003 以下である。

### 6.2 カーブでの定常誤差

![定常誤差](results/steady_error.png)

半径 50 m の円を周回した結果である。負の値は外側へ膨らんだことを意味する。

| $k_p$ | $k_i$ | 予測 [m] | 実測 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0 | -0.539 | -0.534 |
| 0.2 | 0 | -0.270 | -0.268 |
| 0.4 | 0 | -0.135 | -0.134 |
| 0.2 | 0.05 | 0 | -0.008 |

予測 3 は約 1% 以内で一致する。I 項を入れた場合に 0.008 m 残っているのは、まだ収束途中の値だからである。

**まとめ**：D 項は選択肢ではなく必須であり、 $k_d$ は境界である $0.25k_p$ より十分大きく取る必要がある。

## 7. 限界

- **道路の曲率を知らない**：誤差が生じてから初めて反応する。曲率を先読みして反映するフィードフォワードは [LQR](../04_lqr/README.ja.md) で扱う。
- **ゲインの意味が直感的でない**：経路の幾何を利用する [Pure Pursuit](../02_pure_pursuit/README.ja.md) はパラメータが 1 つしかない。
- **大きな誤差に弱い**：ゲインが大きいと操舵限界に達して追従に失敗する。[総合比較](../06_comparison/README.ja.md) で確認する。

## 8. 確認問題

1. $k_p$ = 0.5、 $\tau$ = 0.3 s のとき、制御周期を無視すれば $k_d$ は最小でいくら必要か？

<details><summary>解答</summary>

式 (4) より $k_d > 0.3 \times 0.5 = 0.15$。制御周期による遅れがあれば、さらに大きくする必要がある。

</details>

2. 式 (4) には速度が含まれていない。では、速度が変わっても同じゲインを使ってよいのか？

<details><summary>解答</summary>

安定するかどうかだけを見るなら、遅れが $\tau$ のみのときはその通りである。しかし、式 (3) の係数は $v^2$ に比例するため、応答速度と減衰特性は変化する。また、高速になるほど応答が速くなり制御周期遅れの影響が大きくなるため、実際には速度に応じてゲインを切り替える。

</details>

## 参考文献

**論文**

1. N. Minorsky, [Directional Stability of Automatically Steered Bodies](https://doi.org/10.1111/j.1559-3584.1922.tb04958.x), Journal of the American Society for Naval Engineers, 1922<br>船舶の自動操舵から始まった PID 制御の原典。
2. R. Marino, S. Scalzi, M. Netto, [Nested PID Steering Control for Lane Keeping in Autonomous Vehicles](https://doi.org/10.1016/j.conengprac.2011.08.005), Control Engineering Practice, 2011<br>車線維持に PID を二重に重ねて用いた例。
3. K. H. Ang, G. Chong, Y. Li, [PID Control System Analysis, Design, and Technology](https://doi.org/10.1109/TCST.2005.847331), IEEE Transactions on Control Systems Technology, 2005 ([無料公開版](https://eprints.gla.ac.uk/3817/))<br>各項の役割、チューニング、積分ワインドアップの整理。

**さらに学ぶには**

- K. J. Åström, R. M. Murray, *Feedback Systems*, Princeton University Press
- [Algorithms for Automated Driving](https://github.com/thomasfermi/Algorithms-for-Automated-Driving) の制御の章
