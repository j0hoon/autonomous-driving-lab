<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Stanley

> **一言サマリー**：前輪をパスと平行に合わせ、前輪がパスから外れた分だけパス側へさらに切る。
>
> **名称の由来**：Stanley = 2005 年の砂漠無人車レース（DARPA Grand Challenge）で優勝したスタンフォード大学の車両名
>
> **略語**：DARPA（Defense Advanced Research Projects Agency、米国防高等研究計画局） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[Pure Pursuit](../02_pure_pursuit/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` のあと `python 02_control/03_stanley/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/stanley/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/02_control/03_stanley/README.md)

![Stanley の幾何学](../../assets/figures/stanley_geometry.svg)

## 1. 直感

Pure Pursuit は前方の 1 点を見るのに対し、Stanley は**前輪の真下にあるパス**を見る。行うことは次の 2 つだけである。

- 前輪をパスと同じ向きに回す。
- 前輪がパスから外れていればパス側へさらに切る。ただし速度が速いほど少ししか切らない。

2005 年の DARPA Grand Challenge で優勝した車両 Stanley が採用した手法である。

このトピックの核心となる問いは 1 つだけだ。**なぜ速度で割るのか？**

![動作例](results/animation.gif)

速度が 3 倍違っても、誤差が減少するのにかかる時間はほぼ同じである。

## 2. 問題設定

- **入力**：前輪軸の横方向誤差 $e_f$、方位角誤差 $\theta_e$、速度 $v$
- **出力**：操舵角 $\delta$
- **仮定**：タイヤがスリップしない（[キネマティックバイシクルモデル](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md)）

| 記号 | 意味 |
| --- | --- |
| $e_f$ | 前輪軸中心の横方向誤差 |
| $e$ | 後輪軸中心の横方向誤差 |
| $\theta_e$ | 方位角誤差（車両 − パス） |
| $k$ | ゲイン [1/s] |
| $L, v$ | ホイールベース、速度 |
| $\tau$ | ステアリングアクチュエータの時定数 |

## 3. 式の導出

**第 1 段階：前輪が進む向きを求める。** 前輪の進行方向はパスに対して $\theta_e + \delta$ だけ傾いている。操舵角が小さければ前輪の速さは $v$ に等しいため、

$$
\dot{e}_f = v \sin(\theta_e + \delta) \qquad (1)
$$

**第 2 段階：誤差が指数関数的に減衰するようにする。** $\dot{e}_f = -k e_f$ となるには、微小角のもとで $\theta_e + \delta = -k e_f / v$ でなければならない。誤差が大きくても 90 度を超えないように $\arctan$ をとる。

$$
\delta = -\theta_e - \arctan\left(\frac{k e_f}{v}\right) \qquad (2)
$$

速度で割る理由がここにある。速度が速いほど同じ角度でもパスへ速く近づくため、 $v$ で割ることで接近速度を一定に保つことができる。

## 4. 分析と予測

式 (2) を式 (1) に代入すると、

$$
\dot{e}_f = -\frac{k e_f}{\sqrt{1 + (k e_f / v)^2}} \approx -k e_f \qquad (3)
$$

誤差が小さければ、 $e_f$ は速度に関係なく時定数 $1/k$ で減衰する。

操舵遅れ $\tau$ を含めて線形化すると、特性方程式は次のようになる。

$$
\tau s^3 + s^2 + \left(\frac{v}{L} + k\right)s + \frac{kv}{L} = 0
$$

Routh の安定判別法を適用すると、 $v \le L/\tau$ では常に安定であり、それより速くなるとゲインに上限が生じる。

$$
k < \frac{v}{\tau v - L} \qquad (4)
$$

カーブでは、前輪がパス上に乗っていても後輪は内側へ入り込む。前輪が半径 $R$ の円を描くとき、後輪は半径 $\sqrt{R^2 - L^2}$ の円を描く。

$$
e = R - \sqrt{R^2 - L^2} \approx \frac{L^2}{2R} \qquad (5)
$$

> **予測**
> 1. 収束時間は速度に関係なく $1/k$ である。
> 2. 速度が速いほど使用できるゲインが小さくなる。
> 3. カーブでは後輪が式 (5) の分だけ内側へ入り込む。

## 5. 実装

核心は [stanley.py](stanley.py) の 2 か所にある。後輪軸基準の状態を前輪軸へ移したうえで式 (2) を適用する。

```python
front = replace(state, x=state.x + self.wheelbase * np.cos(state.yaw),
                y=state.y + self.wheelbase * np.sin(state.yaw))
front_error, heading_error = path.errors(front)
return 0.0, float(-heading_error - np.arctan2(self.gain * front_error, state.v))   # 式 (2)
```

`arctan2` を使えば、停止状態（ $v = 0$）でもゼロ除算にならない。

## 6. 実験

**条件**：ホイールベース 2.7 m、 $\tau$ = 0.2 s、制御周期 0.05 s。全数値表は [results/tables.md](results/tables.md) にある。

### 6.1 収束時間と安定境界

![収束と安定境界](results/stability.png)

左図は $k$ = 0.5 /s、初期誤差 0.5 m から出発した結果で、誤差が初期値の $1/e$ に減少するまでの時間を計測した。

| v [m/s] | 予測時定数 [s] | 実測 [s] |
| ---: | ---: | ---: |
| 5 | 2.00 | 1.90 |
| 10 | 2.00 | 2.00 |
| 15 | 2.00 | 1.95 |

予測 1 は正しい。3 つの速度の曲線がほぼ重なっている。

| v [m/s] | 予測：操舵遅れのみ [1/s] | 予測：制御周期込み [1/s] | 実測 [1/s] |
| ---: | ---: | ---: | ---: |
| 5 | 常に安定 | 24.41 | 23.95 |
| 10 | 常に安定 | 12.09 | 12.61 |
| 15 | 50.0 | 7.25 | 7.48 |
| 20 | 15.4 | 5.45 | 5.61 |
| 25 | 10.9 | 4.54 | 4.66 |

予測 2 も正しい。しかし操舵遅れのみを考慮した式 (4) は、実際の限界を大きく過大評価する。式 (4) は 10 m/s で常に安定だとしているが、実際には $k$ = 12.6 で不安定になる。**制御周期を省くと結論そのものが誤ってしまう。**

### 6.2 カーブでの後輪誤差

![カーブ追従](results/curve.png)

| R [m] | 予測 [m] | 実測 [m] |
| ---: | ---: | ---: |
| 25 | 0.146 | 0.144 |
| 50 | 0.073 | 0.069 |
| 100 | 0.036 | 0.033 |

予測 3 は 4 mm 以内で一致する。この誤差はゲインを変えても消えない。前輪を基準にしていることによる構造的な結果だからである。

**まとめ**：安定限界より十分小さい $k$ = 1〜2 /s がよい出発点となる。

## 7. 限界

- **後輪基準では内側に偏る**：急なカーブほど式 (5) が大きくなる。
- **前方を見ない（先読みしない）**：パスの現在の方位だけを使うため、曲率が変化すると操舵遅れの分だけ反応が遅れる。
- **パスの方位に敏感である**： $\theta_e$ をそのまま操舵角に加えるため、パスが粗いとハンドルも振動する。
- **高速域で不正確になる**：タイヤのスリップを考慮していない。

## 8. 確認問題

1. ホイールベース 3 m の車両が半径 20 m の円を走行している。後輪はどれだけ内側へ入り込むか？

<details><summary>解答</summary>

式 (5) より $L^2/(2R) = 9/40 = 0.225$ m。正確な値は 0.226 m である。

</details>

2. 誤差が非常に大きいとき（ $k e_f \gg v$）、車両はどのように動くか？

<details><summary>解答</summary>

$\arctan$ が 90 度に近づき、式 (3) は $\dot{e}_f \approx -v$ となる。前輪はパスに向かって垂直に近づき、誤差は指数関数的ではなく一定の速さで減少する。実際には操舵角の制限があるため、それより遅くなる。

</details>

## 参考文献

**論文**

1. G. M. Hoffmann, C. J. Tomlin, M. Montemerlo, S. Thrun, [Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing](https://doi.org/10.1109/ACC.2007.4282788), American Control Conference, 2007 ([無料公開版](https://ai.stanford.edu/~gabeh/papers/hoffmann_stanley_control07.pdf))<br>制御則の導出と収束解析。
2. S. Thrun et al., [Stanley: The Robot that Won the DARPA Grand Challenge](https://doi.org/10.1002/rob.20147), Journal of Field Robotics, 2006 ([無料公開版](https://ai.stanford.edu/~gabeh/papers/thrun.stanley05.pdf))<br>制御器が車両システム全体の中でどのように使われたか。
3. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>ゲイン、速度、パス形状による挙動を他の制御器と並べて比較。

**関連資料**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) の Stanley サンプル
