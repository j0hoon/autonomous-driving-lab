<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 座標変換と Frenet 座標系

> **一言まとめ**：車両の位置を地図上の $(x, y)$ ではなく、「道に沿ってどれだけ進んだか、道からどれだけ外れたか」で表す。
>
> **名称の由来**：Frenet = 曲線に沿って動く座標系を考案した数学者 Jean Frédéric Frenet の名前に由来
>
> **略語**：LQR（Linear Quadratic Regulator、線形二次レギュレータ） · MPC（Model Predictive Control、モデル予測制御）
>
> **前提知識**：なし · **実行**：リポジトリルートで `pip install -e .` を実行後、`python 00_foundations/01_frenet/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/frenet/?lang=ja)

![Frenet 座標系](../../assets/figures/frenet_frame.svg)

## 1. 直感

「座標 (132.4, 58.1) にいる」と言うだけでは、うまく運転できているのか分からない。「出発点から 80 m 進み、車線中央から左へ 0.3 m ずれている」と言えばすぐに理解できる。この後者の表現が Frenet 座標である。

- $s$：道に沿って進んだ距離
- $d$：道から横に外れた距離（左が正）

曲がった道も $(s, d)$ で見ればまっすぐな道になる。そのため、制御と計画がはるかに簡単になる。ただし確認すべき点がある。**道をまっすぐにする代償として何を失うのか？**

![動きの例](results/animation.gif)

同じ速度で並んで走っても、カーブの内側を走る車の $s$ が最も速く増加する。

## 2. 問題設定

- **入力**：車両位置 $\mathbf{p} = (x, y)$、方位角 $\theta$、基準経路 $\mathbf{r}(s)$
- **出力**： $s$、 $d$、方位角誤差 $\theta_e$
- **仮定**：経路が滑らかであり、車両が経路の曲率中心よりも経路に近いこと（ $\kappa d < 1$）

| 記号 | 意味 |
| --- | --- |
| $\mathbf{r}(s)$ | 経路上の点 |
| $\theta_r$ | 経路の方位角 |
| $\mathbf{t}, \mathbf{n}$ | 経路の接線方向、左向き法線方向の単位ベクトル |
| $\kappa$ | 経路の曲率、左旋回が正 |
| $\theta_e$ | 方位角誤差、 $\theta - \theta_r$ |
| $h$ | 経路点間の間隔 |

制御の章で用いる横方向誤差 $e$ は、ここでの $d$ と同じ値である。

## 3. 数式導出

**ステップ 1. 座標軸を道の上に置く。** 接線と法線は経路の方位角によって決まる。

$$
\mathbf{t} = \begin{bmatrix} \cos\theta_r \\
\sin\theta_r \end{bmatrix}, \qquad
\mathbf{n} = \begin{bmatrix} -\sin\theta_r \\
\cos\theta_r \end{bmatrix} \qquad (1)
$$

**ステップ 2. 位置を分解する。** 車両に最も近い経路点では、車両へ向かうベクトルが接線と直交する。したがって法線成分のみが残る。

$$
\mathbf{p} = \mathbf{r}(s) + d\mathbf{n}(s), \qquad d = \mathbf{n}^T(\mathbf{p} - \mathbf{r}(s)) \qquad (2)
$$

左側の式は $(s, d)$ を $(x, y)$ に戻す式でもある。

**ステップ 3. 最近傍点を見つける。** 直交条件を方程式として書き、Newton 法で解く。

$$
f(s) = \mathbf{t}^T(\mathbf{p} - \mathbf{r}(s)) = 0, \qquad s \leftarrow s + \frac{f(s)}{1 - \kappa d} \qquad (3)
$$

分母は $f$ を微分すると得られる。道に沿って進むと座標軸も一緒に回転するため $\mathbf{t}' = \kappa\mathbf{n}$、 $\mathbf{n}' = -\kappa\mathbf{t}$ となり、 $f'(s) = -(1 - \kappa d)$ となる。

**ステップ 4. 速度を変換する。** 式 (2) を時間で微分する。

$$
\dot{\mathbf{p}} = (1 - \kappa d)\dot{s}\mathbf{t} + \dot{d}\mathbf{n} \qquad (4)
$$

車両の速度は経路に対して $\theta_e$ だけ傾いているため、接線成分は $v\cos\theta_e$、法線成分は $v\sin\theta_e$ となる。

$$
\dot{s} = \frac{v\cos\theta_e}{1 - \kappa d}, \qquad
\dot{d} = v\sin\theta_e, \qquad
\dot{\theta}_e = \frac{v}{L}\tan\delta - \kappa\dot{s} \qquad (5)
$$

最後の式は[車両の角速度](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md)から経路の角速度を引いたものである。 $d$、 $\theta_e$、 $\delta$ が小さければ、式 (5) は $\dot{d} = v\theta_e$、 $\dot{\theta}_e = v\delta/L - v\kappa$ となる。[LQR](../../02_control/04_lqr/README.ja.md) や [MPC](../../02_control/05_mpc/README.ja.md) が用いるモデルがまさにこれである。

## 4. 分析と予測

実際の経路は間隔 $h$ の点列である。半径 $R$ の円を例にとると、計算手法によって $s$ の最大誤差が異なる。

$$
\text{最近傍点: } \frac{h}{2}, \qquad \text{弦投影: } \frac{|d|h}{2R} \qquad (6)
$$

最近傍点は点と点の間の位置を無視する。弦投影は点同士を結ぶ線分に投影する手法であり、線分の向きが真の接線と最大で $h/(2R)$ だけ異なり、その差が距離 $d$ 倍に拡大される。

また、式 (3) と式 (5) のどちらにも $1 - \kappa d$ が含まれる。車両が曲率中心に近づくと、この値は 0 に近づく。

$$
\Delta s = \frac{\Delta p}{1 - \kappa d} \qquad (7)
$$

> **予測**
> 1. $s$ の最大誤差は最近傍点で $h/2$、弦投影で $|d|h/(2R)$ である。
> 2. カーブの内側を並走すると、 $s$ は実際の車速より速く増加する。
> 3. 曲率中心に近づくほど、位置の小さなノイズが $s$ において式 (7) の倍率で大きくなる。

## 5. 実装

核となる処理は [frenet.py](frenet.py) にある。最近傍点から始めて式 (3) を反復する。

```python
along = np.cos(yaw) * (x - rx) + np.sin(yaw) * (y - ry)                  # f(s)
d = -np.sin(yaw) * (x - rx) + np.cos(yaw) * (y - ry)                     # 式 (2)
s += along / (1.0 - np.interp(s, path.s, path.curvature) * d)            # 式 (3)
```

逆変換には式 (2) の左辺をそのまま用いる。

```python
return float(x - d * np.sin(yaw)), float(y + d * np.cos(yaw))
```

## 6. 実験

真値が厳密に分かる円経路を用いた。全表は [results/tables.md](results/tables.md) にある。

### 6.1 どの投影手法を使うべきか

![経路点間隔と誤差](results/spacing.png)

**条件**：R = 50 m、d = 5 m、ランダムな 2000 地点での最大誤差

| h [m] | 最近傍点 予測 / 実測 [m] | 弦投影 予測 / 実測 [m] | Newton 実測 [m] |
| ---: | ---: | ---: | ---: |
| 0.1 | 0.050 / 0.050 | 0.005 / 0.005 | 7.1e-09 |
| 0.5 | 0.250 / 0.250 | 0.025 / 0.025 | 8.9e-07 |
| 2 | 1.000 / 1.000 | 0.100 / 0.100 | 5.7e-05 |

予測 1 が正しい。制御の章のコードでは最も単純な最近傍点を用いている。経路点間隔が 0.1 m なので $s$ の誤差は 5 cm 以下であり、制御器が使う $d$ は $s$ の誤差に対してはるかに鈍感だからである。

### 6.2 内側車線のほうが速い

**条件**：R = 20 m の左カーブ、v = 10 m/s、経路と並行に走行

| d [m] | 予測 $\dot{s}$ [m/s] | 実測 $\dot{s}$ [m/s] |
| ---: | ---: | ---: |
| -10 | 6.67 | 6.67 |
| 0 | 10.00 | 10.00 |
| 10 | 20.00 | 20.00 |
| 15 | 40.00 | 40.00 |

予測 2 が正しい。速度計はどれも 10 m/s だが、 $\dot{s}$ は最大 4 倍まで速くなる。Frenet 座標で計画する際、 $\dot{s}$ を車両の速度と取り違えてはならない。

### 6.3 曲率中心で座標が破綻する

**条件**：R = 20 m、h = 0.1 m、位置をあらゆる方向に 1 cm 動かしたときの $s$ の最大変化量

| d [m] | 予測 [m] | Newton 実測 [m] | 弦投影 実測 [m] |
| ---: | ---: | ---: | ---: |
| 0 | 0.010 | 0.010 | 0.010 |
| 10 | 0.020 | 0.020 | 0.060 |
| 18 | 0.100 | 0.100 | 0.190 |
| 19.9 | 2.000 | 2.003 | 2.100 |

Newton は予測 3 と一致する。中心から 10 cm 離れた場所では、1 cm の測位ノイズが $s$ において 2 m になる。

弦投影の変化量がより大きい理由は、線分の折れ目にある。カーブの内側では隣り合う 2 本の線分への投影がつながらないため、折れ目を通過する際に $s$ が約 $|d|h/R$ だけ跳ぶ。d = 10 m では 0.05 m である。ノイズではなく**計算手法が生み出すジャンプ**であるため、 $s$ を微分して速度を求める際には特に危険である。

**まとめ**：道をまっすぐにする代償は $1 - \kappa d$ である。経路の近くではほぼ無償だが、急カーブの内側へ深く入るほど高価になる。

## 7. 限界

- **曲率中心より先では使えない**： $\kappa d \geq 1$ になると、式 (3) の解はもはや最近傍点ではなくなる。
- **自己近接する経路**：U ターン路や交差点では近い点が複数存在する。実際には直前の $s$ の近傍のみで探索する。
- **経路が粗いと結果も粗くなる**： $\theta_r$ と $\kappa$ は経路の 1 階および 2 階微分である。地図上の点がわずかに暴れるだけで $\kappa$ はさらに大きく暴れる。経路を滑らかにするには[最小二乗法](../02_least_squares_qp/README.ja.md)が用いられる。

## 8. 確認問題

1. 半径 30 m の右カーブ経路において、車両が経路の左へ 3 m ずれて並行に走っている。 $\dot{s}$ は車両の速度より速いか、遅いか？

<details><summary>答え</summary>

遅い。右カーブなので $\kappa = -1/30$ かつ $d = 3$ である。 $1 - \kappa d = 1.1$ となるため $\dot{s} = v/1.1$ となる。外側の車線では、同じ区間を通過するのにより長い距離を走る必要がある。

</details>

2. 直線道路では 3 つの投影手法のうちどれを使うべきか？

<details><summary>答え</summary>

弦投影で十分である。直線では $R \to \infty$ となるため式 (6) の誤差が 0 になる。最近傍点では直線でも $h/2$ の誤差が残る。

</details>

## 参考文献

**論文**

1. A. Micaelli, C. Samson, [Trajectory Tracking for Unicycle-Type and Two-Steering-Wheels Mobile Robots](https://inria.hal.science/inria-00074575), INRIA RR-2097, 1993<br>投影点を基準とした運動学方程式から $1 - \kappa d$ が導かれる過程。
2. M. Werling, J. Ziegler, S. Kammel, S. Thrun, [Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame](https://doi.org/10.1109/ROBOT.2010.5509799), ICRA, 2010<br>Frenet 座標を道路走行計画に適用した代表論文。デカルト座標へ戻す式も示されている。
3. R. Reiter, A. Nurkanović, J. Frey, M. Diehl, [Frenet-Cartesian Model Representations for Automotive Obstacle Avoidance within Nonlinear MPC](https://doi.org/10.1016/j.ejcon.2023.100847), European Journal of Control, 2023 ([プレプリント](https://arxiv.org/abs/2212.13115))<br>両座標系の長所と短所の比較。

**関連資料**

- [chhRobotics](https://github.com/CHH3213/chhRobotics) の座標変換まとめ
