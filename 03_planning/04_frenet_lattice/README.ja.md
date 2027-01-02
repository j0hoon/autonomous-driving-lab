<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Frenet Lattice Planner

> **一言で言うと**：道路を基準に滑らかな軌道候補を多数生成し、安全なもののうち最もコストの低い1本を選ぶ。
>
> **名称の由来**：Frenet = 曲線に沿って動く座標系を考案した数学者 Jean Frédéric Frenet の名前 · Lattice = 格子。規則的に並べた軌道候補群を意味する
>
> **略語**：CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **先に読む**：[Frenet 座標系](../../00_foundations/01_frenet/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` の後、`python 03_planning/04_frenet_lattice/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/frenet_lattice/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/03_planning/04_frenet_lattice/README.md)

![Frenet lattice](../../assets/figures/frenet_lattice.svg)

## 1. 直観

道路上では地図全体を探し回る必要はない。やるべきことの大半は「車線に沿って走りつつ、少し左や右へよける」ことである。道路に沿って展開した Frenet 座標では、これは $d$ をいくらに変えるかという問題になる。

そこで到達する $d$ と所要時間をいくつか決めておき、それぞれを滑らかな曲線で結んだうえで、衝突するものを捨てて最良の1本を選ぶ。この処理を 0.2 秒ごとに繰り返す。

核心となる問いは次の通りである。**候補を増やすほど走行は良くなるのか？**

![動く例](results/animation.gif)

0.2 秒ごとに 81 本の候補を作り直す。赤は破棄された候補、緑は実行可能な候補、オレンジは選ばれた軌道である。

## 2. 問題設定

- **入力**：基準経路、現在状態 $(s, \dot{s}, \ddot{s}, d, \dot{d}, \ddot{d})$、障害物
- **出力**：時刻に応じた軌道 $s(t), d(t)$
- **仮定**：障害物は動かず、車両は計画した軌道に正確に従う

| 記号 | 意味 |
| --- | --- |
| $T$ | 軌道の長さ（時間） |
| $d_f$ | 終端での横位置 |
| $v_f$ | 終端での速度 |
| $D$ | 車線変更の幅 |
| $\tau$ | 正規化した時間 $t/T$ |
| $\kappa$ | 道路の曲率 |

## 3. 数式導出

**第1段階：横方向は5次多項式である。** 乗り心地を損なうジャーク（加加速度）の2乗積分を最小化しよう。

$$
\min \int_0^T \dddot{d}(t)^2 dt \qquad (1)
$$

変分法を用いると、最適解は6階微分が 0 でなければならない。すなわち5次多項式であり、6個の係数は両端の位置・速度・加速度によって定まる。

**第2段階：係数を求める。** 開始状態の分を差し引いた残りの差を $h$、 $\Delta v$、 $\Delta a$ とすると、 $t^3, t^4, t^5$ の係数は次のようになる。

$$
h = d_f - d_0 - \dot{d}_0 T - \frac{1}{2}\ddot{d}_0 T^2, \qquad \Delta v = \dot{d}_f - \dot{d}_0 - \ddot{d}_0 T, \qquad \Delta a = \ddot{d}_f - \ddot{d}_0 \qquad (2)
$$

$$
c_3 = \frac{20h - 8\Delta v T + \Delta a T^2}{2T^3}, \qquad c_4 = \frac{-15h + 7\Delta v T - \Delta a T^2}{T^4}, \qquad c_5 = \frac{12h - 6\Delta v T + \Delta a T^2}{2T^5} \qquad (3)
$$

**第3段階：縦方向は4次多項式である。** 終端の速度だけを合わせ、どこまで進むかを固定しない場合、条件が1つ減って4次多項式になる。

**第4段階：コストで選ぶ。**

$$
J = w_j \int_0^T (\dddot{d}^2 + \dddot{s}^2) dt + w_t T + w_d d_f^2 + w_v (v_f - v_{ref})^2 \qquad (4)
$$

**第5段階：実行不可能なものを捨てる。** 候補を直交座標に変換し、曲率、横加速度、障害物との余裕をチェックする。

## 4. 解析と予測

横方向に静止した状態から始めて幅 $D$ だけ移動する車線変更は $d(t) = D(10\tau^3 - 15\tau^4 + 6\tau^5)$ である。2階微分して最大値を求め、3階微分して積分すると次を得る。

$$
\max|\ddot{d}| = \frac{10}{\sqrt{3}}\frac{D}{T^2} \approx 5.77\frac{D}{T^2}, \qquad \int_0^T \dddot{d}^2 dt = \frac{720D^2}{T^5} \qquad (5)
$$

カーブでは道路に沿って曲がるために必要な遠心加速度 $v^2\kappa$ が加わる。

$$
a_{max} \approx v^2\kappa + \frac{10}{\sqrt{3}}\frac{D}{T^2} \qquad (6)
$$

> **予測**
> 1. 車線変更の時間を2倍にすると、横加速度は 1/4、ジャークコストは 1/32 になる。
> 2. カーブでは同じ車線変更でも $v^2\kappa$ の分だけ厳しくなる。
> 3. 候補を増やすと計算時間は比例して増え、走行は次第に滑らかになる。

## 5. 実装

[lattice.py](lattice.py) は候補全体を1つの配列にまとめて一括で計算する。

```python
s = quartic(s_state, self.speed, self.duration)
d = quintic(d_state, (self.offset, 0.0, 0.0), self.duration)                          # 式 (2), (3)
x, y, yaw, curvature, speed = to_cartesian(self.road, t, evaluate(s, t), evaluate(d, t))
feasible = np.abs(curvature).max(axis=1) < MAX_CURVATURE
feasible &= np.abs(speed**2 * curvature).max(axis=1) < MAX_LATERAL_ACCEL
feasible &= self.road.car_clearance(x, y, yaw).min(axis=1) > self.margin
```

`drive` は 0.2 秒ごとに再計画する。新しい解が見つからなければ **直前の軌道を引き続きたどる。** この1行がなぜ必要なのかは 6.2 で確認する。

## 6. 実験

**条件**：v = 10 m/s。回避実験では S 字道路に障害物を 3 個配置し、終了時間 3 通り（3、4、5 秒）と速度 3 通りを組み合わせた。全データの表は [results/tables.md](results/tables.md) にある。

### 6.1 車線変更の時間

![車線変更](results/lane_change.png)

幅 3.5 m、カーブは半径 50 m の左カーブである。表の値は最大横加速度 [m/s²] を示す。

| $T$ [s] | 直線：予測 | 直線：実測 | カーブ：予測 | カーブ：実測 | jerk² 積分：予測 | 実測 |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2 | 5.05 | 4.96 | 7.05 | 7.00 | 275.62 | 275.64 |
| 3 | 2.25 | 2.21 | 4.25 | 4.23 | 36.30 | 36.30 |
| 4 | 1.26 | 1.25 | 3.26 | 3.25 | 8.61 | 8.61 |
| 6 | 0.56 | 0.56 | 2.56 | 2.55 | 1.13 | 1.13 |

予測 1 と 2 は 2% 以内で一致している。乗り心地の基準を 2.5 m/s² とすると直線では 3 秒で足りるが、このカーブでは 6 秒でも不十分である。

### 6.2 候補は多いほど良いか

![回避](results/avoidance.png)

上図の緑は通過した候補、ピンクは破棄された候補である。

| 横方向候補 | 総候補数 | 計画時間 [ms] | 直前軌道を使わない場合 | jerk² 積分 | 最小余裕 [m] |
| ---: | ---: | ---: | --- | ---: | ---: |
| 3 | 27 | 1.0 | 完走 | 20.2 | 0.33 |
| 5 | 45 | 1.4 | 完走 | 16.4 | 0.30 |
| 9 | 81 | 2.1 | **失敗** | 28.7 | 0.29 |
| 17 | 153 | 3.5 | **失敗** | 11.9 | 0.29 |
| 33 | 297 | 6.3 | **失敗** | 13.0 | 0.29 |
| 65 | 585 | 12.4 | 完走 | 23.7 | 0.28 |

**予測 3 は半分しか当たっていない。** 時間は候補数にほぼ比例して増えたが、走行は一貫して滑らかにはならなかった。さらに驚くべきことに、候補を増やすと **解がないとして停止するケース** が発生した。

失敗した瞬間を調べると、直前の軌道の余裕が 0.292 m だった。許容限界 0.3 m より 8 mm 足りない。

1. 候補が密になると、コストが最も低い軌道は制約の境界すれすれを通るようになる。
2. 衝突は約 0.1 秒間隔の離散点でのみ判定している。0.2 秒後に再計画すると判定点の位置がずれるため、直前まで通過していた軌道が今回は限界を超えたと判定されることがある。
3. すでに障害物の横まで来ているため、より大きく外側へ避ける時間もなく、すべての候補が脱落する。

直前の軌道を継続して使えるようにすると、すべてのケースで完走できた。走行が一貫して滑らかにならない理由も同様である。式 (4) は計画 **1本分** のコストであり、計画を切り替えながら走った走行全体のコストではない。

**まとめ**：lattice の品質は候補の数よりも、連続する計画同士が互いに矛盾しないように保つことにかかっている。

## 7. 限界

- **決まった形状しか作れない**：1 回につき片方向へ単調によけることしかできないため、1 本の軌道の中で S 字に避ける経路は作れない。[最適化に基づく軌道計画](../05_path_optimization/README.ja.md) にはこの制約がない。
- **低速域には向かない**： $d$ を時間の関数にすると、ほぼ停止している車が真横に動く軌道が出ることがある。低速域では $d(s)$ を用いる。
- **大きめの余裕が必要**：余裕をハード制約としてだけ与えると限界すれすれを通るようになる。障害物までの距離をコストにも含めるのが一般的である。

## 8. 確認問題

1. 幅 3.5 m の車線変更において、横加速度を 1 m/s² 以下に保つには直線で最低何秒必要か？

<details><summary>解答</summary>

式 (5) より $T \ge \sqrt{5.77 \times 3.5 / 1} \approx 4.5$ 秒である。

</details>

2. 再計画のときに開始状態として位置だけを使い、横速度と横加速度を 0 にするとどうなるか？

<details><summary>解答</summary>

計画が切り替わるたびに横速度と横加速度が不連続になる。すでに横へ移動している車が毎回最初から発進し直すようなものなので、車線変更が遅くなりステアリングが振動する。

</details>

## 参考文献

**論文**

1. M. Werling, J. Ziegler, S. Kammel, S. Thrun, [Optimal Trajectory Generation for Dynamic Street Scenarios in a Frenét Frame](https://doi.org/10.1109/ROBOT.2010.5509799), ICRA, 2010<br>縦方向と横方向の多項式候補をコストで選ぶ手法の原典。
2. M. Werling, S. Kammel, J. Ziegler, L. Gröll, [Optimal Trajectories for Time-Critical Street Scenarios Using Discretized Terminal Manifolds](https://doi.org/10.1177/0278364911423042), International Journal of Robotics Research, 2012<br>到達状態の離散化数が結果に与える影響を分析した論文。
3. M. McNaughton, C. Urmson, J. M. Dolan, J.-W. Lee, [Motion Planning for Autonomous Driving with a Conformal Spatiotemporal Lattice](https://doi.org/10.1109/ICRA.2011.5980223), ICRA, 2011 ([無料公開版](https://www.ri.cmu.edu/publications/motion-planning-for-autonomous-driving-with-a-conformal-spatiotemporal-lattice/))<br>道路形状に沿った時空間格子を探索する別系統の lattice 手法。

**さらに学ぶ**

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) の Frenet Optimal Trajectory サンプル
