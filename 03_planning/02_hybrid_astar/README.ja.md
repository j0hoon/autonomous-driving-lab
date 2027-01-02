<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Hybrid A\*

> **一言でいうと**：A\* の探索に車両の運動を組み込み、最初から車両が追従できる経路だけを見つける手法。
>
> **名前の由来**：Hybrid A\* = 格子探索（A\*）と連続的な車両運動を組み合わせたもの
>
> **略語**：RMS（Root Mean Square、二乗平均平方根） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[A\*](../01_astar/README.ja.md), [Kinematic bicycle model](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` の後、`python 03_planning/02_hybrid_astar/run.py`（約 20 秒）
>
> **試してみる**：[ブラウザでパラメータを変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/hybrid_astar/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/03_planning/02_hybrid_astar/README.md)

![A\* と Hybrid A\*](../../assets/figures/hybrid_astar.svg)

## 1. 直観

A\* の経路はマスの中心を結びます。自動車はその場旋回ができないため、 $90^\circ$ に折れ曲がった経路には追従できません。

Hybrid A\* はマス目の代わりに**車両の動き**で進みます。ハンドルを左・中央・右に切った状態で少しずつ進めてみて、到達した連続的な姿勢をそのまま保存します。格子は「似た姿勢をすでに探索したか」を判定するためだけに使います。

その代わり状態に方位角が加わるため、探索すべき空間が大きく増えます。核心となる問いはこうです。**車両の制約を守りながら、探索量を現実的な範囲に収められるか？**

![動作例](results/animation.gif)

どちらのヒューリスティックも同じ速さで探索します。壁を考慮する右側は 5 分の 1 だけ探索して経路を見つけ、先に出発します。

## 2. 問題設定

- **入力**：障害物マップ、出発姿勢 $(x, y, \theta)$、目標姿勢
- **出力**：最小旋回半径の制約を満たし、衝突しない姿勢の列
- **仮定**：障害物は静止しており、低速のためタイヤの横滑りは起きない

車両は半径 1.3 m の円盤 3 つで覆って衝突判定を行います。

| 記号 | 意味 |
| --- | --- |
| $R$ | 計画に用いる最小旋回半径 |
| $L$ | ホイールベース（2.7 m） |
| $\delta_{p}$ | 計画に用いる最大舵角（ $30^\circ$） |
| $\sigma$ | 1 ステップの移動の符号付き弧長（後退は負） |
| $\kappa$ | 曲率： $-1/R$、 $0$、 $1/R$ のいずれか |
| $r_c$ | 車両を覆う円盤の半径（1.3 m） |

## 3. 数式の導出

**ステップ 1：旋回半径を決める。** Bicycle model より $\kappa = \tan\delta / L$ であるため、

$$
R = \frac{L}{\tan\delta_p} = 4.68 \text{ m} \qquad (1)
$$

車両の物理的な舵角限界は $35^\circ$ です。計画では $30^\circ$ までにとどめ、残りの $5^\circ$ は制御器が誤差を補正するための余裕として残します。

**ステップ 2：1 ステップの移動を厳密に計算する。** 曲率が一定であれば車両は円弧を描きます。始点と終点を結ぶ弦の向きは前後の方位角の中間になります。

$$
x' = x + c\cos\left(\theta + \frac{\kappa\sigma}{2}\right), \qquad y' = y + c\sin\left(\theta + \frac{\kappa\sigma}{2}\right), \qquad \theta' = \theta + \kappa\sigma \qquad (2)
$$

$$
c = \sigma\frac{\sin(\kappa\sigma/2)}{\kappa\sigma/2} \qquad (3)
$$

**ステップ 3：コストを定める。** 後退や頻繁なハンドル操作を避けるようにペナルティを与えます。

$$
\Delta g = \lvert\sigma\rvert \cdot (1 \text{ または } 2) + 0.3 \cdot [\text{操舵または進行方向が変化}] \qquad (4)
$$

後退時の係数は 2 です。

**ステップ 4：壁を考慮したヒューリスティックを使う。** 方位角と旋回半径を無視し、目標から逆向きに解いた 2 次元 Dijkstra の距離表 $h_{2D}$ をあらかじめ作成します。

$$
h = \max(h_{euclid}, h_{2D}) \qquad (5)
$$

格子経路は実際の距離より最大 8.2% 長くなり得るため（[A\*](../01_astar/README.ja.md) の式 (5)）、実装では表の値を 1.082 で割り、1 マス分を引いて過大評価を抑えています。

**ステップ 5：目標に正確に到達する。** 固定長の移動だけでは目標姿勢にぴったり到達できません。そこで展開の途中でときどき目標まで **Dubins 曲線**（円弧-直線-円弧）を引いてみて、衝突がなければ即座に終了します。

## 4. 解析と予測

前進だけで切り返さずに U ターンするには、どれだけの広さが必要でしょうか。壁に正面から向き合って最大舵角で切ると、後輪軸は半径 $R$ の円を描き、前輪軸はその外側を回ります。壁までに必要な距離は

$$
d_{min} = \sqrt{R^2 + L^2} + r_c = 5.40 + 1.30 = 6.70 \text{ m} \qquad (6)
$$

> **予測**
> 1. 壁を考慮したヒューリスティックは展開ノード数を大幅に削減する。
> 2. 壁までの距離が 6.70 m より短いと前進だけでは解がなく、後退を許可すると解が見つかる。
> 3. Hybrid A\* の経路は A\* の経路よりも追従誤差が小さい。

## 5. 実装

[hybrid_astar.py](hybrid_astar.py) で近傍ノードを生成する部分が A\* と異なります。

```python
for direction, turn in primitives:
    s = direction * np.array([0.5, 1.0, ARC])
    x, y, yaw = advance(pose, turn / RADIUS, s)                            # 式 (2), (3)
    arc = np.column_stack([x, y, np.broadcast_to(yaw, s.shape)])
    if world.car_clearance(*arc.T).min() <= 0.0:
        continue
    new = cost + ARC * (1.0 if direction > 0 else REVERSE_COST)            # 式 (4)
```

訪問済みノードを区別する格子は 1 m × 1 m × $15^\circ$ です。同じセルに入った姿勢のうち 1 つだけを残すため、**最適性は保証されません。** これが「hybrid」の代償です。

Dubins 曲線は [dubins.py](dubins.py) にあります。ランダムな姿勢ペア 500 組で終点誤差が $10^{-13}$ 以下であることを確認しました。

## 6. 実験

**条件**：[A\*](../01_astar/README.ja.md) と同じマップ、1 ステップの移動距離 1.5 m。全データの表は [results/tables.md](results/tables.md) にあります。

### 6.1 壁を考慮したヒューリスティック

![探索](results/search.png)

| 条件 | 展開ノード数 | 経路長 [m] | 時間 [s] |
| --- | ---: | ---: | ---: |
| 直線距離ヒューリスティック | 10696 | 90.6 | 9.1 |
| 壁を考慮したヒューリスティック | 2071 | 88.0 | 1.8 |

予測 1 の通りです。ノード数が 1/5 に減りました。直線距離だけでは壁の裏側の行き止まりまでくまなく探索してしまいます。

### 6.2 旋回に必要なスペース

出発点を壁に近づけながら、壁に正面を向けて出発しました。

| 壁までの距離 [m] | 6.0 | 6.2 | 6.4 | 6.6 | 6.8 | 7.0 |
| --- | --- | --- | --- | --- | --- | --- |
| 前進のみでの解 | なし | なし | なし | なし | あり | あり |

境界は 6.6 m と 6.8 m の間にあり、式 (6) の 6.70 m と一致します。距離が 5 m のときに後退を許可すると、少し下がってから向きを変えて脱出する経路が見つかります（上図の右側）。

### 6.3 車両は実際に追従できるか

![追従](results/tracking.png)

2 つの経路を [Pure Pursuit](../../02_control/02_pure_pursuit/README.ja.md) で速度 3 m/s にて追従しました。

| 経路 | 横方向誤差 RMS [m] | 最大横方向誤差 [m] | 走行中の最小余裕 [m] |
| --- | ---: | ---: | ---: |
| A\* | 0.480 | 1.924 | **-0.10（衝突）** |
| Hybrid A\* | 0.126 | 0.278 | 0.59 |

予測 3 の通りです。A\* は障害物を 2 m も膨張させて計画したにもかかわらず衝突しました。車両が経路の角を曲がりきれず、外側へ 1.9 m はみ出したためです。**衝突しない経路と、衝突しない走行は別物です。**

**まとめ**：車両モデルを探索に組み込むと計算コストは増えますが、優れたヒューリスティックがその大部分を取り戻してくれます。

## 7. 限界

- **経路が蛇行する**：操舵が 3 通りしかないため、直線区間でも左右にふらつきます。実際には[経路最適化](../05_path_optimization/README.ja.md)で滑らかに整えて使います。
- **曲率が不連続**：直線から円弧へ切り替わるときにハンドルを瞬間的に回す必要があり、低速でしか成り立ちません。
- **時間を扱わない**：動的な障害物は回避できません。

## 8. 確認問題

1. 計画で舵角限界の $35^\circ$ をすべて使ってしまうと、どのような問題が起きますか？

<details><summary>解答</summary>

最も急なカーブで制御器がさらに切り増す余裕がなくなります。外側にはみ出したときに戻れなくなり、計画上の安全余裕が失われます。

</details>

2. 最後につなぐ曲線を Dubins から Reeds-Shepp に変えると何が変わりますか？

<details><summary>解答</summary>

Reeds-Shepp 曲線は後退も含みます。駐車のように最後にバックが必要な目標姿勢では、より早く探索を終えられます。

</details>

## 参考文献

**論文**

1. D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, [Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments](https://doi.org/10.1177/0278364909359210), International Journal of Robotics Research, 2010 ([オープンアクセス版](https://ai.stanford.edu/~ddolgov/papers/dolgov_gpp_stair08.pdf))<br>2 つのヒューリスティックの組み合わせを解説した中核論文（無料リンクは 2008 年の先行論文）。
2. J. A. Reeds, L. A. Shepp, [Optimal Paths for a Car that Goes Both Forwards and Backwards](https://doi.org/10.2140/pjm.1990.145.367), Pacific Journal of Mathematics, 1990<br>後退を許した場合の最短経路に関する原典論文。
3. L. E. Dubins, [On Curves of Minimal Length with a Constraint on Average Curvature, and with Prescribed Initial and Terminal Positions and Tangents](https://doi.org/10.2307/2372560), American Journal of Mathematics, 1957<br>前進のみの最短経路が円弧と直線で構成されることを示した原典論文。

**さらに学ぶには**

- D. Dolgov, S. Thrun, M. Montemerlo, J. Diebel, *Practical Search Techniques in Path Planning for Autonomous Driving*, AAAI Workshop, 2008
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) の Hybrid A\* サンプル
