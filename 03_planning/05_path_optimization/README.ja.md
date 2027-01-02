<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 最適化に基づく経路計画

> **一行要約**: 経路を点の列として表し、通行可能な範囲内で最も滑らかな形状を QP で一度に求める。
>
> **略語**: QP（Quadratic Programming、二次計画法）· OSQP（Operator Splitting Quadratic Program、QP を解く公開ライブラリ）· ST（Station-Time、経路に沿った距離と時間） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**: [最小二乗法と QP](../../00_foundations/02_least_squares_qp/README.ja.md)、[Frenet Lattice プランナー](../04_frenet_lattice/README.ja.md) · **実行**: リポジトリルートで `pip install -e .` の後、`python 03_planning/05_path_optimization/run.py`
>
> **試してみる**: [ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/path_optimization/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/03_planning/05_path_optimization/README.md)

![コリドーと経路](../../assets/figures/path_corridor.svg)

## 1. 直観

Lattice ではあらかじめ用意した形状の中から選んだ。今回は形状を決めない。道路に沿って一定間隔で点を配置し、各点が左右に動ける範囲を定めたうえで、最も滑らかにつながる位置をまとめて求める。両側の壁の間に弾性のある定規を入れて手を放すようなものだ。

この問題は QP であるため、唯一の最適解を高速に求められる。ただし、障害物を左に避けるか右に避けるかは先に決めておく必要がある。核心となる問いはこれだ。**最適化は何を解いてくれ、何を人間（または上位計画）が決めるべきか？**

![動く例](results/animation.gif)

中央の障害物が横方向に動く。経路は少しずつ変化していき、ある瞬間に反対側へ丸ごと跳ぶ。

## 2. 問題定義

- **入力**: 基準経路、各点の下限と上限 $l_i, u_i$、目標横位置 $r_i$
- **出力**: 各点の横位置 $d_i$
- **仮定**: 基準経路から外れる角度が小さく、障害物は静止している

| 記号 | 意味 |
| --- | --- |
| $h$ | 点の間隔 (0.5 m) |
| $N$ | 点の数 |
| $w_0, w_2, w_3$ | 横位置、2 階微分、3 階微分の重み |
| $D_k$ | $k$ 階微分を作る差分行列 |
| $\omega$ | 基準経路に沿った空間周波数 (rad/m) |
| $\lambda$ | 波長 $2\pi/\omega$ |

## 3. 数式導出

**ステップ 1. 滑らかさを微分で表す。** 外れる角度が小さければ、経路の曲率は道路の曲率に $d$ の 2 階微分を加えた値になる。

$$
\kappa \approx \kappa_r + d'' \qquad (1)
$$

したがって $d''$ が小さければ操舵角が少なくて済み、 $d'''$ が小さければハンドルをゆっくり回すことになる。

**ステップ 2. コストを書く。** 点の間の微分は差分で近似する。 $d''$ は $(d_{i-1} - 2d_i + d_{i+1})/h^2$ である。

$$
J = h\left( w_0 \lVert d - r \rVert^2 + w_2 \lVert D_2 d \rVert^2 + w_3 \lVert D_3 d \rVert^2 \right) \qquad (2)
$$

**ステップ 3. 制約を書く。**

$$
l_i \le d_i \le u_i, \qquad |(D_2 d)_i| \le d''_{max} \qquad (3)
$$

**ステップ 4. QP に整理する。** 式 (2) を展開すると $\frac{1}{2}d^T P d + q^T d$ となり、

$$
P = 2h(w_0 I + w_2 D_2^T D_2 + w_3 D_3^T D_3), \qquad q = -2h w_0 r \qquad (4)
$$

$w_0 > 0$ であれば $P$ は正定値となるため、制約を満たす点が存在する限り最適解は唯一となる。また各点は近傍の点としか結びつかないため、 $P$ は対角線付近のみに非ゼロ要素が詰まった行列になる。

## 4. 分析と予測

**平滑化はローパスフィルタである。** 制約がなく $w_3 = 0$ のとき、最適条件は $w_0(d - r) + w_2 d'''' = 0$ である。目標として $r = \sin(\omega s)$ を入力すると、振幅は次の倍率に減衰する。

$$
G(\omega) = \frac{1}{1 + (w_2/w_0)\omega^4} \qquad (5)
$$

振幅が半分になる波長は $\lambda_{1/2} = 2\pi(w_2/w_0)^{1/4}$ である。この波長を 2 倍にするには重みを 16 倍にする必要がある。点の間隔が有限であるため、厳密に比較するときは $\omega$ の代わりに $2\sin(\omega h/2)/h$ を用いる。

**左右の選択は非凸である。** 障害物の左側を通る経路と右側を通る経路の平均は、障害物を突き抜けてしまう。そのため障害物が $k$ 個あれば、 $2^k$ 個の QP を別々に解かなければならない。

> **予測**
> 1. ゲインは式 (5) に従う。 $w_2/w_0 = 200$ であれば波長 23.6 m で半分になる。
> 2. 行列が帯状であるため、計算時間は点の数に比例する。
> 3. 左右の選択によってコストは大きく変わる。

## 5. 実装

[path_qp.py](path_qp.py) では差分行列を疎行列として作成し、OSQP に渡している。

```python
hessian = 2.0 * h * (weights.offset * sparse.eye(n) + weights.second * second.T @ second
                     + weights.third * third.T @ third)                               # 式 (4)
constraints = sparse.vstack([sparse.eye(n), h**2 * second], format="csc")             # 式 (3)
```

2 つ目の制約に $h^2$ を掛けているのは、すべての行のスケールを揃えるためである。OSQP のような一次法は、行ごとの大きさが大きく異なると収束が遅くなる。

車両の長さは、コリドーを前方に 2.7 m 伸ばすことで反映する。後輪軸が障害物より 2.7 m 手前にあるとき、車両の先端はすでに障害物の横に位置しているためである。

## 6. 実験

**条件**: 間隔 0.5 m、 $(w_0, w_2, w_3) = (1, 200, 2000)$、 $d''_{max}$ = 0.1 1/m。全表は [results/tables.md](results/tables.md) にある。

### 6.1 平滑化の正体

![平滑化](results/smoothing.png)

制約なしで $w_3 = 0$ とし、正弦波を入力した。

| 波長 [m] | 予測ゲイン | 実測ゲイン |
| ---: | ---: | ---: |
| 10 | 0.0316 | 0.0316 |
| 20 | 0.3401 | 0.3401 |
| 25 | 0.5568 | 0.5568 |
| 40 | 0.8916 | 0.8916 |
| 80 | 0.9924 | 0.9924 |

予測 1 が小数点以下 4 桁まで一致している。この式を使えば、重みを勘で選ぶ必要がなくなる。取り除きたい揺れの波長を先に決め、 $w_2/w_0$ を逆算すればよい。

### 6.2 左右の選択

![左右の選択](results/sides.png)

[Lattice](../04_frenet_lattice/README.ja.md) と同じ道路で 8 通りの組み合わせをすべて解いた。

| 通過方向 | コスト | 最大横位置 [m] |
| --- | ---: | ---: |
| 右-左-右 | **161.5** | 2.14 |
| 左-左-右 | 242.6 | 3.26 |
| 右-左-左 | 259.0 | 3.37 |
| 右-右-右 | 290.6 | 3.60 |
| 左-左-左 | 340.1 | 3.37 |
| 左-右-右 | 374.4 | 3.60 |
| 右-右-左 | 390.8 | 3.60 |
| 左-右-左 | 474.6 | 3.60 |

予測 3 が正しい。最悪の選択のコストは最良の選択の 2.9 倍である。8 つともそれぞれの QP の中では**最適解**だ。ソルバーが「最適」と答えても、それは与えたコリドーの中での話に過ぎない。

この道路では、障害物ごとに回避量が少なくて済む側を選んだものが全体でも最良となった。障害物同士の間隔が約 40 m と広いためである。間隔が近いと、手前の選択が後ろのコストを変えてしまうため、この方法は通用しないことがある。

### 6.3 計算時間

| 点の数 | 時間 [ms] |
| ---: | ---: |
| 200 | 6.9 |
| 400 | 7.8 |
| 800 | 9.3 |
| 1600 | 12.8 |
| 3200 | 19.8 |

固定コストを加味すると予測 2 が成り立つ。結果はおよそ $6 + 0.0043N$ ms の直線に近い。点が数百個の通常の問題では、解く時間よりもソルバーを準備する固定時間の方が大きい。

**まとめ**: QP は定められたコリドー内の滑らかさを完璧に解いてくれるが、どのコリドーを通るかは決めてくれない。

## 7. 限界

- **組み合わせが指数的に増える**: 障害物が 10 個あれば 1024 通りになる。実際のシステムは動的計画法や Lattice で先にコリドーを選ぶ。
- **経路のみを扱い、速度は扱わない**: 同じ手法で $s(t)$ を解く速度最適化を後ろにつなぐのが一般的である。
- **式 (1) は近似である**: 大きく外れたり道路の曲率が大きかったりすると誤差が大きくなる。
- **時間を知らない**: 障害物が動く場合は、いつ通過するかも決めなければならない。[ST グラフ速度計画](../07_speed_planning/README.ja.md) が同じ構造を時間軸に適用している。

## 8. 確認問題

1. 波長 10 m の揺れを 1/10 以下に抑えるには、 $w_2/w_0$ はいくら以上であるべきか？

<details><summary>解答</summary>

$1 + (w_2/w_0)\omega^4 \ge 10$ でなければならない。 $\omega = 2\pi/10 = 0.628$ なので、 $w_2/w_0 \ge 9/0.156 \approx 58$ となる。

</details>

2. $w_0 = 0$ と置くと何が問題になるか？

<details><summary>解答</summary>

直線 $d = a + bs$ は 2 階微分も 3 階微分も 0 になるためコストが 0 になる。制約に引っかからない限りすべての直線が同じように良くなるため、解が一意に定まらない。

</details>

## 参考文献

**論文**

1. Y. Zhang, H. Sun, J. Zhou, J. Pan, J. Hu, J. Miao, [Optimal Vehicle Path Planning Using Quadratic Optimization for Baidu Apollo Open Platform](https://doi.org/10.1109/IV47402.2020.9304787), IEEE Intelligent Vehicles Symposium, 2020（[無料公開版](https://arxiv.org/abs/2112.02132)）<br>コリドー内で経路を QP により解く手法の核心論文。
2. P. Bender, Ö. Ş. Taş, J. Ziegler, C. Stiller, [The Combinatorial Aspect of Motion Planning: Maneuver Variants in Structured Environments](https://doi.org/10.1109/IVS.2015.7225909), IEEE Intelligent Vehicles Symposium, 2015（[無料公開版](https://publikationen.bibliothek.kit.edu/1000135905)）<br>左と右の選択がなぜ別の問題になるのかを論じている。
3. H. Fan et al., [Baidu Apollo EM Motion Planner](https://arxiv.org/abs/1807.08048), arXiv, 2018<br>どちら側を通るか先に決め、QP で滑らかに整える 2 段階構成。

**さらに読む**

- B. Stellato ら, *OSQP: An Operator Splitting Solver for Quadratic Programs*, Mathematical Programming Computation, 2020
