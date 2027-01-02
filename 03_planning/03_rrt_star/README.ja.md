<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# RRT と RRT\*

> **一言まとめ**：ランダムにサンプリングした点に向かって木を伸ばし、RRT\* では新しい点が加わるたびに周囲の枝をより短くなるようつなぎ替える。
>
> **名称の由来**：RRT = Rapidly-exploring Random Tree（急速に広がるランダム木）
>
> **略語**：CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[A\*](../01_astar/README.ja.md) · **実行**：リポジトリのルートで `pip install -e .` を実行後、`python 03_planning/03_rrt_star/run.py`（約 1〜3 分）
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/rrt_star/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/03_planning/03_rrt_star/README.md)

![RRT\* のつなぎ替え](../../assets/figures/rrt_rewire.svg)

## 1. 直感

A\* は空間を格子で隙間なく分割する。次元が増えるとセル数が爆発的に増えてしまう。RRT は格子を捨ててランダムに点を打ち、最も近い枝をその方向へ少しずつ伸ばす。広い自由空間の方向へと枝が急速に広がっていく。

しかし、最初に見つかった経路が良い経路である保証はない。**サンプル数を増やし続ければ、経路も良くなり続けるのだろうか？** RRT と RRT\* はこの問いで分かれる。

![アニメーション例](results/animation.gif)

同じ乱数列で 2 つの木を育てる。RRT は最初に見つかった経路で止まり、RRT\* は枝をつなぎ替えながら経路を短くし続ける。

## 2. 問題設定

- **入力**：障害物マップ、始点、終点、サンプル数
- **出力**：衝突しない経路
- **仮定**：障害物は静止しており、車両は質点とみなし、2 点間は直線で結べる

| 記号 | 意味 |
| --- | --- |
| $x_{rand}$ | ランダムにサンプリングした点 |
| $x_{new}$ | 木に新しく追加する点 |
| $c(x)$ | 始点から枝に沿って $x$ まで到達するコスト |
| $\eta$ | 1 ステップで伸ばす最大長（5 m） |
| $r_n$ | 点が $n$ 個のときの近傍探索半径 |
| $A$ | 自由空間の面積 |

## 3. 式の導出

**ステップ 1：枝を伸ばす（RRT）。** 最も近い点 $x_{near}$ から $x_{rand}$ の方向へ最大 $\eta$ だけ進む。

$$
x_{new} = x_{near} + \min\left(1, \frac{\eta}{\lVert x_{rand} - x_{near} \rVert}\right)(x_{rand} - x_{near}) \qquad (1)
$$

RRT はここで終わる。一度決まった親ノードは二度と変わらない。

**ステップ 2：最良の親を選ぶ（RRT\*）。** 半径 $r_n$ 以内の近傍のうち、衝突せずに結べて総コストが最小になる点を親にする。

$$
c(x_{new}) = \min_{x \in X_{near}} \left( c(x) + \lVert x_{new} - x \rVert \right) \qquad (2)
$$

**ステップ 3：周囲をつなぎ替える（RRT\*）。** 逆に、 $x_{new}$ を経由した方が短くなる近傍点があれば、その親を $x_{new}$ に変更する。

$$
c(x_{new}) + \lVert x - x_{new} \rVert < c(x) \qquad (3)
$$

**ステップ 4：近傍の範囲を決める。** 点が増えるにつれて半径を小さくして計算量を抑えつつ、縮めすぎて良い接続を見逃さないようにする。2 次元で最適性を保証する範囲は次の通りである（Karaman と Frazzoli, 2011）。

$$
r_n = \min\left(\eta, \gamma\sqrt{\frac{\ln n}{n}}\right), \qquad \gamma > 2\sqrt{\frac{3}{2}}\sqrt{\frac{A}{\pi}} \qquad (4)
$$

この範囲に入る点の数は平均で $\ln n$ に比例するため、サンプル数が増えても 1 回に調べる近傍数は緩やかにしか増えない。

## 4. 分析と予測

**RRT**：ゴールへ向かう枝が一度できると親が変わらない。より短い枝が通るべき場所はすでに別の枝に占められている。最適でない値にとどまる確率が 1 であることが証明されている。

**RRT\***：サンプル数を無限に増やすと最短経路に収束する。

**狭い通路**：幅 $w$ の通路を通るには、その内部を狙ったサンプルが必要になる。確率は通路の面積、すなわち $w$ に比例するため、必要なサンプル数はおよそ

$$
N \propto \frac{1}{w} \qquad (5)
$$

> **予測**
> 1. RRT の経路長はサンプル数を増やしても最適値より長いままとどまる。
> 2. RRT\* の経路長は最適値に近づく。
> 3. 通路の幅を半分にすると、必要なサンプル数は約 2 倍になる。

## 5. 実装

両手法は [rrt_star.py](rrt_star.py) の単一の関数に実装されており、`star` フラグで切り替わる。RRT\* で追加される部分は次の通りである。

```python
radius = min(STEP, gamma * np.sqrt(np.log(count + 1) / (count + 1)))                  # 式 (4)
candidate = near[np.argmin(cost[near] + gap[near])]                                   # 式 (2)
...
shorter = cost[index] + gap[other]
if shorter < cost[other] - 1e-9:                                                      # 式 (3)
    parent[other] = index
    _shift(cost, children, other, shorter - cost[other])
```

親を変えると、その配下にあるすべての枝のコストも変わる。`_shift` がこれを伝播させる。この処理を省くと古い大きなコストが残り、誤ったつなぎ替え判定をしてしまう。

比較基準となる厳密な最短距離は `shortest_path` で求める。矩形障害物の間の最短経路は常に矩形の角でのみ曲がるため、角同士を結んだグラフ上で探索すれば求まる。

## 6. 実験

**条件**：[A\*](../01_astar/README.ja.md) と同じマップ（障害物を 2 m 膨張）、 $\eta$ = 5 m、5% の確率でゴールを直接狙う、シード 15 個。全データの表は [results/tables.md](results/tables.md) にある。

### 6.1 サンプルを増やすと経路は良くなるか

![収束グラフ](results/convergence.png)

最短距離は 83.35 m である。値は最短距離に対する比率の中央値。

| 手法 | サンプル 500 | 1000 | 2000 | 3000 |
| --- | ---: | ---: | ---: | ---: |
| RRT | 1.439 | 1.439 | 1.439 | 1.439 |
| RRT\* | 1.108 | 1.043 | 1.025 | 1.019 |

予測 1 と 2 が当たっている。RRT はサンプルを 6 倍に増やしても中央値が 44% 長いまま動かない。RRT\* は同じサンプル数で差を 1.9% まで縮めた。

RRT\* の結果は同じマップ上の A\* よりも短い。A\* の経路は 87.91 m で最短より 5.5% 長い。格子の方向制限がないためである。

### 6.2 狭い通路

![狭い通路](results/passage.png)

厚さ 4 m の壁の中央に隙間を作り、最初の経路を見つけるまでのサンプル数を計測した。RRT を用い、シードは 40 個である。

| 通路の幅 [m] | サンプル数（中央値） | 90 パーセンタイル |
| ---: | ---: | ---: |
| 8 | 49 | 161 |
| 4 | 62 | 309 |
| 2 | 190 | 954 |
| 1 | 758 | 4258 |
| 0.5 | 2286 | 16826 |

**予測 3 は方向性は合っていたが大きさが外れた。** 両対数グラフの傾きは -1 ではなく -1.47 であり、狭い側では幅が半分になるとサンプル数が 3〜4 倍に増えた。式 (5) では通路内に点を 1 つ打てばよいと考えていた。実際にはその点に向かって伸ばす**線分も**壁に当たってはならず、通路が狭いほど通過できる方向の範囲も同時に狭まる。2 つの条件が重なって傾きが -1 より急になったと考えられる。

平均的な性能だけでなくばらつきも問題である。幅 0.5 m では 10 回に 1 回は 16,000 個以上のサンプルが必要になった。

**まとめ**：RRT\* のつなぎ替えは「見つけた」を「どんどん良くなる」に変える。しかし、狭い道を見つける能力自体は変えられない。

## 7. 限界

- **毎回結果が変わる**：同じ状況でも異なる経路が出得るため、公道走行での検証が難しい。
- **最適性は無限サンプルでのみ保証される**：限られた時間内での品質保証はない。
- **車両の旋回限界を知らない**：直線の代わりに Dubins 曲線で結べば解決できる。[Hybrid A\*](../02_hybrid_astar/README.ja.md) の `dubins.py` がその材料になる。

## 8. 確認問題

1. ゴールを直接狙う確率を 5% から 100% に上げるとどうなるか？

<details><summary>解答</summary>

木がゴール方向へばかり伸びて壁にぶつかると、それ以上進めなくなる。ランダムなサンプルが壁を迂回する方法を見つける役割を果たしている。

</details>

2. 式 (4) で半径を縮めず $\eta$ に固定すると、最適性はどうなるか？

<details><summary>解答</summary>

最適性は維持される。ただし半径内の点の数が $n$ に比例して増えるため、点を 1 つ追加するたびの計算が次第に遅くなる。

</details>

## 参考文献

**論文**

1. S. M. LaValle, [Rapidly-Exploring Random Trees: A New Tool for Path Planning](https://lavalle.pl/papers/Lav98c.pdf), TR 98-11, Iowa State University, 1998<br>RRT の原論文。
2. S. Karaman, E. Frazzoli, [Sampling-based Algorithms for Optimal Motion Planning](https://doi.org/10.1177/0278364911406761), International Journal of Robotics Research, 2011 ([無料公開版](https://arxiv.org/abs/1105.1186))<br>RRT は最適解に収束せず、RRT\* は収束することを示した分析。
3. Y. Kuwata, S. Karaman, J. Teo, E. Frazzoli, J. P. How, G. Fiore, [Real-Time Motion Planning With Applications to Autonomous Urban Driving](https://doi.org/10.1109/TCST.2008.2012116), IEEE Transactions on Control Systems Technology, 2009<br>RRT を実際の都市部自動運転に適用した例。

**さらに学ぶには**

- [PathPlanning](https://github.com/zhm-real/PathPlanning)：サンプリングベースプランナの実装集
