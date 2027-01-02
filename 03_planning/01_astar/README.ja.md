<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# A\*

> **一言要約**: スタートからの移動コストとゴールまでの推定残りコストを足し合わせ、最も有望なセルから順に探索する。
>
> **名称の由来**: A\* = エースター。最適性を表すアスタリスクを付けた名前
>
> **略語**: RRT（Rapidly-exploring Random Tree、急速探索ランダムツリー） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **先に読む**: なし · **実行**: リポジトリのルートで `pip install -e .` の後、`python 03_planning/01_astar/run.py`
>
> **試してみる**: [ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/astar/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/03_planning/01_astar/README.md)

![A\* 探索](../../assets/figures/astar_search.svg)

## 1. 直感

地図をグリッドに分割すると、経路探索は「次にどのセルを調べるか」という問題になる。Dijkstra はスタートに近いセルから全方向へ均等に広がっていく。A\* はそこにゴールまでの残り距離の推定値を加えることで、ゴール方向を優先的に探索する。

推定は外れることがある。そこで核となる問いは次の通りである。**速く探索しつつ最短経路を見落とさないためには、残り距離をどう推定すべきか？**

![動く例](results/animation.gif)

3 つの探索は同じ速さでセルを調べる。ヒューリスティックが大きいほど早くゴールに届くが、経路は少し長くなる。

## 2. 問題設定

- **入力**: 障害物マップ、スタート地点、ゴール地点
- **出力**: 衝突しない最短のグリッド経路
- **仮定**: 障害物は静止しており、車両は点であって、どの方向へも即座に曲がれる

車両の大きさは、障害物を 2 m 膨張させることで代わりに反映する。

| 記号 | 意味 |
| --- | --- |
| $n$ | グリッドのセル（ノード） |
| $g(n)$ | スタートから $n$ までの到達コスト |
| $h(n)$ | $n$ からゴールまでの残りコストの推定値（ヒューリスティック） |
| $h^\ast(n)$ | 残りコストの真値 |
| $w$ | ヒューリスティックの重み |
| $\varphi$ | グリッド軸から測ったゴールの方向 |

## 3. 数式の導出

**ステップ 1. 優先度を決める。** 次の値が最も小さいセルから展開する。

$$
f(n) = g(n) + w h(n) \qquad (1)
$$

$h = 0$ なら Dijkstra、 $w = 1$ なら A\*、 $w > 1$ なら重み付き A\*（Weighted A\*）である。

**ステップ 2. 最適性の条件を求める。** 推定値が真値を超えないとき、許容的（admissible）であるという。

$$
h(n) \le h^\ast(n) \qquad (2)
$$

$w = 1$ のとき、最適コスト $C^\ast$ を持つ経路の上には未展開のセル $n$ が常に存在し、そのセルは $f(n) \le g(n) + h^\ast(n) = C^\ast$ を満たす。したがって、コストが $C^\ast$ より大きいゴール経路がそのセルより先に選ばれることはない。

**ステップ 3. 重み付けの代償を求める。** 同じ論法により、 $w \ge 1$ ならば $f(n) \le g(n) + w h^\ast(n) \le w C^\ast$ となるため、見つかる経路のコスト $C$ は次を超えない。

$$
C \le w C^\ast \qquad (3)
$$

**ステップ 4. 8 近傍グリッドに適した推定値を作る。** 障害物がないとき、8 近傍グリッド上で実際にかかる距離がオクタイル距離（octile distance）である。

$$
h_{oct} = \max(|\Delta x|, |\Delta y|) + (\sqrt{2} - 1)\min(|\Delta x|, |\Delta y|) \qquad (4)
$$

直線距離（Euclidean）より常に大きいか等しく、かつ真値を超えないため、より正確な推定となる。

実装では一度展開したセルを再び開かない。直線距離とオクタイル距離は隣接セル間で移動コスト以上に減少しない（consistent である）ため、このようにしても上記の結論は保たれる。

## 4. 分析と予測

グリッド経路は決まった方向にしか進めない。方向 $\varphi$ $(0 \le \varphi \le 45^\circ)$ へ距離 1 だけ進むには $\Delta x = \cos\varphi$、 $\Delta y = \sin\varphi$ となるため、直線に対する長さの比は次になる。

$$
\rho_4 = \cos\varphi + \sin\varphi, \qquad \rho_8 = \cos\varphi + (\sqrt{2} - 1)\sin\varphi \qquad (5)
$$

8 方向移動での最大値は $\varphi = 22.5^\circ$ のとき 1.082 である。この式には**グリッドのサイズが含まれていない**。

> **予測**
> 1. 推定が正確であるほど展開するセルが減り、 $w = 1$ のときの経路コストはいずれも同じになる。
> 2. 重み付き A\* のコストは最適コストの $w$ 倍を超えない。
> 3. グリッドを細かくしても、経路は直線より最大 8.2% 長くなる。

## 5. 実装

[astar.py](astar.py) の核は 1 つの優先度付きキューである。

```python
new = cost[node] + length
if new < cost.get((i, j), np.inf) - 1e-12:
    cost[i, j], parent[i, j] = new, node
    count -= 1
    heapq.heappush(queue, (new + weight * heuristic(goal[0] - i, goal[1] - j), count, (i, j)))   # 式 (1)
```

`count` を減らしながら挿入することで、 $f$ が同じセルのうち最近追加されたものを先に取り出す。斜め移動は両隣の 2 セルがともに空いている場合のみ許可し、角をすり抜けないようにしている。

地図と衝突判定は [adlab/world.py](../../adlab/world.py) にあり、本章の他のプランナと共有している。

## 6. 実験

**条件**: 60 m × 40 m の空間に壁 2 つ、グリッド 0.5 m、8 方向。全表は [results/tables.md](results/tables.md) にある。

### 6.1 推定が探索量を決める

![ヒューリスティック](results/heuristics.png)

水色は展開したセルを示す。

| ヒューリスティック | 展開したセル数 | 最適比コスト | 上界 $w$ |
| --- | ---: | ---: | ---: |
| Dijkstra ($h = 0$) | 6906 | 1.000 | 1 |
| Euclidean | 4611 | 1.000 | 1 |
| Octile | 4464 | 1.000 | 1 |
| Octile, $w = 1.5$ | 3726 | 1.019 | 1.5 |
| Octile, $w = 3$ | 1555 | 1.032 | 3 |
| Octile, $w = 10$ | 1203 | 1.170 | 10 |

予測 1 と 2 は正しい。実際の損失は上界よりはるかに小さく、 $w = 3$ であれば探索量は約 1/3 になり、長さは 3.2% 増えるだけである。

許容的な推定値同士では差が小さい。壁が道を塞ぐ地図では、直線距離もオクタイル距離も**壁を知らない**ためである。

### 6.2 細かいグリッドでも解決できない誤差

![方向別の長さ](results/directions.png)

障害物のない空間で方向 $22.6^\circ$ のゴールまで進んだ結果である。

| グリッドサイズ [m] | 予測比率 | 測定比率 | Dijkstra が展開したセル数 |
| ---: | ---: | ---: | ---: |
| 2 | 1.0824 | 1.0824 | 589 |
| 1 | 1.0824 | 1.0824 | 2297 |
| 0.5 | 1.0824 | 1.0824 | 9073 |
| 0.25 | 1.0824 | 1.0824 | 36067 |

予測 3 も正しい。セル幅を半分にすると計算量は 4 倍になるが、経路長はそのまま変わらない。問題は解像度ではなく**移動できる方向の数**にある。

**まとめ**: ヒューリスティックは速度を、移動方向の集合は経路の品質を決める。

## 7. 限界

- **車両が追従できない**: 経路が $45^\circ$ や $90^\circ$ に急折れする。[Hybrid A\*](../02_hybrid_astar/README.ja.md) がこの問題を扱う。
- **次元が増えると遅くなる**: セルの数が次元に対して指数関数的に増加する。[RRT\*](../03_rrt_star/README.ja.md) はグリッドの代わりにサンプリングを用いる。
- **地図が変わると最初から解き直す**: D\* Lite のような手法は変化した部分だけを再計算する。

## 8. 確認問題

1. 8 近傍グリッドでマンハッタン距離 $|\Delta x| + |\Delta y|$ をヒューリスティックに使うとどうなるか？

<details><summary>答え</summary>

斜めに 1 セル進む実際のコストは $\sqrt{2}$ であるのに対し推定値は 2 になるため、式 (2) に反する。その結果、最短経路を見逃す可能性がある。推定値は真値の $\sqrt{2}$ 倍を超えないため、損失は最大 $\sqrt{2}$ 倍となる。

</details>

2. $h = h^\ast$ ならば A\* はいくつのセルを展開するか？

<details><summary>答え</summary>

最短経路が 1 つだけであれば、その経路上のセルだけを展開する。他のセルは $f$ が $C^\ast$ より大きくなるためである。優れたヒューリスティックを作ることは、あらかじめ問題を解くことに等しい。

</details>

## 参考文献

**論文**

1. P. E. Hart, N. J. Nilsson, B. Raphael, [A Formal Basis for the Heuristic Determination of Minimum Cost Paths](https://doi.org/10.1109/TSSC.1968.300136), IEEE Transactions on Systems Science and Cybernetics, 1968<br>A\* の原論文。最適性の条件と証明。
2. E. W. Dijkstra, [A Note on Two Problems in Connexion with Graphs](https://doi.org/10.1007/BF01386390), Numerische Mathematik, 1959<br>ヒューリスティックが 0 のときの基準アルゴリズム。
3. R. Dechter, J. Pearl, [Generalized Best-First Search Strategies and the Optimality of A\*](https://doi.org/10.1145/3828.3830), Journal of the ACM, 1985<br>ヒューリスティックが探索するノード数をどのように決めるか。

**さらに読む**

- [PathPlanning](https://github.com/zhm-real/PathPlanning): 探索ベースプランナの実装集
