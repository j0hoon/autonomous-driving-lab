<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# プランナの総合比較

> **一言まとめ**：5 種類のプランナが生成した経路を、同じ車両と同じ制御器で実際に走行させて比較する。
>
> **略語**：RRT（Rapidly-exploring Random Tree、高速探索ランダム木）· QP（Quadratic Programming、二次計画法）· LQR（Linear Quadratic Regulator、線形二次レギュレータ） · CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **前提知識**：[A\*](../01_astar/README.ja.md)、[Hybrid A\*](../02_hybrid_astar/README.ja.md)、[RRT\*](../03_rrt_star/README.ja.md)、[Frenet Lattice](../04_frenet_lattice/README.ja.md)、[最適化に基づく経路生成](../05_path_optimization/README.ja.md) · **実行**：リポジトリルートで `pip install -e .` の後、`python 03_planning/06_comparison/run.py`
>
> **試してみる**：[ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/planning_comparison/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/03_planning/06_comparison/README.md)

## 1. 何を比較するか

| プランナ | 探索手法 | 車両の旋回限界 | 最適性 | 適した環境 |
| --- | --- | --- | --- | --- |
| A\* | グリッド | 考慮しない | グリッド内で最適 | 開けた空間、大まかな経路 |
| RRT\* | ランダムサンプリング | 考慮しない | サンプル数が無限大のとき最適 | 高次元空間 |
| Hybrid A\* | モーションプリミティブ・グリッド | 守る | 保証なし | 駐車場、低速 |
| Frenet Lattice | あらかじめ定めた候補 | 検査して除外 | 候補内で最適 | 道路 |
| QP | 連続最適化 | 2 階微分で制限 | 通路内で最適 | 道路 |

![動くサンプル](results/animation.gif)

破線は計画経路、実線は Pure Pursuit で実際に走行した軌跡である。A\* の折れ曲がった角で車両が大きく外れている。

## 2. 公平な比較方法

計画経路の長さだけを比較すると、車両が追従できない経路が勝ってしまう。そのため、すべての経路を**実際に追従した結果**で評価する。

- 前提環境の異なるプランナを無理に一列に並べるのではなく、開けた空間と道路に分けて比較する。
- 制御器には [Pure Pursuit](../../02_control/02_pure_pursuit/README.ja.md) と [LQR](../../02_control/04_lqr/README.ja.md) の 2 つを用いる。片方の制御器だけに有利な経路を見分けるためである。
- 車両は操舵遅れと操舵角限界を持つ共通モデルとし、経路の開始方向を向いて発進する。

全体の表は [results/tables.md](results/tables.md) にある。

## 3. 開けた空間

![開けた空間](results/open_space.png)

壁 2 枚、3 m/s。A\* と RRT\* は障害物を 2 m 膨張させて計画した。

| プランナ | 計画時間 [ms] | 長さ [m] | Pure Pursuit 最大横誤差 [m] | LQR 最大横誤差 [m] | 最小余裕 (Pure Pursuit / LQR) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| A\* | 48 | 87.9 | 1.924 | 5.397 | **-0.10 / -1.86（衝突）** |
| RRT\* | 550 | 84.5 | 0.432 | 2.909 | 1.02 / 1.54 |
| Hybrid A\* | 916 | 85.4 | **0.278** | **2.031** | 0.59 / 0.60 |

- **最も速い A\* の経路は、両方の制御器で衝突した。** $90^\circ$ に折れ曲がった角が原因である。
- RRT\* の経路にも折れ曲がりはあるが角度が緩やかなため、Pure Pursuit が角を丸く削りながらうまく通過する。この結果は 1 つのシードによる値であり、サンプルによって変化する。
- LQR の誤差は Pure Pursuit よりはるかに大きい。LQR は**現在位置の曲率**しか見ないため急カーブへの反応が遅れ、その後ステアリング限界 $35^\circ$ に突き当たって立て直せない。前方を見据える Pure Pursuit はあらかじめ舵を切り始める。

Hybrid A\* はここでは前進のみを許可した。本実験の制御器が前進走行のみに対応しているためである。

## 4. 道路

![道路](results/road.png)

障害物 3 個、10 m/s。

| プランナ | 計画時間 [ms] | 最大曲率 [1/m] | Pure Pursuit 最大横誤差 [m] | LQR 最大横誤差 [m] | 最小余裕 (Pure Pursuit / LQR) [m] |
| --- | ---: | ---: | ---: | ---: | ---: |
| Lattice | 581（走行全体） | 0.015 | **0.057** | **0.293** | 0.28 / 0.16 |
| QP | 124（QP 8 回） | 0.040 | 0.120 | 0.539 | **0.54 / 0.37** |

両プランナとも両制御器で安全に完走したが、性質は異なる。

- **Lattice** は滑らかだが障害物に近づきやすい。計画時は 0.3 m の余裕を確保していたが、追従誤差が加わって LQR では 0.16 m まで縮まった。
- **QP** は基準経路へ素早く戻ろうとするため曲率は大きくなるが、余裕は広い。走行通路を長方形で確保するため、障害物の丸い角まで余白を空けられるからである。

計画時間の直接比較は難しい。Lattice は 0.2 秒ごとに再計画した時間の合計（1 回あたり約 6 ms）であり、QP は道路全体を一度に計画した時間である。

## 5. 結論

1. **計画時の余裕は追従誤差より大きくなければならない。** A\* はこれを満たせず衝突し、Lattice は余裕のほぼ半分を追従誤差で失った。
2. **プランナと制御器は切り離して選べない。** 同じ経路であっても、制御器によって最大横誤差が 3〜7 倍変わった。
3. **車両モデルはどこかに必ず組み込まなければならない。** 探索に組み込むか（Hybrid A\*）、候補を振るい落とすか（Lattice）、制約として与える（QP）。組み込まなければ、制御器がそのツケを払うことになる。

| 状況 | 推奨 |
| --- | --- |
| 駐車場のように構造のない低速空間 | Hybrid A\* の後に QP で平滑化 |
| 車線のある道路、素早い応答 | Frenet Lattice |
| 車線のある道路、狭い通路 | 通路を先に選んで QP |
| 高次元空間やマップをグリッドに分けにくい場合 | RRT\* |

## 6. 実験

- 障害物は静止している。移動障害物には予測と時間軸に沿った計画が必要になる。
- 環境ごとにシナリオが 1 つしかないため、数値のわずかな差で順位付けすることはできない。
- 制御器はこの実験に合わせて再チューニングしていない。チューニングすれば LQR の誤差は減らせる可能性があるが、操舵限界はそのまま残る。
- 車両位置は正確に把握できていると仮定している。
- 計算時間は 1 台の PC で計測した Python コードの値であるため、相対的な大きさの参考程度にとどめる。

## 参考文献

**論文**

1. B. Paden, M. Čáp, S. Z. Yong, D. Yershov, E. Frazzoli, [A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles](https://doi.org/10.1109/TIV.2016.2578706), IEEE Transactions on Intelligent Vehicles, 2016 ([無料公開版](https://arxiv.org/abs/1604.07446))<br>プランナの完全性・最適性・計算量を理論的に比較したサーベイ。
2. D. González, J. Pérez, V. Milanés, F. Nashashibi, [A Review of Motion Planning Techniques for Automated Vehicles](https://doi.org/10.1109/TITS.2015.2498841), IEEE Transactions on Intelligent Transportation Systems, 2016<br>探索・サンプリング・補間・最適化に分けた分類。
3. M. Althoff, M. Koschi, S. Manzinger, [CommonRoad: Composable Benchmarks for Motion Planning on Roads](https://doi.org/10.1109/IVS.2017.7995802), IEEE Intelligent Vehicles Symposium, 2017<br>モデル・コスト・シナリオを固定して公平に比較する方法。
