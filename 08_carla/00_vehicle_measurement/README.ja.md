<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# CARLA 車両測定

> **一行要約**：シミュレータの車を鵜呑みにせず実測する。いくつか測れば、小さなモデルでその車の挙動をほぼそのまま再現できる。
>
> **名称の由来**：CARLA（Car Learning to Act、自動運転シミュレータ）。ゲームエンジンの上で車の物理演算まで行う。
>
> **先に読む**：[Kinematic Bicycle Model](../../01_vehicle_models/01_kinematic_bicycle/README.ja.md)、[Dynamic Bicycle Model](../../01_vehicle_models/02_dynamic_bicycle/README.ja.md) · **実行**：CARLA 0.9.16 サーバを起動し `pip install -e . carla==0.9.16` の後、`python 08_carla/00_vehicle_measurement/run.py --port 2000`（約 35 秒）。サーバなしでは `--replot` で保存済みの測定値から表と図だけを再生成できる。

![斜めに旋回する車](../../assets/figures/carla_measurement.svg)

## 1. 直感

02 章から 07 章までの車は、私たちが書いた式どおりに動いていた。ホイールベースは 2.7 m、操舵遅れは 0.2 秒だと**決めていた**。CARLA の車は私たちが決めたわけではない。タイヤもエンジンもある。前の章の制御器をここで使うには、まずこの車がどんな車なのかを知る必要がある。

実車を初めて受け取ったときと同じである。広い平地に置いてハンドルを切り、ペダルを踏み、出てきた数値を記録する。

![動きの例](results/animation.gif)

25 m/s で同じ角度だけハンドルを切った。橙色が測定値から作ったモデル、青が CARLA、灰色が前の章で使った運動学モデルである。橙色と青はほぼ重なっている。

## 2. 問題設定

- **対象**：CARLA 0.9.16 の `vehicle.tesla.model3`、乾燥した平地、物理演算ステップ 0.005 秒
- **入力**：スロットルとブレーキ（0〜1）、ステアリング（-1〜1）、0.05 秒ごと
- **出力**：前の章の `VehicleParams` に入れる値、および CARLA の代わりとなる小さなモデル

CARLA とこのリポジトリでは約束事が異なる。[bridge.py](../bridge.py) がその違いをすべて吸収する。

| | このリポジトリ | CARLA |
| --- | --- | --- |
| 座標系 | 左が $+y$ | 右が $+y$ |
| 車の位置 | 後車軸の中心 | 車体の中央付近 |
| 操舵 | 前輪角度 [rad] | 最大角に対する割合、内輪基準 |
| 加速 | 加速度 [m/s²] | ペダルの踏み込み量 |

| 記号 | 意味 | 値 |
| --- | --- | --- |
| $L$ | ホイールベース | 3.005 m |
| $a, b$ | 重心から前軸・後軸までの距離 | $b \approx$ 1.69 m |
| $c$ | 荷重 1 N あたりのタイヤ剛性 | 14.07 /rad |
| $\rho$ | 慣性比 $I_z / (m a b)$ | 0.78 |
| $\alpha$ | スリップ角 | |
| $r$ | ヨーレート | |

## 3. 数式の導出

**ステップ 1. タイヤの剛性は荷重に比例する。** CARLA は車の物理演算を PhysX に任せている。公開されている PhysX のコードでは、タイヤ 1 本の横剛性は静止荷重 $F_z$ と 2 つの設定値（`lat_stiff_value` = 20、`lat_stiff_max_load` = 3）で決まる。荷重が静止状態と同じなら次のようになる。

$$
C = c F_z, \qquad c = 20\left(1 - \frac{1}{3} + \frac{1}{27}\right) = 14.07 \qquad (1)
$$

**ステップ 2. 前後が同じだけ横滑りする。** 定常旋回では、各車軸が自分の支える荷重の割合だけ横に押す。剛性も同じ割合なので荷重と質量が打ち消し合い、スリップ角は前後で等しくなる。

$$
\alpha_f = \alpha_r = -\frac{a_y}{c g} \qquad (2)
$$

前後が等しければ[アンダーステア勾配](../../01_vehicle_models/02_dynamic_bicycle/README.ja.md#4-分析と予測)は 0 である。すなわち定常旋回のヨーレートは運動学モデル $r = v\tan\delta / L$ と一致する。

**ステップ 3. 代わりに車は斜めを向いて回る。** 後輪が $\alpha_r$ だけ横滑りするため、車体は進行方向よりカーブの内側を向く。曲率 $\kappa$ の経路を正確に追従するときの方位角誤差は次の通りである。

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (3)
$$

**ステップ 4. 旋回は遅れて始まる。** ヨー方向の運動方程式に式 (1) を代入すると 1 次遅れになる。

$$
\dot r = \frac{1}{\tau}\left(\frac{v\tan\delta}{L} - r\right), \qquad \tau = \rho\frac{v}{c g} \qquad (4)
$$

前の章の車はハンドルが遅かった。この車は**車体の応答が遅れ、速いほどさらに遅れる。**

## 4. 分析と予測

> **予測**
> 1. 定常旋回のヨーレートは速度によらず運動学モデルと一致する。
> 2. 後輪のスリップ角は式 (2) に従う。横加速度 3 m/s² で約 1.25 度である。
> 3. 旋回の遅れは速度に比例する。

式 (1)〜(4) は 3〜15 m/s で何度か測った後に立てた。そのため予測 1 と 3 のその区間は検証というより説明に近い。スリップ角全体と 20、25 m/s の値は式を立てた後に測った。 $\rho$ は計算で求められなかったため測定値に合わせた。

## 5. 実装

- [bridge.py](../bridge.py)：道路と車を作り、CARLA の値をこのリポジトリの `State` に変換する
- [twin.py](../twin.py)：式 (1)〜(4) で作った小さなモデル `Twin`。CARLA なしで動く

2 つのクラスは同じインターフェースを持つ。そのため制御器は相手が CARLA なのかモデルなのかを意識しない。

```python
front = np.arctan((self.rear_vy + p.wheelbase * self.yaw_rate) / self.v) - self.wheel
rear = np.arctan(self.rear_vy / self.v)
pull = p.grip_slope * GRAVITY / p.wheelbase              # 式 (1)
yaw_accel = -pull / p.inertia_ratio * (front - rear)     # 式 (4)
```

ペダルは式で解かず表にした。10 通りのペダル入力で走って速度ごとの加速度を測って保存し、欲しい加速度が与えられたら表を逆引きする。

## 6. 実験

全表は [results/tables.md](results/tables.md) にある。

### 6.1 旋回

![旋回](results/turn.png)

**条件**：横加速度が約 3 m/s² になるようにハンドルを一度に切った。

| v [m/s] | ヨーレート / 運動学モデル | スリップ角予測 [deg] | 実測 [deg] | 遅れ $\tau$ [s] | $\tau c g / v$ |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 5.4 | 0.996 | -1.46 | -1.76 | 0.053 | 1.36 |
| 10.2 | 0.997 | -1.28 | -1.26 | 0.060 | 0.82 |
| 15.0 | 0.996 | -1.23 | -1.19 | 0.085 | 0.78 |
| 19.8 | 0.994 | -1.21 | -1.16 | 0.112 | 0.78 |
| 24.7 | 0.991 | -1.20 | -1.14 | 0.136 | 0.76 |

- **予測 1 は正しい。** 最も大きくずれた 25 m/s でも 0.9% である。
- **予測 2 は 10 m/s 以上で 5% 以内に収まるが、最初の行では外れた。** 実測値が 20% 大きい。遅いからではなく**ハンドルを大きく切ったから**である。この速度で 3 m/s² を出すには車輪を約 20 度切る必要があり、微小角の仮定が崩れる。市街地の緩やかなカーブ（半径約 51 m）では同じ 5 m/s で予測 0.202 度、実測 0.200 度である（[制御器比較](../02_control/06_comparison/README.ja.md)の記録）。
- **予測 3 も 10 m/s 以上で正しい。** 最初の行の 0.053 秒には、車輪が 20 度まで回る時間が混ざっている。同じ測り方をモデルに適用すると真値 0.031 秒が 0.042 秒になる。

前の章では遅れを 0.2 秒と仮定していた。この車は 10 m/s で 0.06 秒であり、3 倍以上速い。

### 6.2 ステアリング

車輪は指令を受けると遅れなく一定速度で回る。中立から離れるときは毎秒約 145〜160 度、**中立へ戻るときは毎秒 265 度**である。前の章の仮定はどちら向きも毎秒 60 度だった。

この違いは最初見落としていた。左右同速と置いていたところ、[制御器比較](../02_control/06_comparison/README.ja.md)でモデルは PID（Proportional-Integral-Derivative、比例・積分・微分制御）が振動すると予測したのに、CARLA では安定して走った。測り直して初めて気づいた。

### 6.3 限界とペダル

![限界とペダル](results/limits.png)

10 m/s でハンドルを 30 度切っても車は 16.9 m/s² で旋回する。重力の 1.7 倍である。乾燥路面の乗用車は約 0.9 倍で横滑りする。CARLA のタイヤ摩擦設定が 3.5 だからである。**CARLA のデフォルト車両では横滑りする状況を試験できない。**

ペダルから足を離すだけで 10 m/s から 4.1 m/s² で減速し、ブレーキを最後まで踏んでも 7.4 m/s² である。速度を保つにはスロットルを 0.4 ほど踏み続ける必要がある。

## 7. 限界

- **1 車種しか測っていない**：別の車では `run.py` を再実行する必要がある。
- **急な操舵**：車輪を 20 度近く切ると式 (2) が 20% ずれる。駐車や U ターンには使わない。
- **試験場で測った**：このトピックだけは何もない平地で走る。ステップ操舵してもぶつかる物があってはならないためである。次のトピックからは CARLA の都市を走る。
- **ペダルの遅れは表に入っていない**：ペダルを変えてから加速度が落ち着くまで約 0.3 秒かかる。[速度計画](../03_planning/07_speed_planning/README.ja.md#41-計画はそのまま実行されない)で別途測る。
- **平地のみ**：上り坂、濡れた路面、凹凸は測っていない。

次のトピックではこのモデルを使って[制御器 5 種の結果を先に予測し、CARLA で検証する](../02_control/06_comparison/README.ja.md)。

## 8. 確認問題

1. 同じ車に荷物を載せて質量が 2 倍になった。荷物は前後車軸に元と同じ割合で配分される。CARLA における式 (3) の方位角誤差はどうなるか？

<details><summary>答え</summary>

変わらない。必要な横力は 2 倍になるが、式 (1) により剛性も 2 倍になるためである。実際のタイヤは荷重ほど剛性が増えないため、誤差は大きくなる。

</details>

2. 30 m/s での旋回遅れはいくらか？

<details><summary>答え</summary>

式 (4) より 0.78 × 30 / (14.07 × 9.81) ≈ 0.17 秒である。この速度になって初めて前の章で仮定した 0.2 秒に近づく。

</details>

## 参考資料

**論文**

1. A. Dosovitskiy, G. Ros, F. Codevilla, A. López, V. Koltun, [CARLA: An Open Urban Driving Simulator](https://proceedings.mlr.press/v78/dosovitskiy17a.html), Conference on Robot Learning, 2017 ([無料公開版](https://arxiv.org/abs/1711.03938))<br>CARLA の原論文。
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>実車で測定して 2 つのモデルを比較している。この文書と同じ流れである。

**さらに読む**

- [PhysX 3.4 のタイヤ力計算コード](https://github.com/NVIDIAGameWorks/PhysX-3.4/blob/master/PhysX_3.4/Source/PhysXVehicle/src/PxVehicleUpdate.cpp)：式 (1) の出典
- [CARLA ドキュメント：車両物理設定](https://carla.readthedocs.io/en/0.9.16/tuto_G_control_vehicle_physics/)
