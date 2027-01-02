<div align="center">

[![English](../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Dynamic Bicycle Model とタイヤ

> **一行要約**: タイヤが横滑りを伴って力を発生させるという事実を取り入れ、高速走行時の動きを計算する。
>
> **略語**：CARLA（Car Learning to Act、自動運転シミュレータ）
>
> **先に読む**: [Kinematic Bicycle Model](../01_kinematic_bicycle/README.ja.md) · **実行**: リポジトリルートで `pip install -e .` を実行後、`python 01_vehicle_models/02_dynamic_bicycle/run.py`
>
> **試してみる**: [ブラウザで値を変えて試せるビューア](https://j0hoon.github.io/autonomous-driving-lab/dynamic_bicycle/?lang=ja)
>
> **CARLA 実験**：[同じ実験を CARLA の街と車で（韓国語）](../../08_carla/01_vehicle_models/02_dynamic_bicycle/README.md)

![Dynamic bicycle model](../../assets/figures/dynamic_bicycle.svg)

図中の角度やベクトルの長さは、分かりやすさのために誇張して描いている。

## 1. 直感

車がカーブを曲がるには横に押す力が必要であり、その力はタイヤからしか生まれない。ところがタイヤはゴムでできているため、**少しねじれて初めて力が発生する**。車輪が向いている方向と実際に進む方向がわずかにずれるのである。この角度をスリップ角（横滑り角）と呼ぶ。

ゆっくり走るときは必要な力が小さいため、スリップ角もほとんどない。速く走ると力が大きくなり、スリップ角が大きくなり、やがてタイヤがこれ以上力を出せない限界に達する。ここで知りたいことは一つだけだ。**Kinematic モデルはどこまで信頼できるのか？**

![動きの例](results/animation.gif)

同じ速度と操舵角である。Kinematic モデルは摩擦限界より大きな力が必要な円を描き、タイヤを取り入れたモデルははるかに大きく旋回する。

## 2. 問題設定

- **入力**: 前輪操舵角 $\delta$、縦方向速度 $v_x$（一定）
- **出力**: 横方向速度 $v_y$、ヨーレート $r$ の変化
- **仮定**: 縦方向速度は一定、前後輪の荷重は静止時と同じ、左右の荷重移動はない

| 記号 | 意味 | 値 |
| --- | --- | ---: |
| $m$ | 質量 | 1500 kg |
| $I_z$ | ヨー慣性モーメント | 2500 kg m² |
| $l_f, l_r$ | 重心から前軸・後軸までの距離 | 1.2, 1.5 m |
| $C_f, C_r$ | 前軸・後軸のコーナリングスティフネス | 90, 100 kN/rad |
| $\mu$ | 摩擦係数 | 0.9 |
| $\alpha_f, \alpha_r$ | スリップ角（車輪の向きから速度方向への角度） | |
| $F_{yf}, F_{yr}$ | 前後タイヤの横力（左向きが正） | |
| $r$ | ヨーレート $\dot{\theta}$ | |

基準点が後車軸ではなく**重心**である点が kinematic モデルと異なる。

## 3. 数式の導出

**ステップ 1. 力と回転の運動方程式を立てる。** 車体とともに回転する座標系から見るため、 $v_x r$ 項が加わる。

$$
m(\dot{v}_y + v_x r) = F_{yf}\cos\delta + F_{yr}, \qquad
I_z\dot{r} = l_f F_{yf}\cos\delta - l_r F_{yr} \qquad (1)
$$

**ステップ 2. スリップ角を求める。** 車体が回転しているため、前輪は $l_f r$ だけ左向きに、後輪は $l_r r$ だけ右向きに余分に動く。

$$
\alpha_f = \arctan\frac{v_y + l_f r}{v_x} - \delta, \qquad
\alpha_r = \arctan\frac{v_y - l_r r}{v_x} \qquad (2)
$$

**ステップ 3. スリップ角を力に変換する。** 小さな角度では比例関係にある。

$$
F_y = -C\alpha \qquad (3)
$$

左旋回ではスリップ角が負になるため、力は左向きになる。

**ステップ 4. 摩擦限界を組み込む。** 実際のタイヤの力は摩擦係数と垂直荷重 $F_z$ の積を超えられない。簡略化した magic formula は、初期勾配が式 (3) と一致し、最大値が $\mu F_z$ となる曲線である。

$$
F_y = -D\sin\left(c_s\arctan\left(\frac{C}{c_s D}\alpha\right)\right), \qquad D = \mu F_z, \quad c_s = 1.3 \qquad (4)
$$

## 4. 分析と予測

**定常旋回**では $\dot{v}_y = \dot{r} = 0$ である。式 (1) から前後タイヤが分担して生み出す力が決まり、式 (2) と (3) に代入すると必要な操舵角が求まる。

$$
\delta = \frac{L}{v_x}r + K v_x r, \qquad K = \frac{m}{L}\left(\frac{l_r}{C_f} - \frac{l_f}{C_r}\right) \qquad (5)
$$

第 1 項は kinematic モデルによるもの、第 2 項がタイヤの寄与分である。 $K$ をアンダーステア勾配（understeer gradient）と呼ぶ。整理すると

$$
r = \frac{v_x\delta}{L + K v_x^2}, \qquad \frac{r_{kin}}{r} = 1 + \frac{K v_x^2}{L} \qquad (6)
$$

すなわち kinematic モデルは旋回角速度を $K v_x^2/L$ の割合だけ過大評価し、この割合は**速度の 2 乗**に比例して大きくなる。この車両では $K = 0.00259$ s²/m なので、誤差が 10% を超える速度は

$$
v_x = \sqrt{\frac{0.1L}{K}} \approx 10.2 \text{ m/s} \qquad (7)
$$

横加速度には絶対的な上限もある。前後 2 本のタイヤの力をすべて合わせても $\mu mg$ を超えられないため、 $a_y \leq \mu g = 8.83$ m/s² となる。

> **予測**
> 1. 小さな操舵角において、定常ヨーレートは式 (6) に従う。
> 2. Kinematic モデルの誤差は約 10 m/s で 10% となり、20 m/s ではその 4 倍になる。
> 3. 操舵角を大きくしても横加速度は 8.83 m/s² を超えられない。線形タイヤモデルはこの限界を知らない。

## 5. 実装

中核となる実装は [dynamic_bicycle.py](dynamic_bicycle.py) にある。タイヤモデルは関数として渡して差し替えられる。

```python
front_slip = np.arctan2(vy + params.front * yaw_rate, vx) - steer          # 式 (2)
rear_slip = np.arctan2(vy - params.rear * yaw_rate, vx)

peak = params.friction * load                                              # 式 (4)
return -peak * np.sin(params.shape * np.arctan(stiffness / (params.shape * peak) * slip))
```

積分には[前のトピック](../01_kinematic_bicycle/README.ja.md)で検証した中点法を 0.001 s 刻みで用いる。

## 6. 実験

操舵角を固定し、8 秒後の定常状態を測定した。全データの表は [results/tables.md](results/tables.md) にある。

### 6.1 速度と kinematic モデルの誤差

![速度の影響](results/speed.png)

**条件**: 操舵角 0.5 deg、magic formula

| v [m/s] | Kinematic [deg/s] | 予測 [deg/s] | 実測 [deg/s] | Kinematic の過大評価 [%] |
| ---: | ---: | ---: | ---: | ---: |
| 5 | 0.93 | 0.90 | 0.90 | 2.4 |
| 10 | 1.85 | 1.69 | 1.69 | 9.6 |
| 20 | 3.70 | 2.68 | 2.67 | 38.6 |
| 30 | 5.56 | 2.98 | 2.96 | 87.4 |

予測 1 と 2 は正しい。30 m/s で実測値がわずかに小さいのは、力が大きくなるにつれて magic formula が直線から外れるためである。

右の図はもう一つの違いを示している。Kinematic モデルはハンドルを切った瞬間に旋回を始めるが、実際には力が発生して車体が回転するまでに時間がかかる。30 m/s では定常値を一度超えてから収束する。

### 6.2 摩擦限界

![摩擦限界](results/grip.png)

**条件**: v = 15 m/s、操舵角を 1〜10 deg に変化

| 操舵角 [deg] | Kinematic [m/s²] | 線形タイヤ [m/s²] | Magic formula [m/s²] |
| ---: | ---: | ---: | ---: |
| 2 | 2.91 | 2.39 | 2.38 |
| 4 | 5.83 | 4.78 | 4.67 |
| 6 | 8.76 | 7.15 | 6.72 |
| 10 | 14.69 | 11.86 | 8.49 |

予測 3 は正しい。10 deg では kinematic モデルと線形タイヤモデルのいずれも物理的に不可能な値を出す。4 deg までは線形タイヤでも 3% 以内で一致するため、日常的な走行には線形モデルで十分である。

### 6.3 制御の章の結果はどこまで有効か

制御の章のデフォルト速度は 10 m/s である。式 (7) によれば、この車両で kinematic モデルの誤差が 10% に達する境界に当たる。

- デフォルト速度までの結論はおおむね成り立つ。不足する操舵はフィードバックが補うものの、曲率から計算したフィードフォワードは約 10% 不足する。
- それより速い条件の実験は、**タイヤが滑らない世界における比較**として読み取る必要がある。

これは計算に基づく判断であり、制御器を dynamic モデルに直接接続した実験はまだ行っていない。

**まとめ**: Kinematic モデルを信頼できるかどうかは、速度と横加速度で判断する。低速かつ緩やかな旋回なら十分であり、高速なら式 (6) の分だけ、急旋回なら摩擦限界の分だけずれる。

## 7. 限界

- **低速では使えない**: 式 (2) は $v_x$ で割るため、停止状態付近では計算が不安定になる。低速時は kinematic モデルに切り替えて使う。
- **加減速がない**: タイヤの摩擦は縦方向と横方向で分け合う。カーブでブレーキを踏むと横力の限界が下がる。
- **パラメータの把握が難しい**: コーナリングスティフネスや摩擦係数はタイヤ、温度、路面によって変化する。実際には走行データから推定する。

## 8. 確認問題

1. トランクに荷物を満載して重心が後ろに移動した。 $K$ はどう変化し、負になると何が起こるか？

<details><summary>解答</summary>

$l_r$ が減り $l_f$ が増えるため、式 (5) の $K$ は小さくなる。 $K < 0$ のときはオーバーステアになる。 $v_x = \sqrt{-L/K}$ で式 (6) の分母が 0 になって旋回角速度が発散し、それ以上の速度では直進すら不安定になる。

</details>

2. 乾燥路面（ $\mu$ = 0.9）で半径 50 m のカーブを曲がれる最高速度はいくらか？氷上（ $\mu$ = 0.1）ではどうか？

<details><summary>解答</summary>

$v^2/R \leq \mu g$ より、乾燥路面では $\sqrt{0.9 \times 9.81 \times 50} \approx 21$ m/s、氷上では $\sqrt{0.1 \times 9.81 \times 50} \approx 7$ m/s である。Kinematic モデルのみを使うプランナはこの違いを知らないため、横加速度の制限を別途設ける必要がある。

</details>

## 参考文献

**論文**

1. P. Riekert, T. E. Schunck, [Zur Fahrmechanik des gummibereiften Kraftfahrzeugs](https://doi.org/10.1007/BF02086921), Ingenieur-Archiv, 1940<br>横方向ダイナミクスのバイシクルモデルの原典（ドイツ語）。
2. E. Bakker, L. Nyborg, H. B. Pacejka, [Tyre Modelling for Use in Vehicle Dynamics Studies](https://doi.org/10.4271/870421), SAE Technical Paper 870421, 1987<br>Magic formula の初期の原典。係数の物理的意味。
3. H. B. Pacejka, [Tire and Vehicle Dynamics, 3rd ed.](https://doi.org/10.1016/C2010-0-68548-8), Butterworth-Heinemann, 2012<br>アンダーステアとタイヤ飽和を一つの体系として学べる標準的な教科書。

**さらに学ぶために**

- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012
- J. Kong et al., *Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design*, IEEE Intelligent Vehicles Symposium, 2015
