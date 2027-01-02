<div align="center">

[![English](../../../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../../../assets/badges/lang-ko.svg)](README.md)
[![中文](../../../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../../../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# 制御器の総合比較：CARLA 実験

> **一行要約**：02 章の制御器 5 種をそのまま移植すると CARLA のカーブですべて外へ押し出され（最大 24 cm）、順位は当てにならない。この車が斜めに曲がる角を教えて再チューニングすれば 5 つとも中央へ戻り、差はカーブ入口だけで生じる。
>
> **略称**：CARLA（Car Learning to Act、自動運転シミュレータ） · PID（Proportional-Integral-Derivative、比例・積分・微分） · LQR（Linear Quadratic Regulator、線形二次レギュレータ） · MPC（Model Predictive Control、モデル予測制御） · RMS（Root Mean Square、二乗平均平方根）
>
> **元の文書**：[制御器の総合比較](../../../02_control/06_comparison/README.ja.md) · **実行**：CARLA 0.9.16 サーバを起動し `python 08_carla/02_control/06_comparison/run.py --port 2000`（約 2 分）。サーバなしでは `--replot` が保存記録から表と図を、`--tune` がチューニングを再実行する。

![CARLA 画面](results/carla.gif)

市街地（Town10HD）の最初のカーブを 10 m/s で回る PID を真上から見た映像。車の前後に見える白線が基準経路である。左は 02 章のままなので線が車体中央から外れており、右はカーブと横滑りを教えた後なので線の上を走る。[film_drives.py](film_drives.py) で撮影した。

制御器ごとの個別実験は [PID](../01_pid/README.ja.md)、[Pure Pursuit](../02_pure_pursuit/README.ja.md)、[Stanley](../03_stanley/README.ja.md)、[LQR](../04_lqr/README.ja.md)、[MPC](../05_mpc/README.ja.md) にある。ここでは 5 つを同じ道路に並べる。

## 1. 確認すること

| 元の結論 | 元の実験の値（S 字道路、横方向誤差 RMS） | CARLA で変わる理由 |
| --- | --- | --- |
| robust チューニングでは MPC が最も正確である | MPC 0.5 cm、LQR と Pure Pursuit 1.2 cm | 制御器が信じる車と実際の車がもはや同じ式ではない |
| PID が最も不正確である | 5.3 cm | PID はカーブを知らず、実道路のカーブは長い |
| 1 m 外れても 5 つすべて復帰する | RMS 15〜17 cm | 車輪が速く、遅れの種類も異なる |

## 2. 試験条件

| 道路 | 地図 | 長さ | 速度 | 最初の長いカーブ |
| --- | --- | ---: | ---: | ---: |
| 市街地 | Town10HD | 340 m | 5, 10 m/s | 終端付近の半径 51 m |
| 高速道路 | Town04 | 530 m | 15 m/s | 半径約 90 m |

- **車**：Tesla Model 3。どの構成でも設計には[測定値](../../00_vehicle_measurement/README.ja.md)を使い、02 章の制御器コードは改変しない。
- **測るもの**：後車軸の横方向誤差。経路上からの出発と、左に 1 m ずれた出発。
- **元の実験との違い**：道路が実地図であり、車が横滑りする。周辺車両はなく信号はすべて青である。

| 構成 | ゲイン | カーブに必要な方位角誤差 | PID のカーブ操舵 |
| --- | --- | --- | --- |
| 02 章のまま | 02 章の robust チューニング | 知らない | なし |
| 補正と再チューニング | この車のモデルで速度ごとに選び直した値 | 式 (1) で差し引く | $\arctan(L\kappa)$ を足す |

チューニングは[測定値で作ったモデル](../../twin.py)上で車線変更と半径 60 m のカーブで行った。試験用の 2 道路は含めず、スコアは 02 章と同じにした。

## 3. 予測

タイヤが横滑りするため、車はカーブで内側を斜めに向く必要がある（[導出](../../00_vehicle_measurement/README.ja.md#3-数式の導出)）。

$$
\theta_e = \frac{\kappa v^2}{c g} \qquad (1)
$$

![経路から押し出された車](../../../assets/figures/carla_controllers.svg)

制御器はこれを修正すべき誤差とみなし、方位角を直す力と横誤差を減らす力が釣り合う場所、すなわち経路から少し外れた位置で落ち着く。その位置は制御器ごとに手計算で求められる（導出は各文書にある）。

| 制御器 | カーブで落ち着く横方向誤差 | 式 |
| --- | --- | ---: |
| [LQR](../04_lqr/README.ja.md) | $e = -\dfrac{k_\theta}{k_e}\theta_e$ | (2) |
| [Pure Pursuit](../02_pure_pursuit/README.ja.md) | $e = -l_d\theta_e$ | (3) |
| [PID](../01_pid/README.ja.md) | $e = -\dfrac{\arctan(L\kappa) + k_d v\theta_e}{k_p}$ | (4) |
| [Stanley](../03_stanley/README.ja.md) | $e = -\left(\dfrac{v}{k} + L\right)\theta_e + \dfrac{L^2\kappa}{2}$ | (5) |
| 補正：制御器へ渡す方位角 | $\theta_e \leftarrow \theta_e - \dfrac{\kappa v^2}{cg}$ | (6) |
| 補正後の Stanley | $e = \dfrac{L^2\kappa}{2} - L\theta_e$ | (7) |

**横誤差より方位角を重視する制御器ほど大きく外へ押し出される。** 式 (6) の曲率は経路から読む。実測ヨーレートから計算すると車体の動きが再び入力へ帰還して減衰力が弱まるためである。

> **予測**
> 1. 02 章のままでは式 (2)〜(5) の分だけ押し出される。
> 2. 式 (6) で補正すれば Stanley 以外の 4 つは 0 に、Stanley は式 (7) に落ち着く。
> 3. 測定モデルは CARLA の横方向誤差 RMS を正確に当てる。

MPC は解析解ではなくモデルシミュレーションで予測した。式 (1)〜(5) は平地の円で先に確認し、2 道路はその後に初めて走らせた。式 (7) は例外で、最初の補正案が Stanley の前輪位置までずらしてしまうことを道路結果から見つけ、修正した後に立てた。

## 4. 結果

全表は [results/tables.md](results/tables.md) にある。

### 4.1 カーブ内で落ち着く位置

最初の長いカーブの最後の 4 分の 1 で平均した横方向誤差 [cm]。正はカーブ内側。

| 制御器 | 10 m/s そのまま、予測 | CARLA | 15 m/s そのまま、予測 | CARLA | 10 m/s 補正、予測 | CARLA | 15 m/s 補正、予測 | CARLA |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | -23.1 | -22.9 | -24.5 | -23.9 | 0.0 | -0.2 | 0.0 | 0.6 |
| Pure Pursuit | -8.5 | -8.3 | -10.8 | -10.5 | 0.0 | 0.1 | 0.0 | 0.4 |
| Stanley | -2.5 | -2.4 | -13.9 | -13.2 | 4.6 | 4.7 | -0.4 | 0.1 |
| LQR | -7.3 | -7.5 | -10.5 | -10.1 | 0.0 | -0.2 | 0.0 | 0.4 |
| MPC | - | -7.5 | - | -10.3 | - | -0.2 | - | 0.5 |

**予測 1 と 2 が正しい。** 手計算の式と CARLA が 1 cm 以内で一致する。

### 4.2 道路全体

![2 構成の横方向誤差](results/comparison.png)

実線が CARLA、破線がモデルである（左右で縦軸スケールが異なる）。表は横方向誤差 RMS [cm]。

| 制御器 | 元の実験：S 字、10 m/s | 5 m/s そのまま | 5 m/s 補正 | 10 m/s そのまま | 10 m/s 補正 | 15 m/s そのまま | 15 m/s 補正 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | 5.3 | 10.7 | 0.4 | 14.6 | 1.5 | 14.0 | 1.2 |
| Pure Pursuit | 1.2 | 2.5 | 0.6 | 5.5 | **0.3** | 6.4 | 0.6 |
| Stanley | 2.7 | 4.6 | 5.1 | 1.4 | 3.0 | 7.7 | 0.6 |
| LQR | 1.2 | 1.2 | 0.4 | 4.8 | 1.3 | 6.2 | 1.2 |
| MPC | **0.5** | 1.1 | **0.3** | 4.8 | 0.7 | 6.2 | 0.8 |

- **予測 3 が正しい。** 60 回の走行でモデルと CARLA の差は中央値 0.15 cm（2.2%）、最大 0.53 cm である。
- **「MPC が最も正確」という結論はそのまま移すと消える。** 10 m/s で LQR と MPC が同じ 4.8 cm になり、押し出し誤差のほうが大きくて両者の差を覆い隠す。
- **そのままの Stanley が 10 m/s で 1 位なのは偶然である。** 式 (5) の 2 項がこの速度でちょうど打ち消し合っており、5 m/s では内側、15 m/s では外側へずれる。補正すると前輪を経路に合わせる本来の挙動になり、後輪は式 (7) だけ内側を回る。
- **PID が最下位だったのはカーブを知らなかったためである。** 曲率項を与えれば LQR と同等になる。
- **補正後の差はカーブ入口にある。** 地図のカーブは緩和区間がほとんどなく始まるため、先読みする Pure Pursuit と MPC は最大 2〜4 cm、現在曲率のみ見る PID と LQR は 7〜8 cm である（10 m/s）。

### 4.3 1 m ずれた出発

横方向誤差が 10 cm 以内に入り、2 秒間とどまるまでの時間である。

| 制御器 | 10 m/s そのまま [s] | オーバーシュート [cm] | 10 m/s 補正 [s] | オーバーシュート [cm] | 15 m/s 補正 [s] | オーバーシュート [cm] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| PID | 1.1 | 1 | 1.0 | 6 | 0.9 | 1 |
| Pure Pursuit | 1.8 | 11 | 1.6 | 13 | 1.9 | 21 |
| Stanley | 1.5 | 0 | 1.5 | 0 | 0.9 | 4 |
| LQR | 1.6 | 11 | 0.9 | 10 | 1.5 | 19 |
| MPC | 1.5 | 10 | 1.6 | 11 | 1.5 | 24 |

5 つすべてが 2 秒以内に復帰し、元の結論と同じである。02 章のまま 15 m/s で走ると 10 秒以上かかるが、出発直後にカーブが始まって終わるまで 10 cm 以上押し出され続けるためである。

## 5. 変わった理由

差の原因は横滑り角 1 つだった。式 (6) を 1 行加えれば押し出しは消える。制御器コードはそのままにし、[twin.py](../../twin.py) の `Compensated` が外側から包む。

```python
curvature = path.curvature[path.nearest_index(state)]
yaw = state.yaw - self.params.slip(curvature, state.v)             # 式 (6)
accel, steer = self.controller(replace(state, yaw=yaw), path)
```

押し出しはゲインを上げても減らせるが危険な道である。02 章で横方向誤差が最小だった LQR は市街地最初のカーブで 4 回すべて道を外れた。理由は [LQR の 5 節](../04_lqr/README.ja.md#5-変わった理由)で確認した。

元のコードへ渡す値も 2 つ変更する必要があった。

- **操舵角**：制御器が受け取る `state.steer` に車輪角ではなく、車が実際に旋回している等価舵角 $\arctan(Lr/v)$（ $r$ はヨーレート）を渡す。この車で遅れるのは車輪ではなく車体だからである。
- **MPC の制約**：02 章の MPC は 1 ステップで変えられる操舵角を遅れから計算していた。この車では車輪速度が決めるため、その値を渡した。

補正してしまえば 5 つとも十分実用的であり、この程度の差より[センサ雑音](../../04_estimation/02_ekf_ukf/README.ja.md)のほうがはるかに大きい。

## 6. 限界

- **状態を正確に知っている**：シミュレータの真値を使った。
- **限界まで滑らない車である**：CARLA のデフォルトタイヤは[実車よりはるかに硬い](../../00_vehicle_measurement/README.ja.md#63-限界とペダル)。
- **$c$ を知っている**：式 (6) は測定したタイヤ剛性を使うが、実車ではタイヤや路面によって変わる。
- **各条件 1 回ずつ走った**：雑音がないため繰り返してもほぼ同じだが、順位のわずかな差には意味を置かない。

## 参考資料

1. J. M. Snider, [Automatic Steering Methods for Autonomous Automobile Path Tracking](https://www.ri.cmu.edu/publications/automatic-steering-methods-for-autonomous-automobile-path-tracking/), CMU-RI-TR-09-08, 2009<br>タイヤのあるシミュレータで制御器を比較しており、速度が上がると運動学ベースの制御器が外へ押し出される現象も示されている。
2. J. Kong, M. Pfeiffer, G. Schildbach, F. Borrelli, [Kinematic and Dynamic Vehicle Models for Autonomous Driving Control Design](https://doi.org/10.1109/IVS.2015.7225830), IEEE Intelligent Vehicles Symposium, 2015<br>運動学モデルで作った MPC を実車で試験している。
