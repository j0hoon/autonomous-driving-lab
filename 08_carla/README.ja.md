<div align="center">

[![English](../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../assets/badges/lang-ko.svg)](README.md)
[![中文](../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# CARLA 実験

01 章から 07 章までの各トピックについて、同じ問いを CARLA（Car Learning to Act、自動運転シミュレータ）の都市と車両で再検証した対になる文書である。原理と数式の導出は元の文書に譲り、ここでは物理エンジンと市街地道路の上で元の結論がそのまま成り立つのか、変わったとすればなぜ変わったのかを確かめる。

![同じ問いを二度検証する](../assets/figures/carla_pairs.svg)

すべての実験で共通して使う車両の物理特性は、まず [CARLA 車両測定](00_vehicle_measurement/README.ja.md) で実測する。

## 01 章 車両モデル

| トピック | 元の文書 | CARLA 実験 | CARLA でわかったこと |
| --- | --- | --- | --- |
| Kinematic Bicycle Model | [元の文書](../01_vehicle_models/01_kinematic_bicycle/README.ja.md) | [CARLA 実験](01_vehicle_models/01_kinematic_bicycle/README.ja.md) | 積分誤差は 0.1 mm で無視できる。横滑りしないという仮定が 10 m/s で 2 秒先を 0.28 m ずらす |
| Dynamic Bicycle Model とタイヤ | [元の文書](../01_vehicle_models/02_dynamic_bicycle/README.ja.md) | [CARLA 実験](01_vehicle_models/02_dynamic_bicycle/README.ja.md) | この車は 30 m/s でも運動学モデルと 1.4% 以内で同じように旋回する。代わりに車体が斜めになり位置がずれる |

## 02 章 制御

| トピック | 元の文書 | CARLA 実験 | CARLA でわかったこと |
| --- | --- | --- | --- |
| PID | [元の文書](../02_control/01_pid/README.ja.md) | [CARLA 実験](02_control/01_pid/README.ja.md) | 微分項がなければここでも振動する。必要な微分ゲインは速度に応じて大きくなる |
| Pure Pursuit | [元の文書](../02_control/02_pure_pursuit/README.ja.md) | [CARLA 実験](02_control/02_pure_pursuit/README.ja.md) | 安定境界は元の車の約半分である。大きく外れて出発するともっと先を見る必要がある |
| Stanley | [元の文書](../02_control/03_stanley/README.ja.md) | [CARLA 実験](02_control/03_stanley/README.ja.md) | 収束時間は速度によらず 2 秒で同じである。カーブでは内側ではなく外側へ押し出される |
| LQR | [元の文書](../02_control/04_lqr/README.ja.md) | [CARLA 実験](02_control/04_lqr/README.ja.md) | カーブの曲率を教えても横滑り角のため 4〜12 cm 残る。ゲインが大きいと車輪が追いつかず道路から外れる |
| MPC | [元の文書](../02_control/05_mpc/README.ja.md) | [CARLA 実験](02_control/05_mpc/README.ja.md) | 0.5 秒先を見れば十分である。車輪の限界を知る MPC だけが 3.5 m を一気に移動できる |
| 制御器の総合比較 | [元の文書](../02_control/06_comparison/README.ja.md) | [CARLA 実験](02_control/06_comparison/README.ja.md) | そのまま移植すると 5 種すべてがカーブで外へ押し出される。横滑り角を教えるとすべて中央に戻る |
| 安全フィルタ：CBF と RSS | [元の文書](../02_control/07_safety_filter/README.ja.md) | [CARLA 実験](02_control/07_safety_filter/README.ja.md) | 02 章のフィルタは 20 m/s で壁を 2.8 m 越える。遅れと制動余裕を入れると 1.2 m 手前で止まる |

## 03 章 計画

| トピック | 元の文書 | CARLA 実験 | CARLA でわかったこと |
| --- | --- | --- | --- |
| A\* | [元の文書](../03_planning/01_astar/README.ja.md) | [CARLA 実験](03_planning/01_astar/README.ja.md) | 格子経路は角で衝突する。道路では車線グラフを探索すれば横方向誤差 13 cm 以内で走れる |
| Hybrid A\* | [元の文書](../03_planning/02_hybrid_astar/README.ja.md) | [CARLA 実験](03_planning/02_hybrid_astar/README.ja.md) | 経路を横方向誤差 0.29 m で追従する。後退駐車は最後を後退で繋ぐように直して初めて解ける |
| RRT と RRT\* | [元の文書](../03_planning/03_rrt_star/README.ja.md) | [CARLA 実験](03_planning/03_rrt_star/README.ja.md) | RRT\* は最短の 5〜6% 増しまで短縮する。折れ曲がった経路をそのまま走ると 10 回中 8 回衝突する |
| Frenet Lattice Planner | [元の文書](../03_planning/04_frenet_lattice/README.ja.md) | [CARLA 実験](03_planning/04_frenet_lattice/README.ja.md) | 操舵を早めに始めれば 3 秒以上の車線変更で横加速度は式と 12% 以内に収まる |
| 最適化ベースの経路計画 | [元の文書](../03_planning/05_path_optimization/README.ja.md) | [CARLA 実験](03_planning/05_path_optimization/README.ja.md) | 左右の選択を誤るとコストが 3.7 倍になる。毎回よける幅が小さい側を選ぶ方法は障害物間隔が 14 m に迫ると負ける |
| プランナーの総合比較 | [元の文書](../03_planning/06_comparison/README.ja.md) | [CARLA 実験](03_planning/06_comparison/README.ja.md) | 駐車場で元のゲインのまま走ると A\* と RRT\* の経路は 14 回中 13 回衝突する。Hybrid A\* は一度も衝突しない |
| ST グラフ速度計画 | [元の文書](../03_planning/07_speed_planning/README.ja.md) | [CARLA 実験](03_planning/07_speed_planning/README.ja.md) | 計画の加速度だけに従うと停止線を 0.9〜5.8 m 越える。位置と速度の差をフィードバックすれば 7 cm 以内に止まる |

## 04 章 推定

| トピック | 元の文書 | CARLA 実験 | CARLA でわかったこと |
| --- | --- | --- | --- |
| Kalman Filter | [元の文書](../04_estimation/01_kalman_filter/README.ja.md) | [CARLA 実験](04_estimation/01_kalman_filter/README.ja.md) | 加速が約 1.7 秒続くため、雑音の大きさを正確に教えてもフィルタが過信する。継続時間まで組み込むと解消する |
| EKF と UKF | [元の文書](../04_estimation/02_ekf_ukf/README.ja.md) | [CARLA 実験](04_estimation/02_ekf_ukf/README.ja.md) | センサが正確なほど EKF が先に破綻する。モデルが間違っていれば UKF も同様に間違う |
| Particle Filter | [元の文書](../04_estimation/03_particle_filter/README.ja.md) | [CARLA 実験](04_estimation/03_particle_filter/README.ja.md) | 粒子を 12800 個使っても 62% しか見つからない。観測への信頼を弱めると 84% 見つかり、誤った場所を確信しなくなる |
| ESKF | [元の文書](../04_estimation/04_eskf/README.ja.md) | [CARLA 実験](04_estimation/04_eskf/README.ja.md) | 坂道で傾きを無視すると 15 秒で 33 m ずれる。GNSS が 26 秒途切れると 21 m ずれ、フィルタ自身もそれだけずれたと把握する |

## 05 章 学習

| トピック | 元の文書 | CARLA 実験 | CARLA でわかったこと |
| --- | --- | --- | --- |
| DQN | [元の文書](../05_learning/01_dqn/README.ja.md) | [CARLA 実験](05_learning/01_dqn/README.ja.md) | 操舵角の刻みが粗いとカーブで 31 cm 押し出される。カーブを外部から教えると 3 cm になる |
| PPO | [元の文書](../05_learning/02_ppo/README.ja.md) | [CARLA 実験](05_learning/02_ppo/README.ja.md) | 直線で学習した方策がそのまま通用する。大きな誤差では LQR よりコストが 5% 低い |
| SAC | [元の文書](../05_learning/03_sac/README.ja.md) | [CARLA 実験](05_learning/03_sac/README.ja.md) | 5 分走って学習した方策が 80 分走ったものと同じくらい走れる。残る誤差の大半は基準点のずれによる |

## 06 章 追跡と予測

| トピック | 元の文書 | CARLA 実験 | CARLA でわかったこと |
| --- | --- | --- | --- |
| IMM 追跡と短期予測 | [元の文書](../06_prediction/01_imm/README.ja.md) | [CARLA 実験](06_prediction/01_imm/README.ja.md) | LiDAR は車の中心ではなく見える面を測るため 2 m 近く偏る。点群の形に合わせて箱を当てはめると数 cm まで減る |
| IDM と MOBIL | [元の文書](../06_prediction/02_idm_mobil/README.ja.md) | [CARLA 実験](06_prediction/02_idm_mobil/README.ja.md) | のんびりした運転手 12 台は環状交差点で理由もなく渋滞する。ペダル表が 0.19 m/s² ずれるだけでその渋滞が消えたように見える |

## 07 章 統合

| トピック | 元の文書 | CARLA 実験 | CARLA でわかったこと |
| --- | --- | --- | --- |
| 統合走行 | [元の文書](../07_integration/01_full_stack/README.ja.md) | [CARLA 実験](07_integration/01_full_stack/README.ja.md) | 07 章のままでは 8 回すべて車線を逸脱する。この車に合わせて修正すれば 8 回すべて車線内を守る |

## 略称

PID（Proportional-Integral-Derivative、比例・積分・微分） · LQR（Linear Quadratic Regulator、線形二次レギュレータ） · MPC（Model Predictive Control、モデル予測制御） · CBF（Control Barrier Function、制御バリア関数） · RSS（Responsibility-Sensitive Safety、責任感受性安全） · RRT（Rapidly-exploring Random Tree、高速探索ランダム木） · ST（Station-Time、経路に沿った距離と時間） · EKF（Extended Kalman Filter、拡張カルマンフィルタ） · UKF（Unscented Kalman Filter、無香料カルマンフィルタ） · ESKF（Error-State Kalman Filter、誤差状態カルマンフィルタ） · GNSS（Global Navigation Satellite System、衛星測位システム） · DQN（Deep Q-Network、行動価値 Q を予測する深層ニューラルネットワーク） · PPO（Proximal Policy Optimization、近傍方策最適化） · SAC（Soft Actor-Critic、ソフトアクタークリティック） · IMM（Interacting Multiple Model、相互作用多重モデル） · IDM（Intelligent Driver Model、知的運転者モデル） · MOBIL（Minimizing Overall Braking Induced by Lane changes、車線変更による全体制動の最小化）
