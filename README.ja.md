<div align="center">

[![English](assets/badges/lang-en.svg)](README.en.md)
[![한국어](assets/badges/lang-ko.svg)](README.md)
[![中文](assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Autonomous Driving Lab

<!-- hero:start -->
<p align="center">
<img src="gallery/results/carla_drive.gif" width="720"><br>
<sub>統合走行スタックが CARLA（Car Learning to Act、自動運転シミュレータ）の市街地を走る様子、3 倍速。8 回走って衝突も車線逸脱もありませんでした。<a href="08_carla/07_integration/01_full_stack/README.ja.md">詳細</a></sub>
</p>

<!-- hero:end -->

自動運転アルゴリズムを自前で実装・実験し、数式の導出と実験結果を体系的にまとめるリポジトリです。

- **数式の整理**：問題定義から最終式までの導出プロセス
- **実装**：コアアルゴリズムをスクラッチで記述したコード
- **実験結果**：同一の車両モデルとシナリオで測定した比較結果
- **アニメーションとビューア**：各トピックの動くサンプルと、パラメータを変えて試せる **[ビューア](https://j0hoon.github.io/autonomous-driving-lab/?lang=ja)**
- **代表論文**：トピックごとに 3 本とその選定理由

> 基礎、車両モデル、制御、計画、状態推定、強化学習、追跡と予測、統合の各章を公開しています。初めての方は [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.ja.md) から読むか、[制御器 5 種比較](02_control/06_comparison/README.ja.md)、[プランナー 5 種比較](03_planning/06_comparison/README.ja.md)、[統合走行](07_integration/01_full_stack/README.ja.md) で結論から確認できます。

<!-- gallery:start -->
## ひと目で見る

同じグループの手法はすべて**同じ状況**を解きます。名前を押すと数式と実装の文書へ、CARLA を押すと同じ手法をシミュレータの都市で試した文書へ移動します。最初の 4 グループの動画と数値は [gallery/run.py](gallery/run.py) が作ります。

### 経路探索：2 枚の壁を回って目標まで

出発点、目標、車はすべて同じです。水色は探索した場所、破線は計画した経路、青線は車が実際に通った跡です。壁に触れると車が赤くなります。

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/astar.gif" width="100%"><br><b><a href="03_planning/01_astar/README.ja.md">A&#42;</a></b> · <a href="08_carla/03_planning/01_astar/README.ja.md">CARLA</a><br>長さ 87.9 m · 最大横方向誤差 1.92 m · <b>壁に衝突</b></td>
<td width="50%" align="center"><img src="gallery/results/hybrid_astar.gif" width="100%"><br><b><a href="03_planning/02_hybrid_astar/README.ja.md">Hybrid A&#42;</a></b> · <a href="08_carla/03_planning/02_hybrid_astar/README.ja.md">CARLA</a><br>長さ 85.4 m · 最大横方向誤差 0.28 m · 余裕 0.59 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/rrt.gif" width="100%"><br><b><a href="03_planning/03_rrt_star/README.ja.md">RRT</a></b> · <a href="08_carla/03_planning/03_rrt_star/README.ja.md">CARLA</a><br>長さ 114.5 m · 最大横方向誤差 4.72 m · <b>壁に衝突</b></td>
<td width="50%" align="center"><img src="gallery/results/rrt_star.gif" width="100%"><br><b><a href="03_planning/03_rrt_star/README.ja.md">RRT&#42;</a></b> · <a href="08_carla/03_planning/03_rrt_star/README.ja.md">CARLA</a><br>長さ 84.5 m · 最大横方向誤差 0.43 m · 余裕 1.02 m</td>
</tr>
</table>

### 道路での回避：障害物 3 個、10 m/s

水色は比較した候補です。どちらの手法もぶつからずに通過します。

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/lattice.gif" width="100%"><br><b><a href="03_planning/04_frenet_lattice/README.ja.md">Frenet Lattice</a></b> · <a href="08_carla/03_planning/04_frenet_lattice/README.ja.md">CARLA</a><br>長さ 180.7 m · 最大横方向誤差 6 cm · 余裕 0.28 m</td>
<td width="50%" align="center"><img src="gallery/results/path_qp.gif" width="100%"><br><b><a href="03_planning/05_path_optimization/README.ja.md">Path QP</a></b> · <a href="08_carla/03_planning/05_path_optimization/README.ja.md">CARLA</a><br>長さ 179.9 m · 最大横方向誤差 12 cm · 余裕 0.54 m</td>
</tr>
</table>

### 経路追従：曲がった道、10 m/s、1 m ずれて出発

制御器 5 種と学習した方策 3 種です。方策は直線だけで学習したので、カーブに必要な操舵角は外から加えます。誤差は出発 3 秒後からの横方向誤差の RMS（Root Mean Square、二乗平均平方根）です。3 m ずれて出発すると PID だけが道を外れます。

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/pid.gif" width="100%"><br><b><a href="02_control/01_pid/README.ja.md">PID</a></b> · <a href="08_carla/02_control/01_pid/README.ja.md">CARLA</a><br>誤差 5.4 cm · 操舵速度 12.8 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/pure_pursuit.gif" width="100%"><br><b><a href="02_control/02_pure_pursuit/README.ja.md">Pure Pursuit</a></b> · <a href="08_carla/02_control/02_pure_pursuit/README.ja.md">CARLA</a><br>誤差 0.5 cm · 操舵速度 3.8 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/stanley.gif" width="100%"><br><b><a href="02_control/03_stanley/README.ja.md">Stanley</a></b> · <a href="08_carla/02_control/03_stanley/README.ja.md">CARLA</a><br>誤差 2.8 cm · 操舵速度 4.9 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/lqr.gif" width="100%"><br><b><a href="02_control/04_lqr/README.ja.md">LQR</a></b> · <a href="08_carla/02_control/04_lqr/README.ja.md">CARLA</a><br>誤差 1.1 cm · 操舵速度 4.7 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/mpc.gif" width="100%"><br><b><a href="02_control/05_mpc/README.ja.md">MPC</a></b> · <a href="08_carla/02_control/05_mpc/README.ja.md">CARLA</a><br>誤差 0.2 cm · 操舵速度 4.5 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/dqn.gif" width="100%"><br><b><a href="05_learning/01_dqn/README.ja.md">DQN</a></b> · <a href="08_carla/05_learning/01_dqn/README.ja.md">CARLA</a><br>誤差 22.6 cm · 操舵速度 47.0 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/ppo.gif" width="100%"><br><b><a href="05_learning/02_ppo/README.ja.md">PPO</a></b> · <a href="08_carla/05_learning/02_ppo/README.ja.md">CARLA</a><br>誤差 1.1 cm · 操舵速度 4.2 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/sac.gif" width="100%"><br><b><a href="05_learning/03_sac/README.ja.md">SAC</a></b> · <a href="08_carla/05_learning/03_sac/README.ja.md">CARLA</a><br>誤差 7.9 cm · 操舵速度 2.7 deg/s</td>
</tr>
</table>

### 自己位置推定：同じ道を 30 秒走る

緑の車が実際の位置、青線が推定、橙の円がフィルタの信じる範囲です。センサが異なるので、同じセンサ同士で比べてください。誤差は最後の 10 秒の位置誤差で、雑音を変えた 20 回の中央値です。

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/kalman.gif" width="100%"><br><b><a href="04_estimation/01_kalman_filter/README.ja.md">Kalman Filter</a></b> · <a href="08_carla/04_estimation/01_kalman_filter/README.ja.md">CARLA</a><br>1 秒に 1 回の GNSS（Global Navigation Satellite System、衛星測位システム）<br>誤差 1.42 m</td>
<td width="50%" align="center"><img src="gallery/results/eskf.gif" width="100%"><br><b><a href="04_estimation/04_eskf/README.ja.md">ESKF</a></b> · <a href="08_carla/04_estimation/04_eskf/README.ja.md">CARLA</a><br>同じ GNSS + IMU（Inertial Measurement Unit、慣性計測装置）<br>誤差 1.05 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/ekf.gif" width="100%"><br><b><a href="04_estimation/02_ekf_ukf/README.ja.md">EKF</a></b> · <a href="08_carla/04_estimation/02_ekf_ukf/README.ja.md">CARLA</a><br>目印までの距離と方位、約 5 m ずれた出発<br>誤差 0.11 m</td>
<td width="50%" align="center"><img src="gallery/results/ukf.gif" width="100%"><br><b><a href="04_estimation/02_ekf_ukf/README.ja.md">UKF</a></b> · <a href="08_carla/04_estimation/02_ekf_ukf/README.ja.md">CARLA</a><br>目印までの距離と方位、約 5 m ずれた出発<br>誤差 0.11 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/particle.gif" width="100%"><br><b><a href="04_estimation/03_particle_filter/README.ja.md">Particle Filter</a></b> · <a href="08_carla/04_estimation/03_particle_filter/README.ja.md">CARLA</a><br>目印までの距離のみ、出発位置は不明<br>誤差 0.56 m · 20 回中 13 回発見</td>
</tr>
</table>

### CARLA の都市で

同じ手法を物理エンジンの車と市街地の道路で再検証しました。全体の一覧とわかったことは [08 章](08_carla/README.ja.md)にあります。

<table>
<tr>
<td width="50%" align="center"><img src="08_carla/02_control/06_comparison/results/carla.gif" width="100%"><br><a href="08_carla/02_control/06_comparison/README.ja.md">カーブ：02 章の PID と、すべり角を教えた PID</a></td>
<td width="50%" align="center"><img src="08_carla/03_planning/02_hybrid_astar/results/carla.gif" width="100%"><br><a href="08_carla/03_planning/02_hybrid_astar/README.ja.md">Hybrid A&#42; で見つけた後退駐車</a></td>
</tr>
<tr>
<td width="50%" align="center"><img src="08_carla/02_control/07_safety_filter/results/carla.gif" width="100%"><br><a href="08_carla/02_control/07_safety_filter/README.ja.md">安全フィルタ：20 m/s で現れたトラックの前で止まる</a></td>
<td width="50%" align="center"><img src="08_carla/04_estimation/03_particle_filter/results/carla.gif" width="100%"><br><a href="08_carla/04_estimation/03_particle_filter/README.ja.md">Particle Filter：都市のどこにいるか知らずに出発</a></td>
</tr>
</table>

### その他のトピック

<table>
<tr>
<td width="50%" align="center"><img src="01_vehicle_models/02_dynamic_bicycle/results/animation.gif" width="100%"><br><b><a href="01_vehicle_models/02_dynamic_bicycle/README.ja.md">Dynamic Bicycle Model</a></b><br>タイヤがすべると運動学モデルより大きく回る</td>
<td width="50%" align="center"><img src="02_control/07_safety_filter/results/animation.gif" width="100%"><br><b><a href="02_control/07_safety_filter/README.ja.md">CBF / RSS</a></b><br>制動距離を知るフィルタだけが壁の前で止まる</td>
</tr>
<tr>
<td width="50%" align="center"><img src="03_planning/07_speed_planning/results/animation.gif" width="100%"><br><b><a href="03_planning/07_speed_planning/README.ja.md">ST Graph</a></b><br>歩行者を待ち、割り込んだ車の後ろにつく</td>
<td width="50%" align="center"><img src="06_prediction/01_imm/results/animation.gif" width="100%"><br><b><a href="06_prediction/01_imm/README.ja.md">IMM</a></b><br>相手の旋回に気づき 2 秒先を予測する</td>
</tr>
<tr>
<td width="50%" align="center"><img src="06_prediction/02_idm_mobil/results/animation.gif" width="100%"><br><b><a href="06_prediction/02_idm_mobil/README.ja.md">IDM / MOBIL</a></b><br>運転者の機敏さが渋滞を作り、消す</td>
<td width="50%" align="center"><img src="07_integration/01_full_stack/results/animation.gif" width="100%"><br><b><a href="07_integration/01_full_stack/README.ja.md">Full stack</a></b><br>推定から操舵までを一つのループで</td>
</tr>
</table>

<!-- gallery:end -->

![学習ロードマップ](assets/figures/learning_roadmap.svg)

## 構成

| ディレクトリ | 内容 |
| --- | --- |
| `00_foundations/` | 座標変換、Frenet 座標系、最適化の基礎 |
| `01_vehicle_models/` | Kinematic / Dynamic bicycle model、タイヤモデル |
| `02_control/` | 経路追従および車両制御 |
| `03_planning/` | 経路および軌道計画 |
| `04_estimation/` | 状態推定および自己位置推定 |
| `05_learning/` | 強化学習ベースの走行制御 |
| `06_prediction/` | 周囲車両の追跡と予測 |
| `07_integration/` | 推定・予測・計画・制御のフルスタック統合 |
| `08_carla/` | 同じ問いを CARLA（Car Learning to Act、自動運転シミュレータ）で再検証 |
| `gallery/` | このページの動画と数値を作るコード |
| `adlab/` | 共通車両モデル、シナリオ、評価指標 |
| `docs/` | ブラウザ上で操作できるインタラクティブビューア |

各章のフォルダはそのトピックに着手したタイミングで追加します。進行計画は [PLAN.md](PLAN.md)、執筆ルールは [docs/STYLE.md](docs/STYLE.md) に記載しています。

## ロードマップ

- **00 Foundations（基礎）**
  - [x] [座標変換と Frenet 座標系](00_foundations/01_frenet/README.ja.md)
  - [x] [最小二乗法と QP](00_foundations/02_least_squares_qp/README.ja.md)（QP: Quadratic Programming、二次計画法）
- **01 Vehicle Models（車両モデル）**
  - [x] [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.ja.md)
  - [x] [Dynamic bicycle model とタイヤモデル](01_vehicle_models/02_dynamic_bicycle/README.ja.md)
- **02 Control（制御）**
  - [x] [PID](02_control/01_pid/README.ja.md)：Proportional-Integral-Derivative、比例・積分・微分制御
  - [x] [Pure Pursuit](02_control/02_pure_pursuit/README.ja.md)
  - [x] [Stanley](02_control/03_stanley/README.ja.md)
  - [x] [LQR](02_control/04_lqr/README.ja.md)：Linear Quadratic Regulator、線形二次レギュレータ
  - [x] [MPC](02_control/05_mpc/README.ja.md)：Model Predictive Control、モデル予測制御
  - [x] [制御器の総合比較](02_control/06_comparison/README.ja.md)
  - [x] [セーフティフィルタ](02_control/07_safety_filter/README.ja.md)：CBF（Control Barrier Function、制御バリア関数）と RSS（Responsibility-Sensitive Safety）
- **03 Planning（計画）**
  - [x] [A\*](03_planning/01_astar/README.ja.md)
  - [x] [Hybrid A\*](03_planning/02_hybrid_astar/README.ja.md)
  - [x] [RRT と RRT\*](03_planning/03_rrt_star/README.ja.md)：Rapidly-exploring Random Tree
  - [x] [Frenet Lattice Planner](03_planning/04_frenet_lattice/README.ja.md)
  - [x] [最適化ベースの経路計画](03_planning/05_path_optimization/README.ja.md)
  - [x] [プランナーの総合比較](03_planning/06_comparison/README.ja.md)
  - [x] [ST グラフ速度計画](03_planning/07_speed_planning/README.ja.md)：Station-Time、経路に沿った距離と時間
- **04 Estimation（状態推定）**
  - [x] [Kalman Filter（カルマンフィルタ）](04_estimation/01_kalman_filter/README.ja.md)
  - [x] [EKF と UKF](04_estimation/02_ekf_ukf/README.ja.md)：Extended Kalman Filter（拡張カルマンフィルタ）/ Unscented Kalman Filter（無香カルマンフィルタ）
  - [x] [Particle Filter（パーティクルフィルタ）](04_estimation/03_particle_filter/README.ja.md)
  - [x] [ESKF](04_estimation/04_eskf/README.ja.md)：Error-State Kalman Filter、誤差状態カルマンフィルタ
- **05 Learning（強化学習）**
  - [x] [DQN](05_learning/01_dqn/README.ja.md)：Deep Q-Network
  - [x] [PPO](05_learning/02_ppo/README.ja.md)：Proximal Policy Optimization
  - [x] [SAC](05_learning/03_sac/README.ja.md)：Soft Actor-Critic
  - [x] [LQR・MPC との比較](05_learning/02_ppo/README.ja.md#6-実験)
- **06 Prediction（追跡と予測）**
  - [x] [IMM 追跡と短期予測](06_prediction/01_imm/README.ja.md)：Interacting Multiple Model、相互作用多重モデル
  - [x] [IDM と MOBIL](06_prediction/02_idm_mobil/README.ja.md)：Intelligent Driver Model / Minimizing Overall Braking Induced by Lane changes
- **07 Integration（統合）**
  - [x] [フルスタック統合走行](07_integration/01_full_stack/README.ja.md)：部品を一つずつ外し、推定誤差がどこへ向かうかを測る
- **08 CARLA**
  - [x] [26 のトピックを CARLA で再検証](08_carla/README.ja.md)：物理エンジンの車と市街地の道路で何が変わらず、何がなぜ変わるか

## 共通車両モデル

基本モデルは後輪軸中心を基準とした kinematic bicycle model です。

$$
\begin{aligned}
\dot{x} &= v \cos\theta \\
\dot{y} &= v \sin\theta \\
\dot{\theta} &= \frac{v}{L} \tan\delta \\
\dot{v} &= a
\end{aligned}
$$

![Kinematic bicycle model](assets/figures/kinematic_bicycle.svg)

| 記号 | 意味 |
| --- | --- |
| $x, y$ | 後輪軸中心の位置 |
| $\theta$ | 車両のヨー角（方位角） |
| $v$ | 縦方向速度 |
| $L$ | ホイールベース（軸距） |
| $\delta$ | 前輪舵角（制御入力） |
| $a$ | 縦方向加速度（制御入力） |

## 評価指標

| 指標 | 説明 |
| --- | --- |
| 追従誤差 | 横方向誤差および方位角誤差の RMS（Root Mean Square、二乗平均平方根）と最大値 |
| 衝突率 | 全シナリオのうち衝突が発生した割合 |
| 乗り心地 | 加速度、ジャーク（躍度）、操舵角速度 |
| 計算時間 | 制御周期あたりの平均および最大計算時間 |

## 参考リポジトリ

### 理論と実装

- [Algorithms for Automated Driving](https://github.com/thomasfermi/Algorithms-for-Automated-Driving)：車線認識・制御・カメラキャリブレーションの Web ブックと CARLA 演習
- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python)：カルマンフィルタの Jupyter ブック
- [SLAM in Autonomous Driving](https://github.com/gaoxiang12/slam_in_autonomous_driving)：ESKF と LiDAR SLAM 書籍の C++ コード
- [chhRobotics](https://github.com/CHH3213/chhRobotics)：車両モデル、座標変換、計画、制御（Python）
- [MPCC](https://github.com/alexliniger/MPCC)：自動運転レース向け Model Predictive Contouring Control

### アルゴリズム実装集

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)：ロボティクスアルゴリズムのサンプルと教材
- [CppRobotics](https://github.com/onlytailei/CppRobotics)：PythonRobotics の C++ 実装
- [MotionPlanning](https://github.com/zhm-real/MotionPlanning)：自動運転の経路計画と追従
- [PathPlanning](https://github.com/zhm-real/PathPlanning)：探索およびサンプリングベースの経路計画
- [Motion Planning for Autonomous Driving with MPC](https://github.com/TGoldC/Motion-Planning-for-Autonomous-Driving-with-MPC)：CommonRoad ベースの MPC
- [ros_motion_planning](https://github.com/ai-winter/ros_motion_planning)：ROS C++ プランナー
- [python_motion_planning](https://github.com/ai-winter/python_motion_planning)：経路計画・追従・軌道最適化（Python）
- [self-driving-car](https://github.com/ndrplz/self-driving-car)：Udacity 自動運転プロジェクト集

### 強化学習

- [HighwayEnv](https://github.com/Farama-Foundation/HighwayEnv)：走行意思決定シミュレーション環境
- [rl-agents](https://github.com/eleurent/rl-agents)：強化学習および計画エージェントの実装
- [Autonomous Driving in CARLA using Deep RL](https://github.com/idreesshaikh/Autonomous-Driving-in-Carla-using-Deep-Reinforcement-Learning)：CARLA ベースの PPO 走行

### 資料リスト

- [End-to-end Autonomous Driving](https://github.com/OpenDriveLab/End-to-end-Autonomous-Driving)：End-to-end 自動運転の資料集
- [Awesome Autonomous Driving](https://github.com/autonomousdrivingkr/Awesome-Autonomous-Driving)：分野別の論文・データセット・講義

## ライセンス

このリポジトリのコードとドキュメントは [MIT ライセンス](LICENSE) に従います。
