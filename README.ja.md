<div align="center">

[![English](assets/badges/lang-en.svg)](README.en.md)
[![한국어](assets/badges/lang-ko.svg)](README.md)
[![中文](assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Autonomous Driving Lab

自動運転アルゴリズムを自前で実装・実験し、数式の導出と実験結果を体系的にまとめるリポジトリです。

- **数式の整理**：問題定義から最終式までの導出プロセス
- **実装**：コアアルゴリズムをスクラッチで記述したコード
- **実験結果**：同一の車両モデルとシナリオで測定した比較結果
- **アニメーションとビューア**：各トピックの動くサンプルと、パラメータを変えて試せる **[ビューア](https://j0hoon.github.io/autonomous-driving-lab/?lang=ja)**
- **代表論文**：トピックごとに 3 本とその選定理由

> 基礎、車両モデル、制御、計画、状態推定、強化学習、追跡と予測、統合の各章を公開しています。初めての方は [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.ja.md) から読むか、[制御器 5 種比較](02_control/06_comparison/README.ja.md)、[プランナー 5 種比較](03_planning/06_comparison/README.ja.md)、[統合走行](07_integration/01_full_stack/README.ja.md) で結論から確認できます。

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
