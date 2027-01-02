<div align="center">

[![English](assets/badges/lang-en.svg)](README.en.md)
[![한국어](assets/badges/lang-ko.svg)](README.md)
[![中文](assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](assets/badges/lang-ja.svg)](README.ja.md)

</div>

# Autonomous Driving Lab

자율주행 기술을 직접 구현하고 실험하면서 수식과 결과를 정리하는 레포입니다.

- **수식 정리**: 문제 정의부터 최종 식까지의 유도 과정
- **구현**: 핵심 알고리즘을 직접 작성한 코드
- **실험 결과**: 같은 차량 모델과 시나리오에서 측정한 비교 결과
- **애니메이션과 뷰어**: 주제마다 움직이는 예시, 그리고 값을 바꿔 보는 **[뷰어](https://j0hoon.github.io/autonomous-driving-lab/)**
- **대표 논문**: 주제마다 3편과 고른 이유

> 기초, 차량 모델, 제어, 계획, 추정, 학습, 추적과 예측, 통합까지 모든 장을 공개했습니다. 처음이라면 [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.md)부터 읽거나, [제어기 5종 비교](02_control/06_comparison/README.md)와 [플래너 5종 비교](03_planning/06_comparison/README.md), 모든 부품을 이은 [통합 주행](07_integration/01_full_stack/README.md)에서 결론부터 볼 수 있습니다.

![학습 순서](assets/figures/learning_roadmap.svg)

## 구조

| 폴더 | 내용 |
| --- | --- |
| `00_foundations/` | 좌표 변환, Frenet 좌표계, 최적화 기초 |
| `01_vehicle_models/` | Kinematic, dynamic bicycle model, 타이어 모델 |
| `02_control/` | 경로 추종 및 차량 제어 |
| `03_planning/` | 경로 및 궤적 계획 |
| `04_estimation/` | 상태 추정 및 측위 |
| `05_learning/` | 강화학습 기반 주행 |
| `06_prediction/` | 다른 차량의 추적과 예측 |
| `07_integration/` | 추정, 예측, 계획, 제어 통합 |
| `08_carla/` | CARLA(Car Learning to Act, 자율주행 시뮬레이터)에서 다시 시험 |
| `adlab/` | 공용 차량 모델, 시나리오, 평가 지표 |
| `docs/` | 브라우저에서 조작하는 뷰어 |

진행 계획은 [PLAN.md](PLAN.md), 작성 규칙은 [docs/STYLE.md](docs/STYLE.md)에 있습니다.

## 로드맵

- **00 Foundations**
  - [x] [좌표 변환과 Frenet 좌표계](00_foundations/01_frenet/README.md)
  - [x] [최소제곱과 QP](00_foundations/02_least_squares_qp/README.md) (QP: Quadratic Programming, 이차 계획법)
- **01 Vehicle Models**
  - [x] [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.md)
  - [x] [Dynamic bicycle model과 타이어 모델](01_vehicle_models/02_dynamic_bicycle/README.md)
- **02 Control**
  - [x] [PID](02_control/01_pid/README.md): Proportional-Integral-Derivative, 비례-적분-미분 제어
  - [x] [Pure Pursuit](02_control/02_pure_pursuit/README.md)
  - [x] [Stanley](02_control/03_stanley/README.md)
  - [x] [LQR](02_control/04_lqr/README.md): Linear Quadratic Regulator, 선형 이차 조절기
  - [x] [MPC](02_control/05_mpc/README.md): Model Predictive Control, 모델 예측 제어
  - [x] [제어기 종합 비교](02_control/06_comparison/README.md)
  - [x] [안전 필터](02_control/07_safety_filter/README.md): CBF(Control Barrier Function, 제어 장벽 함수)와 RSS(Responsibility-Sensitive Safety, 책임에 민감한 안전)
- **03 Planning**
  - [x] [A\*](03_planning/01_astar/README.md)
  - [x] [Hybrid A\*](03_planning/02_hybrid_astar/README.md)
  - [x] [RRT와 RRT\*](03_planning/03_rrt_star/README.md): Rapidly-exploring Random Tree, 빠르게 퍼지는 무작위 나무
  - [x] [Frenet Lattice Planner](03_planning/04_frenet_lattice/README.md)
  - [x] [최적화 기반 경로 계획](03_planning/05_path_optimization/README.md)
  - [x] [플래너 종합 비교](03_planning/06_comparison/README.md)
  - [x] [ST 그래프 속도 계획](03_planning/07_speed_planning/README.md): Station-Time, 경로를 따라 잰 거리와 시간
- **04 Estimation**
  - [x] [Kalman Filter](04_estimation/01_kalman_filter/README.md)
  - [x] [EKF와 UKF](04_estimation/02_ekf_ukf/README.md): Extended Kalman Filter, 확장 칼만 필터 / Unscented Kalman Filter, 무향 칼만 필터
  - [x] [Particle Filter](04_estimation/03_particle_filter/README.md)
  - [x] [ESKF](04_estimation/04_eskf/README.md): Error-State Kalman Filter, 오차 상태 칼만 필터
- **05 Learning**
  - [x] [DQN](05_learning/01_dqn/README.md): Deep Q-Network
  - [x] [PPO](05_learning/02_ppo/README.md): Proximal Policy Optimization
  - [x] [SAC](05_learning/03_sac/README.md): Soft Actor-Critic
  - [x] [LQR, MPC와 비교](05_learning/02_ppo/README.md#6-실험)
- **06 Prediction**
  - [x] [IMM 추적과 단기 예측](06_prediction/01_imm/README.md): Interacting Multiple Model, 상호작용 다중 모델
  - [x] [IDM과 MOBIL](06_prediction/02_idm_mobil/README.md): Intelligent Driver Model, 지능형 운전자 모델 / Minimizing Overall Braking Induced by Lane changes, 차선 변경의 전체 제동을 최소로
- **07 Integration**
  - [x] [전체 스택 통합 주행](07_integration/01_full_stack/README.md): 부품을 하나씩 빼 보고, 추정 오차가 어디로 가는지 잰다
- **08 CARLA**
  - [x] [차량 측정](08_carla/01_vehicle_measurement/README.md): 시험장에서 CARLA의 차를 재서 작은 모델로 흉내 낸다
  - [x] [제어기 비교](08_carla/02_controller_comparison/README.md): 02장의 제어기 5종으로 CARLA의 도심과 고속도로를 달리고, 미끄럼각 보정 전과 후를 비교한다
  - [x] [위치 추정](08_carla/03_estimation/README.md): 커브에서 방향각이 쏠리는 크기를 계산하고, 추정과 제어에서 함께 없앤다
  - [x] [추적](08_carla/04_tracking/README.md): 교차로에서 좌회전하는 차의 중심과 방향을 라이다 점에서 찾아 IMM에 넣는다
  - [x] [속도 계획](08_carla/05_speed_planning/README.md): 늦게 듣는 브레이크로 정지선에 서고, 횡단보도의 보행자에게 양보한다
  - [x] [안전 필터](08_carla/06_safety_filter/README.md): 벽을 넘던 필터를 지연과 제동 여유로 고쳐 모든 속도에서 세운다
  - [x] [통합 주행](08_carla/07_full_stack/README.md): 스택 전체로 CARLA의 도심을 달리고, 어느 보정이 정말 필요한지 하나씩 빼 본다

## 공통 차량 모델

기본 모델은 뒷바퀴 축 중심을 기준으로 한 kinematic bicycle model입니다.

$$
\begin{aligned}
\dot{x} &= v \cos\theta \\
\dot{y} &= v \sin\theta \\
\dot{\theta} &= \frac{v}{L} \tan\delta \\
\dot{v} &= a
\end{aligned}
$$

![Kinematic bicycle model](assets/figures/kinematic_bicycle.svg)

| 기호 | 의미 |
| --- | --- |
| $x, y$ | 뒷바퀴 축 중심의 위치 |
| $\theta$ | 차량의 방향각 |
| $v$ | 종방향 속도 |
| $L$ | 축간거리 |
| $\delta$ | 앞바퀴 조향각 (제어 입력) |
| $a$ | 종방향 가속도 (제어 입력) |

## 평가 지표

| 지표 | 설명 |
| --- | --- |
| 추종 오차 | 횡방향 오차와 방향각 오차의 RMS(Root Mean Square, 제곱평균제곱근) 및 최댓값 |
| 충돌률 | 전체 시나리오 중 충돌이 발생한 비율 |
| 승차감 | 가속도, 저크, 조향 변화율 |
| 계산 시간 | 제어 주기당 평균 및 최대 계산 시간 |

## 참고한 레포

### 이론과 구현

- [Algorithms for Automated Driving](https://github.com/thomasfermi/Algorithms-for-Automated-Driving): 차선 인식, 제어, 카메라 보정 웹북과 CARLA 실습
- [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python): 칼만 필터 Jupyter 책
- [SLAM in Autonomous Driving](https://github.com/gaoxiang12/slam_in_autonomous_driving): ESKF와 LiDAR SLAM 책의 C++ 코드
- [chhRobotics](https://github.com/CHH3213/chhRobotics): 차량 모델, 좌표 변환, 계획, 제어 (Python)
- [MPCC](https://github.com/alexliniger/MPCC): 자율주행 레이싱용 Model Predictive Contouring Control

### 알고리즘 구현 모음

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics): 로보틱스 알고리즘 예제와 교재
- [CppRobotics](https://github.com/onlytailei/CppRobotics): PythonRobotics의 C++ 구현
- [MotionPlanning](https://github.com/zhm-real/MotionPlanning): 자율주행 경로 계획과 추종
- [PathPlanning](https://github.com/zhm-real/PathPlanning): 탐색 및 샘플링 기반 경로 계획
- [Motion Planning for Autonomous Driving with MPC](https://github.com/TGoldC/Motion-Planning-for-Autonomous-Driving-with-MPC): CommonRoad 기반 MPC
- [ros_motion_planning](https://github.com/ai-winter/ros_motion_planning): ROS C++ 플래너
- [python_motion_planning](https://github.com/ai-winter/python_motion_planning): 경로 계획, 추종, 궤적 최적화 (Python)
- [self-driving-car](https://github.com/ndrplz/self-driving-car): Udacity 자율주행 프로젝트 모음

### 강화학습

- [HighwayEnv](https://github.com/Farama-Foundation/HighwayEnv): 주행 의사결정 환경
- [rl-agents](https://github.com/eleurent/rl-agents): 강화학습 및 계획 에이전트 구현
- [Autonomous Driving in CARLA using Deep RL](https://github.com/idreesshaikh/Autonomous-Driving-in-Carla-using-Deep-Reinforcement-Learning): CARLA 기반 PPO 주행

### 자료 목록

- [End-to-end Autonomous Driving](https://github.com/OpenDriveLab/End-to-end-Autonomous-Driving): End-to-end 자율주행 자료
- [Awesome Autonomous Driving](https://github.com/autonomousdrivingkr/Awesome-Autonomous-Driving): 분야별 논문, 데이터셋, 강의

## 라이선스

이 레포의 코드와 문서는 [MIT 라이선스](LICENSE)를 따릅니다.
