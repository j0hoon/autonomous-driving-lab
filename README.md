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
<sub>통합 주행 스택이 CARLA(Car Learning to Act, 자율주행 시뮬레이터)의 도심을 달리는 모습, 3배속. 8번 달려 충돌과 차선 이탈이 한 번도 없었습니다. <a href="08_carla/07_integration/01_full_stack/README.md">자세히</a></sub>
</p>

<!-- hero:end -->

자율주행 기술을 직접 구현하고 실험하면서 수식과 결과를 정리하는 레포입니다.

- **수식 정리**: 문제 정의부터 최종 식까지의 유도 과정
- **구현**: 핵심 알고리즘을 직접 작성한 코드
- **실험 결과**: 같은 차량 모델과 시나리오에서 측정한 비교 결과
- **애니메이션과 뷰어**: 주제마다 움직이는 예시, 그리고 값을 바꿔 보는 **[뷰어](https://j0hoon.github.io/autonomous-driving-lab/)**
- **대표 논문**: 주제마다 3편과 고른 이유

> 기초, 차량 모델, 제어, 계획, 추정, 학습, 추적과 예측, 통합까지 모든 장을 공개했습니다. 처음이라면 [Kinematic bicycle model](01_vehicle_models/01_kinematic_bicycle/README.md)부터 읽거나, [제어기 5종 비교](02_control/06_comparison/README.md)와 [플래너 5종 비교](03_planning/06_comparison/README.md), 모든 부품을 이은 [통합 주행](07_integration/01_full_stack/README.md)에서 결론부터 볼 수 있습니다.

<!-- gallery:start -->
## 한눈에 보기

한 묶음 안에서는 모든 기술이 **같은 상황**을 풉니다. 이름을 누르면 수식과 구현이 있는 문서로, CARLA를 누르면 같은 기술을 시뮬레이터의 도시에서 시험한 문서로 갑니다. 아래 네 묶음의 영상과 숫자는 [gallery/run.py](gallery/run.py)가 만듭니다.

### 경로 찾기: 벽 두 개를 돌아 목표까지

출발과 목표, 차가 모두 같습니다. 하늘색은 탐색한 곳, 점선은 계획한 경로, 파란 선은 차가 실제로 지나간 길입니다. 차가 벽에 닿으면 빨갛게 변합니다.

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/astar.gif" width="100%"><br><b><a href="03_planning/01_astar/README.md">A&#42;</a></b> · <a href="08_carla/03_planning/01_astar/README.md">CARLA</a><br>길이 87.9 m · 최대 횡오차 1.92 m · <b>벽에 부딪힘</b></td>
<td width="50%" align="center"><img src="gallery/results/hybrid_astar.gif" width="100%"><br><b><a href="03_planning/02_hybrid_astar/README.md">Hybrid A&#42;</a></b> · <a href="08_carla/03_planning/02_hybrid_astar/README.md">CARLA</a><br>길이 85.4 m · 최대 횡오차 0.28 m · 여유 0.59 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/rrt.gif" width="100%"><br><b><a href="03_planning/03_rrt_star/README.md">RRT</a></b> · <a href="08_carla/03_planning/03_rrt_star/README.md">CARLA</a><br>길이 114.5 m · 최대 횡오차 4.72 m · <b>벽에 부딪힘</b></td>
<td width="50%" align="center"><img src="gallery/results/rrt_star.gif" width="100%"><br><b><a href="03_planning/03_rrt_star/README.md">RRT&#42;</a></b> · <a href="08_carla/03_planning/03_rrt_star/README.md">CARLA</a><br>길이 84.5 m · 최대 횡오차 0.43 m · 여유 1.02 m</td>
</tr>
</table>

### 도로에서 피하기: 장애물 3개, 10 m/s

하늘색은 비교한 후보입니다. 두 방법 모두 부딪히지 않고 지나갑니다.

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/lattice.gif" width="100%"><br><b><a href="03_planning/04_frenet_lattice/README.md">Frenet Lattice</a></b> · <a href="08_carla/03_planning/04_frenet_lattice/README.md">CARLA</a><br>길이 180.7 m · 최대 횡오차 6 cm · 여유 0.28 m</td>
<td width="50%" align="center"><img src="gallery/results/path_qp.gif" width="100%"><br><b><a href="03_planning/05_path_optimization/README.md">Path QP</a></b> · <a href="08_carla/03_planning/05_path_optimization/README.md">CARLA</a><br>길이 179.9 m · 최대 횡오차 12 cm · 여유 0.54 m</td>
</tr>
</table>

### 경로 따라가기: 굽은 길, 10 m/s, 1 m 벗어난 출발

제어기 5종과 학습한 정책 3종입니다. 정책은 직선에서만 배웠으므로 커브에 필요한 조향각은 바깥에서 더해 줍니다. 오차는 출발 3초 뒤부터 잰 횡오차의 RMS(Root Mean Square, 제곱평균제곱근)입니다. 3 m 벗어나 출발하면 PID만 길을 잃습니다.

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/pid.gif" width="100%"><br><b><a href="02_control/01_pid/README.md">PID</a></b> · <a href="08_carla/02_control/01_pid/README.md">CARLA</a><br>오차 5.4 cm · 조향 속도 12.8 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/pure_pursuit.gif" width="100%"><br><b><a href="02_control/02_pure_pursuit/README.md">Pure Pursuit</a></b> · <a href="08_carla/02_control/02_pure_pursuit/README.md">CARLA</a><br>오차 0.5 cm · 조향 속도 3.8 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/stanley.gif" width="100%"><br><b><a href="02_control/03_stanley/README.md">Stanley</a></b> · <a href="08_carla/02_control/03_stanley/README.md">CARLA</a><br>오차 2.8 cm · 조향 속도 4.9 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/lqr.gif" width="100%"><br><b><a href="02_control/04_lqr/README.md">LQR</a></b> · <a href="08_carla/02_control/04_lqr/README.md">CARLA</a><br>오차 1.1 cm · 조향 속도 4.7 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/mpc.gif" width="100%"><br><b><a href="02_control/05_mpc/README.md">MPC</a></b> · <a href="08_carla/02_control/05_mpc/README.md">CARLA</a><br>오차 0.2 cm · 조향 속도 4.5 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/dqn.gif" width="100%"><br><b><a href="05_learning/01_dqn/README.md">DQN</a></b> · <a href="08_carla/05_learning/01_dqn/README.md">CARLA</a><br>오차 22.6 cm · 조향 속도 47.0 deg/s</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/ppo.gif" width="100%"><br><b><a href="05_learning/02_ppo/README.md">PPO</a></b> · <a href="08_carla/05_learning/02_ppo/README.md">CARLA</a><br>오차 1.1 cm · 조향 속도 4.2 deg/s</td>
<td width="50%" align="center"><img src="gallery/results/sac.gif" width="100%"><br><b><a href="05_learning/03_sac/README.md">SAC</a></b> · <a href="08_carla/05_learning/03_sac/README.md">CARLA</a><br>오차 7.9 cm · 조향 속도 2.7 deg/s</td>
</tr>
</table>

### 내 위치 찾기: 같은 길을 30초 달리기

초록 차가 실제 위치, 파란 선이 추정, 주황 원이 필터가 믿는 범위입니다. 센서가 다르므로 같은 센서끼리 비교하세요. 오차는 마지막 10초의 위치 오차이고, 잡음을 바꾼 20번의 중앙값입니다.

<table>
<tr>
<td width="50%" align="center"><img src="gallery/results/kalman.gif" width="100%"><br><b><a href="04_estimation/01_kalman_filter/README.md">Kalman Filter</a></b> · <a href="08_carla/04_estimation/01_kalman_filter/README.md">CARLA</a><br>1초에 한 번 GNSS(Global Navigation Satellite System, 위성 항법 시스템)<br>오차 1.42 m</td>
<td width="50%" align="center"><img src="gallery/results/eskf.gif" width="100%"><br><b><a href="04_estimation/04_eskf/README.md">ESKF</a></b> · <a href="08_carla/04_estimation/04_eskf/README.md">CARLA</a><br>같은 GNSS + IMU(Inertial Measurement Unit, 관성 측정 장치)<br>오차 1.05 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/ekf.gif" width="100%"><br><b><a href="04_estimation/02_ekf_ukf/README.md">EKF</a></b> · <a href="08_carla/04_estimation/02_ekf_ukf/README.md">CARLA</a><br>표지의 거리와 방향, 약 5 m 틀린 출발<br>오차 0.11 m</td>
<td width="50%" align="center"><img src="gallery/results/ukf.gif" width="100%"><br><b><a href="04_estimation/02_ekf_ukf/README.md">UKF</a></b> · <a href="08_carla/04_estimation/02_ekf_ukf/README.md">CARLA</a><br>표지의 거리와 방향, 약 5 m 틀린 출발<br>오차 0.11 m</td>
</tr>
<tr>
<td width="50%" align="center"><img src="gallery/results/particle.gif" width="100%"><br><b><a href="04_estimation/03_particle_filter/README.md">Particle Filter</a></b> · <a href="08_carla/04_estimation/03_particle_filter/README.md">CARLA</a><br>표지의 거리만, 출발 위치 모름<br>오차 0.56 m · 20번 중 13번 찾음</td>
</tr>
</table>

### CARLA의 도시에서

같은 기술을 물리 엔진의 차와 도시 도로에서 다시 시험했습니다. 전체 목록과 알게 된 것은 [08장](08_carla/README.md)에 있습니다.

<table>
<tr>
<td width="50%" align="center"><img src="08_carla/02_control/06_comparison/results/carla.gif" width="100%"><br><a href="08_carla/02_control/06_comparison/README.md">커브: 02장의 PID와 미끄럼각을 알려 준 PID</a></td>
<td width="50%" align="center"><img src="08_carla/03_planning/02_hybrid_astar/results/carla.gif" width="100%"><br><a href="08_carla/03_planning/02_hybrid_astar/README.md">Hybrid A&#42;로 찾은 후진 주차</a></td>
</tr>
<tr>
<td width="50%" align="center"><img src="08_carla/02_control/07_safety_filter/results/carla.gif" width="100%"><br><a href="08_carla/02_control/07_safety_filter/README.md">안전 필터: 20 m/s에서 나타난 트럭 앞에 서기</a></td>
<td width="50%" align="center"><img src="08_carla/04_estimation/03_particle_filter/results/carla.gif" width="100%"><br><a href="08_carla/04_estimation/03_particle_filter/README.md">Particle Filter: 도시 어디에 있는지 모르고 출발</a></td>
</tr>
</table>

### 그 밖의 주제

<table>
<tr>
<td width="50%" align="center"><img src="01_vehicle_models/02_dynamic_bicycle/results/animation.gif" width="100%"><br><b><a href="01_vehicle_models/02_dynamic_bicycle/README.md">Dynamic Bicycle Model</a></b><br>타이어가 미끄러지면 운동학 모델보다 크게 돈다</td>
<td width="50%" align="center"><img src="02_control/07_safety_filter/results/animation.gif" width="100%"><br><b><a href="02_control/07_safety_filter/README.md">CBF / RSS</a></b><br>제동거리를 아는 필터만 벽 앞에 선다</td>
</tr>
<tr>
<td width="50%" align="center"><img src="03_planning/07_speed_planning/results/animation.gif" width="100%"><br><b><a href="03_planning/07_speed_planning/README.md">ST Graph</a></b><br>보행자를 기다리고 끼어든 차의 뒤를 따른다</td>
<td width="50%" align="center"><img src="06_prediction/01_imm/results/animation.gif" width="100%"><br><b><a href="06_prediction/01_imm/README.md">IMM</a></b><br>상대 차의 회전을 알아채고 2초 앞을 예측한다</td>
</tr>
<tr>
<td width="50%" align="center"><img src="06_prediction/02_idm_mobil/results/animation.gif" width="100%"><br><b><a href="06_prediction/02_idm_mobil/README.md">IDM / MOBIL</a></b><br>운전자의 민첩함이 정체를 만들고 없앤다</td>
<td width="50%" align="center"><img src="07_integration/01_full_stack/results/animation.gif" width="100%"><br><b><a href="07_integration/01_full_stack/README.md">Full stack</a></b><br>추정부터 조향까지 한 번에</td>
</tr>
</table>

<!-- gallery:end -->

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
| `gallery/` | 첫 화면의 영상과 숫자를 만드는 코드 |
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
- **08 CARLA**: [전체 목차와 알게 된 것](08_carla/README.md)
  - [x] [차량 측정](08_carla/00_vehicle_measurement/README.md): 시험장에서 CARLA의 차를 재서 작은 모델로 흉내 낸다
  - [x] 위의 26개 주제마다 같은 이름의 짝 문서가 있다. 원래 결론을 CARLA의 도시와 차로 다시 시험하고, 달라졌으면 이유를 찾는다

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
