# 개발 계획

## 목표

자율주행 알고리즘을 **수식, 코드, 실험**이 서로 맞물리는 하나의 교재로 만든다. 기존 레포와 다음 네 가지로 차별화한다.

| 원칙 | 의미 |
| --- | --- |
| 같은 조건 | 모든 제어기와 플래너를 같은 차량, 시나리오, 지표로 비교한다 |
| 예측 후 검증 | 수식에서 예측을 도출하고 실험으로 맞는지 확인한다 |
| 재현 가능 | 모든 결과 그림과 표는 `run.py` 하나로 다시 만들어진다 |
| 실패도 기록 | 잘 안 되는 조건과 그 이유를 반드시 적는다 |

## 구성

| 장 | 주제 | 장의 핵심 실험 |
| --- | --- | --- |
| `00_foundations` | 좌표 변환, Frenet 좌표계, 최소제곱과 QP | Cartesian과 Frenet 왕복 변환 오차 |
| `01_vehicle_models` | Kinematic bicycle, dynamic bicycle, 타이어 모델 | 속도에 따라 두 모델이 갈라지는 지점 |
| `02_control` | PID, Pure Pursuit, Stanley, LQR, MPC | 제어기 5종을 같은 시나리오에서 비교 |
| `03_planning` | A\*, Hybrid A\*, RRT\*, Frenet Lattice, 최적화 기반 궤적 | 경로 품질과 계산 시간의 관계 |
| `04_estimation` | KF, EKF, UKF, Particle Filter, ESKF | 비선형성과 이상치에 대한 강건성 |
| `05_learning` | DQN, PPO, SAC | 강화학습과 MPC를 같은 지표로 비교 |
| `06_integration` | 추정 + 계획 + 제어 통합 | 추정 오차가 주행 성능에 미치는 영향 |

인지(차선 인식 등)와 LiDAR SLAM은 위 내용을 마친 뒤 확장한다.

## 진행 단계

각 단계는 완료 조건을 만족해야 다음으로 넘어간다.

| 단계 | 작업 | 완료 조건 |
| --- | --- | --- |
| 1. 파일럿 | 공용 패키지 `adlab`, 템플릿, Pure Pursuit | 템플릿대로 한 주제가 끝까지 완성되고 사용자 검토를 통과 |
| 2. 제어 | PID, Stanley, LQR, MPC, 종합 비교 | 5종 비교표가 명령 하나로 생성 |
| 3. 기초 | `00`, `01` 장 | 제어 장에서 쓴 모든 수식의 출처가 이 장으로 연결 |
| 4. 계획 | `03` 장 | 모든 플래너의 결과를 2단계 제어기로 추종 |
| 5. 추정 | `04` 장 | 각 필터의 일관성(NEES) 검사 포함 |
| 6. 학습 | `05` 장 | 여러 시드의 평균과 편차를 보고 |
| 7. 통합 | `06` 장, 웹북 배포 | 전체 스택이 하나의 시나리오를 완주 |

## 추가 후보 (제안, 아직 승인 전)

지금 내용의 가장 큰 공백은 **움직이는 상대 차량**이다. 그래서 이를 다루는 주제를 1차로 둔다.

| 차례 | 주제 | 장 | 더하는 내용 | 대표 논문 |
| --- | --- | --- | --- | --- |
| 1 | Speed planning on the ST graph (경로-시간 그래프 속도 계획) | 계획 | 앞차와 보행자에 맞춰 언제 지나갈지 정한다 | [Kant, Zucker 1986](https://doi.org/10.1177/027836498600500304), [Apollo EM Planner 2018](https://arxiv.org/abs/1807.08048), [Paden 외 2016](https://doi.org/10.1109/TIV.2016.2578706) |
| 1 | CBF(Control Barrier Function, 제어 장벽 함수) 안전 필터와 RSS(Responsibility-Sensitive Safety) | 제어 | 어떤 제어기 뒤에도 붙일 수 있는 안전 보장 | [Ames 외 2017](https://doi.org/10.1109/TAC.2016.2638961), [Shalev-Shwartz 외 2017](https://arxiv.org/abs/1708.06374), [Ames 외 2019](https://doi.org/10.23919/ECC.2019.8796030) |
| 1 | IMM(Interacting Multiple Model, 상호작용 다중 모델) 추적과 단기 예측 | 추적과 예측 (새 장) | 상대 차량의 상태와 의도를 추정한다 | [Blom, Bar-Shalom 1988](https://doi.org/10.1109/9.1299), [Mazor 외 1998](https://doi.org/10.1109/7.640267), [Kaempchen 외 2004](https://doi.org/10.1109/IVS.2004.1336491) |
| 1 | IDM(Intelligent Driver Model)과 MOBIL(Minimizing Overall Braking Induced by Lane changes) | 추적과 예측 (새 장) | 반응하는 주변 차량, 교통 흐름의 안정성 | [Treiber 외 2000](https://doi.org/10.1103/PhysRevE.62.1805), [Kesting 외 2007](https://doi.org/10.3141/1999-10), [Wilson, Ward 2011](https://doi.org/10.1080/03081060.2011.530826) |
| 2 | Pose graph optimization (자세 그래프 최적화) | 추정 | 필터와 달리 과거까지 한꺼번에 고친다 | [Lu, Milios 1997](https://doi.org/10.1023/A:1008854305733), [Dellaert, Kaess 2006](https://doi.org/10.1177/0278364906072768), [Grisetti 외 2010](https://doi.org/10.1109/MITS.2010.939925) |
| 2 | BC(Behavior Cloning, 행동 복제)와 DAgger(Dataset Aggregation) | 학습 | MPC를 따라 배우고 오차가 쌓이는 현상을 확인한다 | [Ross 외 2011](https://arxiv.org/abs/1011.0686), [ChauffeurNet 2019](https://doi.org/10.15607/RSS.2019.XV.031), [Osa 외 2018](https://doi.org/10.1561/2300000053) |
| 2 | iLQR(iterative LQR)과 CILQR(Constrained iLQR) | 제어 | LQR을 비선형 문제와 제약으로 넓힌다 | [Li, Todorov 2004](https://doi.org/10.5220/0001143902220229), [Tassa 외 2014](https://doi.org/10.1109/ICRA.2014.6907001), [Chen 외 2019](https://doi.org/10.1109/TIV.2019.2904385) |
| 2 | MPPI(Model Predictive Path Integral) | 제어 | 미분 없이 표본으로 푸는 MPC | [Williams 외 2016](https://doi.org/10.1109/ICRA.2016.7487277), [Williams 외 2018](https://doi.org/10.1109/TRO.2018.2865891), [Kazim 외 2024](https://doi.org/10.1016/j.arcontrol.2023.100931) |
| 여유 시 | 데이터 연관: Hungarian, JPDA(Joint Probabilistic Data Association) | 추적과 예측 (새 장) | 측정값이 어느 차의 것인지 정한다 | [Fortmann 외 1983](https://doi.org/10.1109/JOE.1983.1145560), [Bar-Shalom 외 2009](https://doi.org/10.1109/MCS.2009.934469), [Weng 외 2020](https://doi.org/10.1109/IROS45743.2020.9341164) |
| 여유 시 | 점군 정합: ICP(Iterative Closest Point), NDT(Normal Distributions Transform) | 추정 | LiDAR로 위치를 맞춘다 | [Besl, McKay 1992](https://doi.org/10.1109/34.121791), [Biber, Strasser 2003](https://doi.org/10.1109/IROS.2003.1249285), [Pomerleau 외 2015](https://doi.org/10.1561/2300000035) |

넣지 않기로 권하는 것:

- D\* Lite, Theta\*, Jump Point Search: A\*의 변형이므로 새 주제보다 A\* 글의 부록이 알맞다. Informed RRT\*도 같은 이유로 RRT\* 글에 둔다.
- TD3(Twin Delayed Deep Deterministic policy gradient): SAC와 내용이 많이 겹친다.
- Diffusion planner와 예측 신경망: 공개 데이터셋과 긴 학습이 필요해 `run.py` 하나로 재현하기 어렵다.

## 역할 분담

| 담당 | 작업 |
| --- | --- |
| Claude | 수식, 코드, 실험, 본문, 그림 명세 작성과 검수 |
| agy | 개념도 제작 (`assets/figures/*.svg`) |
| 사용자 | 단계별 검토, 범위와 우선순위 결정 |

개념도는 agy가 그리고, **실험 결과 그림은 반드시 코드로 생성한다.** 결과를 손으로 그리지 않는다.

## 외부 코드 사용 기준

| 레포 | 라이선스 | 사용 |
| --- | --- | --- |
| PythonRobotics, CppRobotics, PathPlanning, HighwayEnv, rl-agents, CARLA PPO | MIT | 저작권 고지를 포함해 재사용 가능 |
| MPCC | Apache-2.0 | 라이선스와 변경 고지를 포함해 재사용 가능 |
| Algorithms for Automated Driving, Kalman and Bayesian Filters | CC BY 4.0 | 출처와 변경 사항을 표시하고 인용 가능 |
| ros_motion_planning, python_motion_planning | GPL-3.0 | 코드를 가져오지 않고 참고만 한다 |
| MotionPlanning, chhRobotics, MPC(TGoldC), SLAM in AD, self-driving-car | 표시 없음 | 코드를 가져오지 않고 참고만 한다 |

코드를 가져온 파일은 맨 위에 출처를 적고, 원문 라이선스를 `THIRD_PARTY.md`에 모은다.

## 환경

- Python 3.10, 전용 가상환경 사용
- 기본: NumPy, SciPy, Matplotlib
- QP: OSQP (MPC와 경로 최적화에서 사용)
- 강화학습: PyTorch (`pip install -e ".[learning]"`)
