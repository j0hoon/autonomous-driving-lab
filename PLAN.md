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
| `03_planning` | A*, Hybrid A*, RRT*, Frenet Lattice, 최적화 기반 궤적 | 경로 품질과 계산 시간의 관계 |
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
- QP: OSQP (MPC에서 사용), 비선형 궤적 최적화 도구는 4단계에서 결정
- 강화학습: Gymnasium, HighwayEnv, PyTorch (6단계에서 추가)
