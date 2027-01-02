<div align="center">

[![English](../assets/badges/lang-en.svg)](README.en.md)
[![한국어](../assets/badges/lang-ko.svg)](README.md)
[![中文](../assets/badges/lang-zh.svg)](README.zh.md)
[![日本語](../assets/badges/lang-ja.svg)](README.ja.md)

</div>

# CARLA 실험

01장부터 07장까지의 주제마다 같은 질문을 CARLA(Car Learning to Act, 자율주행 시뮬레이터)의 도시와 차로 다시 시험한 짝 문서다. 원리와 수식 유도는 원래 문서에 두고, 여기서는 물리 엔진과 도시 도로 위에서 원래 결론이 그대로인지, 달라졌다면 왜 달라졌는지 확인한다.

![같은 질문을 두 번](../assets/figures/carla_pairs.svg)

모든 실험이 공통으로 쓰는 차량의 물리 특성은 [CARLA 차량 측정](00_vehicle_measurement/README.md)에서 먼저 잰다.

## 01장 차량 모델

| 주제 | 원래 문서 | CARLA 실험 | CARLA에서 알게 된 것 |
| --- | --- | --- | --- |
| Kinematic Bicycle Model | [원래 문서](../01_vehicle_models/01_kinematic_bicycle/README.md) | [CARLA 실험](01_vehicle_models/01_kinematic_bicycle/README.md) | 적분 오차는 0.1 mm로 무시할 수 있다. 미끄러지지 않는다는 가정이 2초 앞을 10 m/s에서 0.28 m 틀리게 한다 |
| Dynamic Bicycle Model과 타이어 | [원래 문서](../01_vehicle_models/02_dynamic_bicycle/README.md) | [CARLA 실험](01_vehicle_models/02_dynamic_bicycle/README.md) | 이 차는 30 m/s에서도 운동학 모델과 1.4% 안에서 똑같이 돈다. 대신 차체가 비스듬해 위치가 어긋난다 |

## 02장 제어

| 주제 | 원래 문서 | CARLA 실험 | CARLA에서 알게 된 것 |
| --- | --- | --- | --- |
| PID | [원래 문서](../02_control/01_pid/README.md) | [CARLA 실험](02_control/01_pid/README.md) | 미분 항이 없으면 여기서도 흔들린다. 필요한 미분 게인은 속도에 따라 커진다 |
| Pure Pursuit | [원래 문서](../02_control/02_pure_pursuit/README.md) | [CARLA 실험](02_control/02_pure_pursuit/README.md) | 안정 경계는 원래 차의 절반쯤이다. 많이 벗어나 출발하면 더 멀리 봐야 한다 |
| Stanley | [원래 문서](../02_control/03_stanley/README.md) | [CARLA 실험](02_control/03_stanley/README.md) | 수렴 시간은 속도와 무관하게 2초로 같다. 커브에서는 안쪽이 아니라 바깥으로 밀려난다 |
| LQR | [원래 문서](../02_control/04_lqr/README.md) | [CARLA 실험](02_control/04_lqr/README.md) | 커브를 알려 줘도 미끄럼각 때문에 4~12 cm가 남는다. 게인이 크면 바퀴가 못 따라가 도로를 벗어난다 |
| MPC | [원래 문서](../02_control/05_mpc/README.md) | [CARLA 실험](02_control/05_mpc/README.md) | 0.5초만 내다봐도 충분하다. 바퀴의 한계를 아는 MPC만 3.5 m를 한 번에 옮긴다 |
| 제어기 종합 비교 | [원래 문서](../02_control/06_comparison/README.md) | [CARLA 실험](02_control/06_comparison/README.md) | 그대로 옮기면 다섯 모두 커브에서 밀려난다. 미끄럼각을 알려 주면 모두 가운데로 돌아온다 |
| 안전 필터: CBF와 RSS | [원래 문서](../02_control/07_safety_filter/README.md) | [CARLA 실험](02_control/07_safety_filter/README.md) | 02장의 필터는 20 m/s에서 벽을 2.8 m 넘는다. 지연과 제동 여유를 넣으면 1.2 m 앞에 선다 |

## 03장 계획

| 주제 | 원래 문서 | CARLA 실험 | CARLA에서 알게 된 것 |
| --- | --- | --- | --- |
| A\* | [원래 문서](../03_planning/01_astar/README.md) | [CARLA 실험](03_planning/01_astar/README.md) | 격자 경로는 모서리에서 부딪힌다. 도로에서는 차로 그래프를 탐색하면 횡오차 13 cm 안으로 달린다 |
| Hybrid A\* | [원래 문서](../03_planning/02_hybrid_astar/README.md) | [CARLA 실험](03_planning/02_hybrid_astar/README.md) | 경로를 횡오차 0.29 m로 따라간다. 후진 주차는 마지막을 후진으로 잇게 고쳐야 풀린다 |
| RRT와 RRT\* | [원래 문서](../03_planning/03_rrt_star/README.md) | [CARLA 실험](03_planning/03_rrt_star/README.md) | RRT\*는 최단보다 5~6% 긴 곳까지 줄인다. 꺾인 경로를 그대로 달리면 10번 중 8번 부딪힌다 |
| Frenet Lattice Planner | [원래 문서](../03_planning/04_frenet_lattice/README.md) | [CARLA 실험](03_planning/04_frenet_lattice/README.md) | 조향을 미리 시작하면 3초 이상의 차선 변경에서 횡가속도가 식과 12% 안이다 |
| 최적화 기반 경로 계획 | [원래 문서](../03_planning/05_path_optimization/README.md) | [CARLA 실험](03_planning/05_path_optimization/README.md) | 좌우를 잘못 고르면 비용이 3.7배다. 매번 덜 비켜가는 쪽을 고르는 방법은 장애물이 14 m로 붙으면 진다 |
| 플래너 종합 비교 | [원래 문서](../03_planning/06_comparison/README.md) | [CARLA 실험](03_planning/06_comparison/README.md) | 주차장에서 원래 게인으로 달리면 A\*와 RRT\*의 경로는 14번 중 13번 부딪힌다. Hybrid A\*는 한 번도 부딪히지 않는다 |
| ST 그래프 속도 계획 | [원래 문서](../03_planning/07_speed_planning/README.md) | [CARLA 실험](03_planning/07_speed_planning/README.md) | 계획의 가속도만 따르면 정지선을 0.9~5.8 m 넘는다. 위치와 속도의 차이를 되먹이면 7 cm 안에 선다 |

## 04장 추정

| 주제 | 원래 문서 | CARLA 실험 | CARLA에서 알게 된 것 |
| --- | --- | --- | --- |
| Kalman Filter | [원래 문서](../04_estimation/01_kalman_filter/README.md) | [CARLA 실험](04_estimation/01_kalman_filter/README.md) | 가속이 1.7초쯤 이어져서, 잡음의 크기를 정확히 알려 줘도 필터가 과신한다. 이어지는 시간까지 넣으면 사라진다 |
| EKF와 UKF | [원래 문서](../04_estimation/02_ekf_ukf/README.md) | [CARLA 실험](04_estimation/02_ekf_ukf/README.md) | 센서가 정확할수록 EKF가 먼저 무너진다. 모델이 틀리면 UKF도 똑같이 틀린다 |
| Particle Filter | [원래 문서](../04_estimation/03_particle_filter/README.md) | [CARLA 실험](04_estimation/03_particle_filter/README.md) | 입자를 12800개 써도 62%만 찾는다. 증거를 약하게 믿으면 84%를 찾고, 틀린 곳을 확신하지 않는다 |
| ESKF | [원래 문서](../04_estimation/04_eskf/README.md) | [CARLA 실험](04_estimation/04_eskf/README.md) | 언덕에서 기울기를 무시하면 15초 만에 33 m 틀린다. GNSS가 26초 끊기면 21 m 틀리고, 필터도 그만큼이라고 안다 |

## 05장 학습

| 주제 | 원래 문서 | CARLA 실험 | CARLA에서 알게 된 것 |
| --- | --- | --- | --- |
| DQN | [원래 문서](../05_learning/01_dqn/README.md) | [CARLA 실험](05_learning/01_dqn/README.md) | 조향각이 거칠면 커브에서 31 cm 밀려난다. 커브를 바깥에서 알려 주면 3 cm다 |
| PPO | [원래 문서](../05_learning/02_ppo/README.md) | [CARLA 실험](05_learning/02_ppo/README.md) | 직선에서 배운 정책이 그대로 통한다. 큰 오차에서는 LQR보다 비용이 5% 낮다 |
| SAC | [원래 문서](../05_learning/03_sac/README.md) | [CARLA 실험](05_learning/03_sac/README.md) | 5분 달리며 배운 정책이 80분 달린 것만큼 달린다. 남는 오차는 대부분 기준점이 어긋난 탓이다 |

## 06장 추적과 예측

| 주제 | 원래 문서 | CARLA 실험 | CARLA에서 알게 된 것 |
| --- | --- | --- | --- |
| IMM 추적과 단기 예측 | [원래 문서](../06_prediction/01_imm/README.md) | [CARLA 실험](06_prediction/01_imm/README.md) | 라이다는 차의 중심이 아니라 보이는 면을 재서 2 m 가까이 쏠린다. 상자를 점의 모양대로 맞추면 몇 cm로 준다 |
| IDM과 MOBIL | [원래 문서](../06_prediction/02_idm_mobil/README.md) | [CARLA 실험](06_prediction/02_idm_mobil/README.md) | 느긋한 운전자 12대는 원형 교차로에서 이유 없이 막힌다. 페달 표가 0.19 m/s²만 틀려도 그 정체가 사라져 보인다 |

## 07장 통합

| 주제 | 원래 문서 | CARLA 실험 | CARLA에서 알게 된 것 |
| --- | --- | --- | --- |
| 통합 주행 | [원래 문서](../07_integration/01_full_stack/README.md) | [CARLA 실험](07_integration/01_full_stack/README.md) | 07장 그대로면 8번 모두 차선을 벗어난다. 이 차에 맞게 고치면 8번 모두 지킨다 |

## 줄임말

PID(Proportional-Integral-Derivative, 비례-적분-미분) · LQR(Linear Quadratic Regulator, 선형 이차 조절기) · MPC(Model Predictive Control, 모델 예측 제어) · CBF(Control Barrier Function, 제어 장벽 함수) · RSS(Responsibility-Sensitive Safety, 책임에 민감한 안전) · RRT(Rapidly-exploring Random Tree, 빠르게 퍼지는 무작위 나무) · ST(Station-Time, 경로를 따라 잰 거리와 시간) · EKF(Extended Kalman Filter, 확장 칼만 필터) · UKF(Unscented Kalman Filter, 무향 칼만 필터) · ESKF(Error-State Kalman Filter, 오차 상태 칼만 필터) · GNSS(Global Navigation Satellite System, 위성 항법 시스템) · DQN(Deep Q-Network, 행동의 가치 Q를 예상하는 심층 신경망) · PPO(Proximal Policy Optimization, 정책을 조금씩만 바꾸는 근접 정책 최적화) · SAC(Soft Actor-Critic, 무작위성에도 보상을 주는 행위자-평가자) · IMM(Interacting Multiple Model, 상호작용 다중 모델) · IDM(Intelligent Driver Model, 지능형 운전자 모델) · MOBIL(Minimizing Overall Braking Induced by Lane changes, 차선 변경이 일으키는 전체 제동을 최소로)
