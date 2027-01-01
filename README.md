# Autonomous Driving Lab

자율주행 기술을 직접 구현하고 실험하면서 수식과 결과를 정리하는 레포입니다.

- **수식 정리**: 문제 정의부터 최종 식까지의 유도 과정
- **구현**: 핵심 알고리즘을 직접 작성한 코드
- **실험 결과**: 같은 차량 모델과 시나리오에서 측정한 비교 결과

> 현재 초기 단계이며, 아래 주제는 모두 작성 예정입니다.

## 구조

폴더는 해당 주제를 시작할 때 추가합니다.

| 폴더 | 내용 |
| --- | --- |
| `common/` | 차량 모델, 시뮬레이션 환경, 평가 지표 |
| `planning/` | 경로 및 궤적 계획 |
| `control/` | 경로 추종 및 차량 제어 |
| `estimation/` | 상태 추정 및 측위 |
| `learning/` | 강화학습 기반 주행 |

## 로드맵

### Common
- [ ] Kinematic bicycle model
- [ ] Gymnasium 형식(`reset` / `step`)의 시뮬레이션 환경
- [ ] 평가 지표

### Control
- [ ] PID
- [ ] Pure Pursuit
- [ ] Stanley
- [ ] LQR
- [ ] MPC

### Planning
- [ ] A* / Hybrid A*
- [ ] RRT / RRT*
- [ ] Frenet 좌표계 기반 Lattice Planner

### Estimation
- [ ] Kalman Filter
- [ ] Extended Kalman Filter
- [ ] Particle Filter

### Learning
- [ ] 경로 추종 강화학습 (PPO, SAC)
- [ ] 강화학습과 기존 제어기(Pure Pursuit, LQR, MPC) 비교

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
| 추종 오차 | 횡방향 오차와 방향각 오차의 RMS 및 최댓값 |
| 충돌률 | 전체 시나리오 중 충돌이 발생한 비율 |
| 승차감 | 가속도, 저크, 조향 변화율 |
| 계산 시간 | 제어 주기당 평균 및 최대 계산 시간 |

## 주제별 문서 형식

각 주제 폴더의 `README.md`는 다음 순서로 작성합니다.

1. 문제 정의
2. 수식 유도
3. 구현
4. 실험 조건과 결과
5. 한계와 배운 점
6. 참고 자료

## 참고한 레포

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
- [MotionPlanning](https://github.com/zhm-real/MotionPlanning)
- [Motion Planning for Autonomous Driving with MPC](https://github.com/TGoldC/Motion-Planning-for-Autonomous-Driving-with-MPC)
