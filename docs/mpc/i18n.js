"use strict";

I18N.register({
  en: {
    "MPC: 핸들의 한계를 미리 알면 무엇이 달라지는가?": "MPC: What Changes When You Know the Steering Limits Ahead of Time?",
    "MPC는 매 순간 앞으로 N걸음을 계획하고 첫 걸음만 실행한다. 계획 안에 '핸들은 이보다 빨리 못 돈다'를 넣을 수 있다는 점이 LQR과 다르다.":
      "At every step, MPC plans N steps ahead and executes only the first step. Unlike LQR, it can build 'the steering wheel cannot turn faster than this' directly into the plan.",
    "지금 세운 계획": "Current planned path",
    "제어기": "Controller",
    "MPC: 조향각과 조향 속도 제약": "MPC: Steering angle & rate limits",
    "MPC: 조향각 제약만": "MPC: Steering angle limit only",
    "예측 걸음 수 <i>N</i>": "Prediction horizon <i>N</i>",
    "횡오차의 비용 <i>q</i>": "Lateral error weight <i>q</i>",
    "조향의 비용 <i>r</i>": "Steering weight <i>r</i>",
    "제약이 걸린 시간": "Time on constraint",
    "LQR은 제약을 모른다": "LQR ignores limits",
    "이때만 LQR과 다른 답을 낸다": "Differs from LQR only here",
    "마지막 2초의 횡오차": "Lateral error in last 2 s",
    "✕ 돌아오지 못함": "✕ Did not recover",
    "✓ 돌아옴": "✓ Recovered",
    "MPC의 명령은 핸들이 따라올 수 있는 만큼만 앞서 나간다. 명령과 실제의 차이가 곧 조향 속도이기 때문이다.":
      "MPC's command leads the actual angle only as far as the steering can follow, because the gap between command and actual angle is proportional to the steering rate.",
    "지금 횡오차 {0} m, 방향각 오차 {1}°, 조향각 {2}°": "Current lateral error {0} m, heading error {1}°, steering angle {2}°",
    "보낼 명령 <b>{0}°</b>, &nbsp; 명령 − 조향각 = {1}° (한계 ±{2}°){3}": "Command <b>{0}°</b>, &nbsp; cmd − steer = {1}° (limit ±{2}°){3}",
    "제약이 걸림": "Constraint active",
    "제약 없음": "Unconstrained",
    "조향 속도는 (명령 − 조향각) / τ다. 그래서 속도 제한 60°/s는 '명령이 조향각보다 12° 넘게 앞서지 않는다'는 선형 제약이 되고, 문제는 QP로 남는다.":
      "Steering rate equals (command − angle) / τ. Thus the 60°/s rate limit becomes a linear constraint—'command leads actual angle by at most 12°'—and the problem remains a QP.",
    "같은 비용의 LQR은 어떻게 되는가?": "What happens with LQR at the same cost?",
    "3 m 오차에서 LQR은 도로를 벗어난다. 핸들이 늦게 따라온다는 사실을 모른 채 계속 큰 명령을 내기 때문이다. 1 m에서도 실패한다.":
      "At a 3 m offset, LQR leaves the road because it keeps issuing large commands unaware that the steering lags behind. It fails even at 1 m.",
    "조향각 제약만 넣으면 충분한가?": "Is limiting only the steering angle enough?",
    "충분하지 않다. 조향각은 35° 안에 있어도 속도 제한에 걸려 계획대로 움직이지 못한다. 실제로 걸리는 제약을 모델에 넣어야 한다.":
      "No. Even while the angle stays within 35°, the steering hits the rate limit and cannot follow the plan. The model must include the constraints that actually bind.",
    "짧게 내다보면?": "What if the horizon is short?",
    "N = 5(0.25초)이면 지금 핸들을 꺾은 결과가 계획 안에 거의 나타나지 않아 추종이 느슨하다. N = 30이면 제약이 걸리지 않을 때 LQR의 이득과 0.02%만 다르다.":
      "With N = 5 (0.25 s), the effect of steering now barely shows up within the horizon, making tracking sluggish. With N = 30, the unconstrained gain differs from LQR by only 0.02%.",
  },
  zh: {
    "MPC: 핸들의 한계를 미리 알면 무엇이 달라지는가?": "MPC：预先知道转向极限会有什么不同？",
    "MPC는 매 순간 앞으로 N걸음을 계획하고 첫 걸음만 실행한다. 계획 안에 '핸들은 이보다 빨리 못 돈다'를 넣을 수 있다는 점이 LQR과 다르다.":
      "MPC 在每一时刻向前规划 N 步，但只执行第一步。与 LQR 不同的是，它能把“方向盘的转动速度不能超过此值”直接写进规划中。",
    "지금 세운 계획": "当前规划路径",
    "제어기": "控制器",
    "MPC: 조향각과 조향 속도 제약": "MPC：转向角与转向速率约束",
    "MPC: 조향각 제약만": "MPC：仅转向角约束",
    "예측 걸음 수 <i>N</i>": "预测步数 <i>N</i>",
    "횡오차의 비용 <i>q</i>": "横向误差权重 <i>q</i>",
    "조향의 비용 <i>r</i>": "转向权重 <i>r</i>",
    "제약이 걸린 시간": "触发约束时间",
    "LQR은 제약을 모른다": "LQR 不知道约束",
    "이때만 LQR과 다른 답을 낸다": "仅在此时给出与 LQR 不同的解",
    "마지막 2초의 횡오차": "最后 2 秒的横向误差",
    "✕ 돌아오지 못함": "✕ 未能回到路径",
    "✓ 돌아옴": "✓ 已回到路径",
    "MPC의 명령은 핸들이 따라올 수 있는 만큼만 앞서 나간다. 명령과 실제의 차이가 곧 조향 속도이기 때문이다.":
      "MPC 的指令只领先于方向盘能够跟上的范围，因为指令与实际转向角之差就对应着转向速率。",
    "지금 횡오차 {0} m, 방향각 오차 {1}°, 조향각 {2}°": "当前横向误差 {0} m，航向角误差 {1}°，转向角 {2}°",
    "보낼 명령 <b>{0}°</b>, &nbsp; 명령 − 조향각 = {1}° (한계 ±{2}°){3}": "发送指令 <b>{0}°</b>，&nbsp; 指令 − 转向角 = {1}°（限制 ±{2}°）{3}",
    "제약이 걸림": "触发约束",
    "제약 없음": "无约束",
    "조향 속도는 (명령 − 조향각) / τ다. 그래서 속도 제한 60°/s는 '명령이 조향각보다 12° 넘게 앞서지 않는다'는 선형 제약이 되고, 문제는 QP로 남는다.":
      "转向速率等于 (指令 − 转向角) / τ。因此 60°/s 的速率限制就成了“指令最多超前转向角 12°”的线性约束，问题依然保持为 QP。",
    "같은 비용의 LQR은 어떻게 되는가?": "相同代价权重下的 LQR 会怎样？",
    "3 m 오차에서 LQR은 도로를 벗어난다. 핸들이 늦게 따라온다는 사실을 모른 채 계속 큰 명령을 내기 때문이다. 1 m에서도 실패한다.":
      "在 3 m 偏差下 LQR 会冲出道路，因为它不知道方向盘响应有延迟，仍持续发出大指令。甚至在 1 m 时也会失败。",
    "조향각 제약만 넣으면 충분한가?": "只加入转向角约束就够了吗？",
    "충분하지 않다. 조향각은 35° 안에 있어도 속도 제한에 걸려 계획대로 움직이지 못한다. 실제로 걸리는 제약을 모델에 넣어야 한다.":
      "不够。即使转向角保持在 35° 以内，也会触发速率限制而无法按规划动作。必须把实际会生效的约束纳入模型。",
    "짧게 내다보면?": "如果预测步数较短会怎样？",
    "N = 5(0.25초)이면 지금 핸들을 꺾은 결과가 계획 안에 거의 나타나지 않아 추종이 느슨하다. N = 30이면 제약이 걸리지 않을 때 LQR의 이득과 0.02%만 다르다.":
      "当 N = 5（0.25 秒）时，当前打方向的效果几乎无法在预测窗口内体现，导致跟踪松散。当 N = 30 且未触发约束时，增益与 LQR 仅相差 0.02%。",
  },
  ja: {
    "MPC: 핸들의 한계를 미리 알면 무엇이 달라지는가?": "MPC：ステアリングの限界を事前に知っていると何が変わるか？",
    "MPC는 매 순간 앞으로 N걸음을 계획하고 첫 걸음만 실행한다. 계획 안에 '핸들은 이보다 빨리 못 돈다'를 넣을 수 있다는 점이 LQR과 다르다.":
      "MPC は毎瞬間 N ステップ先まで計画し、最初の 1 ステップだけを実行する。計画の中に「ステアリングはこれ以上速く回せない」という制約を入れられる点が LQR と異なる。",
    "지금 세운 계획": "現在の計画経路",
    "제어기": "制御器",
    "MPC: 조향각과 조향 속도 제약": "MPC：操舵角と操舵角速度の制約",
    "MPC: 조향각 제약만": "MPC：操舵角の制約のみ",
    "예측 걸음 수 <i>N</i>": "予測ステップ数 <i>N</i>",
    "횡오차의 비용 <i>q</i>": "横誤差の重み <i>q</i>",
    "조향의 비용 <i>r</i>": "操舵の重み <i>r</i>",
    "제약이 걸린 시간": "制約に掛かった時間",
    "LQR은 제약을 모른다": "LQR は制約を知らない",
    "이때만 LQR과 다른 답을 낸다": "この間だけ LQR と異なる解を出す",
    "마지막 2초의 횡오차": "最後の 2 秒の横誤差",
    "✕ 돌아오지 못함": "✕ 復帰できず",
    "✓ 돌아옴": "✓ 復帰",
    "MPC의 명령은 핸들이 따라올 수 있는 만큼만 앞서 나간다. 명령과 실제의 차이가 곧 조향 속도이기 때문이다.":
      "MPC の指令はステアリングが追従できる分だけ先行する。指令値と実操舵角の差がそのまま操舵角速度になるためだ。",
    "지금 횡오차 {0} m, 방향각 오차 {1}°, 조향각 {2}°": "現在の横誤差 {0} m、方位角誤差 {1}°、操舵角 {2}°",
    "보낼 명령 <b>{0}°</b>, &nbsp; 명령 − 조향각 = {1}° (한계 ±{2}°){3}": "送信指令 <b>{0}°</b>、&nbsp; 指令 − 操舵角 = {1}°（上限 ±{2}°）{3}",
    "제약이 걸림": "制約あり",
    "제약 없음": "制約なし",
    "조향 속도는 (명령 − 조향각) / τ다. 그래서 속도 제한 60°/s는 '명령이 조향각보다 12° 넘게 앞서지 않는다'는 선형 제약이 되고, 문제는 QP로 남는다.":
      "操舵角速度は (指令 − 操舵角) / τ である。そのため 60°/s の速度制限は「指令が操舵角より 12° 以上先行しない」という線形制約となり、問題は QP のまま解ける。",
    "같은 비용의 LQR은 어떻게 되는가?": "同じ重みの LQR はどうなるか？",
    "3 m 오차에서 LQR은 도로를 벗어난다. 핸들이 늦게 따라온다는 사실을 모른 채 계속 큰 명령을 내기 때문이다. 1 m에서도 실패한다.":
      "3 m の誤差で LQR は道路から逸脱する。ステアリングの追従遅れを知らないまま大きな指令を出し続けるためだ。1 m でも失敗する。",
    "조향각 제약만 넣으면 충분한가?": "操舵角の制約だけ入れれば十分か？",
    "충분하지 않다. 조향각은 35° 안에 있어도 속도 제한에 걸려 계획대로 움직이지 못한다. 실제로 걸리는 제약을 모델에 넣어야 한다.":
      "十分ではない。操舵角が 35° 以内に収まっていても速度制限に引っかかり計画通りに動けない。実際に掛かる制約をモデルに入れる必要がある。",
    "짧게 내다보면?": "予測ホライズンを短くすると？",
    "N = 5(0.25초)이면 지금 핸들을 꺾은 결과가 계획 안에 거의 나타나지 않아 추종이 느슨하다. N = 30이면 제약이 걸리지 않을 때 LQR의 이득과 0.02%만 다르다.":
      "N = 5（0.25 秒）では、今ステアリングを切った結果が計画範囲内にほとんど現れず追従が緩くなる。N = 30 であれば制約が掛からないとき LQR のゲインと 0.02% しか違わない。",
  },
});
