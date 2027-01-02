"use strict";

I18N.register({
  en: {
    "Pure Pursuit: 얼마나 앞을 봐야 하는가?": "Pure Pursuit: How Far Ahead Should You Look?",
    "전방 주시 거리를 바꿔 보자. 너무 가까우면 핸들이 흔들리고, 너무 멀면 코너를 가로지른다. 그 경계는 식으로 미리 알 수 있다.":
      "Try changing the lookahead distance. Too close and the steering oscillates; too far and the car cuts corners. An equation tells you that boundary in advance.",
    "따라갈 원호": "Target arc",
    "목표점": "Goal point",
    "전방 주시 거리 <i>l<sub>d</sub></i>": "Lookahead distance <i>l<sub>d</sub></i>",
    "경계 {0} m보다 멀다": "Beyond the {0} m boundary",
    "경계 {0} m보다 가깝다": "Closer than the {0} m boundary",
    "안정성 지도": "Stability map",
    "점을 끌어 속도와 거리를 함께 바꿀 수 있다. Python 실험값은 τ = 0.2 s에서 잰 것이다.":
      "Drag the dot to change speed and lookahead together. Python measurements were taken at τ = 0.2 s.",
    "조향 지연만 넣은 경계 (τv)": "Boundary with steering lag only (τv)",
    "속도 v [m/s]": "Speed v [m/s]",
    "전방 주시 거리 [m]": "Lookahead distance [m]",
    "α는 차의 방향과 목표점 방향 사이의 각이다. 원호의 곡률 κ를 구해 조향각 δ로 바꾸는 것이 Pure Pursuit의 전부다.":
      "α is the angle between the car's heading and the direction to the goal point. Finding the arc curvature κ and converting it to the steering angle δ is all of Pure Pursuit.",
    "흔들림은 어디서 시작하는가?": "Where does oscillation start?",
    "조향 지연만 생각하면 경계는 τv = 2.0 m이므로 2.5 m는 안전해 보인다. 하지만 진동이 점점 커지다가 차가 도로를 벗어난다. 제어 명령이 0.05초 동안 유지되는 지연까지 넣으면 경계가 2.7 m이기 때문이다. 거리를 3.5 m로 올리면 진동이 사라진다.":
      "Considering steering lag alone, the boundary is τv = 2.0 m, so 2.5 m looks safe. Yet oscillations grow until the car leaves the road, because adding the 0.05 s hold of the control command raises the boundary to 2.7 m. Raising the lookahead to 3.5 m eliminates the oscillation.",
    "멀리 보면 왜 코너를 자르는가?": "Why does looking far ahead cut corners?",
    "원호는 목표점 하나만 지나면 된다. 그 사이의 경로가 휘어 있어도 모른다. 주황색 원호와 회색 경로가 벌어진 만큼 차가 안쪽으로 들어간다.":
      "The arc only has to pass through that single goal point—it has no idea how the path curves in between. The car cuts inside by however much the orange arc separates from the gray path.",
    "좋은 거리를 정한 뒤 속도만 올리면?": "What if you pick a good lookahead and then just raise the speed?",
    "10 m/s에서 잘 달리던 4 m가 20 m/s에서는 경계(5.4 m) 아래로 들어간다. 경계가 속도에 비례하므로 거리도 속도에 비례해 키워야 한다.":
      "A 4 m lookahead that tracks smoothly at 10 m/s falls below the boundary (5.4 m) at 20 m/s. Since the boundary grows linearly with speed, the lookahead must grow proportionally with speed too.",
    "불안정한 주행은 아주 작은 반올림에도 크게 갈라지므로 시간이 지나면 Python과 모양이 다를 수 있다.":
      "Unstable runs diverge sharply from tiny rounding differences, so their shape may differ from Python over time.",
  },
  zh: {
    "Pure Pursuit: 얼마나 앞을 봐야 하는가?": "Pure Pursuit：应该向前看多远？",
    "전방 주시 거리를 바꿔 보자. 너무 가까우면 핸들이 흔들리고, 너무 멀면 코너를 가로지른다. 그 경계는 식으로 미리 알 수 있다.":
      "试着调整前视距离。太近时方向盘会剧烈摆动，太远时车辆会切弯。这个边界可以通过公式提前算出来。",
    "따라갈 원호": "追踪圆弧",
    "목표점": "目标点",
    "전방 주시 거리 <i>l<sub>d</sub></i>": "前视距离 <i>l<sub>d</sub></i>",
    "경계 {0} m보다 멀다": "远于边界 {0} m",
    "경계 {0} m보다 가깝다": "近于边界 {0} m",
    "안정성 지도": "稳定性图",
    "점을 끌어 속도와 거리를 함께 바꿀 수 있다. Python 실험값은 τ = 0.2 s에서 잰 것이다.":
      "拖动圆点可以同时改变速度和前视距离。Python 实验值是在 τ = 0.2 s 下测得的。",
    "조향 지연만 넣은 경계 (τv)": "仅含转向延迟的边界 (τv)",
    "속도 v [m/s]": "速度 v [m/s]",
    "전방 주시 거리 [m]": "前视距离 [m]",
    "α는 차의 방향과 목표점 방향 사이의 각이다. 원호의 곡률 κ를 구해 조향각 δ로 바꾸는 것이 Pure Pursuit의 전부다.":
      "α 是车辆航向与目标点方向之间的夹角。求出圆弧曲率 κ 并将其换算为转向角 δ，这就是 Pure Pursuit 的全部。",
    "흔들림은 어디서 시작하는가?": "振荡从哪里开始？",
    "조향 지연만 생각하면 경계는 τv = 2.0 m이므로 2.5 m는 안전해 보인다. 하지만 진동이 점점 커지다가 차가 도로를 벗어난다. 제어 명령이 0.05초 동안 유지되는 지연까지 넣으면 경계가 2.7 m이기 때문이다. 거리를 3.5 m로 올리면 진동이 사라진다.":
      "如果只考虑转向延迟，边界为 τv = 2.0 m，因此 2.5 m 看起来是安全的。但实际振荡会不断放大，最终使车辆偏离道路。这是因为计入控制指令保持 0.05 秒的延迟后，边界提高到了 2.7 m。将前视距离提高到 3.5 m，振荡就会消失。",
    "멀리 보면 왜 코너를 자르는가?": "为什么看得太远会切弯？",
    "원호는 목표점 하나만 지나면 된다. 그 사이의 경로가 휘어 있어도 모른다. 주황색 원호와 회색 경로가 벌어진 만큼 차가 안쪽으로 들어간다.":
      "圆弧只需穿过那一个目标点即可，它并不知道中间路径是如何弯曲的。橙色圆弧与灰色路径偏离多少，车辆就会向弯内切入多少。",
    "좋은 거리를 정한 뒤 속도만 올리면?": "选好合适的前视距离后只提高速度会怎样？",
    "10 m/s에서 잘 달리던 4 m가 20 m/s에서는 경계(5.4 m) 아래로 들어간다. 경계가 속도에 비례하므로 거리도 속도에 비례해 키워야 한다.":
      "在 10 m/s 下表现良好的 4 m 前视距离，到 20 m/s 时会落到边界（5.4 m）以下。由于边界与速度成正比，前视距离也必须随速度成比例增大。",
    "불안정한 주행은 아주 작은 반올림에도 크게 갈라지므로 시간이 지나면 Python과 모양이 다를 수 있다.":
      "不稳定行驶对极小的舍入误差都非常敏感，因此随着时间推移，其轨迹形状可能与 Python 结果有所不同。",
  },
  ja: {
    "Pure Pursuit: 얼마나 앞을 봐야 하는가?": "Pure Pursuit：どれだけ先を見るべきか？",
    "전방 주시 거리를 바꿔 보자. 너무 가까우면 핸들이 흔들리고, 너무 멀면 코너를 가로지른다. 그 경계는 식으로 미리 알 수 있다.":
      "前方注視距離を変えてみよう。近すぎるとハンドルが振動し、遠すぎるとコーナーをショートカットする。その境界は式で事前に求められる。",
    "따라갈 원호": "追従する円弧",
    "목표점": "目標点",
    "전방 주시 거리 <i>l<sub>d</sub></i>": "前方注視距離 <i>l<sub>d</sub></i>",
    "경계 {0} m보다 멀다": "境界 {0} m より遠い",
    "경계 {0} m보다 가깝다": "境界 {0} m より近い",
    "안정성 지도": "安定性マップ",
    "점을 끌어 속도와 거리를 함께 바꿀 수 있다. Python 실험값은 τ = 0.2 s에서 잰 것이다.":
      "点をドラッグすると速度と注視距離を同時に変えられる。Python 実験値は τ = 0.2 s で測ったもの。",
    "조향 지연만 넣은 경계 (τv)": "操舵遅れのみの境界 (τv)",
    "속도 v [m/s]": "速度 v [m/s]",
    "전방 주시 거리 [m]": "前方注視距離 [m]",
    "α는 차의 방향과 목표점 방향 사이의 각이다. 원호의 곡률 κ를 구해 조향각 δ로 바꾸는 것이 Pure Pursuit의 전부다.":
      "α は車両の向きと目標点方向のなす角である。円弧の曲率 κ を求めて操舵角 δ に変換する、それが Pure Pursuit のすべてだ。",
    "흔들림은 어디서 시작하는가?": "振動はどこから始まるか？",
    "조향 지연만 생각하면 경계는 τv = 2.0 m이므로 2.5 m는 안전해 보인다. 하지만 진동이 점점 커지다가 차가 도로를 벗어난다. 제어 명령이 0.05초 동안 유지되는 지연까지 넣으면 경계가 2.7 m이기 때문이다. 거리를 3.5 m로 올리면 진동이 사라진다.":
      "操舵遅れだけを考えると境界は τv = 2.0 m なので、2.5 m は安全に見える。しかし振動が次第に大きくなり車は道路から外れてしまう。制御指令が 0.05 秒間保持される遅れまで含めると境界が 2.7 m になるためだ。距離を 3.5 m に上げると振動は消える。",
    "멀리 보면 왜 코너를 자르는가?": "遠くを見ると、なぜコーナーをショートカットするのか？",
    "원호는 목표점 하나만 지나면 된다. 그 사이의 경로가 휘어 있어도 모른다. 주황색 원호와 회색 경로가 벌어진 만큼 차가 안쪽으로 들어간다.":
      "円弧は目標点の 1 点だけを通ればよく、その間の経路が曲がっていても関知しない。オレンジの円弧と灰色の経路が開いた分だけ、車は内側へ入り込む。",
    "좋은 거리를 정한 뒤 속도만 올리면?": "適切な距離を決めた後で速度だけを上げると？",
    "10 m/s에서 잘 달리던 4 m가 20 m/s에서는 경계(5.4 m) 아래로 들어간다. 경계가 속도에 비례하므로 거리도 속도에 비례해 키워야 한다.":
      "10 m/s で安定して走れていた 4 m も、20 m/s では境界（5.4 m）を下回る。境界は速度に比例するため、注視距離も速度に比例して大きくする必要がある。",
    "불안정한 주행은 아주 작은 반올림에도 크게 갈라지므로 시간이 지나면 Python과 모양이 다를 수 있다.":
      "不安定な走行はごくわずかな丸め誤差でも大きく分岐するため、時間が経つと Python と軌道が異なる場合がある。",
  },
});
