"use strict";

I18N.register({
  en: {
    "Stanley: 왜 앞바퀴를 기준으로 삼는가?": "Stanley: Why Use the Front Axle as the Reference?",
    "Stanley는 앞축의 오차를 본다. 그러면 오차가 줄어드는 빠르기가 속도와 상관없이 이득 k 하나로 정해진다. 속도를 바꿔 가며 확인해 보자.":
      "Stanley measures error at the front axle. As a result, the rate at which error shrinks depends only on a single gain k, regardless of speed. Try changing the speed to see.",
    "앞축": "Front axle",
    "앞축의 오차": "Front-axle error",
    "앞바퀴가 향할 방향": "Front-wheel target direction",
    "이득 <i>k</i>": "Gain <i>k</i>",
    "이득의 경계 {0} 1/s": "Gain boundary {0} 1/s",
    "오차가 37%로 줄어드는 시간": "Time to shrink error to 37%",
    "작은 오차에서 예측 1/k = {0} s (직선)": "Small-error prediction 1/k = {0} s (straight)",
    "앞축과 뒤축의 오차": "Front vs. rear axle error",
    "오차 [m]": "Error [m]",
    "뒤축": "Rear axle",
    "예측 e^(−kt) (직선)": "Prediction e^(−kt) (straight)",
    "뒤축 [m]": "Rear axle [m]",
    "앞축 [m]": "Front axle [m]",
    "안정성 지도": "Stability map",
    "점을 끌어 속도와 이득을 함께 바꿀 수 있다. Python 실험값은 τ = 0.2 s에서 잰 것이다.":
      "Drag the dot to adjust speed and gain together. Python measured values are taken at τ = 0.2 s.",
    "속도 v [m/s]": "Speed v [m/s]",
    "이득 k [1/s]": "Gain k [1/s]",
    "방향 항: −θ<sub>e</sub> = {0}°, &nbsp; 위치 항: −atan(<i>k e<sub>f</sub></i> / <i>v</i>) = −atan({1} × {2} / {3}) = {4}°":
      "Heading term: −θ<sub>e</sub> = {0}°, &nbsp; Cross-track term: −atan(<i>k e<sub>f</sub></i> / <i>v</i>) = −atan({1} × {2} / {3}) = {4}°",
    "δ = 방향 항 + 위치 항 = <b>{0}°</b> &nbsp; (실제 조향각 {1}°)":
      "δ = heading term + cross-track term = <b>{0}°</b> &nbsp; (actual steer {1}°)",
    "앞바퀴가 향하는 방향과 경로의 각이 ψ이면 앞축의 오차는 v sin ψ로 변한다. 위 식은 v sin ψ가 대략 −k e가 되도록 ψ를 정하므로 오차가 e^(−kt)로 줄어든다.":
      "If the angle between the front wheel direction and the path is ψ, the front-axle error changes at rate v sin ψ. The formula above chooses ψ so that v sin ψ ≈ −k e, making the error decay as e^(−kt).",
    "속도를 바꿔도 수렴 시간이 같은가?": "Does convergence time stay the same when speed changes?",
    "앞축의 오차가 37%로 줄어드는 시간은 속도 5, 10, 15 m/s에서 모두 약 2초(1/k)다. 속도가 빠를수록 위치 항의 각도를 작게 만들기 때문이다.":
      "The time for the front-axle error to drop to 37% is about 2 s (1/k) at 5, 10, and 15 m/s alike, because higher speed reduces the angle from the cross-track term.",
    "이득을 크게 올리면?": "What if we raise the gain high?",
    "조향 지연만 생각하면 10 m/s에서는 이득이 아무리 커도 안정하다. 그러나 제어 주기까지 넣으면 경계가 약 12다. 14에서는 작은 오차도 흔들림으로 바뀐다.":
      "Considering steering lag alone, the system stays stable at 10 m/s no matter how high the gain is. Including the control step, however, puts the boundary near 12—at 14, even a small error grows into oscillation.",
    "커브에서 뒷바퀴는 어디로 지나가는가?": "Where do the rear wheels track on a curve?",
    "앞축은 경로 위에 있지만 뒤축은 안쪽으로 약 7 cm 들어간다. 반지름 R인 원을 앞축이 돌면 뒤축은 √(R² − L²)인 원을 돌기 때문이다. 기하학이 정한 값이라 이득을 바꿔도 거의 같다.":
      "While the front axle rides on the path, the rear axle cuts inward by about 7 cm. When the front axle traces a circle of radius R, the rear axle traces one of radius √(R² − L²). Because geometry fixes this offset, changing the gain barely alters it.",
  },
  zh: {
    "Stanley: 왜 앞바퀴를 기준으로 삼는가?": "Stanley：为什么要以前轮为基准？",
    "Stanley는 앞축의 오차를 본다. 그러면 오차가 줄어드는 빠르기가 속도와 상관없이 이득 k 하나로 정해진다. 속도를 바꿔 가며 확인해 보자.":
      "Stanley 观测的是前轴误差。这样一来，误差衰减的快慢与速度无关，只由单个增益 k 决定。试着改变速度来验证一下吧。",
    "앞축": "前轴",
    "앞축의 오차": "前轴误差",
    "앞바퀴가 향할 방향": "前轮指向方向",
    "이득 <i>k</i>": "增益 <i>k</i>",
    "이득의 경계 {0} 1/s": "增益边界 {0} 1/s",
    "오차가 37%로 줄어드는 시간": "误差降至 37% 的时间",
    "작은 오차에서 예측 1/k = {0} s (직선)": "小误差预测 1/k = {0} s（直线）",
    "앞축과 뒤축의 오차": "前轴与后轴误差",
    "오차 [m]": "误差 [m]",
    "뒤축": "后轴",
    "예측 e^(−kt) (직선)": "预测 e^(−kt)（直线）",
    "뒤축 [m]": "后轴 [m]",
    "앞축 [m]": "前轴 [m]",
    "안정성 지도": "稳定性图",
    "점을 끌어 속도와 이득을 함께 바꿀 수 있다. Python 실험값은 τ = 0.2 s에서 잰 것이다.":
      "拖动圆点可以同时改变速度和增益。Python 实验值是在 τ = 0.2 s 下测得的。",
    "속도 v [m/s]": "速度 v [m/s]",
    "이득 k [1/s]": "增益 k [1/s]",
    "방향 항: −θ<sub>e</sub> = {0}°, &nbsp; 위치 항: −atan(<i>k e<sub>f</sub></i> / <i>v</i>) = −atan({1} × {2} / {3}) = {4}°":
      "航向项：−θ<sub>e</sub> = {0}°, &nbsp; 横向位置项：−atan(<i>k e<sub>f</sub></i> / <i>v</i>) = −atan({1} × {2} / {3}) = {4}°",
    "δ = 방향 항 + 위치 항 = <b>{0}°</b> &nbsp; (실제 조향각 {1}°)":
      "δ = 航向项 + 横向位置项 = <b>{0}°</b> &nbsp; （实际转向角 {1}°）",
    "앞바퀴가 향하는 방향과 경로의 각이 ψ이면 앞축의 오차는 v sin ψ로 변한다. 위 식은 v sin ψ가 대략 −k e가 되도록 ψ를 정하므로 오차가 e^(−kt)로 줄어든다.":
      "若前轮朝向与路径之间的夹角为 ψ，则前轴误差的变化率为 v sin ψ。上式选择 ψ 使得 v sin ψ ≈ −k e，从而使误差按 e^(−kt) 衰减。",
    "속도를 바꿔도 수렴 시간이 같은가?": "改变速度后收敛时间还一样吗？",
    "앞축의 오차가 37%로 줄어드는 시간은 속도 5, 10, 15 m/s에서 모두 약 2초(1/k)다. 속도가 빠를수록 위치 항의 각도를 작게 만들기 때문이다.":
      "在 5、10、15 m/s 的速度下，前轴误差降至 37% 的时间都约为 2 秒（1/k）。因为速度越快，位置项产生的角度就越小。",
    "이득을 크게 올리면?": "把增益调得很大时会怎样？",
    "조향 지연만 생각하면 10 m/s에서는 이득이 아무리 커도 안정하다. 그러나 제어 주기까지 넣으면 경계가 약 12다. 14에서는 작은 오차도 흔들림으로 바뀐다.":
      "如果只考虑转向延迟，在 10 m/s 下无论增益多大都是稳定的。但把控制周期也算进去后，稳定边界大约在 12 左右；在 14 时连微小的误差也会变成振荡。",
    "커브에서 뒷바퀴는 어디로 지나가는가?": "在弯道上后轮会从哪里经过？",
    "앞축은 경로 위에 있지만 뒤축은 안쪽으로 약 7 cm 들어간다. 반지름 R인 원을 앞축이 돌면 뒤축은 √(R² − L²)인 원을 돌기 때문이다. 기하학이 정한 값이라 이득을 바꿔도 거의 같다.":
      "前轴虽然紧贴路径，但后轴会向内侧切入约 7 cm。因为当前轴沿着半径为 R 的圆行驶时，后轴行驶的圆半径为 √(R² − L²)。这是由几何关系决定的，因此改变增益后结果几乎相同。",
  },
  ja: {
    "Stanley: 왜 앞바퀴를 기준으로 삼는가?": "Stanley：なぜ前輪を基準にするのか？",
    "Stanley는 앞축의 오차를 본다. 그러면 오차가 줄어드는 빠르기가 속도와 상관없이 이득 k 하나로 정해진다. 속도를 바꿔 가며 확인해 보자.":
      "Stanley は前軸の誤差を見る。すると、誤差が縮む速さは速度に関係なくゲイン k ひとつで決まる。速度を変えながら確かめてみよう。",
    "앞축": "前軸",
    "앞축의 오차": "前軸の誤差",
    "앞바퀴가 향할 방향": "前輪が向く方向",
    "이득 <i>k</i>": "ゲイン <i>k</i>",
    "이득의 경계 {0} 1/s": "ゲインの境界 {0} 1/s",
    "오차가 37%로 줄어드는 시간": "誤差が 37% に減る時間",
    "작은 오차에서 예측 1/k = {0} s (직선)": "微小誤差での予測 1/k = {0} s（直線）",
    "앞축과 뒤축의 오차": "前軸と後軸の誤差",
    "오차 [m]": "誤差 [m]",
    "뒤축": "後軸",
    "예측 e^(−kt) (직선)": "予測 e^(−kt)（直線）",
    "뒤축 [m]": "後軸 [m]",
    "앞축 [m]": "前軸 [m]",
    "안정성 지도": "安定性マップ",
    "점을 끌어 속도와 이득을 함께 바꿀 수 있다. Python 실험값은 τ = 0.2 s에서 잰 것이다.":
      "点をドラッグして速度とゲインを同時に変えられる。Python 実験値は τ = 0.2 s で測ったもの。",
    "속도 v [m/s]": "速度 v [m/s]",
    "이득 k [1/s]": "ゲイン k [1/s]",
    "방향 항: −θ<sub>e</sub> = {0}°, &nbsp; 위치 항: −atan(<i>k e<sub>f</sub></i> / <i>v</i>) = −atan({1} × {2} / {3}) = {4}°":
      "方位角項: −θ<sub>e</sub> = {0}°, &nbsp; 位置項: −atan(<i>k e<sub>f</sub></i> / <i>v</i>) = −atan({1} × {2} / {3}) = {4}°",
    "δ = 방향 항 + 위치 항 = <b>{0}°</b> &nbsp; (실제 조향각 {1}°)":
      "δ = 方位角項 + 位置項 = <b>{0}°</b> &nbsp; （実際の操舵角 {1}°）",
    "앞바퀴가 향하는 방향과 경로의 각이 ψ이면 앞축의 오차는 v sin ψ로 변한다. 위 식은 v sin ψ가 대략 −k e가 되도록 ψ를 정하므로 오차가 e^(−kt)로 줄어든다.":
      "前輪の向く方向と経路との角度が ψ のとき、前軸の誤差は v sin ψ で変化する。上式は v sin ψ がおよそ −k e になるように ψ を決めるため、誤差は e^(−kt) で減少する。",
    "속도를 바꿔도 수렴 시간이 같은가?": "速度を変えても収束時間は同じか？",
    "앞축의 오차가 37%로 줄어드는 시간은 속도 5, 10, 15 m/s에서 모두 약 2초(1/k)다. 속도가 빠를수록 위치 항의 각도를 작게 만들기 때문이다.":
      "前軸の誤差が 37% に減る時間は、速度 5, 10, 15 m/s のいずれでも約 2 秒 (1/k) である。速度が速いほど位置項の角度が小さくなるためだ。",
    "이득을 크게 올리면?": "ゲインを大きく上げるとどうなるか？",
    "조향 지연만 생각하면 10 m/s에서는 이득이 아무리 커도 안정하다. 그러나 제어 주기까지 넣으면 경계가 약 12다. 14에서는 작은 오차도 흔들림으로 바뀐다.":
      "操舵遅れだけを考えれば、10 m/s ではゲインがどれだけ大きくても安定である。しかし制御周期まで含めると境界は約 12 になる。14 では小さな誤差も振動に変わる。",
    "커브에서 뒷바퀴는 어디로 지나가는가?": "カーブで後輪はどこを通るのか？",
    "앞축은 경로 위에 있지만 뒤축은 안쪽으로 약 7 cm 들어간다. 반지름 R인 원을 앞축이 돌면 뒤축은 √(R² − L²)인 원을 돌기 때문이다. 기하학이 정한 값이라 이득을 바꿔도 거의 같다.":
      "前軸は経路上にあるが、後軸は内側へ約 7 cm 入る。半径 R の円を前軸が回ると、後軸は √(R² − L²) の円を回るためだ。幾何学で決まる値なので、ゲインを変えてもほとんど同じになる。",
  },
});
