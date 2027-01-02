"use strict";

I18N.register({
  en: {
    "PID: 미분 항이 없으면 왜 흔들리는가?": "PID: Why Does It Oscillate Without the Derivative Term?",
    "P는 경로 쪽으로 당기고, D는 너무 빨리 다가가지 않게 막고, I는 남은 오차를 없앤다. 값을 하나씩 0으로 만들며 각 항의 일을 확인해 보자.":
      "P pulls toward the path, D keeps it from approaching too fast, and I eliminates steady-state error. Zero each gain one by one to see what each term does.",
    "비례 이득 <i>k<sub>p</sub></i>": "Proportional gain <i>k<sub>p</sub></i>",
    "적분 이득 <i>k<sub>i</sub></i>": "Integral gain <i>k<sub>i</sub></i>",
    "미분 이득 <i>k<sub>d</sub></i>": "Derivative gain <i>k<sub>d</sub></i>",
    "미분 이득의 경계 {0}": "Derivative gain boundary {0}",
    "미분 이득의 경계 {0} (적분 제외)": "Derivative gain boundary {0} (excluding I)",
    "커브에서 남는 오차의 예측 (적분이 없을 때)": "Predicted steady-state curve error (without I)",
    "안정성 지도": "Stability Map",
    "점을 끌어 두 이득을 함께 바꿀 수 있다. Python 실험값은 10 m/s, τ = 0.2 s에서 잰 것이다.":
      "Drag the dot to change both gains together. Python measured points were taken at 10 m/s, τ = 0.2 s.",
    "비례 이득 kp": "Proportional gain kp",
    "미분 이득 kd": "Derivative gain kd",
    "δ = −(P + I + D) = <b>{0}°</b> &nbsp; (실제 조향각 {1}°)":
      "δ = −(P + I + D) = <b>{0}°</b> &nbsp; (Actual steering {1}°)",
    "P와 D의 부호가 반대일 때가 중요하다. 경로로 빠르게 돌아오는 동안 D가 미리 핸들을 풀어 지나치지 않게 한다.":
      "What matters is when P and D have opposite signs: as the car returns quickly toward the path, D eases the steering ahead of time so it does not overshoot.",
    "D를 없애면?": "What if we remove D?",
    "차는 좌우로 점점 크게 흔들리다가 도로를 벗어난다. 조향각은 위치가 아니라 위치의 가속도를 바꾸므로, P만으로는 용수철에 매단 추와 같다. 조향 지연까지 있어 진동이 커진다. k<sub>d</sub>를 0.05보다 키우면 멈춘다.":
      "The car oscillates wider and wider side to side until it leaves the road. Because steering changes the acceleration of position rather than position itself, P alone acts like a mass on a spring—and steering lag amplifies the oscillation. Raising k<sub>d</sub> above 0.05 stops it.",
    "커브에서 오차가 남는 까닭은?": "Why does error remain on a curve?",
    "커브를 돌려면 조향각이 계속 필요한데, P 제어기는 오차가 있어야만 조향각을 만든다. 그래서 약 −0.27 m가 남는다. k<sub>p</sub>를 두 배로 올리면 남는 오차가 반으로 줄어든다.":
      "Turning along a curve requires a steady steering angle, and a P controller only produces steering when there is error—leaving about −0.27 m. Doubling k<sub>p</sub> cuts the steady-state error in half.",
    "I를 넣으면 남은 오차가 사라지는가?": "Does adding I eliminate the remaining error?",
    "사라진다. 대신 몇 초가 걸리고, 커브에 들어갈 때의 오차는 그대로다. 적분은 이미 쌓인 오차에만 반응하기 때문이다. 곡률을 미리 알려 주는 방법은 LQR 뷰어의 피드포워드에서 볼 수 있다.":
      "Yes, though it takes a few seconds, and the initial error when entering the curve stays the same because integral action only responds to accumulated past error. Providing curvature ahead of time is shown in the LQR viewer's feedforward mode.",
  },
  zh: {
    "PID: 미분 항이 없으면 왜 흔들리는가?": "PID：为什么没有微分项就会振荡？",
    "P는 경로 쪽으로 당기고, D는 너무 빨리 다가가지 않게 막고, I는 남은 오차를 없앤다. 값을 하나씩 0으로 만들며 각 항의 일을 확인해 보자.":
      "P 将车拉向路径，D 防止接近过快，I 消除残余稳态误差。试着逐一将各增益设为 0，观察每一项的作用。",
    "비례 이득 <i>k<sub>p</sub></i>": "比例增益 <i>k<sub>p</sub></i>",
    "적분 이득 <i>k<sub>i</sub></i>": "积分增益 <i>k<sub>i</sub></i>",
    "미분 이득 <i>k<sub>d</sub></i>": "微分增益 <i>k<sub>d</sub></i>",
    "미분 이득의 경계 {0}": "微分增益边界 {0}",
    "미분 이득의 경계 {0} (적분 제외)": "微分增益边界 {0}（不含积分）",
    "커브에서 남는 오차의 예측 (적분이 없을 때)": "弯道残留误差预测（无积分时）",
    "안정성 지도": "稳定性地图",
    "점을 끌어 두 이득을 함께 바꿀 수 있다. Python 실험값은 10 m/s, τ = 0.2 s에서 잰 것이다.":
      "拖动圆点可同时调整两个增益。Python 实验值是在 10 m/s、τ = 0.2 s 下测得的。",
    "비례 이득 kp": "比例增益 kp",
    "미분 이득 kd": "微分增益 kd",
    "δ = −(P + I + D) = <b>{0}°</b> &nbsp; (실제 조향각 {1}°)":
      "δ = −(P + I + D) = <b>{0}°</b> &nbsp;（实际转向角 {1}°）",
    "P와 D의 부호가 반대일 때가 중요하다. 경로로 빠르게 돌아오는 동안 D가 미리 핸들을 풀어 지나치지 않게 한다.":
      "关键在于 P 和 D 符号相反的时刻：当车辆快速回到路径时，D 会提前回正方向盘，避免冲过头。",
    "D를 없애면?": "去掉 D 会怎样？",
    "차는 좌우로 점점 크게 흔들리다가 도로를 벗어난다. 조향각은 위치가 아니라 위치의 가속도를 바꾸므로, P만으로는 용수철에 매단 추와 같다. 조향 지연까지 있어 진동이 커진다. k<sub>d</sub>를 0.05보다 키우면 멈춘다.":
      "车辆会左右越摆越大，最终冲出道路。由于转向角改变的是位置的加速度而非位置本身，仅靠 P 就像弹簧上的重物；再加上转向延迟，振荡会不断放大。将 k<sub>d</sub> 调到 0.05 以上即可稳定。",
    "커브에서 오차가 남는 까닭은?": "为什么弯道上会残留误差？",
    "커브를 돌려면 조향각이 계속 필요한데, P 제어기는 오차가 있어야만 조향각을 만든다. 그래서 약 −0.27 m가 남는다. k<sub>p</sub>를 두 배로 올리면 남는 오차가 반으로 줄어든다.":
      "沿弯道行驶需要持续的转向角，而 P 控制器只有在存在误差时才会产生转向角，因此会残留约 −0.27 m 的误差。将 k<sub>p</sub> 翻倍可使残留误差减半。",
    "I를 넣으면 남은 오차가 사라지는가?": "加入 I 后残留误差会消失吗？",
    "사라진다. 대신 몇 초가 걸리고, 커브에 들어갈 때의 오차는 그대로다. 적분은 이미 쌓인 오차에만 반응하기 때문이다. 곡률을 미리 알려 주는 방법은 LQR 뷰어의 피드포워드에서 볼 수 있다.":
      "会消失，但需要几秒钟时间，而且刚进入弯道时的误差依然存在，因为积分只对已经累积的历史误差做出反应。预先提供曲率信息的方法可以在 LQR 视图的前馈模式中看到。",
  },
  ja: {
    "PID: 미분 항이 없으면 왜 흔들리는가?": "PID：微分項がないとなぜ振動するのか？",
    "P는 경로 쪽으로 당기고, D는 너무 빨리 다가가지 않게 막고, I는 남은 오차를 없앤다. 값을 하나씩 0으로 만들며 각 항의 일을 확인해 보자.":
      "P は経路側へ引き寄せ、D は近づきすぎないように抑え、I は残った誤差をなくす。値を 1 つずつ 0 にして各項の働きを確かめてみよう。",
    "비례 이득 <i>k<sub>p</sub></i>": "比例ゲイン <i>k<sub>p</sub></i>",
    "적분 이득 <i>k<sub>i</sub></i>": "積分ゲイン <i>k<sub>i</sub></i>",
    "미분 이득 <i>k<sub>d</sub></i>": "微分ゲイン <i>k<sub>d</sub></i>",
    "미분 이득의 경계 {0}": "微分ゲインの境界 {0}",
    "미분 이득의 경계 {0} (적분 제외)": "微分ゲインの境界 {0}（積分除く）",
    "커브에서 남는 오차의 예측 (적분이 없을 때)": "カーブで残る誤差の予測（積分なし）",
    "안정성 지도": "安定性マップ",
    "점을 끌어 두 이득을 함께 바꿀 수 있다. Python 실험값은 10 m/s, τ = 0.2 s에서 잰 것이다.":
      "点をドラッグして 2 つのゲインを同時に変えられる。Python 実験値は 10 m/s、τ = 0.2 s で測定したもの。",
    "비례 이득 kp": "比例ゲイン kp",
    "미분 이득 kd": "微分ゲイン kd",
    "δ = −(P + I + D) = <b>{0}°</b> &nbsp; (실제 조향각 {1}°)":
      "δ = −(P + I + D) = <b>{0}°</b> &nbsp;（実際の操舵角 {1}°）",
    "P와 D의 부호가 반대일 때가 중요하다. 경로로 빠르게 돌아오는 동안 D가 미리 핸들을 풀어 지나치지 않게 한다.":
      "P と D の符号が逆になるときが重要である。経路へ速く戻る途中で D があらかじめハンドルを戻し、行き過ぎを防ぐ。",
    "D를 없애면?": "D をなくすと？",
    "차는 좌우로 점점 크게 흔들리다가 도로를 벗어난다. 조향각은 위치가 아니라 위치의 가속도를 바꾸므로, P만으로는 용수철에 매단 추와 같다. 조향 지연까지 있어 진동이 커진다. k<sub>d</sub>를 0.05보다 키우면 멈춘다.":
      "車は左右にどんどん大きく揺れて道路から外れる。操舵角は位置ではなく位置の加速度を変えるため、P だけではばねに吊るしたおもりと同じになる。さらに操舵遅れもあるため振動が増大する。k<sub>d</sub> を 0.05 より大きくすると収まる。",
    "커브에서 오차가 남는 까닭은?": "カーブで誤差が残る理由は？",
    "커브를 돌려면 조향각이 계속 필요한데, P 제어기는 오차가 있어야만 조향각을 만든다. 그래서 약 −0.27 m가 남는다. k<sub>p</sub>를 두 배로 올리면 남는 오차가 반으로 줄어든다.":
      "カーブを曲がるには操舵角を出し続ける必要があるが、P 制御器は誤差がなければ操舵角を作れない。そのため約 −0.27 m が残る。k<sub>p</sub> を 2 倍にすると残る誤差は半分になる。",
    "I를 넣으면 남은 오차가 사라지는가?": "I を入れると残った誤差は消えるか？",
    "사라진다. 대신 몇 초가 걸리고, 커브에 들어갈 때의 오차는 그대로다. 적분은 이미 쌓인 오차에만 반응하기 때문이다. 곡률을 미리 알려 주는 방법은 LQR 뷰어의 피드포워드에서 볼 수 있다.":
      "消える。ただし数秒かかり、カーブに入った直後の誤差はそのまま残る。積分はすでに蓄積した誤差にしか反応しないためだ。曲率を事前に与える方法は LQR ビューアのフィードフォワードで見られる。",
  },
});
