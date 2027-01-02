"use strict";

I18N.register({
  en: {
    "중점법": "Midpoint",
    "Kinematic Bicycle: 계산 간격이 크면 어디가 틀리는가?": "Kinematic Bicycle: Where does a large step size go wrong?",
    "핸들을 고정하고 한 바퀴를 돌면 정확한 답은 원이다. 같은 모델이라도 어떻게 적분하느냐에 따라 제자리로 돌아오기도 하고 나선을 그리기도 한다.":
      "With the steering fixed for one full turn, the exact path is a circle. Even with the same model, depending on how you integrate, the car either closes the loop or spirals outward.",
    "적분 방법": "Integrator",
    "모두": "All",
    "계산 간격 <i>Δt</i>": "Time step <i>Δt</i>",
    "회전 반지름 <i>R</i>": "Turning radius <i>R</i>",
    "원을 한 바퀴 도는 차량": "Vehicle driving in a full circle",
    "정확한 원": "Exact circle",
    "{0}의 최대 오차": "{0} max error",
    "간격을 반으로 줄이면 16분의 1": "Halving Δt cuts error by 16×",
    "예측 {0} m": "Predicted {0} m",
    "위치 오차": "Position error",
    "오차 [m] (로그)": "Error [m] (log)",
    "계산 간격과 오차": "Step size vs. error",
    "Euler 예측 vΔt": "Euler predicted vΔt",
    "중점법 예측 2R(ωΔt)²/24": "Midpoint predicted 2R(ωΔt)²/24",
    "지금 잰 값": "Measured now",
    "간격을 10분의 1로 줄이면 Euler의 오차는 10분의 1, 중점법은 100분의 1이 된다. 기울기가 방법의 차수다.":
      "Cutting the step size by 10× reduces Euler error by 10× and Midpoint error by 100×. The slope on the log-log plot is the order of the method.",
    "계산 간격 (10의 거듭제곱) [s]": "Time step (power of 10) [s]",
    "최대 오차 [m]": "Max error [m]",
    "한 걸음 동안 차가 도는 각 = {0} × {1} = <b>{2}°</b>": "Heading angle turned per step = {0} × {1} = <b>{2}°</b>",
    "Euler는 한 걸음 동안 처음 방향을 그대로 쓴다. 중점법은 걸음의 가운데 방향을 쓴다. 이 차이 하나가 오차를 결정한다.":
      "Euler holds the initial heading over the entire step. Midpoint uses the heading at the middle of the step. That single difference governs the error.",
    "Euler로 크게 걸으면?": "What happens with a large Euler step?",
    "최대 오차가 약 5 m다. 방향은 정확한데 위치만 틀린다. 항상 걸음의 처음 방향으로 가므로 원이 통째로 비켜난다.":
      "Max error reaches about 5 m. The heading stays exact, while only the position drifts. Because every step moves along its initial heading, the entire circle shifts off-center.",
    "중점법은 같은 간격에서 얼마나 나은가?": "How much better is Midpoint at the same step size?",
    "오차가 약 8 cm로 줄어든다. 계산은 두 배인데 오차는 60분의 1이다. 그래서 이 레포의 차량 모델은 중점 방향을 쓴다.":
      "The error drops to about 8 cm—twice the compute for 1/60th the error. That is why this repository's vehicle model uses the midpoint heading.",
    "빠르고 급하게 돌면?": "What if you turn fast and sharply?",
    "한 걸음에 도는 각이 커져 모든 방법의 오차가 커진다. 중요한 것은 간격 자체가 아니라 한 걸음 동안 도는 각이다.":
      "The angle turned per step grows, increasing error across all methods. What matters is not Δt alone, but the angle swept during each step.",
  },
  zh: {
    "중점법": "中点法",
    "Kinematic Bicycle: 계산 간격이 크면 어디가 틀리는가?": "Kinematic Bicycle：步长过大时哪里会出错？",
    "핸들을 고정하고 한 바퀴를 돌면 정확한 답은 원이다. 같은 모델이라도 어떻게 적분하느냐에 따라 제자리로 돌아오기도 하고 나선을 그리기도 한다.":
      "固定转向角行驶一圈时，精确轨迹是一个圆。即使是同一个模型，积分方法不同，车辆也可能回到起点或向外画出螺旋线。",
    "적분 방법": "积分方法",
    "모두": "全部",
    "계산 간격 <i>Δt</i>": "时间步长 <i>Δt</i>",
    "회전 반지름 <i>R</i>": "转弯半径 <i>R</i>",
    "원을 한 바퀴 도는 차량": "绕圆行驶一圈的车辆",
    "정확한 원": "精确圆轨迹",
    "{0}의 최대 오차": "{0} 最大误差",
    "간격을 반으로 줄이면 16분의 1": "步长减半，误差降至 1/16",
    "예측 {0} m": "理论预测 {0} m",
    "위치 오차": "位置误差",
    "오차 [m] (로그)": "误差 [m]（对数）",
    "계산 간격과 오차": "步长与误差",
    "Euler 예측 vΔt": "Euler 预测 vΔt",
    "중점법 예측 2R(ωΔt)²/24": "中点法预测 2R(ωΔt)²/24",
    "지금 잰 값": "当前实测值",
    "간격을 10분의 1로 줄이면 Euler의 오차는 10분의 1, 중점법은 100분의 1이 된다. 기울기가 방법의 차수다.":
      "步长缩小为 1/10 时，Euler 的误差降为 1/10，中点法降为 1/100。对数图上的斜率就是积分方法的阶数。",
    "계산 간격 (10의 거듭제곱) [s]": "时间步长（10 的幂）[s]",
    "최대 오차 [m]": "最大误差 [m]",
    "한 걸음 동안 차가 도는 각 = {0} × {1} = <b>{2}°</b>": "单步航向转角 = {0} × {1} = <b>{2}°</b>",
    "Euler는 한 걸음 동안 처음 방향을 그대로 쓴다. 중점법은 걸음의 가운데 방향을 쓴다. 이 차이 하나가 오차를 결정한다.":
      "Euler 在整步内保持初始航向不变；中点法则使用步长中点处的航向。正是这一差异决定了误差大小。",
    "Euler로 크게 걸으면?": "用大步长运行 Euler 会怎样？",
    "최대 오차가 약 5 m다. 방향은 정확한데 위치만 틀린다. 항상 걸음의 처음 방향으로 가므로 원이 통째로 비켜난다.":
      "最大误差约为 5 m。航向角依然准确，只是位置发生了偏移。由于每一步都沿步首方向前进，整个圆会整体偏移。",
    "중점법은 같은 간격에서 얼마나 나은가?": "相同步长下，中点法能好多少？",
    "오차가 약 8 cm로 줄어든다. 계산은 두 배인데 오차는 60분의 1이다. 그래서 이 레포의 차량 모델은 중점 방향을 쓴다.":
      "误差降至约 8 cm。计算量仅翻倍，误差却缩小到 1/60。因此本仓库的车辆模型采用中点航向。",
    "빠르고 급하게 돌면?": "高速急转弯时会怎样？",
    "한 걸음에 도는 각이 커져 모든 방법의 오차가 커진다. 중요한 것은 간격 자체가 아니라 한 걸음 동안 도는 각이다.":
      "单步转过的角度变大，所有方法的误差都会增大。关键不在于时间步长本身，而在于每步转过的角度。",
  },
  ja: {
    "중점법": "中点法",
    "Kinematic Bicycle: 계산 간격이 크면 어디가 틀리는가?": "Kinematic Bicycle：刻み幅が大きいとどこがずれるのか？",
    "핸들을 고정하고 한 바퀴를 돌면 정확한 답은 원이다. 같은 모델이라도 어떻게 적분하느냐에 따라 제자리로 돌아오기도 하고 나선을 그리기도 한다.":
      "操舵を固定して 1 周回ると、厳密解は円になります。同じモデルでも積分法の違いによって、元の位置に戻ることも外へ渦を描くこともあります。",
    "적분 방법": "積分法",
    "모두": "すべて",
    "계산 간격 <i>Δt</i>": "時間刻み <i>Δt</i>",
    "회전 반지름 <i>R</i>": "旋回半径 <i>R</i>",
    "원을 한 바퀴 도는 차량": "円を 1 周する車両",
    "정확한 원": "厳密な円",
    "{0}의 최대 오차": "{0} の最大誤差",
    "간격을 반으로 줄이면 16분의 1": "刻みを半分にすると誤差は 1/16",
    "예측 {0} m": "理論予測 {0} m",
    "위치 오차": "位置誤差",
    "오차 [m] (로그)": "誤差 [m]（対数）",
    "계산 간격과 오차": "時間刻みと誤差",
    "Euler 예측 vΔt": "Euler 予測 vΔt",
    "중점법 예측 2R(ωΔt)²/24": "中点法予測 2R(ωΔt)²/24",
    "지금 잰 값": "現在の計測値",
    "간격을 10분의 1로 줄이면 Euler의 오차는 10분의 1, 중점법은 100분의 1이 된다. 기울기가 방법의 차수다.":
      "刻み幅を 1/10 にすると、Euler の誤差は 1/10、中点法は 1/100 になります。両対数グラフの傾きが手法の次数です。",
    "계산 간격 (10의 거듭제곱) [s]": "時間刻み（10 のべき乗）[s]",
    "최대 오차 [m]": "最大誤差 [m]",
    "한 걸음 동안 차가 도는 각 = {0} × {1} = <b>{2}°</b>": "1 ステップで車両が旋回する角度 = {0} × {1} = <b>{2}°</b>",
    "Euler는 한 걸음 동안 처음 방향을 그대로 쓴다. 중점법은 걸음의 가운데 방향을 쓴다. 이 차이 하나가 오차를 결정한다.":
      "Euler 法は 1 ステップの間ずっと最初の向きを使います。中点法はステップ中央の向きを使います。この 1 つの違いが誤差を決めます。",
    "Euler로 크게 걸으면?": "Euler 法で刻み幅を大きくすると？",
    "최대 오차가 약 5 m다. 방향은 정확한데 위치만 틀린다. 항상 걸음의 처음 방향으로 가므로 원이 통째로 비켜난다.":
      "最大誤差は約 5 m になります。向きは正確で位置だけがずれます。常にステップ開始時の向きへ進むため、円全体がずれてしまいます。",
    "중점법은 같은 간격에서 얼마나 나은가?": "同じ刻み幅で中点法はどれほど優れているか？",
    "오차가 약 8 cm로 줄어든다. 계산은 두 배인데 오차는 60분의 1이다. 그래서 이 레포의 차량 모델은 중점 방향을 쓴다.":
      "誤差は約 8 cm まで減ります。計算量は 2 倍ですが誤差は 1/60 になります。そのためこのリポジトリの車両モデルでは中点の向きを使っています。",
    "빠르고 급하게 돌면?": "高速かつ急旋回すると？",
    "한 걸음에 도는 각이 커져 모든 방법의 오차가 커진다. 중요한 것은 간격 자체가 아니라 한 걸음 동안 도는 각이다.":
      "1 ステップあたりの旋回角が大きくなり、どの手法でも誤差が増えます。重要なのは刻み幅そのものではなく、1 ステップで回る角度です。",
  },
});
