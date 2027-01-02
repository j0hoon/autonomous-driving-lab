"use strict";

I18N.register({
  en: {
    "강화학습: 시행착오만으로 LQR만큼 운전할 수 있는가?": "Reinforcement Learning: Can Trial and Error Drive as Well as LQR?",
    "DQN, PPO, SAC는 차의 모델을 모른 채 비용만 보고 배운다. 학습 단계를 옮기며 처음에는 엉망이던 정책이 LQR을 닮아 가는 과정을 보자.":
      "DQN, PPO, and SAC learn solely from costs without knowing the vehicle model. Step through training snapshots to see a policy that starts out erratic gradually come to resemble LQR.",
    "방법": "Method",
    "학습 단계": "Training step",
    "{0} 걸음": "{0} steps",
    "처음 방향각 오차": "Initial heading error",
    "직선 도로에서 학습한 차와 LQR 차": "Learned car and LQR car on a straight road",
    "도로의 가운데": "Road centerline",
    "학습한 정책": "Learned policy",
    "이번 주행의 비용": "Cost of this run",
    "LQR은 {0}": "LQR is {0}",
    "200가지 출발의 평균 비용": "Mean cost over 200 starts",
    "학습 전": "Before training",
    "Python에서 잰 값, LQR은 {0}": "Measured in Python; LQR is {0}",
    "지금의 조향 명령": "Current steering command",
    "같은 상태에서 LQR은 {0}°": "LQR at the same state is {0}°",
    "정책의 모양: 횡오차에 따른 조향 명령": "Policy shape: steering command vs. lateral error",
    "지금": "Now",
    "지금의 방향각 오차와 조향각에서 횡오차만 바꿨을 때의 명령이다. DQN은 9가지 각도만 고를 수 있어 계단 모양이 된다.":
      "Steering command as lateral error varies at the current heading error and steering angle. DQN can only pick from 9 discrete angles, producing a staircase shape.",
    "조향 명령 [°]": "Steering command [°]",
    "학습 곡선": "Learning curve",
    "평균 비용": "Mean cost",
    "지금 보는 학습 단계": "Current training step",
    "점을 누르면 가장 가까운 학습 단계로 옮겨 간다. 시드 하나(0번)의 결과이므로 여러 시드의 비교는 문서를 보자.":
      "Click a point to jump to the nearest training step. This shows a single seed (seed 0); see the doc for a multi-seed comparison.",
    "주행 걸음 [천]": "Environment steps [×1k]",
    "비용 (로그)": "Cost (log)",
    "신경망의 출력": "Network output",
    "행동의 가치 (DQN)": "Action value (DQN)",
    "고른 행동": "Chosen action",
    "막대는 9가지 조향각의 가치 Q다(가장 낮은 값을 0으로 맞췄다). 가장 높은 막대를 고른다. 이웃한 막대의 차이가 아주 작아 조금만 틀려도 다른 각도를 고른다.":
      "Bars show the Q-values of the 9 steering angles (shifted so the lowest is 0); the highest bar is selected. Adjacent bars differ very little, so tiny estimation errors can switch the chosen angle.",
    "PPO의 신경망은 조향 명령의 평균을 바로 낸다. 파란 점이 그 값이다. 학습할 때는 이 평균 주변에서 무작위로 뽑아 시도한다.":
      "PPO's network directly outputs the mean steering command, shown by the blue dot. During training, actions are sampled randomly around this mean.",
    "SAC도 조향 명령의 평균을 내지만 마지막에 tanh를 통과시켜 항상 한계 안에 들어오게 한다.":
      "SAC also outputs the mean steering command, passing it through tanh at the end so it always stays within the steering limits.",
    "가치의 차이": "Value difference",
    "점선은 LQR의 명령": "Dashed line is LQR's command",
    "배우기 전의 정책은 어떤가?": "What does the policy look like before training?",
    "신경망의 값이 거의 0이라 핸들을 움직이지 않는다. 횡오차가 그대로 남아 비용이 쌓인다. 학습 단계를 하나씩 올리면 정책의 모양이 LQR의 직선에 가까워진다.":
      "The network outputs nearly 0, so the steering wheel barely moves. Lateral error persists and cost piles up. Advancing the training steps pulls the policy shape closer to LQR's straight line.",
    "각도를 9개만 쓸 수 있으면?": "What happens when only 9 angles are allowed?",
    "정책이 계단 모양이다. 경로 근처에서도 두 각도 사이를 오가며 조금씩 흔들린다. 학습 곡선도 끝까지 출렁인다. 행동의 가치 차이가 학습 오차보다 작기 때문이다.":
      "The policy forms a staircase. Even near the path, it chatters between two angles and wobbles slightly. The learning curve keeps oscillating to the end because differences between action values are smaller than training noise.",
    "처음 보는 큰 오차를 주면?": "What if we give a large unseen initial error?",
    "학습할 때의 출발은 횡오차 ±1.5 m, 방향각 약 ±11° 안이었다. 그 바깥에서는 정책이 무엇을 할지 아무도 보장하지 않는다. 여러 값을 넣어 LQR과 달라지는 곳을 찾아보자.":
      "Training starts were within ±1.5 m lateral error and roughly ±11° heading error. Outside that region, there is no guarantee what the policy will do. Try various values to find where it diverges from LQR.",
    "학습은 Python에서 했고, 저장한 신경망을 브라우저에서 실행한다.":
      "Training was done in Python, and the saved neural networks run in your browser.",
  },
  zh: {
    "강화학습: 시행착오만으로 LQR만큼 운전할 수 있는가?": "强化学习：仅凭试错能开得和 LQR 一样好吗？",
    "DQN, PPO, SAC는 차의 모델을 모른 채 비용만 보고 배운다. 학습 단계를 옮기며 처음에는 엉망이던 정책이 LQR을 닮아 가는 과정을 보자.":
      "DQN、PPO 和 SAC 在不知道车辆模型的情况下，仅凭代价学习。移动训练步数，观察最初杂乱无章的策略如何逐渐变得接近 LQR。",
    "방법": "方法",
    "학습 단계": "训练步数",
    "{0} 걸음": "{0} 步",
    "처음 방향각 오차": "初始航向角误差",
    "직선 도로에서 학습한 차와 LQR 차": "在直道上行驶的学习策略车辆与 LQR 车辆",
    "도로의 가운데": "道路中心线",
    "학습한 정책": "学习到的策略",
    "이번 주행의 비용": "本次行驶代价",
    "LQR은 {0}": "LQR 为 {0}",
    "200가지 출발의 평균 비용": "200 次起步的平均代价",
    "학습 전": "训练前",
    "Python에서 잰 값, LQR은 {0}": "Python 实测值，LQR 为 {0}",
    "지금의 조향 명령": "当前转向指令",
    "같은 상태에서 LQR은 {0}°": "同一状态下 LQR 为 {0}°",
    "정책의 모양: 횡오차에 따른 조향 명령": "策略形状：随横向误差变化的转向指令",
    "지금": "当前",
    "지금의 방향각 오차와 조향각에서 횡오차만 바꿨을 때의 명령이다. DQN은 9가지 각도만 고를 수 있어 계단 모양이 된다.":
      "在当前航向角误差和转向角下仅改变横向误差时的指令。DQN 只能从 9 个离散角度中选择，因此呈阶梯状。",
    "조향 명령 [°]": "转向指令 [°]",
    "학습 곡선": "学习曲线",
    "평균 비용": "平均代价",
    "지금 보는 학습 단계": "当前查看的训练步数",
    "점을 누르면 가장 가까운 학습 단계로 옮겨 간다. 시드 하나(0번)의 결과이므로 여러 시드의 비교는 문서를 보자.":
      "点击曲线上的点可跳转到最近的训练步数。此处展示单个种子（0 号）的结果，多种子对比请参阅文档。",
    "주행 걸음 [천]": "行驶步数 [千]",
    "비용 (로그)": "代价（对数）",
    "신경망의 출력": "神经网络输出",
    "행동의 가치 (DQN)": "动作价值 (DQN)",
    "고른 행동": "所选动作",
    "막대는 9가지 조향각의 가치 Q다(가장 낮은 값을 0으로 맞췄다). 가장 높은 막대를 고른다. 이웃한 막대의 차이가 아주 작아 조금만 틀려도 다른 각도를 고른다.":
      "柱形表示 9 个转向角的价值 Q（已将最小值对齐为 0），选择最高的柱。相邻柱的差距极小，稍有误差就会改选其他角度。",
    "PPO의 신경망은 조향 명령의 평균을 바로 낸다. 파란 점이 그 값이다. 학습할 때는 이 평균 주변에서 무작위로 뽑아 시도한다.":
      "PPO 的神经网络直接输出转向指令的均值，蓝点即为此值。训练时会在该均值附近随机采样进行探索。",
    "SAC도 조향 명령의 평균을 내지만 마지막에 tanh를 통과시켜 항상 한계 안에 들어오게 한다.":
      "SAC 同样输出转向指令的均值，但在最后通过 tanh，使其始终保持在限幅范围内。",
    "가치의 차이": "价值差",
    "점선은 LQR의 명령": "虚线为 LQR 指令",
    "배우기 전의 정책은 어떤가?": "训练前的策略是什么样的？",
    "신경망의 값이 거의 0이라 핸들을 움직이지 않는다. 횡오차가 그대로 남아 비용이 쌓인다. 학습 단계를 하나씩 올리면 정책의 모양이 LQR의 직선에 가까워진다.":
      "神经网络输出几乎为 0，因此方向盘几乎不动。横向误差持续存在，代价不断累积。逐步提高训练步数，策略形状就会逐渐逼近 LQR 的直线。",
    "각도를 9개만 쓸 수 있으면?": "如果只能使用 9 个角度会怎样？",
    "정책이 계단 모양이다. 경로 근처에서도 두 각도 사이를 오가며 조금씩 흔들린다. 학습 곡선도 끝까지 출렁인다. 행동의 가치 차이가 학습 오차보다 작기 때문이다.":
      "策略呈阶梯状。即使在路径附近也会在两个角度之间来回切换、轻微晃动。学习曲线直到最后仍在波动，因为不同动作的价值差小于训练误差。",
    "처음 보는 큰 오차를 주면?": "如果给出训练中没见过的大误差会怎样？",
    "학습할 때의 출발은 횡오차 ±1.5 m, 방향각 약 ±11° 안이었다. 그 바깥에서는 정책이 무엇을 할지 아무도 보장하지 않는다. 여러 값을 넣어 LQR과 달라지는 곳을 찾아보자.":
      "训练时的起步范围在横向误差 ±1.5 m、航向角约 ±11° 以内。超出该范围后，无法保证策略会做出什么动作。试着输入不同数值，找出它与 LQR 出现分歧的区域。",
    "학습은 Python에서 했고, 저장한 신경망을 브라우저에서 실행한다.":
      "训练在 Python 中完成，保存的神经网络直接在浏览器中运行。",
  },
  ja: {
    "강화학습: 시행착오만으로 LQR만큼 운전할 수 있는가?": "強化学習：試行錯誤だけで LQR と同じくらいうまく運転できるか？",
    "DQN, PPO, SAC는 차의 모델을 모른 채 비용만 보고 배운다. 학습 단계를 옮기며 처음에는 엉망이던 정책이 LQR을 닮아 가는 과정을 보자.":
      "DQN、PPO、SAC は車両モデルを知らないままコストだけを見て学習します。学習ステップを動かしながら、最初はでたらめだった方策が次第に LQR に近づいていく様子を見てみましょう。",
    "방법": "手法",
    "학습 단계": "学習ステップ",
    "{0} 걸음": "{0} ステップ",
    "처음 방향각 오차": "初期方位角誤差",
    "직선 도로에서 학습한 차와 LQR 차": "直線道路を走る学習済み車両と LQR 車両",
    "도로의 가운데": "道路の中央",
    "학습한 정책": "学習済み方策",
    "이번 주행의 비용": "今回の走行コスト",
    "LQR은 {0}": "LQR は {0}",
    "200가지 출발의 평균 비용": "200 通りの初期状態の平均コスト",
    "학습 전": "学習前",
    "Python에서 잰 값, LQR은 {0}": "Python での計測値、LQR は {0}",
    "지금의 조향 명령": "現在の操舵指令",
    "같은 상태에서 LQR은 {0}°": "同じ状態での LQR は {0}°",
    "정책의 모양: 횡오차에 따른 조향 명령": "方策の形：横誤差に対する操舵指令",
    "지금": "現在",
    "지금의 방향각 오차와 조향각에서 횡오차만 바꿨을 때의 명령이다. DQN은 9가지 각도만 고를 수 있어 계단 모양이 된다.":
      "現在の方位角誤差と操舵角のまま横誤差だけを変えたときの指令です。DQN は 9 通りの角度しか選べないため階段状になります。",
    "조향 명령 [°]": "操舵指令 [°]",
    "학습 곡선": "学習曲線",
    "평균 비용": "平均コスト",
    "지금 보는 학습 단계": "現在表示中の学習ステップ",
    "점을 누르면 가장 가까운 학습 단계로 옮겨 간다. 시드 하나(0번)의 결과이므로 여러 시드의 비교는 문서를 보자.":
      "点をクリックすると最も近い学習ステップへ移動します。1 つのシード（0 番）の結果であるため、複数シードの比較はドキュメントをご覧ください。",
    "주행 걸음 [천]": "走行ステップ [千]",
    "비용 (로그)": "コスト（対数）",
    "신경망의 출력": "ニューラルネットの出力",
    "행동의 가치 (DQN)": "行動の価値 (DQN)",
    "고른 행동": "選択した行動",
    "막대는 9가지 조향각의 가치 Q다(가장 낮은 값을 0으로 맞췄다). 가장 높은 막대를 고른다. 이웃한 막대의 차이가 아주 작아 조금만 틀려도 다른 각도를 고른다.":
      "棒は 9 通りの操舵角の価値 Q を表します（最小値を 0 に揃えています）。最も高い棒を選びますが、隣り合う棒の差が非常に小さいため、わずかな誤差で別の角度が選ばれます。",
    "PPO의 신경망은 조향 명령의 평균을 바로 낸다. 파란 점이 그 값이다. 학습할 때는 이 평균 주변에서 무작위로 뽑아 시도한다.":
      "PPO のニューラルネットは操舵指令の平均を直接出力します。青い点がその値です。学習時はこの平均の周辺からランダムにサンプリングして試行します。",
    "SAC도 조향 명령의 평균을 내지만 마지막에 tanh를 통과시켜 항상 한계 안에 들어오게 한다.":
      "SAC も操舵指令の平均を出しますが、最後に tanh を通すことで常に制限範囲内に収まるようにしています。",
    "가치의 차이": "価値の差",
    "점선은 LQR의 명령": "破線は LQR の指令",
    "배우기 전의 정책은 어떤가?": "学習前の方策はどうなっているか？",
    "신경망의 값이 거의 0이라 핸들을 움직이지 않는다. 횡오차가 그대로 남아 비용이 쌓인다. 학습 단계를 하나씩 올리면 정책의 모양이 LQR의 직선에 가까워진다.":
      "ニューラルネットの出力がほぼ 0 のためハンドルが動かず、横誤差がそのまま残ってコストが積み上がります。学習ステップを 1 つずつ上げていくと、方策の形が LQR の直線に近づきます。",
    "각도를 9개만 쓸 수 있으면?": "角度を 9 通りしか使えないとどうなるか？",
    "정책이 계단 모양이다. 경로 근처에서도 두 각도 사이를 오가며 조금씩 흔들린다. 학습 곡선도 끝까지 출렁인다. 행동의 가치 차이가 학습 오차보다 작기 때문이다.":
      "方策が階段状になります。経路の近くでも 2 つの角度を行き来して細かく揺れます。行動間の価値の差が学習誤差より小さいため、学習曲線も最後まで上下に揺れ続けます。",
    "처음 보는 큰 오차를 주면?": "学習時に見たことのない大きな誤差を与えると？",
    "학습할 때의 출발은 횡오차 ±1.5 m, 방향각 약 ±11° 안이었다. 그 바깥에서는 정책이 무엇을 할지 아무도 보장하지 않는다. 여러 값을 넣어 LQR과 달라지는 곳을 찾아보자.":
      "学習時の初期状態は横誤差 ±1.5 m、方位角約 ±11° の範囲内でした。その外側では方策が何をするか誰も保証できません。いろいろな値を入れて LQR と食い違う場所を探してみましょう。",
    "학습은 Python에서 했고, 저장한 신경망을 브라우저에서 실행한다.":
      "学習は Python で行い、保存したニューラルネットをブラウザ上で実行しています。",
  },
});
