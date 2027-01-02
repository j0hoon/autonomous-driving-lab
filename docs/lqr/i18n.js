"use strict";

I18N.register({
  en: {
    "LQR: 이득을 손으로 맞추지 않으려면?": "LQR: How Do You Avoid Tuning Gains by Hand?",
    "이득 대신 '오차가 얼마나 싫은가(q)'와 '핸들을 쓰는 것이 얼마나 싫은가(r)'를 정하면, 비용이 가장 작은 이득을 LQR이 계산한다.":
      "Instead of tuning gains directly, specify how much you dislike error (q) and how much you dislike steering effort (r)—LQR computes the gains with minimum cost.",
    "피드포워드": "Feedforward",
    "곡률을 미리 반영": "Pre-apply curvature",
    "피드백만": "Feedback only",
    "횡오차의 비용 <i>q</i>": "Lateral error cost <i>q</i>",
    "조향의 비용 <i>r</i>": "Steering cost <i>r</i>",
    "계산된 이득 K": "Computed gain K",
    "횡오차, 방향각 오차, 조향각": "Lateral error, heading error, steer angle",
    "조향 속도가 포화되는 횡오차": "Lateral error at steering-rate saturation",
    "처음 횡오차가 더 크다": "Initial lateral error is larger",
    "이보다 작으면 설계대로 움직인다": "Below this, moves as designed",
    "피드백만 쓸 때 커브에서 남는 오차의 예측": "Predicted steady-state curve error (feedback only)",
    "비용 r과 이득": "Cost r vs. Gains",
    "횡오차의 이득 K₁": "Lateral error gain K₁",
    "방향각의 이득 K₂": "Heading error gain K₂",
    "지금": "Current",
    "r을 키우면 이득이 모두 작아져 부드럽고 느린 제어기가 된다.":
      "Increasing r lowers all gains, yielding a smoother, slower controller.",
    "r의 지수 (10의 거듭제곱)": "Exponent of r (power of 10)",
    "이득": "Gain",
    "피드백: K·x = {0} × {1} + {2} × {3} + {4} × {5} = {6}":
      "Feedback: K·x = {0} × {1} + {2} × {3} + {4} × {5} = {6}",
    "δ<sub>ff</sub> = atan(Lκ)는 지금 커브를 오차 없이 도는 데 필요한 조향각이다. 이 값을 미리 더하면 피드백은 벗어난 만큼만 고치면 된다.":
      "δ<sub>ff</sub> = atan(Lκ) is the steering angle needed to follow the current curve with zero error. Adding it ahead of time lets feedback correct only the deviation.",
    "피드포워드를 빼면?": "What if we remove feedforward?",
    "커브에서 약 0.36 m가 남는다. 최적 제어인데도 오차가 남는 까닭은 LQR이 '곡률이 없는 도로'의 문제를 풀었기 때문이다. 커브에 필요한 조향각은 비용 안에 들어 있지 않다.":
      "About 0.36 m of error remains on the curve. Even though it is optimal control, error persists because LQR solved the problem for a straight (zero-curvature) road—the steering needed for the curve is not inside the cost.",
    "오차를 아주 싫어하게 만들면 항상 좋은가?": "Is penalizing error heavily always better?",
    "q = 1, r = 0.1이면 이득이 커서 2 m 오차에 핸들을 확 꺾으려 한다. 실제 핸들은 초당 60°까지만 돌 수 있는데 LQR은 이것을 모른다. 명령(주황)과 실제(파랑)가 크게 벌어지고 차는 돌아오지 못한다.":
      "With q = 1 and r = 0.1, the gains are large, so at a 2 m error it tries to snap the wheel hard. The real steering wheel can only turn at up to 60°/s, which LQR does not know. Command (orange) and actual (blue) diverge sharply, and the car fails to recover.",
    "같은 오차에서 r만 키우면?": "What if we only increase r at the same error?",
    "r = 10에서는 문제없이 돌아온다. 제한을 모르는 LQR에서는 큰 오차가 올 수 있는 만큼 이득을 낮춰 잡아야 한다. 이득을 낮추지 않고 해결하는 방법이 MPC다.":
      "At r = 10, it recovers without issue. In LQR, which has no knowledge of actuator limits, you must lower the gains enough to handle the largest expected error. MPC solves this without lowering the gains.",
  },
  zh: {
    "LQR: 이득을 손으로 맞추지 않으려면?": "LQR：如何不用手动调增益？",
    "이득 대신 '오차가 얼마나 싫은가(q)'와 '핸들을 쓰는 것이 얼마나 싫은가(r)'를 정하면, 비용이 가장 작은 이득을 LQR이 계산한다.":
      "不必直接调整增益，只需设定“有多讨厌误差 (q)”和“有多讨厌打方向盘 (r)”，LQR 就会计算出总代价最小的增益。",
    "피드포워드": "前馈",
    "곡률을 미리 반영": "预先计入曲率",
    "피드백만": "仅反馈",
    "횡오차의 비용 <i>q</i>": "横向误差代价 <i>q</i>",
    "조향의 비용 <i>r</i>": "转向代价 <i>r</i>",
    "계산된 이득 K": "计算出的增益 K",
    "횡오차, 방향각 오차, 조향각": "横向误差、航向角误差、转向角",
    "조향 속도가 포화되는 횡오차": "转向速率达到饱和时的横向误差",
    "처음 횡오차가 더 크다": "初始横向误差更大",
    "이보다 작으면 설계대로 움직인다": "小于该值则按设计响应",
    "피드백만 쓸 때 커브에서 남는 오차의 예측": "仅用反馈时弯道残留误差的预测值",
    "비용 r과 이득": "代价 r 与增益",
    "횡오차의 이득 K₁": "横向误差增益 K₁",
    "방향각의 이득 K₂": "航向角增益 K₂",
    "지금": "当前",
    "r을 키우면 이득이 모두 작아져 부드럽고 느린 제어기가 된다.":
      "增大 r 会使所有增益都变小，从而得到更平顺但响应更慢的控制器。",
    "r의 지수 (10의 거듭제곱)": "r 的指数（10 的幂次）",
    "이득": "增益",
    "피드백: K·x = {0} × {1} + {2} × {3} + {4} × {5} = {6}":
      "反馈：K·x = {0} × {1} + {2} × {3} + {4} × {5} = {6}",
    "δ<sub>ff</sub> = atan(Lκ)는 지금 커브를 오차 없이 도는 데 필요한 조향각이다. 이 값을 미리 더하면 피드백은 벗어난 만큼만 고치면 된다.":
      "δ<sub>ff</sub> = atan(Lκ) 是无误差通过当前弯道所需的转向角。预先加上该值后，反馈只需修正偏离的部分即可。",
    "피드포워드를 빼면?": "去掉前馈会怎样？",
    "커브에서 약 0.36 m가 남는다. 최적 제어인데도 오차가 남는 까닭은 LQR이 '곡률이 없는 도로'의 문제를 풀었기 때문이다. 커브에 필요한 조향각은 비용 안에 들어 있지 않다.":
      "弯道上会残留约 0.36 m 的误差。尽管是最优控制却仍有误差，是因为 LQR 求解的是“无曲率直道”的问题，弯道所需的转向角并不在代价函数中。",
    "오차를 아주 싫어하게 만들면 항상 좋은가?": "把误差惩罚设得很大总是更好吗？",
    "q = 1, r = 0.1이면 이득이 커서 2 m 오차에 핸들을 확 꺾으려 한다. 실제 핸들은 초당 60°까지만 돌 수 있는데 LQR은 이것을 모른다. 명령(주황)과 실제(파랑)가 크게 벌어지고 차는 돌아오지 못한다.":
      "当 q = 1, r = 0.1 时，增益很大，遇到 2 m 误差时会试图猛打方向盘。实际方向盘每秒最多只能转 60°，而 LQR 并不知道这一点。指令（橙色）与实际（蓝色）大幅偏离，车辆无法回到路径。",
    "같은 오차에서 r만 키우면?": "在相同误差下只增大 r 会怎样？",
    "r = 10에서는 문제없이 돌아온다. 제한을 모르는 LQR에서는 큰 오차가 올 수 있는 만큼 이득을 낮춰 잡아야 한다. 이득을 낮추지 않고 해결하는 방법이 MPC다.":
      "在 r = 10 时车辆能顺利回到路径。对于不知晓执行器限制的 LQR，必须按可能出现的最大误差把增益调低。不用降低增益就能解决这一问题的方法就是 MPC。",
  },
  ja: {
    "LQR: 이득을 손으로 맞추지 않으려면?": "LQR：ゲインを手動で合わせない方法は？",
    "이득 대신 '오차가 얼마나 싫은가(q)'와 '핸들을 쓰는 것이 얼마나 싫은가(r)'를 정하면, 비용이 가장 작은 이득을 LQR이 계산한다.":
      "ゲインの代わりに「誤差をどれだけ嫌うか (q)」と「ハンドル操作をどれだけ嫌うか (r)」を決めれば、コスト最小のゲインを LQR が計算する。",
    "피드포워드": "フィードフォワード",
    "곡률을 미리 반영": "曲率を事前に反映",
    "피드백만": "フィードバックのみ",
    "횡오차의 비용 <i>q</i>": "横誤差のコスト <i>q</i>",
    "조향의 비용 <i>r</i>": "操舵のコスト <i>r</i>",
    "계산된 이득 K": "計算されたゲイン K",
    "횡오차, 방향각 오차, 조향각": "横誤差、方位角誤差、操舵角",
    "조향 속도가 포화되는 횡오차": "操舵角速度が飽和する横誤差",
    "처음 횡오차가 더 크다": "初期横誤差の方が大きい",
    "이보다 작으면 설계대로 움직인다": "これより小さければ設計通りに動く",
    "피드백만 쓸 때 커브에서 남는 오차의 예측": "フィードバックのみ時のカーブ残留誤差の予測",
    "비용 r과 이득": "コスト r とゲイン",
    "횡오차의 이득 K₁": "横誤差のゲイン K₁",
    "방향각의 이득 K₂": "方位角のゲイン K₂",
    "지금": "現在",
    "r을 키우면 이득이 모두 작아져 부드럽고 느린 제어기가 된다.":
      "r を大きくするとゲインがすべて小さくなり、滑らかで応答の遅い制御器になる。",
    "r의 지수 (10의 거듭제곱)": "r の指数（10 のべき乗）",
    "이득": "ゲイン",
    "피드백: K·x = {0} × {1} + {2} × {3} + {4} × {5} = {6}":
      "フィードバック: K·x = {0} × {1} + {2} × {3} + {4} × {5} = {6}",
    "δ<sub>ff</sub> = atan(Lκ)는 지금 커브를 오차 없이 도는 데 필요한 조향각이다. 이 값을 미리 더하면 피드백은 벗어난 만큼만 고치면 된다.":
      "δ<sub>ff</sub> = atan(Lκ) は現在のカーブを誤差なしで曲がるのに必要な操舵角である。この値をあらかじめ加えておけば、フィードバックはずれた分だけを修正すればよい。",
    "피드포워드를 빼면?": "フィードフォワードを外すと？",
    "커브에서 약 0.36 m가 남는다. 최적 제어인데도 오차가 남는 까닭은 LQR이 '곡률이 없는 도로'의 문제를 풀었기 때문이다. 커브에 필요한 조향각은 비용 안에 들어 있지 않다.":
      "カーブで約 0.36 m の誤差が残る。最適制御なのに誤差が残る理由は、LQR が「曲率のない道路」の問題を解いているためだ。カーブに必要な操舵角はコストの中に含まれていない。",
    "오차를 아주 싫어하게 만들면 항상 좋은가?": "誤差を極端に嫌う設定にすれば常に良いのか？",
    "q = 1, r = 0.1이면 이득이 커서 2 m 오차에 핸들을 확 꺾으려 한다. 실제 핸들은 초당 60°까지만 돌 수 있는데 LQR은 이것을 모른다. 명령(주황)과 실제(파랑)가 크게 벌어지고 차는 돌아오지 못한다.":
      "q = 1, r = 0.1 ではゲインが大きく、2 m の誤差に対してハンドルを一気に切ろうとする。実際のハンドルは毎秒 60° までしか回せないが、LQR はそれを知らない。指令（オレンジ）と実際（青）が大きく乖離し、車はコースに戻れない。",
    "같은 오차에서 r만 키우면?": "同じ誤差で r だけを大きくすると？",
    "r = 10에서는 문제없이 돌아온다. 제한을 모르는 LQR에서는 큰 오차가 올 수 있는 만큼 이득을 낮춰 잡아야 한다. 이득을 낮추지 않고 해결하는 방법이 MPC다.":
      "r = 10 では問題なくコースに戻る。制限を知らない LQR では、大きな誤差が生じ得る分だけゲインを低く抑えておく必要がある。ゲインを下げずに解決する方法が MPC である。",
  },
});
