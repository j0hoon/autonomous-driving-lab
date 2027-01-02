"use strict";

I18N.register({
  en: {
    "제어기 비교: 좋은 제어기는 튜닝이 정하는가?": "Controller Comparison: Does Tuning Make a Good Controller?",
    "다섯 제어기를 같은 차, 같은 도로, 같은 방법으로 튜닝해 달리게 한다. 처음 횡오차를 키우면 순위가 뒤집힌다.":
      "Five controllers drive the same car on the same road, tuned with the same method. Increase the initial lateral error, and the ranking flips.",
    "튜닝": "Tuning",
    "오차 없이 출발할 때의 최적": "Optimal for zero-offset start",
    "1 m 벗어난 출발도 함께 고려": "Also considers 1 m offset start",
    "보기": "View",
    "모두": "All",
    "같은 도로를 달리는 다섯 대의 차": "Five cars driving on the same road",
    "✕ 이탈": "✕ Off-road",
    "횡오차 RMS{0}, 조향 속도 {1} °/s": "Lateral error RMS{0}, steering rate {1} °/s",
    "오차 없이 출발하면 누가 이기는가?": "Who wins when starting with zero error?",
    "LQR과 MPC의 횡오차가 나머지의 수십 분의 1이다. 곡률을 미리 반영하기 때문이다. 이 결과만 보면 LQR을 고르게 된다.":
      "LQR and MPC have lateral errors dozens of times smaller than the rest, because they account for curvature ahead of time. Looking only at this result, you would pick LQR.",
    "1 m만 벗어나서 출발하면?": "What if we start just 1 m off the path?",
    "방금 1등이던 LQR과 PID가 도로를 벗어난다. 작은 오차에 맞춰 이득을 크게 잡아 조향 속도 제한에 걸린 것이다. 제한을 아는 MPC와, 이득이 낮은 Stanley와 Pure Pursuit는 살아남는다.":
      "LQR and PID—which just came in first—leave the road. Their high gains tuned for tiny errors hit the steering rate limit. MPC, which knows the limit, and lower-gain Stanley and Pure Pursuit survive.",
    "튜닝할 때 1 m 오차를 함께 고려하면?": "What if we also account for a 1 m offset during tuning?",
    "다섯 제어기가 모두 돌아온다. 알고리즘보다 '무엇을 가정하고 튜닝했는가'가 결과를 더 크게 바꾼다는 뜻이다.":
      "All five controllers stay on track. This shows that what you assume when tuning changes the outcome more than the algorithm itself.",
  },
  zh: {
    "제어기 비교: 좋은 제어기는 튜닝이 정하는가?": "控制器对比：好控制器是由调参决定的吗？",
    "다섯 제어기를 같은 차, 같은 도로, 같은 방법으로 튜닝해 달리게 한다. 처음 횡오차를 키우면 순위가 뒤집힌다.":
      "让五个控制器用同样的方法调参，在相同车辆和相同道路上行驶。增大初始横向误差后，排名就会反转。",
    "튜닝": "调参",
    "오차 없이 출발할 때의 최적": "无误差起步最优",
    "1 m 벗어난 출발도 함께 고려": "兼顾偏离 1 m 起步",
    "보기": "显示",
    "모두": "全部",
    "같은 도로를 달리는 다섯 대의 차": "在同一道路上行驶的五辆车",
    "✕ 이탈": "✕ 偏离",
    "횡오차 RMS{0}, 조향 속도 {1} °/s": "横向误差 RMS{0}，转向速率 {1} °/s",
    "오차 없이 출발하면 누가 이기는가?": "无误差起步时谁胜出？",
    "LQR과 MPC의 횡오차가 나머지의 수십 분의 1이다. 곡률을 미리 반영하기 때문이다. 이 결과만 보면 LQR을 고르게 된다.":
      "LQR 和 MPC 的横向误差只有其余控制器的几十分之一，因为它们预先计入了道路曲率。仅看这个结果的话，你会选 LQR。",
    "1 m만 벗어나서 출발하면?": "如果仅偏离 1 m 起步呢？",
    "방금 1등이던 LQR과 PID가 도로를 벗어난다. 작은 오차에 맞춰 이득을 크게 잡아 조향 속도 제한에 걸린 것이다. 제한을 아는 MPC와, 이득이 낮은 Stanley와 Pure Pursuit는 살아남는다.":
      "刚才排第一的 LQR 和 PID 冲出了道路。因为它们针对小误差把增益调得太大，触及了转向速率限制。知晓限制的 MPC，以及增益较低的 Stanley 和 Pure Pursuit 存活了下来。",
    "튜닝할 때 1 m 오차를 함께 고려하면?": "如果在调参时一并考虑 1 m 误差呢？",
    "다섯 제어기가 모두 돌아온다. 알고리즘보다 '무엇을 가정하고 튜닝했는가'가 결과를 더 크게 바꾼다는 뜻이다.":
      "五个控制器都能顺利回到赛道。这说明比起算法本身，“基于什么假设来调参”对结果的影响更大。",
  },
  ja: {
    "제어기 비교: 좋은 제어기는 튜닝이 정하는가?": "制御器比較：良い制御器はチューニングで決まるのか？",
    "다섯 제어기를 같은 차, 같은 도로, 같은 방법으로 튜닝해 달리게 한다. 처음 횡오차를 키우면 순위가 뒤집힌다.":
      "5つの制御器を同じ車両・同じ道路・同じ手法でチューニングして走らせる。初期横誤差を大きくすると順位が逆転する。",
    "튜닝": "チューニング",
    "오차 없이 출발할 때의 최적": "誤差なし発進での最適",
    "1 m 벗어난 출발도 함께 고려": "1 m ずれ発進も考慮",
    "보기": "表示",
    "모두": "すべて",
    "같은 도로를 달리는 다섯 대의 차": "同じ道路を走る5台の車",
    "✕ 이탈": "✕ 逸脱",
    "횡오차 RMS{0}, 조향 속도 {1} °/s": "横誤差 RMS{0}、操舵角速度 {1} °/s",
    "오차 없이 출발하면 누가 이기는가?": "誤差なしで発進すると誰が勝つか？",
    "LQR과 MPC의 횡오차가 나머지의 수십 분의 1이다. 곡률을 미리 반영하기 때문이다. 이 결과만 보면 LQR을 고르게 된다.":
      "LQR と MPC の横誤差は他の数十分の1である。曲率を事前に反映しているためだ。この結果だけを見れば LQR を選ぶことになる。",
    "1 m만 벗어나서 출발하면?": "1 m だけずれて発進すると？",
    "방금 1등이던 LQR과 PID가 도로를 벗어난다. 작은 오차에 맞춰 이득을 크게 잡아 조향 속도 제한에 걸린 것이다. 제한을 아는 MPC와, 이득이 낮은 Stanley와 Pure Pursuit는 살아남는다.":
      "先ほど1位だった LQR と PID が道路から逸脱する。小さな誤差に合わせてゲインを大きくしたため操舵角速度制限に引っかかったのだ。制限を知っている MPC と、ゲインの低い Stanley・Pure Pursuit は生き残る。",
    "튜닝할 때 1 m 오차를 함께 고려하면?": "チューニング時に 1 m の誤差も一緒に考慮すると？",
    "다섯 제어기가 모두 돌아온다. 알고리즘보다 '무엇을 가정하고 튜닝했는가'가 결과를 더 크게 바꾼다는 뜻이다.":
      "5つの制御器すべてがコースに戻る。アルゴリズムよりも「何を仮定してチューニングしたか」の方が結果を大きく左右するということだ。",
  },
});
