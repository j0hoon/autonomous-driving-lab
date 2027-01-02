"use strict";

I18N.register({
  en: {
    "Dynamic Bicycle: 빠르게 달리면 왜 덜 도는가?": "Dynamic Bicycle: Why does the car turn less at higher speeds?",
    "Kinematic 모델(회색)은 바퀴가 향하는 대로 차가 간다고 믿는다. 실제 타이어는 옆으로 미끄러져야 힘을 낸다. 속도와 조향각을 올려 두 차가 갈라지는 것을 보자.":
      "The Kinematic model (gray) assumes the car travels strictly where its wheels point. Real tires must slip laterally to generate cornering force. Increase speed and steering angle to watch the two paths diverge.",
    "조향각 <i>δ</i>": "Steering angle <i>δ</i>",
    "마찰 계수 <i>μ</i>": "Friction coefficient <i>μ</i>",
    "같은 조향각으로 도는 두 차": "Two cars turning with the same steering angle",
    "Kinematic 모델": "Kinematic model",
    "Dynamic 모델": "Dynamic model",
    "차의 방향과 지나온 길이 어긋난 만큼이 옆미끄러짐이다.": "The mismatch between the car's heading and its actual path is sideslip.",
    "요 각속도": "Yaw rate",
    "Kinematic의 과대평가": "Kinematic overestimate",
    "{0}초 뒤의 값으로 비교": "Compared at {0} s",
    "횡가속도": "Lateral acceleration",
    "마찰 한계 μg = {0} m/s²": "Friction limit μg = {0} m/s²",
    "작은 조향각에서의 예측": "Small-angle prediction",
    "언더스티어 계수 {0} s²/m": "Understeer gradient {0} s²/m",
    "각속도 [°/s]": "Yaw rate [°/s]",
    "타이어가 내는 힘": "Tire lateral force",
    "앞 타이어": "Front tire",
    "뒤 타이어": "Rear tire",
    "선형 타이어 (앞)": "Linear tire (front)",
    "점이 곡선의 평평한 곳에 닿으면 핸들을 더 꺾어도 힘이 늘지 않는다. 그 높이가 마찰 한계다.":
      "Once the dot reaches the flat plateau of the curve, steering harder yields no extra force. That plateau is the friction limit.",
    "미끄럼각 [°]": "Slip angle [°]",
    "옆 방향 힘 [kN]": "Lateral force [kN]",
    "핸들을 아주 조금만 꺾고 빨리 달리면?": "What if you steer slightly at high speed?",
    "Kinematic 모델은 실제보다 87%나 더 돈다고 말한다. 마찰 한계보다 한참 아래인데도 그렇다. 앞뒤 타이어의 강성과 무게 배분 때문에 생기는 언더스티어이고, 속도의 제곱에 비례해 커진다.":
      "The Kinematic model predicts 87% more yaw rate than reality—even far below the friction limit. This is understeer caused by front/rear cornering stiffness and weight distribution, growing with the square of speed.",
    "느리게 달리면 Kinematic으로 충분한가?": "Is the Kinematic model enough at low speed?",
    "차이가 약 2%다. 주차나 골목길에서는 Kinematic 모델이면 충분하다는 뜻이다.":
      "The difference is only about 2%. That means the Kinematic model is accurate enough for parking or narrow alleys.",
    "눈길에서 핸들을 꺾으면?": "What happens when steering on snow?",
    "횡가속도가 μg(약 2.9 m/s²)에서 멈춘다. 앞 타이어가 힘 곡선의 평평한 곳에 닿아 핸들을 더 꺾어도 거의 돌지 않는다. 선형 타이어 모델은 이 한계를 전혀 모른다.":
      "Lateral acceleration saturates at μg (about 2.9 m/s²). The front tire hits the flat plateau of its force curve, so steering harder barely turns the car—a limit the linear tire model knows nothing about.",
  },
  zh: {
    "Dynamic Bicycle: 빠르게 달리면 왜 덜 도는가?": "Dynamic Bicycle：为什么开得越快转得越少？",
    "Kinematic 모델(회색)은 바퀴가 향하는 대로 차가 간다고 믿는다. 실제 타이어는 옆으로 미끄러져야 힘을 낸다. 속도와 조향각을 올려 두 차가 갈라지는 것을 보자.":
      "Kinematic 模型（灰色）假定车辆严格沿车轮指向行驶。真实轮胎必须产生侧滑才能输出侧向力。提高车速和转向角，观察两车轨迹如何分岔。",
    "조향각 <i>δ</i>": "转向角 <i>δ</i>",
    "마찰 계수 <i>μ</i>": "摩擦系数 <i>μ</i>",
    "같은 조향각으로 도는 두 차": "以相同转向角转弯的两辆车",
    "Kinematic 모델": "Kinematic 模型",
    "Dynamic 모델": "Dynamic 模型",
    "차의 방향과 지나온 길이 어긋난 만큼이 옆미끄러짐이다.": "车身朝向与实际行驶轨迹之间的夹角偏差就是侧滑。",
    "요 각속도": "横摆角速度",
    "Kinematic의 과대평가": "Kinematic 的高估量",
    "{0}초 뒤의 값으로 비교": "对比 {0} s 后的数值",
    "횡가속도": "横向加速度",
    "마찰 한계 μg = {0} m/s²": "摩擦极限 μg = {0} m/s²",
    "작은 조향각에서의 예측": "小转向角理论预测",
    "언더스티어 계수 {0} s²/m": "不足转向系数 {0} s²/m",
    "각속도 [°/s]": "角速度 [°/s]",
    "타이어가 내는 힘": "轮胎侧向力",
    "앞 타이어": "前轮",
    "뒤 타이어": "后轮",
    "선형 타이어 (앞)": "线性轮胎（前轮）",
    "점이 곡선의 평평한 곳에 닿으면 핸들을 더 꺾어도 힘이 늘지 않는다. 그 높이가 마찰 한계다.":
      "当圆点到达曲线的平坦段时，继续打方向盘也不会增加侧向力。该高度就是摩擦极限。",
    "미끄럼각 [°]": "侧偏角 [°]",
    "옆 방향 힘 [kN]": "侧向力 [kN]",
    "핸들을 아주 조금만 꺾고 빨리 달리면?": "小幅转向并高速行驶会怎样？",
    "Kinematic 모델은 실제보다 87%나 더 돈다고 말한다. 마찰 한계보다 한참 아래인데도 그렇다. 앞뒤 타이어의 강성과 무게 배분 때문에 생기는 언더스티어이고, 속도의 제곱에 비례해 커진다.":
      "Kinematic 模型预测的偏航率比实际高出 87%——即便远低于摩擦极限也是如此。这是由前后轮胎刚度与载荷分配引起的不足转向，其效应随车速的平方增长。",
    "느리게 달리면 Kinematic으로 충분한가?": "低速行驶时 Kinematic 模型足够吗？",
    "차이가 약 2%다. 주차나 골목길에서는 Kinematic 모델이면 충분하다는 뜻이다.":
      "差异仅约 2%。这意味着在泊车或窄巷低速行驶时，Kinematic 模型已经足够准确。",
    "눈길에서 핸들을 꺾으면?": "在雪地上打方向盘会怎样？",
    "횡가속도가 μg(약 2.9 m/s²)에서 멈춘다. 앞 타이어가 힘 곡선의 평평한 곳에 닿아 핸들을 더 꺾어도 거의 돌지 않는다. 선형 타이어 모델은 이 한계를 전혀 모른다.":
      "横向加速度在 μg（约 2.9 m/s²）处饱和。前轮触及轮胎力曲线的平坦段，继续打方向几乎不会增加转向——线性轮胎模型完全无法反映这一极限。",
  },
  ja: {
    "Dynamic Bicycle: 빠르게 달리면 왜 덜 도는가?": "Dynamic Bicycle：速く走るとなぜ曲がりにくくなるのか？",
    "Kinematic 모델(회색)은 바퀴가 향하는 대로 차가 간다고 믿는다. 실제 타이어는 옆으로 미끄러져야 힘을 낸다. 속도와 조향각을 올려 두 차가 갈라지는 것을 보자.":
      "Kinematic モデル（灰色）はタイヤの向いた通りに車が進むと仮定します。実際のタイヤは横滑りして初めて横力を生みます。速度と操舵角を上げて 2 台の軌跡が分かれる様子を見てみましょう。",
    "조향각 <i>δ</i>": "操舵角 <i>δ</i>",
    "마찰 계수 <i>μ</i>": "摩擦係数 <i>μ</i>",
    "같은 조향각으로 도는 두 차": "同じ操舵角で旋回する 2 台の車両",
    "Kinematic 모델": "Kinematic モデル",
    "Dynamic 모델": "Dynamic モデル",
    "차의 방향과 지나온 길이 어긋난 만큼이 옆미끄러짐이다.": "車の向きと実際の進行軌跡のずれが横滑りです。",
    "요 각속도": "ヨー角速度",
    "Kinematic의 과대평가": "Kinematic の過大評価",
    "{0}초 뒤의 값으로 비교": "{0} 秒後の値で比較",
    "횡가속도": "横加速度",
    "마찰 한계 μg = {0} m/s²": "摩擦限界 μg = {0} m/s²",
    "작은 조향각에서의 예측": "微小操舵角での予測",
    "언더스티어 계수 {0} s²/m": "アンダーステア勾配 {0} s²/m",
    "각속도 [°/s]": "角速度 [°/s]",
    "타이어가 내는 힘": "タイヤが発生する横力",
    "앞 타이어": "前輪",
    "뒤 타이어": "後輪",
    "선형 타이어 (앞)": "線形タイヤ（前輪）",
    "점이 곡선의 평평한 곳에 닿으면 핸들을 더 꺾어도 힘이 늘지 않는다. 그 높이가 마찰 한계다.":
      "点が曲線の平坦部に達すると、ハンドルをさらに切っても横力は増えません。その高さが摩擦限界です。",
    "미끄럼각 [°]": "スリップ角 [°]",
    "옆 방향 힘 [kN]": "横力 [kN]",
    "핸들을 아주 조금만 꺾고 빨리 달리면?": "ハンドルを少しだけ切って高速で走ると？",
    "Kinematic 모델은 실제보다 87%나 더 돈다고 말한다. 마찰 한계보다 한참 아래인데도 그렇다. 앞뒤 타이어의 강성과 무게 배분 때문에 생기는 언더스티어이고, 속도의 제곱에 비례해 커진다.":
      "Kinematic モデルは実際より 87% も多く旋回すると予測します。摩擦限界よりずっと下でも同様です。これは前後タイヤの剛性と重量配分によるアンダーステアであり、速度の 2 乗に比例して大きくなります。",
    "느리게 달리면 Kinematic으로 충분한가?": "低速走行なら Kinematic モデルで十分か？",
    "차이가 약 2%다. 주차나 골목길에서는 Kinematic 모델이면 충분하다는 뜻이다.":
      "差は約 2% です。駐車や路地裏などの低速域では Kinematic モデルで十分だということです。",
    "눈길에서 핸들을 꺾으면?": "雪道でハンドルを切ると？",
    "횡가속도가 μg(약 2.9 m/s²)에서 멈춘다. 앞 타이어가 힘 곡선의 평평한 곳에 닿아 핸들을 더 꺾어도 거의 돌지 않는다. 선형 타이어 모델은 이 한계를 전혀 모른다.":
      "横加速度が μg（約 2.9 m/s²）で頭打ちになります。前輪が横力曲線の平坦部に達し、さらに操舵してもほとんど曲がらなくなります。線形タイヤモデルはこの限界をまったく捉えられません。",
  },
});
