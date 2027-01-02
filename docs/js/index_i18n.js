// Landing page (docs/index.html) i18n for Autonomous Driving Lab viewers.
"use strict";

(() => {
  const main = document.querySelector("main");
  if (!main || typeof I18N === "undefined") return;
  main.prepend(I18N.bar());

  const PAGE = {
    en: {
      title: "Autonomous Driving Lab Viewer",
      lead: 'Explore autonomous driving algorithms by tweaking parameters interactively. Formulas and experiments live in the <a href="https://github.com/j0hoon/autonomous-driving-lab/blob/main/README.en.md">GitHub repo</a>.',
      chapters: {
        "기초": "Foundations",
        "차량 모델": "Vehicle Models",
        "제어": "Control",
        "경로 계획": "Path Planning",
        "상태 추정": "State Estimation",
        "강화학습": "Reinforcement Learning",
        "추적과 예측": "Tracking & Prediction",
        "통합": "Integration",
      },
      tiles: {
        "frenet/index.html": ["Frenet Frame", "What changes when you measure along the road? Drag the point inside a curve."],
        "least_squares_qp/index.html": ["Least Squares & QP", "Quadratic Programming. Why is clamping the unconstrained optimum wrong?"],
        "kinematic_bicycle/index.html": ["Kinematic Bicycle", "Where do large time steps fail? Watch a circle spiral out depending on the integrator."],
        "dynamic_bicycle/index.html": ["Dynamic Bicycle", "Why does a faster car turn less? Raise the speed to find the tire grip limit."],
        "pid/index.html": ["PID", "Proportional-Integral-Derivative. Why does the car oscillate without the derivative term?"],
        "pure_pursuit/index.html": ["Pure Pursuit", "How far ahead should you look? Find the boundary where oscillation begins."],
        "stanley/index.html": ["Stanley", "Why reference the front axle? Check whether error decay stays consistent across speeds."],
        "lqr/index.html": ["LQR", "Linear Quadratic Regulator. How do you avoid hand-tuning feedback gains?"],
        "mpc/index.html": ["MPC", "Model Predictive Control. What changes when the controller anticipates steering limits?"],
        "control_comparison/index.html": ["Controller Comparison", "Run all five controllers side by side under the exact same conditions."],
        "safety_filter/index.html": ["Safety Filter (CBF, RSS)", "Control Barrier Function / Responsibility-Sensitive Safety. Is a 1-second gap enough?"],
        "astar/index.html": ["A*", "Draw your own walls and see how much the heuristic shrinks the search."],
        "hybrid_astar/index.html": ["Hybrid A*", "Find only paths a car can actually drive. Rotate the start and goal headings."],
        "rrt_star/index.html": ["RRT & RRT*", "Rapidly-exploring Random Tree. Can random sampling really find a path?"],
        "frenet_lattice/index.html": ["Frenet Lattice", "Generate dozens of candidate trajectories each step. Drag obstacles to block the road."],
        "path_optimization/index.html": ["Path Optimization", "Pass an obstacle on the left or right? Compare all eight homotopy combinations."],
        "planning_comparison/index.html": ["Planner Comparison", "Is the shortest path the best? Drive a real vehicle model along each planned path."],
        "speed_planning/index.html": ["ST-Graph Speed Planning", "Station-Time graph. Go before the pedestrian or yield? Drag the shape to flip the decision."],
        "kalman_filter/index.html": ["Kalman Filter", "How much should you trust prediction vs. measurement? Feed intentionally wrong noise."],
        "ekf_ukf/index.html": ["EKF & UKF", "Extended / Unscented Kalman Filter. How do you handle curved nonlinear measurements?"],
        "particle_filter/index.html": ["Particle Filter", "What if you have no idea where you start? Scatter thousands of hypotheses and filter them."],
        "eskf/index.html": ["ESKF", "Error-State Kalman Filter. Can you still know where you are during a GPS outage?"],
        "learning/index.html?algo=dqn": ["DQN", "Deep Q-Network. Can a car drive using only 9 discrete steering angles?"],
        "learning/index.html?algo=ppo": ["PPO", "Proximal Policy Optimization. Scrub through training steps to watch the policy refine."],
        "learning/index.html?algo=sac": ["SAC", "Soft Actor-Critic. How much faster does it learn by reusing past experience?"],
        "imm/index.html": ["IMM", "Interacting Multiple Model. How quickly can you detect that another car started turning?"],
        "idm_mobil/index.html": ["IDM & MOBIL", "Intelligent Driver Model. Why do traffic jams form without accidents? Make drivers slightly sharper."],
        "full_stack/index.html": ["Full-Stack Driving", "Estimation, prediction, planning, and control wired together. Turn off one module and see what breaks."],
      },
    },
    zh: {
      title: "Autonomous Driving Lab 交互视图",
      lead: '通过实时调整参数直观理解自动驾驶算法。公式推导与实验见 <a href="https://github.com/j0hoon/autonomous-driving-lab/blob/main/README.zh.md">GitHub 仓库</a>。',
      chapters: {
        "기초": "基础",
        "차량 모델": "车辆模型",
        "제어": "控制",
        "경로 계획": "路径规划",
        "상태 추정": "状态估计",
        "강화학습": "强化学习",
        "추적과 예측": "跟踪与预测",
        "통합": "系统集成",
      },
      tiles: {
        "frenet/index.html": ["Frenet 坐标系", "沿道路度量会有什么不同？拖动点到弯道内侧试试。"],
        "least_squares_qp/index.html": ["最小二乘与 QP", "Quadratic Programming（二次规划）。为什么直接裁剪无约束最优解会出错？"],
        "kinematic_bicycle/index.html": ["Kinematic Bicycle", "步长变大时哪里会失真？观察不同积分法如何让圆变成螺旋。"],
        "dynamic_bicycle/index.html": ["Dynamic Bicycle", "车速越快为什么转向越弱？提高速度寻找轮胎抓地力极限。"],
        "pid/index.html": ["PID", "Proportional-Integral-Derivative（比例-积分-微分）。没有微分项为什么会振荡？"],
        "pure_pursuit/index.html": ["Pure Pursuit", "应该向前看多远？找出振荡开始的临界边界。"],
        "stanley/index.html": ["Stanley", "为什么以前轴为参考点？检验改变车速时误差收敛速度是否不变。"],
        "lqr/index.html": ["LQR", "Linear Quadratic Regulator（线性二次调节器）。如何免去手动调参？"],
        "mpc/index.html": ["MPC", "Model Predictive Control（模型预测控制）。提前考虑转向限幅会带来什么改变？"],
        "control_comparison/index.html": ["控制器对比", "让五种控制器在完全相同的条件下同场竞技。"],
        "safety_filter/index.html": ["安全滤波器 (CBF, RSS)", "Control Barrier Function / Responsibility-Sensitive Safety。仅保持 1 秒车距就安全吗？"],
        "astar/index.html": ["A*", "亲手画墙，观察启发式估计能减少多少搜索量。"],
        "hybrid_astar/index.html": ["Hybrid A*", "只寻找车辆实际可行驶的路径。旋转起点与终点的航向角试试。"],
        "rrt_star/index.html": ["RRT 与 RRT*", "Rapidly-exploring Random Tree（快速探索随机树）。随机撒点真能找到路径吗？"],
        "frenet_lattice/index.html": ["Frenet Lattice", "每一步生成数十条候选轨迹。拖动障碍物挡住去路试试。"],
        "path_optimization/index.html": ["路径优化", "从障碍物左侧还是右侧绕行更好？对比八种拓扑组合。"],
        "planning_comparison/index.html": ["规划器对比", "最短路径就是最好的吗？用真实车辆模型跑一遍各条规划路径。"],
        "speed_planning/index.html": ["ST 图速度规划", "Station-Time 里程-时间图。抢在行人前通过还是礼让？拖动色块翻转决策。"],
        "kalman_filter/index.html": ["Kalman Filter", "预测和观测各应相信多少？故意输入错误的噪声参数看看。"],
        "ekf_ukf/index.html": ["EKF 与 UKF", "Extended / Unscented Kalman Filter（扩展/无迹卡尔曼滤波）。如何处理非线性弯曲观测？"],
        "particle_filter/index.html": ["Particle Filter", "完全不知道初始位置怎么办？撒出数万个假设并逐步筛选。"],
        "eskf/index.html": ["ESKF", "Error-State Kalman Filter（误差状态卡尔曼滤波）。GPS 中断时还能知道自己在哪吗？"],
        "learning/index.html?algo=dqn": ["DQN", "Deep Q-Network。仅靠 9 个离散转向角能开好车吗？"],
        "learning/index.html?algo=ppo": ["PPO", "Proximal Policy Optimization。拖动训练步数观察策略逐步收敛。"],
        "learning/index.html?algo=sac": ["SAC", "Soft Actor-Critic。复用历史经验能让学习快多少？"],
        "imm/index.html": ["IMM", "Interacting Multiple Model（交互多模型）。多快能察觉前车开始转弯？"],
        "idm_mobil/index.html": ["IDM 与 MOBIL", "Intelligent Driver Model（智能驾驶员模型）。没有事故为什么也会堵车？调高驾驶员灵敏度试试。"],
        "full_stack/index.html": ["全栈集成驾驶", "将估计、预测、规划与控制串联运行。关掉任意模块看看系统如何崩溃。"],
      },
    },
    ja: {
      title: "Autonomous Driving Lab ビューア",
      lead: 'パラメータを直接動かして自動運転アルゴリズムを体験するページです。数式と実験は <a href="https://github.com/j0hoon/autonomous-driving-lab/blob/main/README.ja.md">GitHub リポジトリ</a> にあります。',
      chapters: {
        "기초": "基礎",
        "차량 모델": "車両モデル",
        "제어": "制御",
        "경로 계획": "経路計画",
        "상태 추정": "状態推定",
        "강화학습": "強化学習",
        "추적과 예측": "追跡と予測",
        "통합": "統合",
      },
      tiles: {
        "frenet/index.html": ["Frenet 座標系", "道路に沿って測ると何が変わるか？点をドラッグしてカーブ内側へ動かします。"],
        "least_squares_qp/index.html": ["最小二乗法と QP", "Quadratic Programming（二次計画法）。最適解を範囲で切り落とすとなぜ間違うのか？"],
        "kinematic_bicycle/index.html": ["Kinematic Bicycle", "時間刻みが大きいとどこがずれるか？積分法によって円が螺旋になります。"],
        "dynamic_bicycle/index.html": ["Dynamic Bicycle", "速く走るとなぜ曲がりにくくなるか？速度を上げてタイヤの限界を探ります。"],
        "pid/index.html": ["PID", "Proportional-Integral-Derivative（比例・積分・微分）。微分項がないとなぜ振動するのか？"],
        "pure_pursuit/index.html": ["Pure Pursuit", "どれだけ先を見るべきか？振動が始まる境界を探します。"],
        "stanley/index.html": ["Stanley", "なぜ前輪を基準にするのか？速度を変えても誤差の収束が保たれるか確かめます。"],
        "lqr/index.html": ["LQR", "Linear Quadratic Regulator（線形二次レギュレータ）。ゲインを手調整しない方法は？"],
        "mpc/index.html": ["MPC", "Model Predictive Control（モデル予測制御）。操舵限界を先読みすると何が変わるか？"],
        "control_comparison/index.html": ["制御器の比較", "5 つの制御器を同じ条件で同時に走らせます。"],
        "safety_filter/index.html": ["セーフティフィルタ (CBF, RSS)", "Control Barrier Function / Responsibility-Sensitive Safety。1 秒車間だけで安全か？"],
        "astar/index.html": ["A*", "壁を自分で描き、ヒューリスティックが探索をどれだけ減らすか見ます。"],
        "hybrid_astar/index.html": ["Hybrid A*", "車が実際に走れる道だけを探します。開始と目標の向きを回してみてください。"],
        "rrt_star/index.html": ["RRT と RRT*", "Rapidly-exploring Random Tree。ランダムに点を打つだけで道が見つかるのか？"],
        "frenet_lattice/index.html": ["Frenet Lattice", "毎ステップ数十本の軌道候補を生成します。障害物をドラッグして道を塞ぎます。"],
        "path_optimization/index.html": ["経路最適化", "障害物の左と右、どちらが良いか？8 通りの組み合わせを比較します。"],
        "planning_comparison/index.html": ["プランナー比較", "短い道が良い道か？計画した経路を実際の車両モデルで走らせます。"],
        "speed_planning/index.html": ["ST グラフ速度計画", "Station-Time グラフ。歩行者より先に行くか譲るか？図形をドラッグして判断を反転させます。"],
        "kalman_filter/index.html": ["Kalman Filter", "予測と観測をどれだけ信じるか？わざと誤ったノイズを与えてみます。"],
        "ekf_ukf/index.html": ["EKF と UKF", "Extended / Unscented Kalman Filter（拡張・無香カルマンフィルタ）。非線形観測をどう扱うか？"],
        "particle_filter/index.html": ["Particle Filter", "初期位置が全く分からないときは？数万の仮説を撒いて絞り込みます。"],
        "eskf/index.html": ["ESKF", "Error-State Kalman Filter（誤差状態カルマンフィルタ）。GPS が途切れても位置が分かるか？"],
        "learning/index.html?algo=dqn": ["DQN", "Deep Q-Network。9 通りの操舵角だけで運転できるのか？"],
        "learning/index.html?algo=ppo": ["PPO", "Proximal Policy Optimization。学習ステップを動かして方策が洗練される過程を見ます。"],
        "learning/index.html?algo=sac": ["SAC", "Soft Actor-Critic。過去の経験を再利用するとどれだけ速く学ぶか？"],
        "imm/index.html": ["IMM", "Interacting Multiple Model（相互作用多重モデル）。他車が曲がり始めたことをどれだけ速く察知できるか？"],
        "idm_mobil/index.html": ["IDM と MOBIL", "Intelligent Driver Model。事故もないのになぜ渋滞が起きるのか？運転手を少し機敏に変えてみます。"],
        "full_stack/index.html": ["統合走行", "推定・予測・計画・制御をすべてつないだ車が走ります。部品を 1 つ切ると何が崩れるか？"],
      },
    },
  };

  const tr = PAGE[I18N.lang];
  for (const tile of main.querySelectorAll("a.tile")) {
    const rawHref = tile.getAttribute("href");
    if (tr && tr.tiles[rawHref]) {
      const [name, desc] = tr.tiles[rawHref];
      const b = tile.querySelector("b");
      const span = tile.querySelector("span");
      if (b) b.textContent = name;
      if (span) span.textContent = desc;
    }
    tile.setAttribute("href", I18N.link(rawHref));
  }

  if (tr) {
    document.title = tr.title;
    const h1 = main.querySelector("h1");
    if (h1) h1.textContent = tr.title;
    const lead = main.querySelector("p.lead");
    if (lead) lead.innerHTML = tr.lead;
    for (const h2 of main.querySelectorAll("h2.chapter")) {
      const key = h2.textContent.trim();
      if (tr.chapters[key]) h2.textContent = tr.chapters[key];
    }
  }
})();
