// Client-side i18n helper for Autonomous Driving Lab viewers (works on file:// and GitHub Pages).
"use strict";

const I18N = (() => {
  const LANGS = [
    { code: "en", label: "English", color: "#2563eb" },
    { code: "ko", label: "한국어", color: "#16a34a" },
    { code: "zh", label: "中文", color: "#dc2626" },
    { code: "ja", label: "日本語", color: "#f97316" },
  ];
  const VALID = new Set(LANGS.map((l) => l.code));
  const STORAGE_KEY = "adlab_lang";

  function detectLang() {
    try {
      const q = new URLSearchParams(location.search).get("lang");
      if (q && VALID.has(q)) {
        try { localStorage.setItem(STORAGE_KEY, q); } catch {}
        return q;
      }
    } catch {}
    try {
      const saved = localStorage.getItem(STORAGE_KEY);
      if (saved && VALID.has(saved)) return saved;
    } catch {}
    return "ko";
  }

  const lang = detectLang();
  if (typeof document !== "undefined") {
    document.documentElement.lang = lang === "zh" ? "zh-CN" : lang;
  }

  const dict = {
    en: {
      // ui.js shared controls & labels
      "재생": "Play",
      "멈춤": "Pause",
      "시간": "Time",
      "한 걸음": "Step",
      "처음으로": "Reset",
      "새 잡음으로 다시": "New noise seed",
      "이 조건으로 시작": "Try this setting",
      "무엇을 볼까": "What to look for",
      "뷰어 목록": "All viewers",
      "수식과 실험 문서": "Math & experiments",
      "조작 화면": "Interactive canvas",
      "지금 이 순간의 계산": "Calculation at this instant",
      "해 보기": "Try it yourself",
      "시간 [s]": "Time [s]",
      "그래프를 가리키면 값이 보이고, 누르면 그 시각으로 이동한다.": "Hover to inspect values; click to jump to that time.",
      "계산은 모두 브라우저에서 한다. Python 코드를 JavaScript로 옮겼고, 결과가 같은지 <a href=\"{0}/tests\">자동으로 검사</a>한다. {1}":
        "All computations run in your browser. The Python code is ported to JavaScript and <a href=\"{0}/tests\">automatically verified</a> to match. {1}",
      // tracking.js shared strings
      "도로": "Road",
      "차선 변경": "Lane change",
      "S자 도로": "S-curve",
      "직선 도로": "Straight",
      "일정한 커브": "Constant arc",
      "속도 <i>v</i>": "Speed <i>v</i>",
      "조향 지연 <i>τ</i>": "Steering lag <i>τ</i>",
      "처음 횡오차": "Initial lateral offset",
      "횡오차": "Lateral error",
      "횡오차 [m] (왼쪽이 +)": "Lateral error [m] (+ left)",
      "횡오차 [m]": "Lateral error [m]",
      "조향각": "Steering angle",
      "각도 [°]": "Angle [°]",
      "실제 조향각": "Actual steering",
      "명령": "Command",
      "명령 [°]": "Cmd [°]",
      "조향각 [°]": "Steer [°]",
      "횡오차 RMS": "Lateral error RMS",
      "횡오차 최대": "Max lateral error",
      "전체 주행": "Full run",
      "조향 속도 RMS": "Steering rate RMS",
      "작을수록 부드럽다": "Lower is smoother",
      "안정성 (식의 예측)": "Stability (theory)",
      "✓ 안정": "✓ Stable",
      "✕ 불안정": "✕ Unstable",
      "제어 주기까지 넣은 경계": "Boundary incl. control step",
      "Python 실험값": "Python measured",
      "경로를 따라가는 차량": "Vehicle following reference path",
      "기준 경로": "Reference path",
      "지나온 길": "Driven path",
    },
    zh: {
      "재생": "播放",
      "멈춤": "暂停",
      "시간": "时间",
      "한 걸음": "单步",
      "처음으로": "重置",
      "새 잡음으로 다시": "更换噪声重试",
      "이 조건으로 시작": "按此条件开始",
      "무엇을 볼까": "观察要点",
      "뷰어 목록": "视图列表",
      "수식과 실험 문서": "公式与实验文档",
      "조작 화면": "交互画面",
      "지금 이 순간의 계산": "当前时刻的计算",
      "해 보기": "动手试试",
      "시간 [s]": "时间 [s]",
      "그래프를 가리키면 값이 보이고, 누르면 그 시각으로 이동한다.": "悬停可查看数值，点击可跳转到对应时刻。",
      "계산은 모두 브라우저에서 한다. Python 코드를 JavaScript로 옮겼고, 결과가 같은지 <a href=\"{0}/tests\">자동으로 검사</a>한다. {1}":
        "所有计算均在浏览器中完成。Python 代码已移植到 JavaScript，并通过<a href=\"{0}/tests\">自动测试</a>验证结果一致。{1}",
      "도로": "道路",
      "차선 변경": "变道",
      "S자 도로": "S 形道路",
      "직선 도로": "直道",
      "일정한 커브": "定曲率弯道",
      "속도 <i>v</i>": "速度 <i>v</i>",
      "조향 지연 <i>τ</i>": "转向延迟 <i>τ</i>",
      "처음 횡오차": "初始横向误差",
      "횡오차": "横向误差",
      "횡오차 [m] (왼쪽이 +)": "横向误差 [m]（左为 +）",
      "횡오차 [m]": "横向误差 [m]",
      "조향각": "转向角",
      "각도 [°]": "角度 [°]",
      "실제 조향각": "实际转向角",
      "명령": "指令",
      "명령 [°]": "指令 [°]",
      "조향각 [°]": "转向角 [°]",
      "횡오차 RMS": "横向误差 RMS",
      "횡오차 최대": "最大横向误差",
      "전체 주행": "全程行驶",
      "조향 속도 RMS": "转向速率 RMS",
      "작을수록 부드럽다": "越小越平顺",
      "안정성 (식의 예측)": "稳定性（理论预测）",
      "✓ 안정": "✓ 稳定",
      "✕ 불안정": "✕ 不稳定",
      "제어 주기까지 넣은 경계": "含控制周期的边界",
      "Python 실험값": "Python 实验值",
      "경로를 따라가는 차량": "沿参考路径行驶的车辆",
      "기준 경로": "参考路径",
      "지나온 길": "已行驶轨迹",
    },
    ja: {
      "재생": "再生",
      "멈춤": "一時停止",
      "시간": "時間",
      "한 걸음": "1 ステップ",
      "처음으로": "最初へ",
      "새 잡음으로 다시": "新しいノイズで再実行",
      "이 조건으로 시작": "この条件で試す",
      "무엇을 볼까": "注目ポイント",
      "뷰어 목록": "ビューア一覧",
      "수식과 실험 문서": "数式と実験ドキュメント",
      "조작 화면": "操作画面",
      "지금 이 순간의 계산": "この瞬間の計算",
      "해 보기": "試してみよう",
      "시간 [s]": "時間 [s]",
      "그래프를 가리키면 값이 보이고, 누르면 그 시각으로 이동한다.": "グラフにカーソルを合わせると値が表示され、クリックでその時刻へ移動します。",
      "계산은 모두 브라우저에서 한다. Python 코드를 JavaScript로 옮겼고, 결과가 같은지 <a href=\"{0}/tests\">자동으로 검사</a>한다. {1}":
        "計算はすべてブラウザ上で行われます。Python コードを JavaScript に移植し、一致することを<a href=\"{0}/tests\">自動テスト</a>で確認しています。{1}",
      "도로": "道路",
      "차선 변경": "車線変更",
      "S자 도로": "S 字道路",
      "직선 도로": "直線道路",
      "일정한 커브": "一定カーブ",
      "속도 <i>v</i>": "速度 <i>v</i>",
      "조향 지연 <i>τ</i>": "操舵遅れ <i>τ</i>",
      "처음 횡오차": "初期横誤差",
      "횡오차": "横誤差",
      "횡오차 [m] (왼쪽이 +)": "横誤差 [m]（左が +）",
      "횡오차 [m]": "横誤差 [m]",
      "조향각": "操舵角",
      "각도 [°]": "角度 [°]",
      "실제 조향각": "実際の操舵角",
      "명령": "指令",
      "명령 [°]": "指令 [°]",
      "조향각 [°]": "操舵角 [°]",
      "횡오차 RMS": "横誤差 RMS",
      "횡오차 최대": "最大横誤差",
      "전체 주행": "全走行",
      "조향 속도 RMS": "操舵角速度 RMS",
      "작을수록 부드럽다": "小さいほど滑らか",
      "안정성 (식의 예측)": "安定性（理論予測）",
      "✓ 안정": "✓ 安定",
      "✕ 불안정": "✕ 不安定",
      "제어 주기까지 넣은 경계": "制御周期を含む境界",
      "Python 실험값": "Python 実験値",
      "경로를 따라가는 차량": "基準経路を追従する車両",
      "기준 경로": "基準経路",
      "지나온 길": "走行軌跡",
    },
  };

  const namesByLang = {
    en: {
      "A*": "A-star, named with a star denoting optimality",
      "Hybrid A*": "Combines grid search (A*) with continuous vehicle motion",
      "CARLA": "Car Learning to Act, autonomous driving simulator",
      "CBF": "Control Barrier Function",
      "DARE": "Discrete Algebraic Riccati Equation",
      "DARPA": "Defense Advanced Research Projects Agency",
      "DQN": "Deep Q-Network, neural network estimating action values Q",
      "EKF": "Extended Kalman Filter",
      "ESKF": "Error-State Kalman Filter",
      "Frenet": "Named after mathematician Jean Frédéric Frenet, who defined curve-following coordinates",
      "GNSS": "Global Navigation Satellite System",
      "GPS": "Global Positioning System",
      "IDM": "Intelligent Driver Model",
      "IMM": "Interacting Multiple Model",
      "IMU": "Inertial Measurement Unit",
      "Kalman Filter": "Named after Rudolf E. Kálmán",
      "KKT": "Karush-Kuhn-Tucker optimality conditions for constrained optimization",
      "Lattice": "Regularly spaced grid of candidate trajectories",
      "LiDAR": "Light Detection and Ranging",
      "LQR": "Linear Quadratic Regulator",
      "MOBIL": "Minimizing Overall Braking Induced by Lane changes",
      "MPC": "Model Predictive Control",
      "NEES": "Normalized Estimation Error Squared",
      "NIS": "Normalized Innovation Squared",
      "OSQP": "Operator Splitting Quadratic Program solver",
      "Particle Filter": "Each particle represents one state hypothesis",
      "PID": "Proportional-Integral-Derivative",
      "PPO": "Proximal Policy Optimization",
      "Pure Pursuit": "Geometric controller chasing a lookahead target point",
      "QP": "Quadratic Programming",
      "QR": "Factorization of a matrix into orthogonal Q and upper-triangular R",
      "RK4": "4th-order Runge-Kutta numerical integration",
      "RL": "Reinforcement Learning",
      "RMS": "Root Mean Square",
      "RMSE": "Root Mean Square Error",
      "RRT": "Rapidly-exploring Random Tree",
      "RSS": "Responsibility-Sensitive Safety",
      "SAC": "Soft Actor-Critic",
      "SLAM": "Simultaneous Localization and Mapping",
      "ST": "Station-Time, distance along path vs. time",
      "Stanley": "Stanford University's 2005 DARPA Grand Challenge winning vehicle",
      "UKF": "Unscented Kalman Filter",
    },
    zh: {
      "A*": "A 星算法，星号表示最优性",
      "Hybrid A*": "将网格搜索 (A*) 与连续车辆运动结合的算法",
      "CARLA": "Car Learning to Act，自动驾驶仿真器",
      "CBF": "Control Barrier Function，控制障碍函数",
      "DARE": "Discrete Algebraic Riccati Equation，离散代数黎卡提方程",
      "DARPA": "Defense Advanced Research Projects Agency，美国国防高级研究计划局",
      "DQN": "Deep Q-Network，估计动作价值 Q 的深度神经网络",
      "EKF": "Extended Kalman Filter，扩展卡尔曼滤波",
      "ESKF": "Error-State Kalman Filter，误差状态卡尔曼滤波",
      "Frenet": "以提出曲线坐标系的数学家 Jean Frédéric Frenet 命名",
      "GNSS": "Global Navigation Satellite System，全球导航卫星系统",
      "GPS": "Global Positioning System，全球定位系统",
      "IDM": "Intelligent Driver Model，智能驾驶员模型",
      "IMM": "Interacting Multiple Model，交互多模型",
      "IMU": "Inertial Measurement Unit，惯性测量单元",
      "Kalman Filter": "卡尔曼滤波，以提出者 Rudolf E. Kálmán 命名",
      "KKT": "Karush-Kuhn-Tucker，约束优化最优性条件",
      "Lattice": "网格，指规则排列的候选轨迹集合",
      "LiDAR": "Light Detection and Ranging，激光雷达",
      "LQR": "Linear Quadratic Regulator，线性二次调节器",
      "MOBIL": "Minimizing Overall Braking Induced by Lane changes，最小化换道引起的整体制动",
      "MPC": "Model Predictive Control，模型预测控制",
      "NEES": "Normalized Estimation Error Squared，归一化估计误差平方",
      "NIS": "Normalized Innovation Squared，归一化新息平方",
      "OSQP": "Operator Splitting Quadratic Program，求解 QP 的开源库",
      "Particle Filter": "粒子滤波，每个粒子代表一种可能的状态假设",
      "PID": "Proportional-Integral-Derivative，比例-积分-微分",
      "PPO": "Proximal Policy Optimization，近端策略优化",
      "Pure Pursuit": "纯追踪，追随前方预瞄目标点的几何控制方法",
      "QP": "Quadratic Programming，二次规划",
      "QR": "将矩阵分解为正交矩阵 Q 与上三角矩阵 R 的分解",
      "RK4": "四阶 Runge-Kutta 数值积分法",
      "RL": "Reinforcement Learning，强化学习",
      "RMS": "Root Mean Square，均方根",
      "RMSE": "Root Mean Square Error，均方根误差",
      "RRT": "Rapidly-exploring Random Tree，快速探索随机树",
      "RSS": "Responsibility-Sensitive Safety，责任敏感安全",
      "SAC": "Soft Actor-Critic，柔性演员-评论家算法",
      "SLAM": "Simultaneous Localization and Mapping，同步定位与建图",
      "ST": "Station-Time，沿路径里程与时间",
      "Stanley": "2005 年 DARPA 无人车挑战赛冠军斯坦福大学车辆名称",
      "UKF": "Unscented Kalman Filter，无迹卡尔曼滤波",
    },
    ja: {
      "A*": "エースター。最適性を示す星印を付けた探索アルゴリズム",
      "Hybrid A*": "グリッド探索 (A*) と連続的な車両運動を組み合わせた手法",
      "CARLA": "Car Learning to Act、自動運転シミュレータ",
      "CBF": "Control Barrier Function、制御バリア関数",
      "DARE": "Discrete Algebraic Riccati Equation、離散代数リッカチ方程式",
      "DARPA": "Defense Advanced Research Projects Agency、米国防高等研究計画局",
      "DQN": "Deep Q-Network、行動価値 Q を推定する深層ニューラルネット",
      "EKF": "Extended Kalman Filter、拡張カルマンフィルタ",
      "ESKF": "Error-State Kalman Filter、誤差状態カルマンフィルタ",
      "Frenet": "曲線に沿う座標系を定義した数学者 Jean Frédéric Frenet に由来",
      "GNSS": "Global Navigation Satellite System、全球測位衛星システム",
      "GPS": "Global Positioning System、衛星測位システム",
      "IDM": "Intelligent Driver Model、知的ドライバーモデル",
      "IMM": "Interacting Multiple Model、相互作用多重モデル",
      "IMU": "Inertial Measurement Unit、慣性計測装置",
      "Kalman Filter": "カルマンフィルタ。考案者 Rudolf E. Kálmán に由来",
      "KKT": "Karush-Kuhn-Tucker、制約付き最適化の最適性条件",
      "Lattice": "格子。規則的に並べた軌道候補群を指す",
      "LiDAR": "Light Detection and Ranging、レーザー測距センサ",
      "LQR": "Linear Quadratic Regulator、線形二次レギュレータ",
      "MOBIL": "Minimizing Overall Braking Induced by Lane changes、車線変更による全体減速の最小化",
      "MPC": "Model Predictive Control、モデル予測制御",
      "NEES": "Normalized Estimation Error Squared、正規化推定誤差二乗",
      "NIS": "Normalized Innovation Squared、正規化イノベーション二乗",
      "OSQP": "Operator Splitting Quadratic Program、QP を解く公開ソルバ",
      "Particle Filter": "パーティクルフィルタ。各粒子が 1 つの状態仮説を表す",
      "PID": "Proportional-Integral-Derivative、比例・積分・微分",
      "PPO": "Proximal Policy Optimization、近接方策最適化",
      "Pure Pursuit": "純粋追従。前方の目標点を追う幾何学的制御法",
      "QP": "Quadratic Programming、二次計画法",
      "QR": "行列を直交行列 Q と上三角行列 R の積に分ける分解",
      "RK4": "4 次 Runge-Kutta 数値積分法",
      "RL": "Reinforcement Learning、強化学習",
      "RMS": "Root Mean Square、二乗平均平方根",
      "RMSE": "Root Mean Square Error、二乗平均平方根誤差",
      "RRT": "Rapidly-exploring Random Tree、高速探索ランダム木",
      "RSS": "Responsibility-Sensitive Safety、責任感応型安全モデル",
      "SAC": "Soft Actor-Critic、エントロピー正則化付きアクター・クリティック",
      "SLAM": "Simultaneous Localization and Mapping、自己位置推定と地図作成の同時実行",
      "ST": "Station-Time、経路に沿った距離と時間",
      "Stanley": "2005 年 DARPA グランドチャレンジ優勝のスタンフォード大学車両名",
      "UKF": "Unscented Kalman Filter、無香カルマンフィルタ",
    },
  };

  function register(extra) {
    if (!extra) return;
    for (const code of ["en", "zh", "ja"]) {
      if (extra[code]) Object.assign(dict[code], extra[code]);
    }
  }

  function t(str, ...args) {
    const template = lang === "ko" ? str : (dict[lang] && str in dict[lang] ? dict[lang][str] : str);
    if (!args.length) return template;
    return template.replace(/\{(\d+)\}/g, (_, i) => (args[Number(i)] !== undefined ? args[Number(i)] : `{${i}}`));
  }

  function names() {
    if (lang === "ko") return typeof NAMES !== "undefined" ? NAMES : {};
    return namesByLang[lang] || (typeof NAMES !== "undefined" ? NAMES : {});
  }

  function readmeName() {
    return lang === "ko" ? "README.md" : `README.${lang}.md`;
  }

  function link(href) {
    if (lang === "ko" || !href || href.startsWith("http") || href.startsWith("#")) return href;
    const [base, hash] = href.split("#");
    const [path, query] = base.split("?");
    const params = new URLSearchParams(query || "");
    params.set("lang", lang);
    return `${path}?${params.toString()}${hash ? `#${hash}` : ""}`;
  }

  function switchLang(next) {
    if (!VALID.has(next) || next === lang) return;
    try { localStorage.setItem(STORAGE_KEY, next); } catch {}
    const params = new URLSearchParams(location.search);
    if (next === "ko") params.delete("lang");
    else params.set("lang", next);
    const qs = params.toString();
    location.href = `${location.pathname}${qs ? `?${qs}` : ""}${location.hash}`;
  }

  function bar() {
    const nav = document.createElement("nav");
    nav.className = "lang-bar";
    nav.setAttribute("aria-label", "Language");
    for (const { code, label, color } of LANGS) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "lang-btn";
      btn.textContent = label;
      btn.style.background = color;
      btn.setAttribute("aria-pressed", String(code === lang));
      btn.addEventListener("click", () => switchLang(code));
      nav.append(btn);
    }
    return nav;
  }

  return { lang, LANGS, register, t, names, readmeName, link, switchLang, bar };
})();
