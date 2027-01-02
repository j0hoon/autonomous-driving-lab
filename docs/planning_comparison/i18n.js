"use strict";

I18N.register({
  en: {
    "플래너 비교: 짧은 길이 좋은 길인가?": "Planner Comparison: Is a Shorter Path Better?",
    "플래너가 그린 선(점선)을 실제 차가 따라가면(실선) 어떻게 되는가? 짧아도 꺾인 길은 차가 따라가지 못하고, 벗어난 만큼 벽에 가까워진다.":
      "What happens when a real vehicle (solid) follows the planned line (dashed)? A path with sharp corners may be short, but the vehicle cannot track it—and the deviation brings it closer to the walls.",
    "장소": "Environment",
    "두 벽이 있는 공간": "Space with two walls",
    "장애물이 있는 도로": "Road with obstacles",
    "따라가는 제어기": "Tracking controller",
    "속도": "Speed",
    "전방 주시 거리": "Lookahead distance",
    "플래너마다 다른 경로와 그 경로를 따라간 차": "Paths from different planners and the vehicles following them",
    "점선은 계획, 실선은 실제로 달린 길": "Dashed: planned, solid: actual driven path",
    "✕ 충돌": "✕ Collision",
    "✓ 통과": "✓ Pass",
    "길이 {0} m, 최대 횡오차 {1} m, 최소 여유 {2} m": "Length {0} m, max lateral error {1} m, min clearance {2} m",
    "계획에서 벗어난 거리 [m]": "Deviation from plan [m]",
    "계획한 경로의 곡률": "Curvature of planned path",
    "차가 돌 수 있는 한계 (±0.214)": "Vehicle turning limit (±0.214)",
    "한계를 넘는 뾰족한 봉우리에서는 어떤 제어기도 경로를 그대로 따라갈 수 없다.":
      "At sharp spikes exceeding the limit, no controller can follow the path as drawn.",
    "경로를 따라 잰 거리 [m]": "Distance along path [m]",
    "곡률 [1/m]": "Curvature [1/m]",
    "A*의 경로를 그대로 따라가면?": "What happens when following the A* path?",
    "꺾이는 곳에서 최대 1.9 m를 벗어나 차체가 벽에 닿는다(여유가 0보다 작다). A*는 벽을 2 m 부풀려 계획했는데도 그렇다. Hybrid A*는 처음부터 차가 돌 수 있는 커브만 쓰므로 0.3 m 안에서 따라간다.":
      "At sharp corners, the vehicle deviates up to 1.9 m and hits the wall (clearance below 0)—even though A* inflated walls by 2 m. Hybrid A* only uses curves the vehicle can actually turn, keeping error within 0.3 m.",
    "제어기를 LQR로 바꾸면 나아지는가?": "Does switching the controller to LQR help?",
    "오히려 나빠진다. LQR은 경로의 곡률을 그대로 피드포워드로 쓰는데, 꺾인 곳의 곡률은 아주 크고 짧다. 제어기가 좋아도 경로가 나쁘면 소용없다.":
      "It actually gets worse. LQR feeds the path curvature directly as feedforward, and the curvature at sharp corners is huge and brief. A better controller cannot fix a bad path.",
    "도로에서는 어떤가?": "How do they perform on the road?",
    "Lattice와 QP 모두 곡률이 한계보다 훨씬 작은 경로를 만들어 10 m/s에서도 잘 따라간다. 도로라는 기준선이 있으면 처음부터 매끄러운 모양만 고를 수 있다.":
      "Both Lattice and QP generate paths with curvature well below the limit, tracking smoothly even at 10 m/s. With a road centerline as reference, planners can select smooth shapes from the start.",
    "RRT*는 난수가 Python과 달라 문서의 수치와 조금 다르다.":
      "RRT* uses different random numbers than Python, so values differ slightly from the document.",
  },
  zh: {
    "플래너 비교: 짧은 길이 좋은 길인가?": "规划器对比：路径越短越好吗？",
    "플래너가 그린 선(점선)을 실제 차가 따라가면(실선) 어떻게 되는가? 짧아도 꺾인 길은 차가 따라가지 못하고, 벗어난 만큼 벽에 가까워진다.":
      "当实际车辆（实线）沿规划器画出的路径（虚线）行驶时会发生什么？即使路程更短，带急折的路径车辆也无法跟上，偏离的幅度就会让车身更贴近墙壁。",
    "장소": "场景",
    "두 벽이 있는 공간": "双墙空间",
    "장애물이 있는 도로": "有障碍物的道路",
    "따라가는 제어기": "跟踪控制器",
    "속도": "速度",
    "전방 주시 거리": "前瞻距离",
    "플래너마다 다른 경로와 그 경로를 따라간 차": "各规划器生成的路径及沿路径行驶的车辆",
    "점선은 계획, 실선은 실제로 달린 길": "虚线为规划路径，实线为实际行驶轨迹",
    "✕ 충돌": "✕ 碰撞",
    "✓ 통과": "✓ 通过",
    "길이 {0} m, 최대 횡오차 {1} m, 최소 여유 {2} m": "长度 {0} m，最大横向误差 {1} m，最小余量 {2} m",
    "계획에서 벗어난 거리 [m]": "偏离规划路径的距离 [m]",
    "계획한 경로의 곡률": "规划路径的曲率",
    "차가 돌 수 있는 한계 (±0.214)": "车辆转向极限 (±0.214)",
    "한계를 넘는 뾰족한 봉우리에서는 어떤 제어기도 경로를 그대로 따라갈 수 없다.":
      "在超过极限的尖峰处，任何控制器都无法严格沿着路径行驶。",
    "경로를 따라 잰 거리 [m]": "沿路径行驶距离 [m]",
    "곡률 [1/m]": "曲率 [1/m]",
    "A*의 경로를 그대로 따라가면?": "直接跟踪 A* 的路径会怎样？",
    "꺾이는 곳에서 최대 1.9 m를 벗어나 차체가 벽에 닿는다(여유가 0보다 작다). A*는 벽을 2 m 부풀려 계획했는데도 그렇다. Hybrid A*는 처음부터 차가 돌 수 있는 커브만 쓰므로 0.3 m 안에서 따라간다.":
      "在急折处会偏离多达 1.9 m，车身撞上墙壁（余量小于 0）——即便 A* 已将墙壁向外膨胀了 2 m 也是如此。Hybrid A* 从一开始就只使用车辆能够转弯的曲率，因此可将跟踪误差控制在 0.3 m 以内。",
    "제어기를 LQR로 바꾸면 나아지는가?": "把控制器换成 LQR 会改善吗？",
    "오히려 나빠진다. LQR은 경로의 곡률을 그대로 피드포워드로 쓰는데, 꺾인 곳의 곡률은 아주 크고 짧다. 제어기가 좋아도 경로가 나쁘면 소용없다.":
      "反而会更差。LQR 直接将路径曲率用作前馈，而急折处的曲率极大且持续极短。即使控制器再优秀，路径不好也无济于事。",
    "도로에서는 어떤가?": "在道路场景下表现如何？",
    "Lattice와 QP 모두 곡률이 한계보다 훨씬 작은 경로를 만들어 10 m/s에서도 잘 따라간다. 도로라는 기준선이 있으면 처음부터 매끄러운 모양만 고를 수 있다.":
      "Lattice 和 QP 生成的路径曲率都远低于极限，即使在 10 m/s 下也能很好地跟踪。有了道路中心线作为参考，从一开始就可以只选取平顺的形状。",
    "RRT*는 난수가 Python과 달라 문서의 수치와 조금 다르다.":
      "RRT* 的随机数与 Python 不同，因此数值与文档略有差异。",
  },
  ja: {
    "플래너 비교: 짧은 길이 좋은 길인가?": "プランナー比較：短い道ほど良い道か？",
    "플래너가 그린 선(점선)을 실제 차가 따라가면(실선) 어떻게 되는가? 짧아도 꺾인 길은 차가 따라가지 못하고, 벗어난 만큼 벽에 가까워진다.":
      "プランナーが描いた線（破線）を実際の車両（実線）が追従するとどうなるか？短くても急角度に折れた道は車両が追従できず、外れた分だけ壁に近づく。",
    "장소": "環境",
    "두 벽이 있는 공간": "2 つの壁がある空間",
    "장애물이 있는 도로": "障害物のある道路",
    "따라가는 제어기": "追従コントローラ",
    "속도": "速度",
    "전방 주시 거리": "前方注視距離",
    "플래너마다 다른 경로와 그 경로를 따라간 차": "プランナーごとの異なる経路とそれを追従する車両",
    "점선은 계획, 실선은 실제로 달린 길": "破線は計画、実線は実際に走行した軌跡",
    "✕ 충돌": "✕ 衝突",
    "✓ 통과": "✓ 通過",
    "길이 {0} m, 최대 횡오차 {1} m, 최소 여유 {2} m": "長さ {0} m、最大横誤差 {1} m、最小余裕 {2} m",
    "계획에서 벗어난 거리 [m]": "計画からのずれ [m]",
    "계획한 경로의 곡률": "計画経路の曲率",
    "차가 돌 수 있는 한계 (±0.214)": "車両が曲がれる限界 (±0.214)",
    "한계를 넘는 뾰족한 봉우리에서는 어떤 제어기도 경로를 그대로 따라갈 수 없다.":
      "限界を超える鋭いピークでは、どのコントローラでも経路どおりに追従できない。",
    "경로를 따라 잰 거리 [m]": "経路に沿った距離 [m]",
    "곡률 [1/m]": "曲率 [1/m]",
    "A*의 경로를 그대로 따라가면?": "A* の経路をそのまま追従すると？",
    "꺾이는 곳에서 최대 1.9 m를 벗어나 차체가 벽에 닿는다(여유가 0보다 작다). A*는 벽을 2 m 부풀려 계획했는데도 그렇다. Hybrid A*는 처음부터 차가 돌 수 있는 커브만 쓰므로 0.3 m 안에서 따라간다.":
      "折れ角の箇所で最大 1.9 m 外れて車体が壁に接触する（余裕が 0 未満）。A* は壁を 2 m 膨張させて計画したにもかかわらずこうなる。Hybrid A* は最初から車両が曲がれるカーブのみを使うため 0.3 m 以内で追従できる。",
    "제어기를 LQR로 바꾸면 나아지는가?": "コントローラを LQR に変えると良くなるか？",
    "오히려 나빠진다. LQR은 경로의 곡률을 그대로 피드포워드로 쓰는데, 꺾인 곳의 곡률은 아주 크고 짧다. 제어기가 좋아도 경로가 나쁘면 소용없다.":
      "むしろ悪化する。LQR は経路の曲率をそのままフィードフォワードに使うが、折れた箇所の曲率は非常に大きく短い。コントローラが良くても経路が悪ければ意味がない。",
    "도로에서는 어떤가?": "道路ではどうか？",
    "Lattice와 QP 모두 곡률이 한계보다 훨씬 작은 경로를 만들어 10 m/s에서도 잘 따라간다. 도로라는 기준선이 있으면 처음부터 매끄러운 모양만 고를 수 있다.":
      "Lattice と QP のどちらも曲率が限界よりずっと小さい経路を作り、10 m/s でもよく追従する。道路という基準線があれば最初から滑らかな形状だけを選べる。",
    "RRT*는 난수가 Python과 달라 문서의 수치와 조금 다르다.":
      "RRT* は乱数が Python と異なるため、ドキュメントの数値と少し異なる。",
  },
});
