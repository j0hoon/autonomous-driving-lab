"use strict";

I18N.register({
  en: {
    "최근접점": "Nearest point",
    "현 투영": "Chord projection",
    "Frenet 좌표: 도로를 따라 재면 무엇이 달라지는가?": "Frenet Coordinates: What Changes When Measuring Along the Road?",
    "위치를 (x, y) 대신 '길을 따라 얼마나 갔는가 s'와 '길에서 얼마나 벗어났는가 d'로 나타낸다. 점을 끌어 커브 안쪽으로 옮겨 보자. 같은 속도로 달려도 s는 더 빨리 늘어난다.":
      "Position is expressed not as (x, y), but as 'distance traveled along the road s' and 'lateral offset from the road d'. Try dragging the dot toward the inside of the curve: even at the same speed, s grows faster.",
    "횡방향 거리 <i>d</i> (왼쪽이 +)": "Lateral offset <i>d</i> (+ left)",
    "도로의 반지름 <i>R</i>": "Road radius <i>R</i>",
    "경로점 간격 <i>h</i>": "Waypoint spacing <i>h</i>",
    "원호 도로와 그 옆을 나란히 달리는 점": "Circular road and a point moving alongside it",
    "기준 경로와 경로점": "Reference path and waypoints",
    "점이 지나온 길": "Path traveled by the point",
    "경로에서 지나간 길이 s": "Arc length s along the path",
    "횡방향 거리 d": "Lateral offset d",
    "커브의 중심": "Center of curvature",
    "파란 점을 끌면 시작 위치가 바뀐다. 중심에 다가갈수록 s가 급하게 변하고, 중심에서는 좌표가 정해지지 않는다.":
      "Drag the blue dot to change the starting position. Closer to the center, s changes rapidly, and at the exact center the coordinate is undefined.",
    "s가 늘어나는 속도": "Growth rate of s",
    "점의 속도는 {0} m/s": "Point speed is {0} m/s",
    "{0}의 s 오차": "{0} s error",
    "곡률까지 쓰는 반복 계산": "Iterative solver using curvature",
    "간격이 정하는 한계 {0} m": "Spacing bound {0} m",
    "투영 방법에 따른 s의 오차": "s Error by Projection Method",
    "오차 [m]": "Error [m]",
    "s가 몇 배로 빨라지는가": "Speedup Factor of s",
    "지금": "Current",
    "d가 반지름 R에 가까워지면 배율이 끝없이 커진다. 이 성질 때문에 급한 커브의 안쪽 깊은 곳에서는 Frenet 좌표를 쓰기 어렵다.":
      "As d approaches radius R, the factor grows without bound. For this reason, Frenet coordinates break down deep inside sharp curves.",
    "횡방향 거리 d [m]": "Lateral offset d [m]",
    "배율": "Factor",
    "커브 안쪽의 둘레는 바깥보다 짧다: 반지름 {0} m 대 {1} m": "The inner curve is shorter than the outer one: radius {0} m vs. {1} m",
    "커브 안쪽 깊이 들어가면?": "What if you go deep inside the curve?",
    "점은 8 m/s로 움직이는데 s는 40 m/s로 늘어난다. 안쪽 원의 둘레가 5분의 1이기 때문이다. 같은 이유로 위치 오차 1 cm가 s에서는 5 cm가 된다.":
      "The point moves at 8 m/s, yet s grows at 40 m/s because the inner circle's circumference is one-fifth of the reference circle. For the same reason, a 1 cm position error becomes 5 cm in s.",
    "경로점이 드문드문하면?": "What if waypoints are sparse?",
    "최근접점은 s가 톱니 모양으로 튀고 최대 오차가 간격의 절반인 3 m다. 현 투영은 선분 안을 채워 오차가 크게 줄지만 선분이 바뀔 때 조금씩 튄다. 곡률을 쓰는 Newton은 거의 정확하다.":
      "Nearest-point projection causes s to jump in a sawtooth pattern with a max error of 3 m (half the spacing). Chord projection interpolates along segments, greatly reducing the error, though it jumps slightly at segment transitions. Newton's method uses curvature and is nearly exact.",
    "커브 바깥으로 나가면?": "What if you move outside the curve?",
    "이번에는 s가 점보다 느리게 늘어난다. 바깥쪽이 더 먼 길이라는 뜻이다. 앞차와의 거리를 s로 잴 때 이 차이를 잊으면 안 된다.":
      "This time s grows slower than the point moves, meaning the outer path is longer. Keep this difference in mind when measuring distance to a leading vehicle in s.",
  },
  zh: {
    "최근접점": "最近点",
    "현 투영": "弦投影",
    "Frenet 좌표: 도로를 따라 재면 무엇이 달라지는가?": "Frenet 坐标：沿道路测量有何不同？",
    "위치를 (x, y) 대신 '길을 따라 얼마나 갔는가 s'와 '길에서 얼마나 벗어났는가 d'로 나타낸다. 점을 끌어 커브 안쪽으로 옮겨 보자. 같은 속도로 달려도 s는 더 빨리 늘어난다.":
      "位置不用 (x, y) 表示，而是用“沿道路前进了多远 s”和“偏离道路多远 d”表示。试着把点拖到弯道内侧看看：即使速度相同，s 增长得也更快。",
    "횡방향 거리 <i>d</i> (왼쪽이 +)": "横向距离 <i>d</i>（左为 +）",
    "도로의 반지름 <i>R</i>": "道路半径 <i>R</i>",
    "경로점 간격 <i>h</i>": "路径点间距 <i>h</i>",
    "원호 도로와 그 옆을 나란히 달리는 점": "圆弧道路及沿其并行的点",
    "기준 경로와 경로점": "参考路径与路径点",
    "점이 지나온 길": "点经过的路径",
    "경로에서 지나간 길이 s": "沿路径经过的长度 s",
    "횡방향 거리 d": "横向距离 d",
    "커브의 중심": "弯道圆心",
    "파란 점을 끌면 시작 위치가 바뀐다. 중심에 다가갈수록 s가 급하게 변하고, 중심에서는 좌표가 정해지지 않는다.":
      "拖动蓝点可改变起始位置。越靠近圆心 s 变化越剧烈，而在圆心处坐标无法定义。",
    "s가 늘어나는 속도": "s 的增长速度",
    "점의 속도는 {0} m/s": "点的速度为 {0} m/s",
    "{0}의 s 오차": "{0}的 s 误差",
    "곡률까지 쓰는 반복 계산": "利用曲率的迭代计算",
    "간격이 정하는 한계 {0} m": "间距决定的上限 {0} m",
    "투영 방법에 따른 s의 오차": "不同投影方法的 s 误差",
    "오차 [m]": "误差 [m]",
    "s가 몇 배로 빨라지는가": "s 加快了多少倍",
    "지금": "当前",
    "d가 반지름 R에 가까워지면 배율이 끝없이 커진다. 이 성질 때문에 급한 커브의 안쪽 깊은 곳에서는 Frenet 좌표를 쓰기 어렵다.":
      "当 d 接近半径 R 时，倍率会无限增大。正因为这一性质，急弯内侧深处很难使用 Frenet 坐标。",
    "횡방향 거리 d [m]": "横向距离 d [m]",
    "배율": "倍率",
    "커브 안쪽의 둘레는 바깥보다 짧다: 반지름 {0} m 대 {1} m": "弯道内侧周长比外侧短：半径 {0} m 对比 {1} m",
    "커브 안쪽 깊이 들어가면?": "如果深入弯道内侧会怎样？",
    "점은 8 m/s로 움직이는데 s는 40 m/s로 늘어난다. 안쪽 원의 둘레가 5분의 1이기 때문이다. 같은 이유로 위치 오차 1 cm가 s에서는 5 cm가 된다.":
      "点以 8 m/s 移动，但 s 却以 40 m/s 增长，因为内侧圆的周长只有参考圆的五分之一。出于同样原因，1 cm 的位置误差在 s 上会放大成 5 cm。",
    "경로점이 드문드문하면?": "如果路径点很稀疏会怎样？",
    "최근접점은 s가 톱니 모양으로 튀고 최대 오차가 간격의 절반인 3 m다. 현 투영은 선분 안을 채워 오차가 크게 줄지만 선분이 바뀔 때 조금씩 튄다. 곡률을 쓰는 Newton은 거의 정확하다.":
      "最近点投影会使 s 呈锯齿状跳变，最大误差为间距的一半即 3 m。弦投影在线段内部插值，误差大幅减小，但在切换线段时仍会轻微跳动。利用曲率的 Newton 方法几乎完全精确。",
    "커브 바깥으로 나가면?": "如果移动到弯道外侧会怎样？",
    "이번에는 s가 점보다 느리게 늘어난다. 바깥쪽이 더 먼 길이라는 뜻이다. 앞차와의 거리를 s로 잴 때 이 차이를 잊으면 안 된다.":
      "这一次 s 增长得比点的移动更慢，说明外侧路径更长。用 s 测量与前车的距离时不能忽略这一差异。",
  },
  ja: {
    "최근접점": "最近接点",
    "현 투영": "弦投影",
    "Frenet 좌표: 도로를 따라 재면 무엇이 달라지는가?": "Frenet 座標：道に沿って測ると何が変わるか？",
    "위치를 (x, y) 대신 '길을 따라 얼마나 갔는가 s'와 '길에서 얼마나 벗어났는가 d'로 나타낸다. 점을 끌어 커브 안쪽으로 옮겨 보자. 같은 속도로 달려도 s는 더 빨리 늘어난다.":
      "位置を (x, y) の代わりに「道に沿ってどれだけ進んだか s」と「道からどれだけ外れているか d」で表す。点をドラッグしてカーブの内側へ動かしてみよう。同じ速さで走っても s はより速く増える。",
    "횡방향 거리 <i>d</i> (왼쪽이 +)": "横方向距離 <i>d</i>（左が +）",
    "도로의 반지름 <i>R</i>": "道路の半径 <i>R</i>",
    "경로점 간격 <i>h</i>": "経路点間隔 <i>h</i>",
    "원호 도로와 그 옆을 나란히 달리는 점": "円弧道路とその横を並走する点",
    "기준 경로와 경로점": "基準経路と経路点",
    "점이 지나온 길": "点が通った軌跡",
    "경로에서 지나간 길이 s": "経路上で進んだ長さ s",
    "횡방향 거리 d": "横方向距離 d",
    "커브의 중심": "カーブの中心",
    "파란 점을 끌면 시작 위치가 바뀐다. 중심에 다가갈수록 s가 급하게 변하고, 중심에서는 좌표가 정해지지 않는다.":
      "青い点をドラッグすると開始位置が変わる。中心に近づくほど s が急激に変化し、中心では座標が定まらない。",
    "s가 늘어나는 속도": "s が増える速さ",
    "점의 속도는 {0} m/s": "点の速さは {0} m/s",
    "{0}의 s 오차": "{0}の s 誤差",
    "곡률까지 쓰는 반복 계산": "曲率まで使う反復計算",
    "간격이 정하는 한계 {0} m": "間隔で決まる限界 {0} m",
    "투영 방법에 따른 s의 오차": "投影手法による s の誤差",
    "오차 [m]": "誤差 [m]",
    "s가 몇 배로 빨라지는가": "s が何倍速くなるか",
    "지금": "現在",
    "d가 반지름 R에 가까워지면 배율이 끝없이 커진다. 이 성질 때문에 급한 커브의 안쪽 깊은 곳에서는 Frenet 좌표를 쓰기 어렵다.":
      "d が半径 R に近づくと倍率は限りなく大きくなる。この性質のため、急カーブの内側深くでは Frenet 座標を使いにくい。",
    "횡방향 거리 d [m]": "横方向距離 d [m]",
    "배율": "倍率",
    "커브 안쪽의 둘레는 바깥보다 짧다: 반지름 {0} m 대 {1} m": "カーブの内側は外側より短い：半径 {0} m 対 {1} m",
    "커브 안쪽 깊이 들어가면?": "カーブの内側深くに入ると？",
    "점은 8 m/s로 움직이는데 s는 40 m/s로 늘어난다. 안쪽 원의 둘레가 5분의 1이기 때문이다. 같은 이유로 위치 오차 1 cm가 s에서는 5 cm가 된다.":
      "点は 8 m/s で動くのに s は 40 m/s で増える。内側の円の周長が 5 分の 1 だからである。同じ理由で、位置誤差 1 cm が s では 5 cm になる。",
    "경로점이 드문드문하면?": "経路点の間隔が疎らだと？",
    "최근접점은 s가 톱니 모양으로 튀고 최대 오차가 간격의 절반인 3 m다. 현 투영은 선분 안을 채워 오차가 크게 줄지만 선분이 바뀔 때 조금씩 튄다. 곡률을 쓰는 Newton은 거의 정확하다.":
      "最近接点では s がのこぎり状に飛び、最大誤差は間隔の半分の 3 m になる。弦投影は線分内を補間するため誤差が大きく減るが、線分が切り替わる際にわずかに跳ねる。曲率を使う Newton 法はほぼ正確である。",
    "커브 바깥으로 나가면?": "カーブの外側に出ると？",
    "이번에는 s가 점보다 느리게 늘어난다. 바깥쪽이 더 먼 길이라는 뜻이다. 앞차와의 거리를 s로 잴 때 이 차이를 잊으면 안 된다.":
      "今度は s が点よりゆっくり増える。外側のほうが道のりが長いということだ。先行車との車間を s で測るとき、この違いを忘れてはならない。",
  },
});
