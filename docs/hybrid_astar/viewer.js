"use strict";

const _ = I18N.t;
const { COLOR, rad } = UI;
const world = Planning.twoWalls();
const inside = ([x, y]) => [UI.clip(x, 2, 58), UI.clip(y, 2, 38)];

UI.page({
  title: _("Hybrid A*: 차가 실제로 따라갈 수 있는 길만 찾으려면?"),
  doc: "03_planning/02_hybrid_astar",
  lead: _("칸 사이를 건너뛰는 대신, 핸들을 꺾고 1.5 m 달린 결과를 이어 붙인다. 그래서 찾은 길에는 최소 회전 반지름 4.68 m보다 급한 커브가 없다. 시작과 목표를 끌고 방향을 돌려 보자."),
  state: { x: 5, y: 5, yaw: 0, gx: 53, gy: 34, gyaw: 0, reverse: "yes", heuristic: "aware" },
  slow: true,
  restartOnDrag: true,
  time: { step: 1, speed: (v) => v.d.end / 9, unit: "", digits: 0 },
  choices: [
    { key: "reverse", label: _("후진"), options: [["yes", _("허용")], ["no", _("금지")]] },
    { key: "heuristic", label: _("휴리스틱"), options: [["aware", _("장애물을 돌아가는 거리")], ["straight", _("직선거리")]] },
  ],
  sliders: [
    { key: "yaw", label: _("출발 방향"), min: -180, max: 180, step: 5, unit: "°", digits: 0, reset: true },
    { key: "gyaw", label: _("도착 방향"), min: -180, max: 180, step: 5, unit: "°", digits: 0, reset: true },
  ],
  compute(s) {
    const start = [s.x, s.y, rad(s.yaw)];
    const goal = [s.gx, s.gy, rad(s.gyaw)];
    const blocked = [start, goal].map((p) => Planning.carClearance(world, ...p) <= 0);
    if (blocked[0] || blocked[1]) return { start, goal, blocked, path: null, expanded: [], nodes: [], length: Infinity, count: 0, end: 1 };
    const result = Planning.hybridAstar(world, start, goal, { reverse: s.reverse === "yes", obstacleHeuristic: s.heuristic === "aware", limit: 12000 });
    const { path, expanded } = result;
    const count = expanded.length;
    const d = { ...result, start, goal, blocked, count, end: Math.max(1, Math.round(count * (path ? 1.8 : 1))) };
    if (path) {
      d.along = [0];
      for (let i = 1; i < path.length; i += 1) d.along.push(d.along[i - 1] + Math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]));
      d.clearance = Math.min(...path.map((p) => Planning.carClearance(world, ...p)));
      d.backward = path.slice(1).reduce((sum, p, i) => {
        const step = [p[0] - path[i][0], p[1] - path[i][1]];
        const ahead = step[0] * Math.cos(path[i][2]) + step[1] * Math.sin(path[i][2]);
        return sum + (ahead < 0 ? Math.hypot(...step) : 0);
      }, 0);
    }
    return d;
  },
  scene: {
    height: 430, ratio: 0.7, reach: 30, nudge: 1, aria: _("두 벽이 있는 공간과 탐색한 자세"),
    keys: [["area", "ink", _("벽")], ["line", "#93c5fd", _("살펴본 움직임")], ["line", "orange", _("찾은 경로")], ["line", "green", _("시작 자세")], ["line", "red", _("목표 자세")]],
    note: _("차를 끌어 옮길 수 있다. 차의 앞쪽에 꺾이는 바퀴가 있다."),
    draw(c, v) {
      const m = c.view([0, 60], [0, 40], 4);
      const { d, t } = v;
      m.rect(0, 0, 60, 40, "#f3f4f6");
      world.boxes.forEach((b) => m.rect(...b, COLOR.ink));
      d.expanded.slice(0, Math.floor(t) + 1).forEach((i) => {
        const node = d.nodes[i];
        if (node.parent >= 0) m.line([d.nodes[node.parent].pose, ...node.arc], "#93c5fd", 1);
      });
      m.car({ x: d.start[0], y: d.start[1], yaw: d.start[2] }, d.blocked[0] ? COLOR.gray : COLOR.green);
      m.car({ x: d.goal[0], y: d.goal[1], yaw: d.goal[2] }, d.blocked[1] ? COLOR.gray : COLOR.red);
      if (d.path && t >= d.count) {
        m.line(d.path, COLOR.orange, 3.5);
        const s = ((t - d.count) / Math.max(d.end - d.count, 1)) * d.length;
        const i = Math.min(d.along.findIndex((value) => value >= s - 1e-9) >>> 0, d.path.length - 1);
        const [x, y, yaw] = d.path[i];
        m.car({ x, y, yaw }, COLOR.blue);
      }
      m.ruler(10);
      return m;
    },
    handles: (v) => [["x", "y", "yaw"], ["gx", "gy", "gyaw"]].map(([x, y, yaw]) => {
      const shift = [1.35 * Math.cos(rad(v.s[yaw])), 1.35 * Math.sin(rad(v.s[yaw]))];
      return { at: [v.s[x] + shift[0], v.s[y] + shift[1]], move: (at) => { [v.s[x], v.s[y]] = inside([at[0] - shift[0], at[1] - shift[1]]); } };
    }),
  },
  stats: [
    { label: _("결과"), value: (v) => (v.d.path ? [_("✓ 찾음"), _("길이 {0} m", v.d.length.toFixed(1)), "green"] : v.d.blocked.some(Boolean) ? [_("✕ 겹침"), _("시작이나 목표가 벽에 닿아 있다"), "red"] : [_("✕ 못 찾음"), v.d.count >= 12000 ? _("12000번에서 멈춤") : _("갈 수 있는 자세를 모두 살펴봤다"), "red"]) },
    { label: _("살펴본 자세"), value: (v) => [`${v.d.count}`, _("위치 1 m, 방향 15°씩 구분")] },
    { label: _("후진한 거리"), value: (v) => [v.d.path ? `${v.d.backward.toFixed(1)} m` : "-", _("후진은 비용이 두 배다")] },
    { label: _("벽과의 최소 여유"), value: (v) => [v.d.path ? `${v.d.clearance.toFixed(2)} m` : "-", _("차체를 원 3개로 덮어 잰 값")] },
  ],
  tries: [
    { text: _("휴리스틱이 벽을 모르면?"), set: { heuristic: "straight" }, answer: _("벽 뒤의 막힌 곳까지 모두 살펴보느라 탐색이 2071번에서 10696번으로 늘어난다. 벽을 돌아가는 거리를 미리 계산해 두면 한 번의 준비로 탐색이 5분의 1이 된다.") },
    { text: _("벽을 보고 서 있는데 후진할 수 없다면?"), set: { yaw: 180, reverse: "no" }, answer: _("벽까지의 공간이 모자라 돌아 나올 수 없으므로 금방 '못 찾음'으로 끝난다. 후진을 허용하면 뒤로 조금 물러났다가 돌아 나온다.") },
    { text: _("반대로 바라보며 도착해야 하면?"), set: { gyaw: 180 }, answer: _("목표 위치가 같아도 도착 직전에 크게 돌아 들어가느라 길이 약 5 m 길어진다. 격자 A*는 방향을 모르므로 이런 문제를 풀 수 없다.") },
  ],
});
