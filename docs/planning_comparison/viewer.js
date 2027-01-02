"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const P = ADLab.PARAMS;
const MAX_CURVATURE = 1 / Planning.RADIUS;
const world = Planning.twoWalls();
const road = Planning.obstacleRoad();
const length = (points) => points.slice(1).reduce((sum, p, i) => sum + Math.hypot(p[0] - points[i][0], p[1] - points[i][1]), 0);

const PLANNERS = {
  space: {
    "A*": [COLOR.red, () => {
      const wide = Planning.inflated(world, 2);
      return Planning.astar({ columns: 117, rows: 77, free: (i, j) => Planning.isFree(wide, i / 2, j / 2), start: [10, 10], goal: [106, 68] }).path.map(([i, j]) => [i / 2, j / 2]);
    }],
    "RRT*": [COLOR.orange, () => {
      const wide = Planning.inflated(world, 2);
      const { nodes, parent, events } = Planning.rrt(wide, [5, 5], [53, 34], 3000, LA.random(1));
      const path = [[53, 34]];
      for (let i = events[events.length - 1].finish; i >= 0; i = parent[i]) path.push(nodes[i]);
      return path.reverse();
    }],
    "Hybrid A*": [COLOR.blue, () => Planning.hybridAstar(world, [5, 5, 0], [53, 34, 0], { reverse: false }).path.filter((p, i, all) => !i || Math.hypot(p[0] - all[i - 1][0], p[1] - all[i - 1][1]) > 1e-9)],
  },
  road: {
    Lattice: [COLOR.orange, () => {
      const offsets = UI.range(17, (i) => -4 + i / 2);
      return Planning.driveLattice(road, 180, { offsets }).frames.flatMap((f) => UI.range(4, (k) => Planning.toXY(road, Planning.evaluate(f.plan.s, f.age + k * 0.05), Planning.evaluate(f.plan.d, f.age + k * 0.05))));
    }],
    QP: [COLOR.blue, () => {
      const s = UI.range(360, (i) => i / 2);
      const { lower, upper } = Planning.corridor(road, s, [-1, 1, -1]);
      return Planning.smoothPath(lower, upper, 0.5).d.map((d, i) => Planning.toXY(road, s[i], d));
    }],
  },
};
const plans = {};
function planned(place) {
  plans[place] ??= Object.entries(PLANNERS[place]).map(([name, [color, make]]) => {
    const points = make();
    const path = ADLab.makePath(points.map((p) => p[0]), points.map((p) => p[1]));
    const curvature = path.curvature.map((_, i) => path.curvature.slice(Math.max(0, i - 2), i + 3).reduce((a, b, __, all) => a + b / all.length, 0));
    return { name, color, points, path, curvature, length: length(points) };
  });
  return plans[place];
}

UI.page({
  title: _("플래너 비교: 짧은 길이 좋은 길인가?"),
  doc: "03_planning/06_comparison",
  lead: _("플래너가 그린 선(점선)을 실제 차가 따라가면(실선) 어떻게 되는가? 짧아도 꺾인 길은 차가 따라가지 못하고, 벗어난 만큼 벽에 가까워진다."),
  state: { place: "space", controller: "pp", lookahead: 3, speed: 3 },
  slow: true,
  time: { step: Tracking.DT, speed: (v) => (v.s.place === "space" ? 3 : 1) },
  choices: [
    { key: "place", label: _("장소"), options: [["space", _("두 벽이 있는 공간")], ["road", _("장애물이 있는 도로")]] },
    { key: "controller", label: _("따라가는 제어기"), options: [["pp", "Pure Pursuit"], ["lqr", "LQR"]] },
  ],
  onChoice: (s, key) => { if (key === "place") Object.assign(s, s.place === "space" ? { speed: 3, lookahead: 3 } : { speed: 10, lookahead: 6 }); },
  sliders: [
    { key: "speed", label: _("속도"), min: 2, max: 12, step: 0.5, unit: "m/s", reset: true },
    { key: "lookahead", label: _("전방 주시 거리"), min: 1, max: 12, step: 0.5, unit: "m", hidden: (s) => s.controller !== "pp", reset: true },
  ],
  compute(s) {
    const clearance = s.place === "space" ? (r) => Planning.carClearance(world, r.x, r.y, r.yaw) : (r) => Planning.roadClearance(road, r.x, r.y, r.yaw);
    const runs = planned(s.place).map((plan) => {
      const { path } = plan;
      const controller = s.controller === "pp" ? ADLab.purePursuit(P.wheelbase, s.lookahead) : Control.lqr(P, s.speed, 1, 10);
      const log = ADLab.simulate(controller, path, { x: path.x[0], y: path.y[0], yaw: path.yaw[0], v: s.speed }, P, s.place === "space" ? 3 : 10);
      return { ...plan, log, worst: ADLab.metrics(log).lateralMax, clearance: Math.min(...log.map(clearance)) };
    });
    return { runs, end: Math.max(...runs.map((r) => r.log[r.log.length - 1].t)) };
  },
  scene: {
    height: 420, ratio: 0.7, aria: _("플래너마다 다른 경로와 그 경로를 따라간 차"),
    keys: [["line", "red", "A*"], ["line", "orange", "RRT* / Lattice"], ["line", "blue", "Hybrid A* / QP"], ["dash", "gray", _("점선은 계획, 실선은 실제로 달린 길")]],
    draw(c, v) {
      let m;
      if (v.s.place === "space") {
        m = c.view([0, 60], [0, 40], 4);
        m.rect(0, 0, 60, 40, "#f3f4f6");
        world.boxes.forEach((b) => m.rect(...b, COLOR.ink));
      } else {
        const lead = Tracking.poseAt(v.d.runs[0].log, v.t);
        m = Tracking.follow(c, { ...lead, lateral: 3 }, 50);
        const s = road.path.s.filter((_, i) => i % 5 === 0);
        for (const d of [-5.3, 5.3]) m.line(s.map((at) => Planning.toXY(road, at, d)), COLOR.ink, 2);
        road.obstacles.forEach(([at, d, radius]) => m.circle(Planning.toXY(road, at, d), radius, COLOR.red));
      }
      for (const run of v.d.runs) m.line(run.points, run.color, 1.5, [6, 5]);
      for (const run of v.d.runs) {
        const car = Tracking.poseAt(run.log, v.t);
        m.line(Tracking.trail(run.log, v.t, car), run.color, 2.5);
        m.car(car, run.color);
      }
      m.ruler(10);
      return m;
    },
  },
  stats: UI.range(3, (i) => ({ label: (v) => v.d.runs[i]?.name ?? "-", value: (v) => {
    const run = v.d.runs[i];
    if (!run) return ["-", ""];
    return [run.clearance < 0 ? _("✕ 충돌") : _("✓ 통과"), _("길이 {0} m, 최대 횡오차 {1} m, 최소 여유 {2} m", run.length.toFixed(1), run.worst.toFixed(2), run.clearance.toFixed(2)), run.clearance < 0 ? "red" : undefined];
  } })),
  plots: [
    UI.timePlot({ title: _("횡오차"), yLabel: _("계획에서 벗어난 거리 [m]"), digits: 2, keys: [], series: (v) => v.d.runs.map((r) => ({ x: r.log.map((q) => q.t), y: r.log.map((q) => q.lateral), color: r.color, name: r.name })) }),
    {
      title: _("계획한 경로의 곡률"), keys: [["dash", "gray", _("차가 돌 수 있는 한계 (±0.214)")]], note: _("한계를 넘는 뾰족한 봉우리에서는 어떤 제어기도 경로를 그대로 따라갈 수 없다."),
      draw(c, v) {
        const end = Math.max(...v.d.runs.map((r) => r.path.s[r.path.s.length - 1]));
        const size = v.s.place === "space" ? 1 : 0.25;
        const m = c.axes({ x: [0, end], y: [-size, size], xLabel: _("경로를 따라 잰 거리 [m]"), yLabel: _("곡률 [1/m]") });
        m.inside(() => {
          for (const y of [-MAX_CURVATURE, MAX_CURVATURE]) m.line([[0, y], [end, y]], COLOR.gray, 1.5, [6, 5]);
          for (const r of v.d.runs) m.line(r.curvature.map((k, i) => [r.path.s[i], k]), r.color, 1.5);
        });
        return m;
      },
    },
  ],
  tries: [
    { text: _("A*의 경로를 그대로 따라가면?"), set: {}, answer: _("꺾이는 곳에서 최대 1.9 m를 벗어나 차체가 벽에 닿는다(여유가 0보다 작다). A*는 벽을 2 m 부풀려 계획했는데도 그렇다. Hybrid A*는 처음부터 차가 돌 수 있는 커브만 쓰므로 0.3 m 안에서 따라간다.") },
    { text: _("제어기를 LQR로 바꾸면 나아지는가?"), set: { controller: "lqr" }, answer: _("오히려 나빠진다. LQR은 경로의 곡률을 그대로 피드포워드로 쓰는데, 꺾인 곳의 곡률은 아주 크고 짧다. 제어기가 좋아도 경로가 나쁘면 소용없다.") },
    { text: _("도로에서는 어떤가?"), set: { place: "road", speed: 10, lookahead: 6 }, answer: _("Lattice와 QP 모두 곡률이 한계보다 훨씬 작은 경로를 만들어 10 m/s에서도 잘 따라간다. 도로라는 기준선이 있으면 처음부터 매끄러운 모양만 고를 수 있다.") },
  ],
  footnote: _("RRT*는 난수가 Python과 달라 문서의 수치와 조금 다르다."),
});
