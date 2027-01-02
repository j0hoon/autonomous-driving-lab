"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const walls = Planning.twoWalls();
const world = Planning.inflated(walls, 2);
const keepFree = (at, old) => {
  const p = [UI.clip(at[0], 2.5, 57.5), UI.clip(at[1], 2.5, 37.5)];
  return Planning.isFree(world, ...p) ? p : old;
};
const finite = (values) => values.map((x) => (Number.isFinite(x) ? x : NaN));

UI.page({
  title: _("RRT*: 아무 데나 찍어도 길을 찾을 수 있는가?"),
  doc: "03_planning/03_rrt_star",
  lead: _("무작위로 점을 찍고 가장 가까운 가지를 그쪽으로 뻗는다. RRT는 처음 찾은 구불구불한 길에서 멈추지만, RRT*는 새 점이 생길 때마다 주변 가지를 다시 이어 길을 계속 줄인다."),
  state: { star: "yes", samples: 1500, start: [5, 5], goal: [53, 34] },
  slow: true,
  random: true,
  restartOnDrag: true,
  time: { step: 1, speed: (v) => v.d.end / 10, unit: _("번째 표본"), digits: 0 },
  choices: [{ key: "star", label: _("방법"), keep: true, options: [["yes", _("RRT* (부모 고르기 + 다시 잇기)")], ["no", "RRT"]] }],
  sliders: [{ key: "samples", label: _("표본의 수"), min: 200, max: 3000, step: 100, digits: 0 }],
  compute(s, seed) {
    const run = (star) => Planning.rrt(world, s.start, s.goal, s.samples, LA.random(seed), star);
    return { yes: run(true), no: run(false), shortest: Planning.shortestPath(world, s.start, s.goal), end: s.samples };
  },
  at(v) {
    const run = v.d[v.s.star];
    const parent = [-1];
    let [finish, rewired] = [-1, 0];
    const last = Math.min(Math.floor(v.t + 1e-6), run.events.length);
    for (let k = 0; k < last; k += 1) {
      const { changes, finish: reached } = run.events[k];
      for (const [child, above] of changes) {
        if (parent[child] !== undefined) rewired += 1;
        parent[child] = above;
      }
      if (reached !== undefined) finish = reached;
    }
    return { run, parent, finish, rewired, cost: last ? run.events[last - 1].cost : Infinity, first: run.events.findIndex((e) => e.cost < Infinity) + 1 };
  },
  live: true,
  scene: {
    height: 430, ratio: 0.7, reach: 40, nudge: 1, aria: _("벽이 있는 공간에서 자라는 나무"),
    keys: [["area", "ink", _("벽")], ["area", "light", _("차의 크기만큼 부풀린 벽")], ["line", "#93c5fd", _("나무의 가지")], ["line", "orange", _("지금까지 가장 짧은 길")], ["dot", "green", _("시작")], ["dot", "red", _("목표")]],
    note: _("시작점과 목표를 끌어 옮길 수 있다."),
    draw(c, v) {
      const m = c.view([0, 60], [0, 40], 4);
      const { run, parent, finish } = v.now;
      m.rect(0, 0, 60, 40, "#f3f4f6");
      world.boxes.forEach(([a, b, c1, d]) => m.rect(a, Math.max(b, 0), c1, Math.min(d, 40), COLOR.light));
      walls.boxes.forEach((b) => m.rect(...b, COLOR.ink));
      parent.forEach((above, i) => above >= 0 && m.line([run.nodes[above], run.nodes[i]], "#93c5fd", 1));
      if (finish >= 0) {
        const path = [v.s.goal];
        for (let i = finish; i >= 0; i = parent[i]) path.push(run.nodes[i]);
        m.line(path, COLOR.orange, 3.5);
      }
      m.dot(v.s.start, 8, COLOR.green);
      m.dot(v.s.goal, 8, COLOR.red);
      return m;
    },
    handles: (v) => ["start", "goal"].map((key) => ({ at: v.s[key], move: (at) => { v.s[key] = keepFree(at, v.s[key]); } })),
  },
  stats: [
    { label: _("지금까지 가장 짧은 길"), value: (v) => [v.now.cost < Infinity ? `${v.now.cost.toFixed(1)} m` : _("아직 없음"), _("실제 최단 {0} m", v.d.shortest.toFixed(2))] },
    { label: _("최단 대비 비율"), value: (v) => [v.now.cost < Infinity ? (v.now.cost / v.d.shortest).toFixed(3) : "-", _("1에 가까울수록 좋다")] },
    { label: _("처음 길을 찾은 표본"), value: (v) => [v.now.first ? _("{0}번째", v.now.first) : "-", _("운에 따라 크게 달라진다")] },
    { label: _("다시 이은 가지"), value: (v) => [v.s.star === "yes" ? _("{0}개", v.now.rewired) : "-", _("RRT*에만 있는 일")] },
  ],
  plots: [UI.timePlot({
    title: _("표본이 늘 때 길의 길이"), yLabel: _("길이 [m]"), xLabel: _("표본의 수"), digits: 1, keys: [["line", "blue", "RRT*"], ["line", "red", "RRT"], ["dash", "gray", _("실제 최단")]],
    series: (v) => {
      const x = UI.range(v.d.end, (k) => k + 1);
      return [{ x: [0, v.d.end], y: [v.d.shortest, v.d.shortest], color: COLOR.gray, dash: [6, 5] },
        { x, y: finite(v.d.no.events.map((e) => e.cost)), color: COLOR.red, name: "RRT [m]" }, { x, y: finite(v.d.yes.events.map((e) => e.cost)), color: COLOR.blue, name: "RRT* [m]" }];
    },
    range: (v) => [v.d.shortest * 0.95, v.d.shortest * 1.8],
  })],
  tries: [
    { text: _("RRT는 표본을 더 찍으면 나아지는가?"), set: { star: "no", samples: 3000 }, answer: _("거의 나아지지 않는다. 한 번 이어진 가지를 바꾸지 않으므로 처음 만든 구불구불한 줄기가 끝까지 남는다. Python 실험에서도 표본 500개와 3000개의 결과가 1.439배로 같았다.") },
    { text: _("RRT*는 얼마나 가까이 가는가?"), set: { samples: 3000 }, answer: _("표본이 늘수록 길이가 계단처럼 줄어 최단의 1.02배 안팎까지 간다. 다만 줄어드는 속도는 점점 느려진다.") },
    { text: _("같은 조건에서 잡음만 바꾸면?"), set: { samples: 800 }, answer: _("'새 잡음으로 다시'를 여러 번 눌러 보자. 처음 길을 찾는 시점과 길이가 매번 다르다. 그래서 문서의 실험은 시드 15개의 중앙값으로 비교했다.") },
  ],
});
