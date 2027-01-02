"use strict";

const _ = I18N.t;

const { COLOR, deg } = UI;
const P = ADLab.PARAMS;
const COLORS = { PID: COLOR.purple, "Pure Pursuit": COLOR.blue, Stanley: COLOR.orange, LQR: COLOR.green, MPC: COLOR.red };
const METHODS = Object.keys(COLORS);
// Gains chosen by the grid search in 02_control/06_comparison.
const TUNINGS = {
  nominal: { PID: [0.8, 0, 0.48], "Pure Pursuit": [4], Stanley: [0.1], LQR: [100, 0.01], MPC: [100, 1] },
  robust: { PID: [0.4, 0, 0.24], "Pure Pursuit": [6], Stanley: [2], LQR: [100, 1000], MPC: [1, 10] },
};
const MAKE = {
  PID: (g) => Control.pid(...g), "Pure Pursuit": ([ld]) => ADLab.purePursuit(P.wheelbase, ld), Stanley: ([k]) => Control.stanley(P.wheelbase, k),
  LQR: ([q, r], v) => Control.lqr(P, v, q, r), MPC: ([q, r], v) => Control.mpc(P, v, q, r),
};
const shown = (v) => METHODS.filter((name) => v.s.only === "all" || v.s.only === name);
const each = (key, name, f = (x) => x) => (v) => shown(v).map((n) => ({ x: v.d.logs[n].map((r) => r.t), y: v.d.logs[n].map((r) => f(r[key])), color: COLORS[n], name: n }));

UI.page({
  title: _("제어기 비교: 좋은 제어기는 튜닝이 정하는가?"),
  doc: "02_control/06_comparison",
  lead: _("다섯 제어기를 같은 차, 같은 도로, 같은 방법으로 튜닝해 달리게 한다. 처음 횡오차를 키우면 순위가 뒤집힌다."),
  state: { path: "s_curve", tuning: "nominal", only: "all", speed: 10, offset: 0 },
  slow: true,
  time: { step: Tracking.DT },
  onChoice: (s, key) => { if (key === "path" && s.path === "straight" && !s.offset) s.offset = 1; },
  choices: [
    Tracking.roadChoice,
    { key: "tuning", label: _("튜닝"), options: [["nominal", _("오차 없이 출발할 때의 최적")], ["robust", _("1 m 벗어난 출발도 함께 고려")]] },
    { key: "only", label: _("보기"), keep: true, options: [["all", _("모두")], ...METHODS.map((n) => [n, n])] },
  ],
  sliders: [Tracking.sliders.offset, { ...Tracking.sliders.speed, min: 5, max: 20 }],
  compute(s) {
    const road = Tracking.roads[s.path];
    const logs = Object.fromEntries(METHODS.map((n) => [n, ADLab.simulate(MAKE[n](TUNINGS[s.tuning][n], s.speed), road, { y: s.offset, v: s.speed }, P, 20, 30)]));
    return { road, logs, end: Math.max(...METHODS.map((n) => logs[n][logs[n].length - 1].t)), metrics: Object.fromEntries(METHODS.map((n) => [n, ADLab.metrics(logs[n])])) };
  },
  scene: {
    height: 320, aria: _("같은 도로를 달리는 다섯 대의 차"), keys: [["dash", "gray", _("기준 경로")], ...METHODS.map((n) => ["line", COLORS[n], n])],
    draw(c, v) {
      const cars = Object.fromEntries(METHODS.map((n) => [n, Tracking.poseAt(v.d.logs[n], v.t)]));
      const names = shown(v);
      // Follow the path itself so that one lost car does not take the view away.
      const s = Math.min(v.t * v.s.speed, v.d.road.s[v.d.road.s.length - 1]);
      const centre = { x: ADLab.interp(s, v.d.road.s, v.d.road.x), y: ADLab.interp(s, v.d.road.s, v.d.road.y), lateral: Math.min(6, Math.max(...names.map((n) => Math.abs(cars[n].lateral)))) };
      const m = Tracking.follow(c, centre);
      Tracking.drawRoad(c, m, v.d.road);
      names.forEach((n) => m.line(Tracking.trail(v.d.logs[n], v.t, cars[n]), COLORS[n], 2.5));
      names.forEach((n) => m.car(cars[n], COLORS[n]));
      m.ruler(5);
      return m;
    },
  },
  stats: METHODS.map((n) => ({ label: n, value: (v) => {
    const r = v.d.metrics[n];
    const lost = v.d.logs[n].slice(-20).some((row) => Math.abs(row.lateral) > 1);
    return [lost ? _("✕ 이탈") : `${r.lateralRms.toFixed(4)} m`, _("횡오차 RMS{0}, 조향 속도 {1} °/s", lost ? ` ${r.lateralRms.toFixed(1)} m` : "", deg(r.steerRateRms).toFixed(1)), lost ? "red" : undefined];
  } })),
  plots: [
    UI.timePlot({ title: _("횡오차"), yLabel: _("횡오차 [m]"), keys: METHODS.map((n) => ["line", COLORS[n], n]), series: each("lateral"),
      range: (v) => { const top = UI.clip(Math.max(...shown(v).map((n) => v.d.metrics[n].lateralMax)) * 1.1, 0.01, 6); return [-top, top]; } }),
    UI.timePlot({ title: _("조향각"), yLabel: _("조향각 [°]"), digits: 1, keys: METHODS.map((n) => ["line", COLORS[n], n]), series: each("steer", "", deg) }),
  ],
  tries: [
    { text: _("오차 없이 출발하면 누가 이기는가?"), set: {}, answer: _("LQR과 MPC의 횡오차가 나머지의 수십 분의 1이다. 곡률을 미리 반영하기 때문이다. 이 결과만 보면 LQR을 고르게 된다.") },
    { text: _("1 m만 벗어나서 출발하면?"), set: { offset: 1 }, answer: _("방금 1등이던 LQR과 PID가 도로를 벗어난다. 작은 오차에 맞춰 이득을 크게 잡아 조향 속도 제한에 걸린 것이다. 제한을 아는 MPC와, 이득이 낮은 Stanley와 Pure Pursuit는 살아남는다.") },
    { text: _("튜닝할 때 1 m 오차를 함께 고려하면?"), set: { offset: 1, tuning: "robust" }, answer: _("다섯 제어기가 모두 돌아온다. 알고리즘보다 '무엇을 가정하고 튜닝했는가'가 결과를 더 크게 바꾼다는 뜻이다.") },
  ],
});
