"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const SPEED = 8;
const START = 10;
const point = (R, s, d) => [(R - d) * Math.sin(s / R), R - (R - d) * Math.cos(s / R)];
const exact = (R, [x, y]) => {
  const angle = Math.atan2(x, R - y);
  return [(angle < 0 ? angle + 2 * Math.PI : angle) * R, R - Math.hypot(x, R - y)];
};
const METHODS = [["nearest", _("최근접점"), COLOR.red], ["chord", _("현 투영"), COLOR.blue], ["newton", "Newton", COLOR.green]];
const sAt = (v) => v.s.start + (SPEED / (1 - v.s.d / v.s.radius)) * v.t;

UI.page({
  title: _("Frenet 좌표: 도로를 따라 재면 무엇이 달라지는가?"),
  doc: "00_foundations/01_frenet",
  lead: _("위치를 (x, y) 대신 '길을 따라 얼마나 갔는가 s'와 '길에서 얼마나 벗어났는가 d'로 나타낸다. 점을 끌어 커브 안쪽으로 옮겨 보자. 같은 속도로 달려도 s는 더 빨리 늘어난다."),
  state: { radius: 30, spacing: 2, start: START, d: 6 },
  time: { step: 0.05 },
  live: true,
  restartOnDrag: true,
  sliders: [
    { key: "d", label: _("횡방향 거리 <i>d</i> (왼쪽이 +)"), min: -8, max: 24, step: 0.5, unit: "m", reset: true },
    { key: "radius", label: _("도로의 반지름 <i>R</i>"), min: 25, max: 60, step: 1, unit: "m", digits: 0, reset: true },
    { key: "spacing", label: _("경로점 간격 <i>h</i>"), min: 0.1, max: 8, step: 0.1, unit: "m" },
  ],
  compute(s) {
    const length = s.radius * 2.2;
    const path = Basics.circle(s.radius, s.spacing, length + 2 * s.spacing);
    const end = Math.max((length - s.start) / (SPEED / (1 - s.d / s.radius)), 0.05);
    const t = UI.range(301, (i) => (end * i) / 300);
    const truth = t.map((at) => s.start + (SPEED / (1 - s.d / s.radius)) * at);
    const errors = Object.fromEntries(METHODS.map(([m]) => [m, truth.map((at) => Basics.project[m](path, ...point(s.radius, at, s.d))[0] - at)]));
    return { path, end, t, truth, errors };
  },
  at(v) {
    const position = point(v.s.radius, sAt(v), v.s.d);
    return { position, s: sAt(v), found: Object.fromEntries(METHODS.map(([m]) => [m, Basics.project[m](v.d.path, ...position)])) };
  },
  scene: {
    height: 380, reach: 1e9, aria: _("원호 도로와 그 옆을 나란히 달리는 점"),
    keys: [["dash", "gray", _("기준 경로와 경로점")], ["line", "blue", _("점이 지나온 길")], ["line", "green", _("경로에서 지나간 길이 s")], ["line", "orange", _("횡방향 거리 d")], ["dot", "ink", _("커브의 중심")]],
    note: _("파란 점을 끌면 시작 위치가 바뀐다. 중심에 다가갈수록 s가 급하게 변하고, 중심에서는 좌표가 정해지지 않는다."),
    draw(c, v) {
      const { radius: R, d } = v.s;
      const m = c.view([-8, R + 10], [-10, R * 1.65]);
      const arc = (from, to, off) => UI.range(81, (i) => point(R, from + ((to - from) * i) / 80, off));
      m.line(arc(0, R * 2.2, 0), COLOR.light, 2);
      m.line(v.d.path.x.map((x, i) => [x, v.d.path.y[i]]), COLOR.gray, 1.5, [6, 5]);
      if (v.s.spacing > 0.7) v.d.path.x.forEach((x, i) => m.dot([x, v.d.path.y[i]], 3, COLOR.gray, false));
      m.line(arc(v.s.start, v.now.s, 0), COLOR.green, 5);
      m.line(arc(v.s.start, v.now.s, d), COLOR.blue, 3);
      m.line([point(R, v.now.s, 0), v.now.position], COLOR.orange, 3);
      m.line([[0, R], v.now.position], COLOR.light, 1, [3, 4]);
      m.dot([0, R], 4, COLOR.ink);
      m.dot(v.now.position, 8, COLOR.blue);
      m.text(`d = ${d.toFixed(1)} m`, v.now.position, "right", COLOR.ink, [-12, -8]);
      return m;
    },
    handles: (v) => [{ at: v.now.position, move(at) {
      const [s, d] = exact(v.s.radius, at);
      v.s.start = UI.clip(s > v.s.radius * 4 ? 0 : s, 0, v.s.radius * 2);
      v.s.d = UI.clip(Number(d.toFixed(2)), -8, Math.min(24, v.s.radius - 1));
    } }],
  },
  stats: [
    { label: _("s가 늘어나는 속도"), value: (v) => [`${(SPEED / (1 - v.s.d / v.s.radius)).toFixed(2)} m/s`, _("점의 속도는 {0} m/s", SPEED)] },
    ...METHODS.map(([m, name]) => ({ label: _("{0}의 s 오차", name), value: (v) => {
      const limit = { nearest: v.s.spacing / 2, chord: (Math.abs(v.s.d) * v.s.spacing) / (2 * v.s.radius) }[m];
      const error = Math.abs(v.now.found[m][0] - v.now.s);
      return [error < 1e-3 ? `${error.toExponential(0)} m` : `${error.toFixed(3)} m`, limit === undefined ? _("곡률까지 쓰는 반복 계산") : _("간격이 정하는 한계 {0} m", limit.toFixed(3))];
    } })),
  ],
  plots: [
    UI.timePlot({
      title: _("투영 방법에 따른 s의 오차"), yLabel: _("오차 [m]"), digits: 4, keys: METHODS.map(([, n, color]) => ["line", color, n]),
      series: (v) => METHODS.map(([m, name, color]) => ({ x: v.d.t, y: v.d.errors[m], color, name })),
    }),
    {
      title: _("s가 몇 배로 빨라지는가"), keys: [["line", "blue", "1 / (1 − κd)"], ["dot", "orange", _("지금")]], note: _("d가 반지름 R에 가까워지면 배율이 끝없이 커진다. 이 성질 때문에 급한 커브의 안쪽 깊은 곳에서는 Frenet 좌표를 쓰기 어렵다."),
      draw(c, v) {
        const R = v.s.radius;
        const m = c.axes({ x: [-8, 24], y: [0, 6], xLabel: _("횡방향 거리 d [m]"), yLabel: _("배율") });
        m.inside(() => {
          m.line(UI.range(161, (i) => -8 + i / 5).filter((d) => d < R - 0.5).map((d) => [d, 1 / (1 - d / R)]), COLOR.blue);
          m.dot([v.s.d, 1 / (1 - v.s.d / R)], 6, COLOR.orange);
        });
        return m;
      },
    },
  ],
  equation: ({ s }) => [
    `ds/dt = <i>v</i> cos θ<sub>e</sub> / (1 − κ<i>d</i>) = ${SPEED} / (1 − ${(1 / s.radius).toFixed(4)} × ${s.d.toFixed(1)}) = <b>${(SPEED / (1 - s.d / s.radius)).toFixed(2)}</b> m/s`,
    _("커브 안쪽의 둘레는 바깥보다 짧다: 반지름 {0} m 대 {1} m", (s.radius - s.d).toFixed(1), s.radius.toFixed(0)),
  ],
  tries: [
    { text: _("커브 안쪽 깊이 들어가면?"), set: { radius: 25, d: 20 }, answer: _("점은 8 m/s로 움직이는데 s는 40 m/s로 늘어난다. 안쪽 원의 둘레가 5분의 1이기 때문이다. 같은 이유로 위치 오차 1 cm가 s에서는 5 cm가 된다.") },
    { text: _("경로점이 드문드문하면?"), set: { spacing: 6, d: 6 }, answer: _("최근접점은 s가 톱니 모양으로 튀고 최대 오차가 간격의 절반인 3 m다. 현 투영은 선분 안을 채워 오차가 크게 줄지만 선분이 바뀔 때 조금씩 튄다. 곡률을 쓰는 Newton은 거의 정확하다.") },
    { text: _("커브 바깥으로 나가면?"), set: { d: -8 }, answer: _("이번에는 s가 점보다 느리게 늘어난다. 바깥쪽이 더 먼 길이라는 뜻이다. 앞차와의 거리를 s로 잴 때 이 차이를 잊으면 안 된다.") },
  ],
});
