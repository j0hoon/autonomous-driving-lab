"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const clamp = (u, size) => u.map((x) => UI.clip(x, -size, size));

UI.page({
  title: _("QP: 최적해를 범위에 맞춰 잘라내면 왜 틀리는가?"),
  doc: "00_foundations/02_least_squares_qp",
  lead: _("그릇의 바닥(주황)이 상자 밖에 있을 때 상자 안에서 가장 낮은 곳을 찾는 문제다. 바닥을 상자 안으로 잘라낸 점(빨강)과 진짜 답(초록)은 그릇이 기울어질수록 멀어진다."),
  state: { condition: 10, angle: 35, size: 1, x: 2, y: 1.2 },
  time: { step: 1, speed: 12, unit: _("번째 반복"), digits: 0 },
  sliders: [
    { key: "condition", label: _("그릇의 길쭉함 cond(<i>P</i>)"), min: 1, max: 60, step: 1, digits: 0, reset: true },
    { key: "angle", label: _("그릇이 돌아간 각"), min: 0, max: 90, step: 1, unit: "°", digits: 0, reset: true },
    { key: "size", label: _("상자의 크기 (±)"), min: 0.3, max: 3, step: 0.1, reset: true },
  ],
  compute(s) {
    const center = [s.x, s.y];
    const { P, g } = Basics.bowl(s.condition, UI.rad(s.angle), center);
    const cost = (u) => { const e = u.map((x, i) => x - center[i]); return LA.dot(e, LA.mv(P, e)) / 2; };
    const box = [[-s.size, -s.size], [s.size, s.size]];
    const all = Basics.projectedGradient(P, g, s.condition, ...box, 3000);
    const best = all[3000];
    const distance = all.map((u) => Math.hypot(u[0] - best[0], u[1] - best[1]));
    const settled = distance.findIndex((x) => x < 1e-6);
    const end = UI.clip(settled, 5, 150);
    return { center, cost, iterates: all, best, clipped: clamp(center, s.size), distance, settled, end };
  },
  scene: {
    height: 400, reach: 1e9, nudge: 0.1, aria: _("기울어진 그릇의 등고선과 상자"),
    keys: [["line", "light", _("비용의 등고선")], ["area", "rgba(37,99,235,.12)", _("허용된 상자")], ["dot", "orange", _("그릇의 바닥 (끌 수 있다)")], ["dot", "red", _("잘라낸 답")], ["dot", "green", _("QP의 답")], ["line", "blue", _("투영 경사하강법이 지나간 길")]],
    draw(c, v) {
      const m = c.view([-3.6, 3.6], [-3, 3]);
      const { best, clipped, center, cost } = v.d;
      const [a, k] = [UI.rad(v.s.angle), v.s.condition];
      const level = (value) => UI.range(97, (i) => {
        const w = (i * Math.PI) / 48;
        const [p, q] = [Math.sqrt(2 * value) * Math.cos(w), Math.sqrt((2 * value) / k) * Math.sin(w)];
        return [center[0] + p * Math.cos(a) - q * Math.sin(a), center[1] + p * Math.sin(a) + q * Math.cos(a)];
      });
      const size = v.s.size;
      m.rect(-size, -size, size, size, UI.faded(COLOR.blue, 0.12));
      for (const value of [0.05, 0.3, 1, 2.5, 5, 9, 15, 25, 40, 70]) m.line(level(value), COLOR.light, 1);
      if (cost(best) > 1e-6) m.line(level(cost(best)), COLOR.green, 1.5);
      if (cost(clipped) > 1e-6) m.line(level(cost(clipped)), COLOR.red, 1.5, [5, 4]);
      m.line([center, clipped], COLOR.red, 1, [3, 3]);
      const path = v.d.iterates.slice(0, Math.floor(v.t + 1e-6) + 1);
      m.line(path, COLOR.blue, 2);
      path.slice(0, 40).forEach((u) => m.dot(u, 3, COLOR.blue, false));
      m.dot(clipped, 7, COLOR.red);
      m.dot(best, 7, COLOR.green);
      m.dot(path[path.length - 1], 5, COLOR.blue);
      m.dot(center, 8, COLOR.orange);
      return m;
    },
    handles: (v) => [{ at: [v.s.x, v.s.y], move: ([x, y]) => { [v.s.x, v.s.y] = [UI.clip(x, -3.4, 3.4), UI.clip(y, -2.9, 2.9)]; } }],
  },
  restartOnDrag: true,
  stats: [
    { label: _("잘라낸 답"), value: (v) => [`(${v.d.clipped.map((x) => x.toFixed(2)).join(", ")})`, _("비용 {0}", v.d.cost(v.d.clipped).toFixed(2))] },
    { label: _("QP의 답"), value: (v) => [`(${v.d.best.map((x) => x.toFixed(2)).join(", ")})`, _("비용 {0}", v.d.cost(v.d.best).toFixed(2)), "green"] },
    { label: _("잘라내기의 손해"), value: (v) => {
      const [a, b] = [v.d.cost(v.d.clipped), v.d.cost(v.d.best)];
      if (b < 1e-9) return [_("없음"), _("바닥이 상자 안에 있다")];
      return [_("{0}배", (a / b).toFixed(2)), _("비용의 비율"), a / b > 1.05 ? "red" : undefined];
    } },
    { label: _("QP의 답까지 걸린 반복"), value: (v) => [v.d.settled < 0 ? _("3000번 넘음") : _("{0}번", v.d.settled), _("거리 10⁻⁶까지")] },
  ],
  plots: [
    UI.timePlot({
      title: _("답까지의 거리"), yLabel: _("거리 (로그)"), xLabel: _("반복 횟수"), log: true, range: () => [1e-6, 10],
      keys: [["line", "blue", _("투영 경사하강법")], ["dash", "gray", _("제약이 없을 때의 가장 느린 수렴")]], digits: 6,
      series: (v) => {
        const x = UI.range(v.d.end + 1);
        const rate = (v.s.condition - 1) / (v.s.condition + 1);
        return [{ x, y: x.map((k) => Math.max(v.d.distance[0], 1e-6) * rate ** k), color: COLOR.gray, dash: [6, 5] }, { x, y: x.map((k) => v.d.distance[k]), color: COLOR.blue, name: _("거리") }];
      },
    }),
    {
      title: _("상자 안에서 본 비용"), keys: [["line", "blue", _("상자의 오른쪽 변을 따라 잰 비용")], ["dot", "red", _("잘라낸 답")], ["dot", "green", _("QP의 답")]],
      note: _("두 답이 모두 오른쪽 변 위에 있을 때 점으로 표시된다. 잘라낸 답은 이 곡선의 가장 낮은 곳이 아니다."),
      draw(c, v) {
        const size = v.s.size;
        const curve = UI.range(81, (i) => -size + (2 * size * i) / 80).map((y) => [y, v.d.cost([size, y])]);
        const m = c.axes({ x: [-size, size], y: [0, Math.max(...curve.map((p) => p[1])) * 1.05 + 1e-9], xLabel: _("변 위의 위치 u₂"), yLabel: _("비용") });
        m.line(curve, COLOR.blue);
        for (const [u, color] of [[v.d.clipped, COLOR.red], [v.d.best, COLOR.green]]) if (Math.abs(u[0] - size) < 1e-9) m.dot([u[1], v.d.cost(u)], 6, color);
        return m;
      },
    },
  ],
  tries: [
    { text: _("그릇이 둥글면 잘라내도 되는가?"), set: { condition: 1 }, answer: _("그렇다. 등고선이 원이면 바닥에서 가장 가까운 상자 안의 점이 곧 가장 낮은 점이다. 조건수가 1일 때만 잘라내기가 항상 맞다.") },
    { text: _("길쭉하게 만들면 얼마나 손해인가?"), set: { condition: 30 }, answer: _("잘라낸 답의 비용이 QP 답의 약 4배가 된다. 한 입력을 잘라냈다면 나머지 입력도 다시 정해야 하는데 잘라내기는 그러지 않는다. MPC에서 명령을 그냥 잘라내면 안 되는 까닭이다.") },
    { text: _("축과 나란하면 길쭉해도 괜찮은가?"), set: { condition: 30, angle: 0 }, answer: _("그렇다. 돌아간 각이 0°이면 두 변수가 서로 영향을 주지 않으므로 따로 잘라내도 맞다. 문제는 길쭉함 자체가 아니라 변수들이 서로 얽힌 정도다.") },
  ],
});
