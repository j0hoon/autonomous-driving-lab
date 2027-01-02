"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const H = 0.5;
const LENGTH = 170;
const S = UI.range(LENGTH / H, (i) => i * H);
const base = Planning.obstacleRoad();
const SIDES = UI.range(8, (k) => [0, 1, 2].map((i) => ((k >> (2 - i)) & 1 ? 1 : -1)));
const nameOf = (sides) => sides.map((side) => (side > 0 ? _("좌") : _("우"))).join("-");
const power = (value) => String(Math.round(10 ** value));

UI.page({
  title: _("경로 최적화: 장애물의 왼쪽과 오른쪽, 어느 쪽이 나은가?"),
  doc: "03_planning/05_path_optimization",
  lead: _("장애물마다 지나갈 쪽을 정하면 남는 문제는 통로 안에서 가장 매끄러운 선을 찾는 QP다. 장애물 3개면 조합은 8가지다. 장애물을 끌며 가장 싼 조합이 바뀌는 순간을 찾아보자."),
  state: { second: 2.3, third: 3.3, pick: -1, obstacles: base.obstacles },
  slow: true,
  sliders: [
    { key: "second", label: _("휘어짐(2차 미분)의 비용"), min: 0, max: 4, step: 0.1, show: power },
    { key: "third", label: _("휘어짐이 변하는 비용(3차)"), min: 0, max: 5, step: 0.1, show: power },
  ],
  buttons: [{ label: _("가장 싼 조합 보기"), run: (s) => { s.pick = -1; } }, { label: _("장애물을 처음 자리로"), run: (s) => { s.obstacles = base.obstacles; } }],
  compute(s) {
    const road = { ...base, obstacles: s.obstacles };
    const weights = { second: 10 ** s.second, third: 10 ** s.third };
    const plans = SIDES.map((sides) => {
      const { lower, upper } = Planning.corridor(road, S, sides);
      const solution = Planning.smoothPath(lower, upper, H, weights);
      return { sides, lower, upper, ...(solution || { d: null, cost: Infinity }) };
    });
    const best = plans.reduce((b, p, i) => (p.cost < plans[b].cost ? i : b), 0);
    const shown = s.pick >= 0 ? s.pick : best;
    return { road, plans, best, shown, plan: plans[shown] };
  },
  scene: {
    height: 300, reach: 40, nudge: 0.5, aria: _("도로를 곧게 편 그림과 통로, 경로"),
    keys: [["area", "#dbeafe", _("차의 뒤축이 지나갈 수 있는 통로")], ["line", "blue", _("QP가 찾은 경로")], ["dot", "red", _("장애물 (끌 수 있다)")]],
    note: _("도로를 곧게 펴고 세로 방향을 늘려 그렸다. 통로는 차의 크기만큼 장애물을 부풀린 뒤 남은 곳이다."),
    draw(c, v) {
      const m = c.axes({ x: [0, LENGTH], y: [-5.5, 5.5], xLabel: _("경로를 따라 잰 거리 s [m]"), yLabel: _("횡위치 d [m]"), yTicks: [-4, -2, 0, 2, 4] });
      const { lower, upper, d } = v.d.plan;
      m.inside(() => {
        UI.range(S.length - 1).forEach((i) => lower[i] < upper[i] && m.rect(S[i], lower[i], S[i] + H, upper[i], "#dbeafe"));
        if (d) m.line(d.map((value, i) => [S[i], value]), COLOR.blue, 3);
        for (const [s, offset, radius] of v.s.obstacles) m.circle([s, offset], radius, COLOR.red);
        if (!d) m.text(_("이 조합으로는 지나갈 수 없다"), [LENGTH / 2, 4.6], "center", COLOR.red);
      });
      return m;
    },
    handles: (v) => v.s.obstacles.map(([s, d, radius], k) => ({ at: [s, d], move([x, y]) {
      v.s.obstacles = v.s.obstacles.map((o, i) => (i === k ? [UI.clip(x, 20, 160), UI.clip(y, -4, 4), radius] : o));
    } })),
  },
  stats: [
    { label: _("보고 있는 조합"), value: (v) => [nameOf(SIDES[v.d.shown]), v.d.plans[v.d.best].cost === Infinity ? _("모든 조합이 막혔다") : v.d.shown === v.d.best ? _("가장 싼 조합") : _("가장 싼 것은 {0}", nameOf(SIDES[v.d.best])), v.d.shown === v.d.best && v.d.plan.d ? "green" : undefined] },
    { label: _("비용"), value: (v) => [v.d.plan.d ? v.d.plan.cost.toFixed(1) : _("불가능"), _("가장 싼 비용 {0}", Number.isFinite(v.d.plans[v.d.best].cost) ? v.d.plans[v.d.best].cost.toFixed(1) : "-")] },
    { label: _("최대 횡위치"), value: (v) => [v.d.plan.d ? `${Math.max(...v.d.plan.d.map(Math.abs)).toFixed(2)} m` : "-", _("도로의 한계는 4 m")] },
    { label: _("지나갈 수 있는 조합"), value: (v) => [`${v.d.plans.filter((p) => p.d).length} / 8`, _("나머지는 통로가 막힌다")] },
  ],
  plots: [
    {
      title: _("8가지 조합의 비용"), height: 260, keys: [["area", "green", _("가장 싼 조합")], ["area", "blue", _("보고 있는 조합")], ["area", "gray", _("나머지")]], note: _("막대를 누르면 그 조합의 경로를 볼 수 있다."),
      draw(c, v) {
        const costs = v.d.plans.map((p) => p.cost);
        const top = Math.max(...costs.filter(Number.isFinite), 1) * 1.15;
        const m = c.axes({ x: [-0.6, 7.6], y: [0, top], xLabel: "", yLabel: _("비용"), xTicks: [] });
        costs.forEach((cost, i) => {
          const color = i === v.d.best ? COLOR.green : i === v.d.shown ? COLOR.blue : COLOR.gray;
          if (Number.isFinite(cost)) m.rect(i - 0.32, 0, i + 0.32, cost, i === v.d.best || i === v.d.shown ? color : UI.faded(COLOR.gray, 0.5));
          m.text(Number.isFinite(cost) ? cost.toFixed(0) : _("막힘"), [i, Number.isFinite(cost) ? cost : 0], "center", COLOR.ink, [0, -5]);
          m.text(c.width < 420 ? nameOf(SIDES[i]).replaceAll("-", "") : nameOf(SIDES[i]), [i, 0], "center", COLOR.muted, [0, 15]);
        });
        return m;
      },
      click(v, [x], api) {
        v.s.pick = UI.clip(Math.round(x), 0, 7);
        api.update();
      },
    },
    {
      title: _("경로가 휘어진 정도"), height: 260, keys: [["line", "blue", _("2차 미분 d″")], ["dash", "red", _("한계 ±0.1 1/m")]], note: _("비용을 키우면 이 값이 작아지고, 대신 경로가 가운데에서 더 오래 벗어나 있는다."),
      draw(c, v) {
        const m = c.axes({ x: [0, LENGTH], y: [-0.11, 0.11], xLabel: "s [m]", yLabel: "d″ [1/m]" });
        for (const y of [-0.1, 0.1]) m.line([[0, y], [LENGTH, y]], COLOR.red, 1.5, [6, 5]);
        const { d } = v.d.plan;
        if (d) m.line(d.slice(2).map((value, i) => [S[i + 1], (value - 2 * d[i + 1] + d[i]) / (H * H)]), COLOR.blue);
        return m;
      },
    },
  ],
  tries: [
    { text: _("일부러 나쁜 쪽을 고르면?"), set: { pick: 5 }, answer: _("좌-우-좌는 비용이 가장 싼 우-좌-우의 약 3배다. 세 장애물이 모두 가운데에서 살짝 비켜 있으므로 넓은 쪽을 번갈아 지나는 편이 낫다. QP는 정해 준 조합 안에서만 최선을 찾는다.") },
    { text: _("장애물 하나가 가운데에 오면?"), set: { obstacles: [[45, 0.5, 0.8], [85, 0, 0.8], [125, 0.6, 0.8]] }, answer: _("싼 조합이 '우-우-우'로 바뀌었다. 가운데 장애물을 위아래로 조금씩 끌어 보자. 가장 싼 조합이 어느 순간 갑자기 바뀌고 경로도 통째로 바뀐다. 좌우 선택은 연속으로 변하지 않아서 QP 하나로는 풀 수 없다.") },
    { text: _("매끄러움의 비용을 낮추면?"), set: { second: 0, third: 0 }, answer: _("경로가 장애물 앞까지 가운데를 지키다가 급하게 비켜난다. 휘어진 정도가 한계 ±0.1에 닿는다. 비용의 비율이 경로의 성격을 정한다.") },
  ],
});
