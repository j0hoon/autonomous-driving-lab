"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const { TIMES, KNOT } = Traffic;
const WANTED = 12;
const START = [{ start: 3, end: 5, low: 30, high: 40, speed: 0 }, { start: 5, end: 8, low: 60, high: 72, speed: 6 }];
const LABELS = [_("보행자"), _("느린 차"), _("교차하는 차")];
const word = (side) => (side < 0 ? _("양보") : _("먼저"));

UI.page({
  title: _("ST 그래프 속도 계획: 먼저 지나갈까, 기다릴까?"),
  doc: "03_planning/07_speed_planning",
  lead: _("길은 이미 정해졌고 이제 속도만 정한다. 가로축을 시간, 세로축을 거리로 놓으면 보행자와 다른 차는 막힌 도형이 된다. 그 위를 지나는 선 하나가 속도 계획이다. 도형을 끌어 선택이 뒤집히는 순간을 찾아보자."),
  state: { speed: 10, jerk: 2, blocked: START },
  slow: true,
  time: { step: 0.05, speed: 1 },
  sliders: [
    { key: "speed", label: _("처음 속도"), min: 4, max: 18, step: 0.5, unit: "m/s" },
    { key: "jerk", label: _("저크의 비용"), min: 0, max: 20, step: 0.5 },
  ],
  buttons: [{ label: _("도형을 처음 자리로"), run: (s) => { s.blocked = START; } },
    { label: _("교차하는 차 추가"), run: (s) => { if (s.blocked.length < 3) s.blocked = [...s.blocked, { start: 1.5, end: 3, low: 52, high: 62, speed: 0 }]; } }],
  compute(s) {
    const weights = { speed: 1, accel: 2, jerk: s.jerk };
    const found = Traffic.search(s.blocked, s.speed, WANTED);
    const plans = UI.range(2 ** s.blocked.length, (k) => {
      const sides = s.blocked.map((_, i) => ((k >> i) & 1 ? 1 : -1));
      const plan = Traffic.smooth(Traffic.corridor(s.blocked, sides), s.speed, WANTED, { weights, eps: 1e-5 });
      return { sides, cost: plan ? plan.cost : Infinity, ...(plan ? { accels: plan.accels, ...Traffic.rollOut(plan.accels, s.speed) } : { s: null }) };
    });
    const chosen = found ? plans.find((p) => p.sides.every((side, i) => side === found.sides[i])) : null;
    const raw = found && Traffic.rollOut(found.accels, s.speed);
    return { found, plans, raw, plan: chosen && chosen.s ? chosen : null, end: 8 };
  },
  at(v) {
    const { plan } = v.d;
    const k = UI.clip(Math.floor(v.t / KNOT), 0, TIMES.length - 2);
    const dt = v.t - TIMES[k];
    if (!plan) return { s: v.s.speed * v.t, v: v.s.speed, a: 0 };
    return { s: plan.s[k] + plan.v[k] * dt + (plan.accels[k] * dt * dt) / 2, v: plan.v[k] + plan.accels[k] * dt, a: plan.accels[k] };
  },
  scene: {
    height: 360, reach: 40, nudge: 0.5, aria: _("시간과 거리의 그래프에 그린 막힌 도형과 속도 계획"),
    keys: [["line", "blue", _("다듬은 계획")], ["dash", "orange", _("탐색 결과 그대로")], ["line", "light", _("다른 순서")], ["area", "#fecaca", _("막힌 곳 (끌 수 있다)")]],
    note: (v) => (v.d.plan ? _("선의 기울기가 속도다. 도형의 아래로 지나면 기다리는 것이고, 위로 지나면 먼저 가는 것이다.") : _("<b>기다릴 수도, 먼저 갈 수도 없다.</b> 딜레마 존이다. 더 일찍 알았어야 한다.")),
    draw(c, v) {
      const m = c.axes({ x: [0, 8], y: [0, 110], xLabel: _("시간 t [s]"), yLabel: _("거리 s [m]") });
      const curve = (s) => s.map((value, k) => [TIMES[k], value]);
      m.inside(() => {
        v.s.blocked.forEach((b, i) => {
          const corner = (t, high) => [t, Traffic.bounds(b, t)[high]];
          m.fill([corner(b.start, 0), corner(b.end, 0), corner(b.end, 1), corner(b.start, 1)], "#fecaca");
          m.text(LABELS[i], [(b.start + b.end) / 2, (b.low + b.high) / 2 + (b.speed * (b.end - b.start)) / 2], "center", "#991b1b", [0, 4]);
        });
        for (const p of v.d.plans) if (p.s && p !== v.d.plan) m.line(curve(p.s), COLOR.light, 1.5);
        if (v.d.raw) m.line(curve(v.d.raw.s), COLOR.orange, 1.5, [5, 4]);
        if (v.d.plan) m.line(curve(v.d.plan.s), COLOR.blue, 3);
        m.line([[v.t, 0], [v.t, 110]], COLOR.light, 1, [3, 3]);
        m.dot([v.t, v.now.s], 6, v.d.plan ? COLOR.blue : COLOR.red);
      });
      return m;
    },
    handles: (v) => v.s.blocked.map((b, k) => {
      const [width, height] = [b.end - b.start, b.high - b.low];
      const rise = (b.speed * width) / 2;
      return { at: [b.start + width / 2, b.low + height / 2 + rise], move([t, s]) {
        const start = UI.clip(t - width / 2, 0.5, 8 - width);
        const low = UI.clip(s - height / 2 - rise, 3, 95);
        v.s.blocked = v.s.blocked.map((one, i) => (i === k ? { ...one, start, end: start + width, low, high: low + height } : one));
      } };
    }),
  },
  stats: [
    { label: _("탐색이 고른 순서"), value: (v) => (v.d.plan ? [v.d.found.sides.map(word).join(", "), _("{0}에 대해", v.s.blocked.map((_, i) => LABELS[i]).join(", "))] : [_("✕ 불가능"), _("어떤 순서로도 지나갈 수 없다"), "red"]) },
    { label: _("비용"), value: (v) => { const best = Math.min(...v.d.plans.map((p) => p.cost)); return [v.d.plan ? v.d.plan.cost.toFixed(0) : "-", Number.isFinite(best) ? _("모든 순서를 푼 최솟값 {0}", best.toFixed(0)) : _("모든 순서가 막혔다"), v.d.plan && v.d.plan.cost < best * 1.001 + 0.01 ? "green" : undefined]; } },
    { label: _("가능한 순서"), value: (v) => [`${v.d.plans.filter((p) => p.s).length} / ${v.d.plans.length}`, _("나머지는 몸체가 막힌 곳을 지난다")] },
    { label: _("가장 센 감속"), value: (v) => [v.d.plan ? `${Math.max(0, -Math.min(...v.d.plan.accels)).toFixed(1)} m/s²` : "-", _("한계는 4 m/s²")] },
  ],
  plots: [
    {
      title: _("도로에서 본 모습"), height: 130, keys: [["area", "blue", _("내 차")], ["area", "#fecaca", _("지금 막힌 곳")]], note: _("막힌 곳은 차의 길이를 더한 크기다. 차의 앞범퍼가 들어가면 안 된다."),
      draw(c, v) {
        const m = c.view([-6, 110], [-6, 6]);
        m.rect(-6, -2, 110, 2, "#f3f4f6");
        for (const b of v.s.blocked) { const [low, high, active] = Traffic.bounds(b, v.t); if (active) m.rect(low, -2, high, 2, "#fecaca"); }
        m.rect(v.now.s - 4.5, -0.95, v.now.s, 0.95, v.d.plan ? COLOR.blue : COLOR.red);
        m.text(`${v.now.v.toFixed(1)} m/s`, [v.now.s - 2, 3.2], "center", COLOR.ink);
        return m;
      },
    },
    {
      title: _("속도"), height: 240, keys: [["line", "blue", _("다듬은 계획")], ["dash", "orange", _("탐색 결과 그대로")], ["dash", "gray", _("바라는 속도 12 m/s")]],
      draw(c, v) {
        const m = c.axes({ x: [0, 8], y: [0, 19], xLabel: _("시간 [s]"), yLabel: _("속도 [m/s]") });
        m.line([[0, WANTED], [8, WANTED]], COLOR.gray, 1.5, [4, 4]);
        if (v.d.raw) m.line(v.d.raw.v.map((y, k) => [TIMES[k], y]), COLOR.orange, 1.5, [5, 4]);
        if (v.d.plan) m.line(v.d.plan.v.map((y, k) => [TIMES[k], y]), COLOR.blue, 2.5);
        m.dot([v.t, v.now.v], 5, COLOR.blue);
        return m;
      },
    },
    {
      title: _("순서마다의 비용"), height: 240, keys: [["area", "blue", _("탐색이 고른 순서")], ["area", "gray", _("나머지")]], note: _("순서 하나마다 QP 하나를 풀었다. 도형이 하나 늘 때마다 막대가 두 배로 늘어난다."),
      draw(c, v) {
        const n = v.d.plans.length;
        const top = Math.max(...v.d.plans.map((p) => p.cost).filter(Number.isFinite), 1) * 1.2;
        const m = c.axes({ x: [-0.6, n - 0.4], y: [0, top], xLabel: "", yLabel: _("비용"), xTicks: [] });
        v.d.plans.forEach((p, i) => {
          if (p.s) m.rect(i - 0.32, 0, i + 0.32, p.cost, p === v.d.plan ? COLOR.blue : UI.faded(COLOR.gray, 0.5));
          m.text(p.s ? p.cost.toFixed(0) : _("불가능"), [i, p.s ? p.cost : 0], "center", COLOR.ink, [0, -5]);
          m.text(p.sides.map((side) => (n > 4 ? word(side)[0] : word(side))).join(n > 4 ? "" : "-"), [i, 0], "center", COLOR.muted, [0, 15]);
        });
        return m;
      },
    },
  ],
  tries: [
    { text: _("보행자가 조금 늦게 들어오면?"), set: { blocked: [{ ...START[0], start: 3.4, end: 5.4 }, START[1]] }, answer: _("0.4초 늦어졌을 뿐인데 계획이 통째로 바뀐다. 이제는 속도를 올려 먼저 지나가는 편이 훨씬 싸다. 두 계획의 중간은 보행자와 부딪히는 선이므로, 선택은 연속으로 변하지 않는다.") },
    { text: _("빠르게 달리다가 발견하면?"), set: { speed: 16, blocked: [{ start: 2, end: 5, low: 28, high: 38, speed: 0 }] }, answer: _("멈추려면 32 m가 필요한데 28 m 앞이고, 먼저 가려면 2초 안에 38 m를 지나야 하는데 35 m밖에 못 간다. 딜레마 존이다. 속도를 12 m/s 아래로 낮추면 이 구간이 사라진다.") },
    { text: _("차 사이로 끼어들 수 있는가?"), set: { speed: 12, blocked: [{ start: 2, end: 4, low: 34, high: 42, speed: 0 }, { start: 4.5, end: 8, low: 62, high: 74, speed: 4 }, { start: 1.5, end: 3, low: 52, high: 62, speed: 0 }] }, answer: _("도형이 셋이면 순서는 여덟 가지다. 탐색은 여덟 가지를 따로 풀지 않고도 가장 싼 순서를 고른다. 지금은 한 가지만 가능하다. 도형을 끌어 가능한 막대를 늘려 보자.") },
  ],
});
