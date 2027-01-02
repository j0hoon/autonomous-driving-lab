"use strict";

const _ = I18N.t;
const { COLOR } = UI;
const LENGTH = { one: 260, two: 900 };
const CARS = 24;

/** Red for standing cars through yellow to blue for the fastest. */
const shade = (v, top) => {
  const stops = [[165, 0, 38], [244, 109, 67], [254, 224, 144], [116, 173, 209], [49, 54, 149]];
  const at = UI.clip(v / top, 0, 1) * 4;
  const i = Math.min(Math.floor(at), 3);
  return `rgb(${stops[i].map((low, k) => Math.round(low + (at - i) * (stops[i + 1][k] - low))).join(",")})`;
};

UI.page({
  title: _("IDM과 MOBIL: 정체는 왜 이유 없이 생기는가?"),
  doc: "06_prediction/02_idm_mobil",
  lead: _("IDM은 앞차와의 간격만 보고 가속도를 정하는 운전자 모델이다. 모두가 같은 규칙을 지켜도, 반응이 느긋하면 작은 흔들림이 뒤로 갈수록 커져 정체가 된다. MOBIL은 언제 차선을 바꿀지 정한다."),
  state: { mode: "one", accel: 0.6, cars: 22, headway: 1.2, politeness: 0, safeBrake: 3 },
  random: true,
  live: true,
  slow: true,
  time: { step: 0.25, speed: 10, digits: 0 },
  choices: [{ key: "mode", label: _("도로"), options: [["one", _("한 차로 (IDM)")], ["two", _("두 차로 (MOBIL)")]] }],
  sliders: [
    { key: "accel", label: _("가속도 a (작을수록 느긋하다)"), min: 0.3, max: 3, step: 0.1, unit: "m/s²" },
    { key: "headway", label: _("앞차와의 시간 간격 T"), min: 0.8, max: 2, step: 0.1, unit: "s" },
    { key: "cars", label: _("차의 수"), min: 8, max: 30, step: 1, digits: 0, unit: _("대"), hidden: (s) => s.mode !== "one" },
    { key: "politeness", label: _("배려 p (0이면 이기적)"), min: 0, max: 1, step: 0.1, hidden: (s) => s.mode !== "two" },
    { key: "safeBrake", label: _("뒤차에 허용하는 감속"), min: 1, max: 9, step: 0.5, unit: "m/s²", hidden: (s) => s.mode !== "two" },
  ],
  compute(s, seed) {
    const driver = { ...Traffic.DRIVER, accel: s.accel, headway: s.headway };
    const end = s.mode === "one" ? 400 : 300;
    if (s.mode === "one") {
      const { rows, steady } = Traffic.ring(s.cars, LENGTH.one, end, driver, 0.5 + 0.1 * seed, 0.05);
      const kept = rows.filter((_, k) => k % 5 === 0).map((r) => ({ x: r.x.map((x) => x % LENGTH.one), v: r.v, lane: r.x.map(() => 0) }));
      return { rows: kept, steady, end, top: 10, slow: kept[0].x.map(() => false), critical: Traffic.criticalAccel(steady, driver), changes: 0, forced: 0 };
    }
    const rng = LA.random(seed);
    const order = UI.range(CARS, (i) => [rng.uniform(), i]).sort((a, b) => a[0] - b[0]).map(([, i]) => i);
    const slow = order.map((rank) => rank < CARS / 4);
    const road = new Traffic.RingRoad(LENGTH.two, UI.range(CARS, (i) => (i * LENGTH.two) / CARS), UI.range(CARS, (i) => i % 2), UI.range(CARS, () => 15), slow.map((truck) => (truck ? 18 : 30)),
      { politeness: s.politeness, safeBrake: s.safeBrake }, driver);
    const rows = UI.range(end * 4, () => {
      road.step(0.25);
      return { x: road.x, v: road.v, lane: [...road.lane], changes: road.changes };
    });
    return { rows, steady: null, end, top: 30, slow, changes: road.changes, forced: Math.max(0, ...road.forced) };
  },
  at: (v) => v.d.rows[UI.clip(Math.round(v.t / 0.25), 0, v.d.rows.length - 1)],
  scene: {
    height: 400, ratio: 0.95, aria: _("원형 도로를 도는 차들"), keys: [["dot", "rgb(165,0,38)", _("멈춘 차")], ["dot", "rgb(254,224,144)", _("느린 차")], ["dot", "rgb(49,54,149)", _("빠른 차")]],
    note: (v) => (v.s.mode === "one" ? _("둘레 260 m의 도로에서 차들이 시계 반대 방향으로 돈다. 처음에는 한 대만 살짝 앞으로 나와 있다. 10배 빠르게 재생한다.") : _("둘레 900 m의 두 차로 도로다. 네모는 시속 65 km로 가려는 트럭, 동그라미는 시속 108 km로 가려는 승용차다. 10배 빠르게 재생한다.")),
    draw(c, v) {
      const m = c.view([-54, 54], [-54, 54]);
      const road = LENGTH[v.s.mode];
      const radii = v.s.mode === "one" ? [44] : [48, 40];
      const circle = (radius) => UI.range(121, (i) => [radius * Math.cos((i * Math.PI) / 60), radius * Math.sin((i * Math.PI) / 60)]);
      for (const radius of radii) m.line(circle(radius), "#e5e7eb", 7 * m.scale);
      v.now.x.forEach((x, i) => {
        const angle = (2 * Math.PI * x) / road;
        const at = [radii[v.now.lane[i]] * Math.cos(angle), radii[v.now.lane[i]] * Math.sin(angle)];
        const color = shade(v.now.v[i], v.d.top);
        if (v.d.slow[i]) m.rect(at[0] - 2.2, at[1] - 2.2, at[0] + 2.2, at[1] + 2.2, color);
        else m.dot(at, Math.max(5, 2 * m.scale), color);
      });
      const mean = v.now.v.reduce((a, b) => a + b, 0) / v.now.v.length;
      m.text(_("평균 {0} m/s", mean.toFixed(1)), [0, 2], "center");
      m.text(_("가장 느린 차 {0} m/s", Math.min(...v.now.v).toFixed(1)), [0, -5], "center", COLOR.muted);
      return m;
    },
  },
  stats: [
    { label: (v) => (v.s.mode === "one" ? _("안정해지는 a (식의 예측)") : _("차선 변경 횟수")), value: (v) => (v.s.mode === "one"
      ? [`${v.d.critical.toFixed(2)} m/s²`, v.s.accel > v.d.critical ? _("✓ 흔들림이 사라진다") : _("✕ 긴 줄에서는 흔들림이 커진다"), v.s.accel > v.d.critical ? "green" : "red"] : [_("{0}번", v.now.changes), _("300초 동안 {0}번", v.d.changes)]) },
    { label: _("마지막 100초의 평균 속도"), value: (v) => { const late = v.d.rows.slice(-400); const mean = late.reduce((sum, r) => sum + r.v.reduce((a, b) => a + b, 0) / r.v.length, 0) / late.length; return [`${mean.toFixed(2)} m/s`, v.d.steady !== null ? _("똑같이 달리면 {0} m/s", v.d.steady.toFixed(2)) : _("트럭은 18, 승용차는 30 m/s를 바란다")]; } },
    { label: _("지금 속도의 범위"), value: (v) => [`${Math.min(...v.now.v).toFixed(1)} ~ ${Math.max(...v.now.v).toFixed(1)}`, "m/s"] },
    { label: (v) => (v.s.mode === "one" ? _("주기 45초 흔들림의 배율") : _("끼어들기로 뒤차가 밟은 최대 감속")), value: (v) => (v.s.mode === "one"
      ? [Traffic.waveGain(v.d.steady, (2 * Math.PI) / 45, { ...Traffic.DRIVER, accel: v.s.accel, headway: v.s.headway }).toFixed(3), _("차 한 대를 지날 때마다 곱해진다")] : [`${v.d.forced.toFixed(2)} m/s²`, _("안전 조건 {0} m/s²를 넘지 않는다", v.s.safeBrake.toFixed(1)), "green"]) },
  ],
  plots: [
    {
      title: _("시간에 따른 모든 차의 위치"), height: 300, keys: [["dot", "rgb(165,0,38)", _("멈춤")], ["dot", "rgb(49,54,149)", _("빠름")]], note: _("선 하나가 차 한 대다. 붉은 띠가 정체다. 차는 위로 가는데 정체는 아래로, 즉 뒤로 움직인다."),
      draw(c, v) {
        const road = LENGTH[v.s.mode];
        const m = c.axes({ x: [0, v.d.end], y: [0, road], xLabel: _("시간 [s]"), yLabel: _("위치 [m]") });
        const { ctx } = c;
        v.d.rows.forEach((r, k) => {
          if (k % 6) return;
          r.x.forEach((x, i) => {
            ctx.fillStyle = shade(r.v[i], v.d.top);
            ctx.fillRect(m.X(k * 0.25), m.Y(x), 1.8, 1.8);
          });
        });
        m.line([[v.t, 0], [v.t, road]], COLOR.orange, 1.5);
        return m;
      },
      click: (v, [t], api) => api.seek(t),
    },
    UI.timePlot({
      title: _("가장 느린 차와 가장 빠른 차"), yLabel: _("속도 [m/s]"), height: 300, digits: 1, keys: [["line", "red", _("가장 느린 차")], ["line", "blue", _("가장 빠른 차")]],
      series: (v) => {
        const rows = v.d.rows.filter((_, k) => k % 4 === 0);
        const x = rows.map((_, k) => k);
        return [{ x, y: rows.map((r) => Math.min(...r.v)), color: COLOR.red, name: _("느린 차") }, { x, y: rows.map((r) => Math.max(...r.v)), color: COLOR.blue, name: _("빠른 차") }];
      },
    }),
  ],
  tries: [
    { text: _("정체를 없애려면 얼마나 민첩해야 하는가?"), set: { accel: 1.6 }, answer: _("a가 식이 예측한 경계를 넘으면 흔들림이 사라지고 모두 같은 속도로 달린다. 차의 수도, 도로도 그대로인데 평균 속도가 크게 오른다. 경계보다 조금 낮은 1.2로 내려 보자.") },
    { text: _("차를 줄이면?"), set: { cars: 12 }, answer: _("a가 경계보다 작은데도 정체가 생기지 않는다. 식은 아주 긴 줄을 가정하는데, 커지는 것은 긴 파장의 흔들림뿐이다. 12대짜리 고리에는 그만큼 긴 흔들림이 들어갈 자리가 없다. 차를 한 대씩 늘리며 언제부터 정체가 생기는지 찾아보자.") },
    { text: _("차선을 이기적으로 바꾸면?"), set: { mode: "two", accel: 1.5, politeness: 0 }, answer: _("승용차가 트럭을 피해 끊임없이 차선을 바꾼다. 뒤차는 안전 조건까지 브레이크를 밟게 된다. p를 1로 올려 보자. 여러 번 평균하면 남을 배려할 때 전체 평균이 더 빠르다.") },
    { text: _("안전 조건을 느슨하게 하면?"), set: { mode: "two", accel: 1.5, politeness: 0, safeBrake: 9 }, answer: _("끼어들기가 크게 늘고 뒤차가 급제동한다. 부딪히지는 않지만 평균 속도는 거의 오르지 않는다. 위험을 감수하고 얻는 것이 적다.") },
  ],
});
