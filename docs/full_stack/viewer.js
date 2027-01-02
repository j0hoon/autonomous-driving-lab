"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const ROAD = Stack.sCurve();
const EDGE = Stack.HALF_LANE - Stack.HALF_WIDTH;
const OFF = { full: {}, gps: { localise: "gps", smoothFrame: false }, predict: { predict: false }, commit: { commit: false }, guard: { guard: false } };

/** Arc length and offset of a point, for the ST graph. */
function onRoad(x, y) {
  const i = ADLab.nearestIndex(ROAD, { x, y });
  return [ROAD.s[i], -Math.sin(ROAD.yaw[i]) * (x - ROAD.x[i]) + Math.cos(ROAD.yaw[i]) * (y - ROAD.y[i])];
}

UI.page({
  title: _("통합 주행: 부품을 이어 붙이면 잘 달릴까?"),
  doc: "07_integration/01_full_stack",
  lead: _("EKF가 내 위치를 추정하고, IMM이 다른 물체를 추적하고, ST 그래프에서 속도를 정하고, LQR이 조향하고, 안전 필터가 마지막으로 지킨다. 지금까지 만든 부품 전부가 한 시나리오를 달린다. 부품을 하나 꺼 보고 무엇이 무너지는지 보자."),
  state: { off: "full", gps: 0.5, bias: 0, start: 1.8, speed: 1.5, trigger: 84 },
  slow: true,
  random: true,
  time: { step: 0.05, speed: 1.5 },
  choices: [{ key: "off", label: _("빼 볼 부품"), options: [["full", _("없음 (전체 스택)")], ["gps", "EKF"], ["predict", _("예측")], ["commit", _("결정 지키기")], ["guard", _("안전 필터")]] }],
  sliders: [
    { key: "gps", label: _("GPS 잡음"), min: 0, max: 3, step: 0.1, unit: "m" },
    { key: "bias", label: _("GPS 치우침 (왼쪽으로)"), min: 0, max: 2, step: 0.1, unit: "m" },
    { key: "start", label: _("보행자가 걷기 시작하는 때"), min: 0, max: 3.5, step: 0.1, unit: "s" },
    { key: "speed", label: _("보행자의 속도"), min: 1, max: 2, step: 0.1, unit: "m/s" },
    { key: "trigger", label: _("옆길의 차가 출발할 때 내 위치"), min: 70, max: 95, step: 1, unit: "m", digits: 0 },
  ],
  compute(s, seed) {
    const actors = [Stack.crossing(ROAD, 60, s.speed, s.start), Stack.turningIn(ROAD, 135, s.trigger)];
    const log = Stack.drive(ROAD, actors, { gpsStd: s.gps, gpsBias: [0, s.bias], ...OFF[s.off] }, Stack.drawNoise(LA.random(seed), 1200, 2));
    const crash = log.findIndex((row) => row.gap <= 0);
    const lanes = [0, 1].map((i) => log.map((row) => onRoad(row.actors[i][0], row.actors[i][1])));
    return { log, lanes, crash: crash < 0 ? null : log[crash].t, end: log[log.length - 1].t };
  },
  at: (v) => v.d.log[UI.clip(Math.round(v.t / 0.05), 0, v.d.log.length - 1)],
  scene: {
    height: 330, aria: _("도로를 달리는 내 차와 보행자와 다른 차"),
    keys: [["area", "blue", _("내 차")], ["dash", "blue", _("추정한 내 위치")], ["area", "red", _("보행자와 다른 차")], ["dot", "orange", _("4초 뒤까지의 예측 (1초마다)")]],
    note: (v) => {
      if (v.now.gap <= 0) return _("<b>부딪혔다.</b>");
      if (v.now.accel < v.now.wanted - 0.05) return _("<b>안전 필터가 계획보다 세게 밟고 있다.</b>");
      if (!v.now.plan) return _("<b>피할 수 있는 계획이 없어 급제동한다.</b>");
      return v.now.first.size && v.now.blocked.length ? _("먼저 지나가기로 했다.") : v.now.blocked.length ? _("양보하거나 뒤따라간다.") : _("앞이 비어 있다.");
    },
    draw(c, v) {
      const [x, y, yaw] = v.now.truth;
      const width = 62;
      const height = (width * c.height) / c.width;
      const m = c.view([x - 14, x - 14 + width], [y - height / 2, y + height / 2], 0);
      const shown = UI.range(ROAD.x.length).filter((i) => Math.abs(ROAD.x[i] - x - 17) < 45 && i % 5 === 0);
      const side = (d) => shown.map((i) => [ROAD.x[i] - d * Math.sin(ROAD.yaw[i]), ROAD.y[i] + d * Math.cos(ROAD.yaw[i])]);
      m.fill([...side(Stack.HALF_LANE), ...side(-Stack.HALF_LANE).reverse()], "#f3f4f6");
      for (const d of [-Stack.HALF_LANE, Stack.HALF_LANE]) m.line(side(d), COLOR.light, 2);
      m.line(side(0), COLOR.light, 1.5, [8, 6]);
      const [walker, other] = v.now.actors;
      m.circle(walker.slice(0, 2), 0.5, COLOR.red);
      m.fill(Stack.corners(...other, Stack.CAR), UI.faded(COLOR.red, 0.6));
      m.car({ x, y, yaw, steer: v.now.steer });
      const middle = (Stack.FRONT - Stack.REAR) / 2;
      const [ex, ey, eyaw] = v.now.estimate;
      const ghost = Stack.corners(ex + middle * Math.cos(eyaw), ey + middle * Math.sin(eyaw), eyaw, [(Stack.FRONT + Stack.REAR) / 2, Stack.HALF_WIDTH]);
      m.line([...ghost, ghost[0]], COLOR.blue, 1.5, [4, 3]);
      for (const future of v.now.futures) for (const point of future) m.dot(point.slice(0, 2), 3, COLOR.orange);
      m.text(`${v.now.v.toFixed(1)} m/s`, [x + 1.3, y], "center", COLOR.ink, [0, -24]);
      m.ruler(10);
      return m;
    },
  },
  stats: [
    { label: _("가장 가까웠던 간격"), value: (v) => { const gap = Math.min(...v.d.log.map((r) => r.gap)); return [`${gap.toFixed(2)} m`, v.d.crash === null ? _("✓ 부딪히지 않았다") : _("✕ {0}초에 부딪혔다", v.d.crash.toFixed(1)), v.d.crash === null ? "green" : "red"]; } },
    { label: _("가장 큰 횡오차"), value: (v) => { const most = Math.max(...v.d.log.map((r) => Math.abs(r.lateral))); return [`${most.toFixed(2)} m`, most > EDGE ? _("✕ {0} m를 넘어 차선을 벗어났다", EDGE.toFixed(2)) : _("✓ 차선 안 ({0} m까지)", EDGE.toFixed(2)), most > EDGE ? "red" : "green"]; } },
    { label: _("도착까지 걸린 시간"), value: (v) => [`${v.d.end.toFixed(1)} s`, _("270 m를 가는 데")] },
    { label: _("안전 필터가 나선 시간"), value: (v) => [`${((100 * v.d.log.filter((r) => r.accel < r.wanted - 0.05).length) / v.d.log.length).toFixed(0)} %`, _("작을수록 계획이 좋았다")] },
  ],
  plots: [
    {
      title: _("지금의 ST 그래프"), height: 250, keys: [["area", "#fecaca", _("지나면 안 되는 곳")], ["line", "blue", _("속도 계획")]],
      note: _("0.5초마다 다시 그리고 다시 푼다. 도형이 얼마나 흔들리는지가 추적과 예측의 품질이다."),
      draw(c, v) {
        const m = c.axes({ x: [0, 8], y: [0, 80], xLabel: _("앞으로의 시간 [s]"), yLabel: _("앞으로의 거리 [m]") });
        m.inside(() => {
          for (const b of v.now.blocked) {
            const corner = (t, high) => [t, Math.min(Traffic.bounds(b, t)[high], 500)];
            m.fill([corner(b.start, 0), corner(b.end, 0), corner(b.end, 1), corner(b.start, 1)], "#fecaca");
          }
          const plan = v.now.plan || new Array(32).fill(-5);
          const from = v.d.log[v.now.plannedAt];
          let [s, speed] = [0, from.v];
          const points = [[0, 0]];
          plan.forEach((a, k) => { const next = Math.max(speed + 0.25 * a, 0); s += 0.125 * (speed + next); speed = next; points.push([0.25 * (k + 1), s]); });
          m.line(points, v.now.plan ? COLOR.blue : COLOR.red, 2.5);
          m.dot([v.now.t - from.t, v.now.s - from.s], 5, COLOR.blue);
        });
        return m;
      },
    },
    {
      title: _("지나온 길"), height: 250, keys: [["line", "blue", _("내 앞범퍼")], ["area", "orange", _("차로 안의 보행자")], ["area", "red", _("차로 안의 다른 차")]],
      draw(c, v) {
        const m = c.axes({ x: [0, v.d.end], y: [0, 290], xLabel: _("시간 [s]"), yLabel: _("도로를 따라 잰 거리 [m]") });
        v.d.lanes.forEach((lane, i) => {
          const half = i ? Stack.CAR[0] : 1;
          const color = i ? UI.faded(COLOR.red, 0.5) : COLOR.orange;
          for (let k = 0; k + 4 < lane.length; k += 4) if (Math.abs(lane[k][1]) < Stack.HALF_LANE) m.fill([[k * 0.05, lane[k][0] - half], [(k + 4) * 0.05, lane[k + 4][0] - half], [(k + 4) * 0.05, lane[k + 4][0] + half], [k * 0.05, lane[k][0] + half]], color);
        });
        m.line(v.d.log.map((r) => [r.t, r.s + Stack.FRONT]), COLOR.blue, 2.5);
        m.dot([v.now.t, v.now.s + Stack.FRONT], 5, COLOR.blue);
        return m;
      },
    },
    UI.timePlot({ title: _("속도와 가속도"), yLabel: "m/s, m/s²", digits: 1, keys: [["line", "blue", _("속도")], ["line", "orange", _("가속도")]],
      series: (v) => [{ x: v.d.log.map((r) => r.t), y: v.d.log.map((r) => r.v), color: COLOR.blue, name: _("속도 [m/s]") }, { x: v.d.log.map((r) => r.t), y: v.d.log.map((r) => r.accel), color: COLOR.orange, name: _("가속도 [m/s²]"), width: 1.5 }] }),
    UI.timePlot({ title: _("횡오차"), yLabel: _("횡오차 [m] (왼쪽이 +)"), digits: 2, keys: [["line", "blue", _("실제 횡오차")], ["dash", "gray", _("차선을 벗어나는 선")]],
      series: (v) => [{ x: v.d.log.map((r) => r.t), y: v.d.log.map((r) => r.lateral), color: COLOR.blue, name: _("실제 횡오차 [m]") },
        ...[EDGE, -EDGE].map((edge) => ({ x: [0, v.d.end], y: [edge, edge], color: COLOR.gray, name: _("차선"), dash: [5, 4], width: 1.5 }))] }),
  ],
  tries: [
    { text: _("예측을 끄면?"), set: { off: "predict", start: 0.5 }, answer: _("보행자가 차로에 들어온 뒤에야 밟는다. 이미 멈출 수 없는 거리다. ST 그래프에 도형이 얼마나 늦게 나타나는지 전체 스택과 비교해 보자.") },
    { text: _("먼저 갈지 기다릴지를 매번 다시 정하면?"), set: { off: "commit", trigger: 88 }, answer: _("옆길의 차 앞에서 결정이 뒤집힌다. 먼저 가려다 말고 밟으면 충돌 지점 안에 선다. '없음'으로 바꾸면 같은 세계, 같은 잡음에서 무사히 지나간다.") },
    { text: _("앞차가 급정거할 때 안전 필터가 없다면?"), set: { off: "guard", start: 2.6, trigger: 82 }, answer: _("계획은 0.5초마다 세우고 4 m/s²까지만 밟는다. 그 사이에 앞차가 6 m/s²로 멈춘다. 필터는 0.05초마다 보고 5 m/s²까지 밟는다.") },
    { text: _("GPS를 거르지 않고 그 좌표에서 추적하면?"), set: { off: "gps", start: 2.2, trigger: 88 }, answer: _("내 위치가 튈 때마다 다른 물체도 함께 튄다. 주황색 예측 점이 흔들리는 것을 보자. 계획기는 이 흔들림을 상대의 움직임으로 믿는다.") },
    { text: _("GPS가 왼쪽으로 1.5 m 치우치면?"), set: { bias: 1.5 }, answer: _("차는 오른쪽으로 그만큼 벗어나 차선을 넘는다. 그런데 다른 물체와의 간격은 지켜진다. 상대를 내 센서로 재면 내 위치의 오차가 양쪽에 똑같이 들어가 지워지기 때문이다.") },
  ],
});
