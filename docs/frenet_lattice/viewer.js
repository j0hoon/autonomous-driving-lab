"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const base = Planning.obstacleRoad();
const LENGTH = 170;
const REASON = { collision: UI.faded(COLOR.red, 0.35), curvature: UI.faded(COLOR.purple, 0.5), accel: UI.faded(COLOR.purple, 0.5) };
const offsets = (count) => UI.range(count, (i) => -base.halfWidth + (2 * base.halfWidth * i) / (count - 1));
function toSD([x, y]) {
  const { path } = base;
  const i = ADLab.nearestIndex(path, { x, y });
  return [path.s[i], -Math.sin(path.yaw[i]) * (x - path.x[i]) + Math.cos(path.yaw[i]) * (y - path.y[i])];
}

UI.page({
  title: _("Frenet Lattice: 매 순간 수십 개의 미래를 그려 보면?"),
  doc: "03_planning/04_frenet_lattice",
  lead: _("0.2초마다 '어느 위치로, 몇 초 동안, 얼마의 속도로'를 바꿔 가며 궤적 후보를 만든다. 부딪히거나 급한 후보를 버리고 남은 것 중 가장 싼 것을 따라간다. 장애물을 끌어 길을 막아 보자."),
  state: { count: 9, target: 10, margin: 0.3, keep: "yes", obstacles: base.obstacles },
  slow: true,
  time: { step: 0.2 },
  live: true,
  choices: [
    { key: "count", label: _("횡방향 후보 수"), options: [[3, "3"], [5, "5"], [9, "9"], [17, "17"]] },
    { key: "keep", label: _("후보가 모두 버려지면"), options: [["yes", _("직전 궤적을 계속 따라간다")], ["no", _("그 자리에서 실패로 본다")]] },
  ],
  sliders: [
    { key: "target", label: _("목표 속도"), min: 7, max: 12, step: 0.5, unit: "m/s" },
    { key: "margin", label: _("장애물과의 여유"), min: 0, max: 1, step: 0.1, unit: "m" },
  ],
  compute(s) {
    const road = { ...base, obstacles: s.obstacles };
    const { frames, stopped } = Planning.driveLattice(road, LENGTH, { offsets: offsets(s.count), target: s.target, margin: s.margin, speeds: [0.7, 0.85, 1].map((k) => k * s.target) }, s.keep === "yes");
    if (!frames.length) return { road, frames, stopped, rows: [], clearance: NaN, end: 0.2 };
    const rows = frames.flatMap((f) => UI.range(4, (k) => {
      const tau = f.age + k * 0.05;
      const [S, D] = [f.plan.s, f.plan.d].map((q) => [0, 1, 2].map((order) => Planning.evaluate(q, tau, order)));
      const [x, y] = Planning.toXY(road, S[0], D[0]);
      const i = Math.min(Math.round(S[0] / 0.1), road.path.s.length - 1);
      const yaw = road.path.yaw[i] + Math.atan2(D[1], S[1] * (1 - road.path.curvature[i] * D[0]));
      return { t: f.t + k * 0.05, x, y, yaw, d: D[0], speed: S[1], clearance: Planning.roadClearance(road, x, y, yaw) };
    }));
    return { road, frames, stopped, rows, clearance: Math.min(...rows.map((r) => r.clearance)), end: rows[rows.length - 1].t };
  },
  at: (v) => ({ frame: v.d.frames[Math.min(Math.floor(v.t / 0.2 + 1e-6), v.d.frames.length - 1)], row: v.d.rows[Math.min(Math.floor(v.t / 0.05 + 1e-6), v.d.rows.length - 1)] }),
  scene: {
    height: 360, ratio: 0.6, reach: 40, aria: _("도로 위의 궤적 후보"),
    keys: [["line", "orange", _("고른 궤적")], ["line", "#93c5fd", _("가능한 후보")], ["line", "#f3a6a6", _("부딪히는 후보")], ["line", "#c9a3ec", _("너무 급한 후보")], ["dot", "red", _("장애물 (끌 수 있다)")]],
    draw(c, v) {
      const { road } = v.d;
      const car = v.now.row || { x: 0, y: 0, yaw: 0 };
      const span = c.width > 600 ? 62 : 46;
      const h = (span * c.height) / c.width;
      const m = c.view([car.x - 10, car.x - 10 + span], [car.y - h / 2, car.y + h / 2], 0);
      const visible = road.path.s.filter((s, i) => i % 5 === 0 && Math.abs(road.path.x[i] - car.x) < span);
      for (const d of [-road.halfWidth - 1.3, road.halfWidth + 1.3]) m.line(visible.map((s) => Planning.toXY(road, s, d)), COLOR.ink, 2);
      m.line(visible.map((s) => Planning.toXY(road, s, 0)), COLOR.gray, 1.5, [8, 6]);
      if (v.now.frame) {
        const { candidates, plan } = v.now.frame;
        const order = (q) => (q.reason ? 0 : 1);
        [...candidates].sort((a, b) => order(a) - order(b)).forEach((q) => m.line(q.xy, q.reason ? REASON[q.reason] : "#93c5fd", 1));
        m.line(plan.xy, COLOR.orange, 4);
        m.line(v.d.rows.filter((r) => r.t <= v.t).map((r) => [r.x, r.y]), COLOR.blue, 2.5);
        m.car(car);
      }
      road.obstacles.forEach(([s, d, radius]) => m.circle(Planning.toXY(road, s, d), radius, COLOR.red));
      m.ruler(5);
      return m;
    },
    handles: (v) => v.s.obstacles.map(([s, d, radius], k) => ({ at: Planning.toXY(base, s, d), move(at) {
      const [ns, nd] = toSD(at);
      v.s.obstacles = v.s.obstacles.map((o, i) => (i === k ? [UI.clip(ns, 15, 165), UI.clip(nd, -5, 5), radius] : o));
    } })),
  },
  stats: [
    { label: _("결과"), value: (v) => (v.d.stopped ? [_("✕ 멈춤"), v.d.frames.length ? _("{0}초에 따라갈 궤적이 없다", v.d.end.toFixed(1)) : _("출발할 수 없다"), "red"] : [_("✓ 완주"), _("{0} m, {1}초", LENGTH, v.d.end.toFixed(1)), "green"]) },
    { label: _("지금의 후보"), value: (v) => {
      if (!v.now.frame) return ["-", ""];
      const ok = v.now.frame.candidates.filter((q) => !q.reason).length;
      return [`${ok} / ${v.now.frame.candidates.length}`, v.now.frame.fresh ? _("살아남은 후보") : _("모두 버려져 직전 궤적을 따른다"), v.now.frame.fresh ? undefined : "red"];
    } },
    { label: _("주행 중 최소 여유"), value: (v) => [Number.isFinite(v.d.clearance) ? `${v.d.clearance.toFixed(2)} m` : "-", _("장애물과 차체 사이"), v.d.clearance < 0 ? "red" : undefined] },
    { label: _("횡위치의 RMS"), value: (v) => [v.d.rows.length ? `${Math.sqrt(v.d.rows.reduce((a, r) => a + r.d ** 2, 0) / v.d.rows.length).toFixed(2)} m` : "-", _("작을수록 중앙에 가깝다")] },
  ],
  plots: [
    UI.timePlot({ title: _("횡위치"), yLabel: _("횡위치 d [m]"), digits: 2, keys: [["line", "blue", _("차의 횡위치")]], series: (v) => [{ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.d), color: COLOR.blue, name: "d [m]" }], range: () => [-4.2, 4.2] }),
    UI.timePlot({ title: _("속도"), yLabel: _("속도 [m/s]"), digits: 2, keys: [["line", "green", _("경로를 따라 나아가는 속도")]], series: (v) => [{ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.speed), color: COLOR.green, name: _("속도 [m/s]") }], range: (v) => [v.s.target * 0.6, v.s.target * 1.1] }),
  ],
  tries: [
    { text: _("후보를 3개로 줄이면?"), set: { count: 3 }, answer: _("도로의 왼쪽 끝, 가운데, 오른쪽 끝으로만 갈 수 있다. 그래도 완주한다. 비켜난 정도도 후보 9개일 때와 거의 같다. 대신 속도를 더 자주 줄여 0.7초쯤 늦게 도착한다. 여러 후보를 이어 붙이며 0.2초마다 다시 고르기 때문에 그 사이의 위치도 지나갈 수 있다.") },
    { text: _("직전 궤적을 버리면 왜 실패하는가?"), set: { count: 9, keep: "no" }, answer: _("방금 여유 0.3 m를 지키던 궤적도 0.2초 뒤 새 후보에 똑같이 들어 있지 않다. 새 후보가 모두 기준을 조금씩 어기는 순간이 생기면 갈 곳이 없어진다. 직전 궤적을 이어 가면 이 틈을 넘는다.") },
    { text: _("장애물이 도로 한가운데를 막으면?"), set: { obstacles: [[45, 0, 1.6], [70, 1.5, 1.2], [110, -1.5, 1.2]] }, answer: _("차가 더 일찍, 더 크게 비켜난다. 장애물을 더 끌어 길을 완전히 막으면 남는 후보가 없어 멈춘다. 이 플래너는 정지하는 후보를 만들지 않는다는 한계도 드러난다.") },
  ],
});
