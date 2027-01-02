"use strict";

const _ = I18N.t;
const { COLOR, rad } = UI;
const DT = 0.5;
const PAIR = [[15, 20], [45, 20]];
const TRIPLE = [[10, 5], [50, 10], [25, 35]];
const DRIVES = {
  mirror: { landmarks: PAIR, start: [12, 10, 0], turns: UI.range(20, () => 0) },
  turning: { landmarks: PAIR, start: [12, 10, 0], turns: UI.range(16, (k) => (k < 8 ? 0 : rad(8))) },
  triple: { landmarks: TRIPLE, start: [15, 15, 0.2], turns: UI.range(20, (k) => rad(6) * Math.sin(0.5 * k)) },
};

UI.page({
  title: _("Particle Filter: 처음에 어디 있는지 전혀 모른다면?"),
  doc: "04_estimation/03_particle_filter",
  lead: _("Particle Filter는 '여기일지도 모른다'는 가설 수만 개를 뿌리고, 표지까지의 거리와 맞지 않는 가설을 지워 나간다. 종 모양 하나로는 표현할 수 없는 '둘 중 하나'도 다룰 수 있다."),
  state: { drive: "turning", count: 40000, outliers: 0, robust: "no" },
  random: true,
  live: true,
  slow: true,
  time: { step: DT, speed: 1.5, digits: 1 },
  choices: [
    { key: "drive", label: _("주행"), options: [["mirror", _("표지 2개, 직진")], ["turning", _("표지 2개, 4초 뒤 좌회전")], ["triple", _("표지 3개")]] },
    { key: "robust", label: _("이상치 대비"), options: [["no", _("없음 (정규분포만)")], ["yes", _("10%는 틀릴 수 있다고 가정")]] },
  ],
  sliders: [
    { key: "count", label: _("입자 수"), min: 500, max: 40000, step: 500, digits: 0, reset: true },
    { key: "outliers", label: _("엉뚱한 거리가 섞이는 비율"), min: 0, max: 0.3, step: 0.05, show: (x) => `${Math.round(100 * x)}%`, reset: true },
  ],
  compute(s, seed) {
    const { landmarks, start, turns } = DRIVES[s.drive];
    // The drive and the filter use separate streams, so changing the particle count keeps the same readings.
    const [world, own] = [LA.random(seed), LA.random(seed + 1000)];
    const filter = new Estimation.ParticleFilter(s.count, [0, 0, -Math.PI], [60, 40, Math.PI], own);
    let pose = start;
    // Resampling keeps the order of the particles, so draw every n-th one instead of the first ones.
    const every = Math.ceil(s.count / 3000);
    const thin = (list) => list.filter((_, i) => i % every === 0);
    const snapshot = (extra) => ({ pose, particles: thin(filter.particles).map((p) => [p[0], p[1]]), weights: thin(filter.weights), estimate: filter.estimate(), ...extra });
    const rows = [snapshot({ t: 0, effective: s.count, ranges: null, mirror: 0.5 })];
    turns.forEach((turn, k) => {
      const middle = pose[2] + turn / 2;
      pose = [pose[0] + 1.5 * Math.cos(middle), pose[1] + 1.5 * Math.sin(middle), pose[2] + turn];
      filter.predict(1.5, turn, 0.1, rad(1));
      const bad = landmarks.map(() => world.uniform(0, 1) < s.outliers);
      const ranges = landmarks.map((m, i) => {
        const [noise, junk] = [world.normal(0.5), world.uniform(0, 100)];
        return bad[i] ? junk : Math.hypot(m[0] - pose[0], m[1] - pose[1]) + noise;
      });
      filter.update(ranges, landmarks, 0.5, s.robust === "yes" ? 0.1 : 0);
      const mirror = filter.particles.reduce((sum, p, i) => sum + (p[1] > 20 ? filter.weights[i] : 0), 0);
      rows.push(snapshot({ t: (k + 1) * DT, ranges, bad, mirror, effective: filter.effective, resampled: filter.resampled }));
    });
    return { rows, landmarks, end: turns.length * DT, error: rows.map((r) => Math.hypot(r.estimate[0] - r.pose[0], r.estimate[1] - r.pose[1])) };
  },
  at(v) {
    const i = Math.min(Math.floor(v.t / DT + 1e-6), v.d.rows.length - 1);
    return { ...v.d.rows[i], error: v.d.error[i] };
  },
  scene: {
    height: 420, ratio: 0.7, aria: _("지도 위에 뿌린 입자와 실제 차"),
    keys: [["dot", "blue", _("입자 (가설)")], ["line", "orange", _("실제 차와 지나온 길")], ["line", "green", _("필터의 추정 (평균, 십자)")], ["dot", "ink", _("표지 (삼각형)")], ["dash", "gray", _("잰 거리")]],
    note: _("회색 원은 표지에서 잰 거리다. 원들이 만나는 곳이 차가 있을 수 있는 자리다. 빨간 원은 엉뚱하게 잰 거리다."),
    draw(c, v) {
      const m = c.view([0, 60], [0, 40], 4);
      const r = v.now;
      m.rect(0, 0, 60, 40, "#f3f4f6");
      const ring = (p, radius, color) => m.line(UI.range(61, (i) => [p[0] + radius * Math.cos((i * Math.PI) / 30), p[1] + radius * Math.sin((i * Math.PI) / 30)]), color, 1, [5, 4]);
      if (r.ranges) r.ranges.forEach((range, i) => ring(v.d.landmarks[i], range, r.bad[i] ? COLOR.red : COLOR.gray));
      const top = r.weights.reduce((a, b) => Math.max(a, b), 0);
      c.ctx.fillStyle = COLOR.blue;
      r.particles.forEach((p, i) => {
        c.ctx.globalAlpha = 0.2 + 0.6 * (r.weights[i] / top);
        c.ctx.fillRect(m.X(p[0]) - 1.5, m.Y(p[1]) - 1.5, 3, 3);
      });
      c.ctx.globalAlpha = 1;
      v.d.landmarks.forEach((p) => m.triangle(p, COLOR.ink));
      m.line(v.d.rows.filter((q) => q.t <= v.t + 1e-9).map((q) => q.pose), COLOR.orange, 2);
      m.car({ x: r.pose[0], y: r.pose[1], yaw: r.pose[2] }, COLOR.orange);
      m.cross(r.estimate, 8, COLOR.green);
      m.ruler(10);
      return m;
    },
  },
  stats: [
    { label: _("추정의 위치 오차"), value: (v) => [`${v.now.error.toFixed(2)} m`, _("가중 평균과 실제의 거리"), v.now.error > 3 ? "red" : undefined] },
    { label: _("유효 입자 수"), value: (v) => [`${Math.round(v.now.effective)}`, v.now.resampled ? _("{0}개 중 실제로 일하는 입자, 다시 뽑음", v.s.count) : _("{0}개 중 실제로 일하는 입자", v.s.count)] },
    { label: _("위쪽 절반에 있는 가중치"), value: (v) => [`${(100 * v.now.mirror).toFixed(0)}%`, v.s.drive === "triple" ? _("y가 20 m보다 큰 입자") : _("거울상(y > 20 m) 쪽의 가설")] },
  ],
  plots: [
    UI.timePlot({ title: _("위치 오차"), yLabel: _("오차 [m]"), digits: 2, keys: [["line", "blue", _("추정의 오차")]], series: (v) => [{ x: v.d.rows.map((r) => r.t), y: v.d.error, color: COLOR.blue, name: _("오차 [m]") }] }),
    UI.timePlot({ title: _("유효 입자 수"), yLabel: _("개수 (로그)"), log: true, digits: 0, keys: [["line", "green", _("유효 입자 수")], ["dash", "gray", _("다시 뽑는 기준 (절반)")]], range: (v) => [1, v.s.count * 1.5],
      series: (v) => [{ x: [0, v.d.end], y: [v.s.count / 2, v.s.count / 2], color: COLOR.gray, dash: [6, 5] }, { x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.effective), color: COLOR.green, name: _("유효 입자") }] }),
  ],
  tries: [
    { text: _("표지가 둘뿐인데 직진만 하면?"), set: { drive: "mirror", count: 40000 }, answer: _("두 표지를 잇는 선의 위와 아래에 입자 무리가 하나씩 생긴다. 거리만으로는 둘을 구별할 수 없다. 두 무리가 함께 있는 동안 추정(초록)은 그 사이, 실제로는 차가 있을 수 없는 곳을 가리킨다. 평균 하나로 답하면 안 되는 경우다. '새 잡음으로 다시'를 누르면 한쪽 무리만 우연히 남기도 한다. 그때 필터는 둘 중 하나를 근거 없이 확신한다.") },
    { text: _("4초 뒤에 왼쪽으로 돌면?"), set: { drive: "turning", count: 40000 }, answer: _("거울상 쪽 입자에게 좌회전은 반대 방향으로 멀어지는 움직임이라 잰 거리와 어긋난다. 그래서 곧 사라진다. 센서를 더하지 않아도 움직임이 정보를 준다. 이제 입자 수를 2000개로 줄여 보자. 회전하기 전에 진짜 무리가 통째로 사라져 틀린 답을 확신하는 일이 잦아진다.") },
    { text: _("거리 하나가 가끔 엉뚱하면?"), set: { drive: "triple", outliers: 0.2, count: 3000 }, answer: _("정규분포만 쓰면 엉뚱한 거리 하나가 맞는 입자를 모두 지워 버릴 수 있다. '10%는 틀릴 수 있다고 가정'을 켜고 비교해 보자. 가능도에 작은 바닥값을 더하는 것만으로 훨씬 잘 버틴다.") },
  ],
  footnote: _("화면에는 입자를 최대 3000개만 고르게 뽑아 그리지만 계산에는 모두 쓴다."),
});
