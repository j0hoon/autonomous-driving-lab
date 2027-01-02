"use strict";

const _ = I18N.t;

const { COLOR, rad, deg } = UI;
const DT = 0.01;
const EVERY = 10;
const N = Estimation.NOISE;
const START_STD = [1, 0.5, rad(3), 0.05, rad(0.1)];
const drives = {};
const driveOf = (curving, duration) => (drives[`${curving} ${duration}`] ??= Estimation.imuDrive(duration, curving));

UI.page({
  title: _("ESKF: GPS가 끊겨도 어디 있는지 알 수 있는가?"),
  doc: "04_estimation/04_eskf",
  lead: _("ESKF는 IMU로 초당 100번 위치를 이어 계산하고, GPS로는 그 '오차'만 추정해 고친다. GPS를 끊거나 직선으로만 달려 보자."),
  state: { curving: "yes", outage: 60, gps: 1, bias: 1 },
  slow: true,
  random: true,
  live: true,
  time: { step: 0.1, speed: 5, digits: 1 },
  choices: [{ key: "curving", label: _("주행"), options: [["yes", _("S자 주행")], ["no", _("직선, 일정한 속도")]] }],
  sliders: [
    { key: "outage", label: _("GPS가 끊기는 시각"), min: 5, max: 60, step: 5, show: (t) => (t >= 60 ? _("끊기지 않음") : _("{0} s부터", t)) },
    { key: "gps", label: _("GPS 잡음"), min: 0.2, max: 5, step: 0.2, unit: "m" },
    { key: "bias", label: _("IMU의 처음 편향 (기준의 배수)"), min: 0, max: 5, step: 0.5, unit: _("배") },
  ],
  compute(s, seed) {
    const truth = driveOf(s.curving === "yes" ? 1 : 0, 60);
    const rng = LA.random(seed);
    const triple = (std) => [rng.normal(std), rng.normal(std), rng.normal(std)];
    const plus = (a, b, k = 1) => a.map((x, i) => x + k * b[i]);
    const first = START_STD.map(triple);
    let [ba, bg] = [first[3], first[4]].map((b) => b.map((x) => x * s.bias));
    const std = START_STD.map((x, i) => (i > 2 ? x * Math.max(s.bias, 0.2) : x));
    const filter = new Estimation.ESKF(plus(truth.p[0], first[0], -1), plus(truth.v[0], first[1], -1), LA.mul(truth.R[0], Estimation.exp(first[2].map((x) => -x))),
      LA.diag(std.flatMap((x) => [x * x, x * x, x * x])));
    const [rows, fixes] = [[], []];
    truth.accel.forEach((accel, k) => {
      filter.predict(plus(plus(accel, ba), triple(N.accel)), plus(plus(truth.gyro[k], bg), triple(N.gyro)), DT);
      ba = plus(ba, triple(N.accelBias * Math.sqrt(DT)));
      bg = plus(bg, triple(N.gyroBias * Math.sqrt(DT)));
      const t = (k + 1) * DT;
      if ((k + 1) % 100 === 0) {
        const z = plus(truth.p[k + 1], triple(s.gps));
        if (t <= s.outage) {
          filter.updatePosition(z, s.gps);
          fixes.push({ t, z });
        }
      }
      if ((k + 1) % EVERY === 0) {
        const error = filter.error(truth.p[k + 1], truth.v[k + 1], truth.R[k + 1], ba, bg);
        const C = filter.cov;
        const yaw = (M) => Math.atan2(M[1][0], M[0][0]);
        rows.push({ t, p: filter.p, yaw: yaw(filter.R), truth: truth.p[k + 1], truthYaw: yaw(truth.R[k + 1]), distance: Math.hypot(error[0], error[1]), own: Math.sqrt(C[0][0] + C[1][1]),
          yawError: deg(error[8]), yawStd: deg(Math.sqrt(C[8][8])), cov: [[C[0][0], C[0][1]], [C[1][0], C[1][1]]] });
      }
    });
    return { rows, fixes, end: 60 };
  },
  at: (v) => v.d.rows[UI.clip(Math.floor(v.t / 0.1 + 1e-6) - 1, 0, v.d.rows.length - 1)],
  scene: {
    height: 340, ratio: 0.8, aria: _("실제 차와 필터가 추정한 차"),
    keys: [["line", "gray", _("실제로 달린 길")], ["line", "blue", _("필터의 추정과 2σ")], ["dot", "orange", "GPS"]],
    draw(c, v) {
      const r = v.now;
      const reach = Math.max(14, 1.3 * r.distance + 6, 2.6 * Math.sqrt(Math.max(r.cov[0][0], r.cov[1][1])));
      const wide = (reach * c.width) / c.height;
      const m = c.view([r.truth[0] - wide, r.truth[0] + wide], [r.truth[1] - reach, r.truth[1] + reach], 0);
      const past = v.d.rows.filter((q) => q.t <= v.t + 1e-9);
      m.line(past.map((q) => q.truth), COLOR.gray, 2.5);
      m.line(past.map((q) => q.p), COLOR.blue, 2);
      m.ellipse(r.p, r.cov, 2, COLOR.blue);
      v.d.fixes.filter((f) => f.t <= v.t).forEach((f) => m.dot(f.z, 4, COLOR.orange));
      m.car({ x: r.truth[0], y: r.truth[1], yaw: r.truthYaw }, COLOR.gray);
      m.car({ x: r.p[0], y: r.p[1], yaw: r.yaw }, COLOR.blue);
      m.ruler(5);
      return m;
    },
  },
  stats: [
    { label: _("수평 위치 오차"), value: (v) => [`${v.now.distance.toFixed(2)} m`, _("필터가 믿는 값 {0} m", v.now.own.toFixed(2))] },
    { label: _("방향각 오차"), value: (v) => [`${v.now.yawError.toFixed(2)}°`, _("필터가 믿는 표준편차 {0}°", v.now.yawStd.toFixed(2))] },
    { label: "GPS", value: (v) => (v.t > v.s.outage ? [_("{0}초째 없음", (v.t - v.s.outage).toFixed(0)), _("IMU만으로 이어 간다"), "red"] : [_("수신 중"), _("1초에 한 번"), "green"]) },
  ],
  plots: [
    UI.timePlot({
      title: _("수평 위치 오차"), yLabel: _("오차 [m]"), digits: 2, keys: [["line", "blue", _("실제 오차")], ["dash", "gray", _("필터가 믿는 크기")]],
      series: (v) => [{ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.own), color: COLOR.gray, dash: [6, 5] }, { x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.distance), color: COLOR.blue, name: _("오차 [m]") }],
    }),
    UI.timePlot({
      title: _("방향각 오차"), yLabel: _("오차 [°]"), digits: 2, keys: [["line", "blue", _("실제 오차")], ["area", UI.faded(COLOR.blue, 0.15), _("필터가 믿는 ±2σ")]],
      series: (v) => [{ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.yawError), color: COLOR.blue, name: _("오차 [°]") }],
      bands: (v) => [{ x: v.d.rows.map((r) => r.t), low: v.d.rows.map((r) => -2 * r.yawStd), high: v.d.rows.map((r) => 2 * r.yawStd), color: UI.faded(COLOR.blue, 0.15) }],
      range: (v) => { const top = Math.max(1, ...v.d.rows.map((r) => Math.max(Math.abs(r.yawError), 2 * r.yawStd))) * 1.05; return [-top, top]; },
    }),
  ],
  tries: [
    { text: _("직선을 일정한 속도로만 달리면?"), set: { curving: "no" }, answer: _("위치는 잘 맞는데 방향각의 띠가 좁아지지 않는다. 가속도가 없으면 차를 조금 돌려 놓아도 위치가 똑같이 변하므로 GPS로는 방향을 알 수 없다. 이런 상태를 '관측 불가능하다'고 한다.") },
    { text: _("S자로 달리면?"), set: { curving: "yes" }, answer: _("좌우로 움직이는 동안 방향각의 띠가 계속 좁아진다. 직선 주행의 띠와 비교해 보자. 옆으로 가속할 때 방향이 틀리면 위치가 엉뚱한 쪽으로 흐르고, GPS가 그것을 알아챈다. 시작할 때 차를 좌우로 움직이는 정렬 절차에는 이런 까닭이 있다.") },
    { text: _("30초에 GPS가 끊기면?"), set: { outage: 30 }, answer: _("처음 몇 초는 거의 문제가 없지만 오차는 시간의 제곱, 세제곱으로 커진다. 기울기가 조금만 틀려도 중력이 옆 방향 가속도로 잘못 들어와 두 번 적분되기 때문이다. 믿는 오차도 함께 커지므로 필터는 정직하다.") },
  ],
});
