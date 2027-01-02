"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const L = 2.7;
const METHODS = [["euler", "Euler", COLOR.red], ["midpoint", _("중점법"), COLOR.blue], ["rk4", "RK4", COLOR.green]];
const steerOf = (s) => Math.atan(L / s.radius);
const truth = (s, t) => { const a = (s.speed * t) / s.radius; return [s.radius * Math.sin(a), s.radius * (1 - Math.cos(a)), a]; };

UI.page({
  title: _("Kinematic Bicycle: 계산 간격이 크면 어디가 틀리는가?"),
  doc: "01_vehicle_models/01_kinematic_bicycle",
  lead: _("핸들을 고정하고 한 바퀴를 돌면 정확한 답은 원이다. 같은 모델이라도 어떻게 적분하느냐에 따라 제자리로 돌아오기도 하고 나선을 그리기도 한다."),
  state: { method: "all", dt: 0.5, speed: 10, radius: 25 },
  time: { step: 0.05, speed: 3 },
  choices: [{ key: "method", label: _("적분 방법"), keep: true, options: [["all", _("모두")], ...METHODS.map(([m, n]) => [m, n])] }],
  sliders: [
    { key: "dt", label: _("계산 간격 <i>Δt</i>"), min: 0.01, max: 1, step: 0.01, unit: "s", digits: 2 },
    { key: "speed", label: _("속도 <i>v</i>"), min: 2, max: 20, step: 0.5, unit: "m/s" },
    { key: "radius", label: _("회전 반지름 <i>R</i>"), min: 5, max: 50, step: 1, unit: "m", digits: 0 },
  ],
  compute(s) {
    const f = Basics.bicycle(s.speed, steerOf(s), L);
    const steps = Math.max(1, Math.round((2 * Math.PI * s.radius) / s.speed / s.dt));
    const t = UI.range(steps + 1, (k) => k * s.dt);
    const runs = Object.fromEntries(METHODS.map(([m]) => {
      const poses = [[0, 0, 0]];
      for (let k = 0; k < steps; k += 1) poses.push(Basics.integrators[m](f, poses[k], s.dt));
      const error = poses.map((p, k) => { const q = truth(s, t[k]); return Math.hypot(p[0] - q[0], p[1] - q[1]); });
      return [m, { poses, error, worst: Math.max(...error) }];
    }));
    return { runs, t, end: steps * s.dt };
  },
  scene: {
    height: 400, aria: _("원을 한 바퀴 도는 차량"), keys: [["dash", "gray", _("정확한 원")], ...METHODS.map(([, n, color]) => ["line", color, n])],
    draw(c, v) {
      const R = v.s.radius;
      const m = c.view([-1.45 * R, 1.45 * R], [-0.3 * R - 2, 2.35 * R]);
      m.line(UI.range(121, (i) => truth(v.s, (i / 120) * 2 * Math.PI * R / v.s.speed)), COLOR.gray, 2, [7, 6]);
      const done = Math.floor(v.t / v.s.dt + 1e-6);
      for (const [name, , color] of METHODS) {
        if (v.s.method !== "all" && v.s.method !== name) continue;
        const poses = v.d.runs[name].poses.slice(0, done + 1);
        m.line(poses, color, 2.5);
        if (v.s.dt >= 0.2) poses.forEach((p) => m.dot(p, 3, color, false));
        m.car({ x: poses[done][0], y: poses[done][1], yaw: poses[done][2], steer: steerOf(v.s) }, color);
      }
      m.ruler(10);
      return m;
    },
  },
  stats: [
    { label: _("조향각"), value: (v) => [`${UI.deg(steerOf(v.s)).toFixed(1)}°`, "atan(L / R)"] },
    ...METHODS.map(([m, name]) => ({ label: _("{0}의 최대 오차", name), value: (v) => {
      const worst = v.d.runs[m].worst;
      const turn = (v.s.speed / v.s.radius) * v.s.dt;
      const predicted = { euler: v.s.speed * v.s.dt, midpoint: (2 * v.s.radius * turn ** 2) / 24 }[m];
      return [worst < 0.01 ? `${worst.toExponential(1)} m` : `${worst.toFixed(3)} m`, predicted === undefined ? _("간격을 반으로 줄이면 16분의 1") : _("예측 {0} m", predicted < 0.01 ? predicted.toExponential(1) : predicted.toFixed(3))];
    } })),
  ],
  plots: [
    UI.timePlot({
      title: _("위치 오차"), yLabel: _("오차 [m] (로그)"), log: true, digits: 6, range: () => [1e-9, 100], keys: METHODS.map(([, n, color]) => ["line", color, n]),
      series: (v) => METHODS.map(([m, name, color]) => ({ x: v.d.t, y: v.d.runs[m].error, color, name })),
    }),
    {
      title: _("계산 간격과 오차"), keys: [["line", "red", _("Euler 예측 vΔt")], ["line", "blue", _("중점법 예측 2R(ωΔt)²/24")], ["dot", "orange", _("지금 잰 값")]],
      note: _("간격을 10분의 1로 줄이면 Euler의 오차는 10분의 1, 중점법은 100분의 1이 된다. 기울기가 방법의 차수다."),
      draw(c, v) {
        const m = c.axes({ x: [-2, 0], y: [1e-6, 100], log: true, xLabel: _("계산 간격 (10의 거듭제곱) [s]"), yLabel: _("최대 오차 [m]") });
        const at = UI.range(41, (i) => -2 + i / 20);
        m.inside(() => {
          m.line(at.map((e) => [e, v.s.speed * 10 ** e]), COLOR.red);
          m.line(at.map((e) => [e, (2 * v.s.radius * ((v.s.speed / v.s.radius) * 10 ** e) ** 2) / 24]), COLOR.blue);
          for (const name of ["euler", "midpoint"]) m.dot([Math.log10(v.s.dt), v.d.runs[name].worst], 6, COLOR.orange);
        });
        return m;
      },
    },
  ],
  equation: ({ s }) => [
    `dθ/dt = <i>v</i> tan δ / <i>L</i> = ${s.speed} × tan(${UI.deg(steerOf(s)).toFixed(1)}°) / 2.7 = ${(s.speed / s.radius).toFixed(3)} rad/s`,
    _("한 걸음 동안 차가 도는 각 = {0} × {1} = <b>{2}°</b>", (s.speed / s.radius).toFixed(3), s.dt.toFixed(2), UI.deg((s.speed / s.radius) * s.dt).toFixed(1)),
  ],
  equationNote: _("Euler는 한 걸음 동안 처음 방향을 그대로 쓴다. 중점법은 걸음의 가운데 방향을 쓴다. 이 차이 하나가 오차를 결정한다."),
  tries: [
    { text: _("Euler로 크게 걸으면?"), set: { method: "euler", dt: 0.5 }, answer: _("최대 오차가 약 5 m다. 방향은 정확한데 위치만 틀린다. 항상 걸음의 처음 방향으로 가므로 원이 통째로 비켜난다.") },
    { text: _("중점법은 같은 간격에서 얼마나 나은가?"), set: { method: "midpoint", dt: 0.5 }, answer: _("오차가 약 8 cm로 줄어든다. 계산은 두 배인데 오차는 60분의 1이다. 그래서 이 레포의 차량 모델은 중점 방향을 쓴다.") },
    { text: _("빠르고 급하게 돌면?"), set: { speed: 20, radius: 8, dt: 0.2 }, answer: _("한 걸음에 도는 각이 커져 모든 방법의 오차가 커진다. 중요한 것은 간격 자체가 아니라 한 걸음 동안 도는 각이다.") },
  ],
});
