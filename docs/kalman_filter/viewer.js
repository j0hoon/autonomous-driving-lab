"use strict";

const _ = I18N.t;
const { COLOR } = UI;
const DT = 0.1;
const STEPS = 300;
const SPEED = 10;
const KF = Estimation.kalman;

/** Closed-form steady-state position gain of the constant-velocity filter. */
function steadyGain(accel, gps) {
  const index = (accel * DT * DT) / gps;
  return 1 - ((4 + index - Math.sqrt(8 * index + index * index)) / 4) ** 2;
}

UI.page({
  title: _("Kalman Filter: 예측과 측정 중 무엇을 얼마나 믿는가?"),
  doc: "04_estimation/01_kalman_filter",
  lead: _("Kalman Filter는 운동 모델의 예측과 GPS 측정을 불확실한 정도에 따라 섞는다. 필터가 '가정한' 잡음을 실제와 다르게 바꿔, 정확도와 정직함이 어떻게 무너지는지 보자."),
  state: { ratio: 0, accel: 1, gps: 1.5, outage: "no" },
  random: true,
  live: true,
  time: { step: DT, speed: 2 },
  choices: [{ key: "outage", label: "GPS", keep: true, options: [["no", _("계속 받음")], ["yes", _("12~18초에 끊김")]] }],
  sliders: [
    { key: "ratio", label: _("가정한 가속도 잡음 / 실제 잡음"), min: -1.5, max: 1.5, step: 0.1, show: (x) => _("{0}배", Number((10 ** x).toPrecision(2))) },
    { key: "accel", label: _("실제 가속도 잡음"), min: 0.2, max: 3, step: 0.1, unit: "m/s²" },
    { key: "gps", label: _("GPS 잡음"), min: 0.5, max: 5, step: 0.1, unit: "m" },
  ],
  compute(s, seed) {
    const rng = LA.random(seed);
    const { F, Q } = KF.model(DT, s.accel * 10 ** s.ratio);
    let truth = [0, SPEED];
    let [x, P] = [[0, SPEED], [[1e-6, 0], [0, 1]]];
    const rows = [];
    for (let k = 0; k < STEPS; k += 1) {
      const a = rng.normal(s.accel);
      const noise = rng.normal(s.gps);
      truth = [truth[0] + DT * truth[1] + (DT * DT * a) / 2, truth[1] + DT * a];
      const lost = s.outage === "yes" && k * DT >= 12 && k * DT < 18;
      [x, P] = KF.predict(x, P, F, Q);
      const prior = { mean: x[0], std: Math.sqrt(P[0][0]) };
      let K = [0, 0];
      if (!lost) [x, P, K] = KF.update(x, P, truth[0] + noise, s.gps ** 2);
      const error = x.map((value, i) => value - truth[i]);
      rows.push({ t: (k + 1) * DT, truth, z: lost ? null : truth[0] + noise, x, prior, std: Math.sqrt(P[0][0]), K, error, nees: Estimation.quadratic(P, error) });
    }
    const late = rows.slice(50);
    const mean = (f) => late.reduce((sum, r) => sum + f(r), 0) / late.length;
    return { rows, end: STEPS * DT, rms: Math.sqrt(mean((r) => r.error[0] ** 2)), nees: mean((r) => r.nees), inside: mean((r) => Math.abs(r.error[0]) < 2 * r.std) };
  },
  at: (v) => v.d.rows[UI.clip(Math.floor(v.t / DT + 1e-6) - 1, 0, STEPS - 1)],
  scene: {
    height: 250, aria: _("직선 도로의 차와 위치 추정의 확률분포"),
    keys: [["line", "gray", _("예측의 분포")], ["line", "orange", _("GPS 측정의 분포")], ["line", "blue", _("섞은 결과의 분포")], ["dot", "ink", _("실제 위치")]],
    note: _("세 종 모양은 '차가 어디에 있다고 믿는가'를 나타낸다. 뾰족할수록 확신한다. 화면은 실제 차를 따라간다."),
    draw(c, v) {
      const r = v.now;
      const at = r.truth[0];
      const reach = Math.max(5, 2.5 * v.s.gps);
      const m = c.axes({ x: [at - reach, at + reach], y: [0, 1.15], xLabel: _("도로를 따라 잰 위치 [m]"), yLabel: _("확률밀도 (각 최댓값 = 1)"), yTicks: [] });
      const bell = (mean, std, color, width) => m.line(UI.range(201, (i) => at - reach + (i / 100) * reach).map((x) => [x, Math.exp(-0.5 * ((x - mean) / std) ** 2)]), color, width);
      m.inside(() => {
        bell(r.prior.mean, r.prior.std, COLOR.gray, 2);
        if (r.z !== null) bell(r.z, v.s.gps, COLOR.orange, 2);
        bell(r.x[0], r.std, COLOR.blue, 3);
        m.line([[at, 0], [at, 1.15]], COLOR.ink, 1, [4, 4]);
      });
      m.dot([at, 0], 7, COLOR.ink);
      return m;
    },
  },
  stats: [
    { label: _("위치 오차 RMS (5초 이후)"), value: (v) => [`${v.d.rms.toFixed(2)} m`, _("GPS만 쓰면 {0} m", v.s.gps.toFixed(1))] },
    { label: _("평균 NEES"), value: (v) => [v.d.nees.toFixed(1), _("정직하면 2, 클수록 과신"), v.d.nees > 4 ? "red" : "green"] },
    { label: _("±2σ 안에 든 비율"), value: (v) => [`${(100 * v.d.inside).toFixed(0)}%`, _("정직하면 95%"), v.d.inside < 0.8 ? "red" : undefined] },
    { label: _("위치의 Kalman 이득"), value: (v) => [v.now.K[0].toFixed(3), _("정상 상태의 예측 {0}", steadyGain(v.s.accel * 10 ** v.s.ratio, v.s.gps).toFixed(3))] },
  ],
  plots: [
    UI.timePlot({
      title: _("위치 오차"), yLabel: _("오차 [m]"), digits: 2, keys: [["line", "blue", _("필터의 오차")], ["area", UI.faded(COLOR.blue, 0.15), _("필터가 믿는 ±2σ")], ["dot", "light", _("GPS의 오차")]],
      series: (v) => [{ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.error[0]), color: COLOR.blue, name: _("오차 [m]") }],
      bands: (v) => [{ x: v.d.rows.map((r) => r.t), low: v.d.rows.map((r) => -2 * r.std), high: v.d.rows.map((r) => 2 * r.std), color: UI.faded(COLOR.blue, 0.15) }],
      marks: (v, m) => v.d.rows.forEach((r) => r.z !== null && m.dot([r.t, r.z - r.truth[0]], 2, COLOR.light, false)),
      range: (v) => { const top = Math.max(3 * v.s.gps, ...v.d.rows.map((r) => Math.abs(r.error[0]) * 1.1)); return [-top, top]; },
    }),
    UI.timePlot({
      title: _("Kalman 이득"), yLabel: _("위치의 이득"), keys: [["line", "blue", _("실제 이득")], ["dash", "orange", _("닫힌 식의 예측")]],
      series: (v) => {
        const g = steadyGain(v.s.accel * 10 ** v.s.ratio, v.s.gps);
        return [{ x: [0, v.d.end], y: [g, g], color: COLOR.orange, dash: [6, 5] }, { x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.K[0]), color: COLOR.blue, name: _("이득") }];
      },
    }),
  ],
  equation: ({ now, s }) => [
    now.z === null ? _("GPS가 없으므로 예측만 한다. 불확실한 정도가 계속 커진다.") : `K = P / (P + R) = ${(now.prior.std ** 2).toFixed(3)} / (${(now.prior.std ** 2).toFixed(3)} + ${(s.gps ** 2).toFixed(2)}) = <b>${now.K[0].toFixed(3)}</b>`,
    now.z === null ? "" : _("새 위치 = 예측 + K × (GPS − 예측) = {0} + {1} × ({2}) = <b>{3}</b> m", now.prior.mean.toFixed(2), now.K[0].toFixed(3), (now.z - now.prior.mean).toFixed(2), now.x[0].toFixed(2)),
  ],
  equationNote: _("NEES는 실제 오차를 필터가 믿는 불확실성으로 나눈 값이다. 상태가 2개이므로 정직한 필터의 평균은 2다. 다만 이것은 여러 번 달렸을 때의 평균이다. 한 번의 30초 주행에서는 1에서 4 사이를 오가므로 '새 잡음으로 다시'를 여러 번 눌러 보자."),
  tries: [
    { text: _("모델을 너무 믿으면?"), set: { ratio: -1.5 }, answer: _("이득이 작아 GPS를 거의 무시한다. 실제 차는 가속하는데 필터는 일정한 속도를 믿으므로 오차가 서서히 커진다. 더 나쁜 것은 오차가 ±2σ 띠를 한참 벗어났는데도 필터가 확신한다는 점이다.") },
    { text: _("GPS를 너무 믿으면?"), set: { ratio: 1.5 }, answer: _("이득이 커져 GPS의 흔들림이 그대로 들어온다. 정확도는 떨어지지만 오차가 띠 안에 있어 정직하다. 확실하지 않을 때는 잡음을 크게 잡는 편이 안전하다.") },
    { text: _("GPS가 6초 동안 끊기면?"), set: { outage: "yes" }, answer: _("띠가 나팔처럼 벌어졌다가 GPS가 돌아오는 순간 바로 좁아진다. 이때 이득도 잠깐 커진다. 불확실한 만큼 측정을 더 믿는 것이다.") },
  ],
});
