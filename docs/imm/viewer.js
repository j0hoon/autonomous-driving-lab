"use strict";

const _ = I18N.t;
const { COLOR } = UI;
const DT = 0.1;
const SPEED = 10;
const TRUE_RATE = 0.4;
const AHEAD = 3;

/** True states at constant speed for a yaw rate per step. */
function track(rates) {
  const rows = [{ x: 0, y: 0, yaw: 0 }];
  for (const rate of rates) {
    const p = rows[rows.length - 1];
    const middle = p.yaw + (rate * DT) / 2;
    const chord = rate ? (2 * SPEED * Math.sin((rate * DT) / 2)) / rate : SPEED * DT;
    rows.push({ x: p.x + chord * Math.cos(middle), y: p.y + chord * Math.sin(middle), yaw: p.yaw + rate * DT });
  }
  return rows;
}
const SCENES = {
  turn: () => UI.range(190, (k) => (k >= 60 && k < 100 ? TRUE_RATE : 0)),
  change: () => UI.range(190, (k) => (k >= 60 && k < 73 ? 0.2 : k >= 73 && k < 86 ? -0.2 : 0)),
  slalom: () => UI.range(190, (k) => (k >= 40 && k < 130 ? TRUE_RATE * (Math.floor((k - 40) / 30) % 2 ? -1 : 1) : 0)),
};

UI.page({
  title: _("IMM: 저 차는 지금 직진하는가, 도는가?"),
  doc: "06_prediction/01_imm",
  lead: _("앞차의 위치만 0.1초마다 흐릿하게 보인다. IMM은 '직진', '좌회전', '우회전' 필터 셋을 함께 돌리고, 측정을 잘 맞히는 쪽의 확률을 높인다. 그 확률로 몇 초 뒤의 위치까지 내다본다."),
  state: { scene: "turn", change: -1.7, noise: 0.4, single: 0.3, rate: 0.4 },
  random: true,
  live: true,
  time: { step: DT, speed: 1, digits: 1 },
  choices: [{ key: "scene", label: _("앞차의 움직임"), options: [["turn", _("직진하다 좌회전")], ["change", _("차선 변경")], ["slalom", _("좌우로 반복")]] }],
  sliders: [
    { key: "change", label: _("한 걸음에 모델이 바뀔 확률"), min: -5, max: -0.7, step: 0.1, show: (x) => Number((10 ** x).toPrecision(2)).toString() },
    { key: "noise", label: _("측정 잡음"), min: 0.1, max: 1.5, step: 0.1, unit: "m" },
    { key: "rate", label: _("모델이 아는 회전 속도"), min: 0.1, max: 0.8, step: 0.05, unit: "rad/s", digits: 2 },
    { key: "single", label: _("비교용 직진 필터의 잡음"), min: 0.1, max: 6, step: 0.1, unit: "m/s²" },
  ],
  compute(s, seed) {
    const rng = LA.random(seed);
    const truth = track(SCENES[s.scene]());
    const end = 16;
    const start = [0, 0, SPEED, rng.normal(0.5)];
    const P = LA.diag([s.noise ** 2, s.noise ** 2, 1, 1]);
    const imm = new Traffic.IMM(start, P, [0, s.rate, -s.rate], 0.3, DT, s.noise, 10 ** s.change);
    const single = new Traffic.IMM(start, P, [0], s.single, DT, s.noise, 0);
    const rows = UI.range(end / DT, (k) => {
      const real = truth[k + 1];
      const z = [real.x + rng.normal(s.noise), real.y + rng.normal(s.noise)];
      const look = (f) => {
        const [x] = f.step(z);
        const far = UI.range(AHEAD * 2 + 1, (i) => f.forecast(i / 2));
        const goal = truth[k + 1 + AHEAD / DT];
        return { x, far, error: Math.hypot(x[0] - real.x, x[1] - real.y), miss: Math.hypot(far[AHEAD * 2][0] - goal.x, far[AHEAD * 2][1] - goal.y) };
      };
      return { t: (k + 1) * DT, real, z, imm: look(imm), single: look(single), weights: [...imm.weights] };
    });
    const rms = (key) => Math.sqrt(rows.slice(20).reduce((sum, r) => sum + r[key].error ** 2, 0) / (rows.length - 20));
    return { truth, rows, end, rms: { imm: rms("imm"), single: rms("single") } };
  },
  at: (v) => v.d.rows[UI.clip(Math.round(v.t / DT) - 1, 0, v.d.rows.length - 1)],
  scene: {
    height: 380, ratio: 0.8, aria: _("앞차의 실제 경로와 측정, 3초 예측"),
    keys: [["line", "blue", _("IMM의 3초 예측")], ["line", "orange", _("직진 필터의 3초 예측")], ["dot", "gray", _("측정")], ["dash", "light", _("실제 경로")]],
    note: _("초록 차가 실제 위치다. 파란 선과 주황 선은 각 필터가 지금 내다본 3초다. 끝의 점이 실제 경로에서 멀수록 예측이 틀린 것이다."),
    draw(c, v) {
      const r = v.now;
      const m = c.view([r.real.x - 30, r.real.x + 42], [r.real.y - 20, r.real.y + 32]);
      m.line(v.d.truth.map((p) => [p.x, p.y]), COLOR.light, 2, [6, 5]);
      for (const old of v.d.rows) if (old.t <= r.t && old.t > r.t - 2) m.dot(old.z, 2.5, COLOR.gray, false);
      m.car({ x: r.real.x, y: r.real.y, yaw: r.real.yaw }, COLOR.green);
      for (const [key, color] of [["single", COLOR.orange], ["imm", COLOR.blue]]) {
        m.line(r[key].far, color, 3);
        m.dot(r[key].far[AHEAD * 2], 5, color);
      }
      const goal = v.d.truth[Math.round(r.t / DT) + AHEAD / DT];
      m.cross([goal.x, goal.y], 6, COLOR.ink);
      m.text(_("3초 뒤의 실제 위치"), [goal.x, goal.y], "center", COLOR.ink, [0, -12]);
      m.ruler(10);
      return m;
    },
  },
  stats: [
    { label: _("지금 가장 그럴듯한 움직임"), value: (v) => { const k = v.now.weights.indexOf(Math.max(...v.now.weights)); return [[_("직진"), _("좌회전"), _("우회전")][k], _("확률 {0}%", (100 * v.now.weights[k]).toFixed(0))]; } },
    { label: _("3초 예측의 오차, IMM"), value: (v) => [`${v.now.imm.miss.toFixed(1)} m`, _("직진 필터는 {0} m", v.now.single.miss.toFixed(1)), v.now.imm.miss < v.now.single.miss ? "green" : "red"] },
    { label: _("위치 오차 RMS, IMM"), value: (v) => [`${v.d.rms.imm.toFixed(2)} m`, _("2초 이후의 전체 주행")] },
    { label: _("위치 오차 RMS, 직진 필터"), value: (v) => [`${v.d.rms.single.toFixed(2)} m`, _("2초 이후의 전체 주행")] },
  ],
  plots: [
    UI.timePlot({
      title: _("각 모델의 확률"), yLabel: _("확률"), digits: 2, range: () => [0, 1.02], keys: [["line", "gray", _("직진")], ["line", "blue", _("좌회전")], ["line", "green", _("우회전")]],
      series: (v) => [[_("직진"), COLOR.gray], [_("좌회전"), COLOR.blue], [_("우회전"), COLOR.green]].map(([name, color], k) => ({ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.weights[k]), color, name })),
    }),
    UI.timePlot({
      title: _("3초 예측의 오차"), yLabel: _("오차 [m]"), digits: 1, keys: [["line", "blue", "IMM"], ["line", "orange", _("직진 필터")]],
      series: (v) => [[_("직진 필터"), "single", COLOR.orange], ["IMM", "imm", COLOR.blue]].map(([name, key, color]) => ({ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r[key].miss), color, name })),
    }),
  ],
  tries: [
    { text: _("회전을 얼마나 빨리 알아채는가?"), set: { change: -5 }, answer: _("모델이 바뀔 확률을 0.02에서 0.00001로 2000배 줄여도 알아채는 시간은 조금밖에 늘지 않는다. 직진 모델의 예측이 빗나가는 거리가 시간의 제곱으로 커져, 증거가 순식간에 쌓이기 때문이다.") },
    { text: _("차선을 바꾸는 차는?"), set: { scene: "change" }, answer: _("IMM의 3초 예측이 직진 필터보다 훨씬 나쁘다. 잠깐 왼쪽으로 꺾은 것을 보고 앞으로도 계속 돌 것이라고 내다보기 때문이다. 움직임을 아는 것만으로는 부족하고, 차선 같은 도로의 구조를 알아야 한다.") },
    { text: _("모델이 아는 회전과 실제가 다르면?"), set: { rate: 0.15 }, answer: _("실제로는 0.4 rad/s로 도는데 모델은 0.15만 안다. 직진보다는 낫지만 예측이 바깥으로 벗어난다. 모델은 후보 안에서만 고를 수 있다.") },
    { text: _("필터 하나로는 안 되는가?"), set: { single: 4 }, answer: _("직진 필터의 잡음을 크게 잡으면 회전도 따라간다. 대신 직진할 때 측정의 흔들림을 그대로 받아 예측선이 이리저리 흔들린다. 하나의 값으로는 차분함과 민첩함을 함께 얻을 수 없다.") },
  ],
});
