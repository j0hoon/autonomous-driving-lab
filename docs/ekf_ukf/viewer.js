"use strict";

const _ = I18N.t;
const { COLOR, rad, deg } = UI;
const DT = 0.1;
const STEPS = 300;
const INPUT_STD = [0.3, rad(1)];
const NOISE = [0.3, rad(2)];
const LANDMARKS = [[20, 15], [45, -10], [60, 30]];
const FILTERS = [["ekf", "EKF", COLOR.red], ["ukf", "UKF", COLOR.blue]];
const inputCov = LA.diag(INPUT_STD.map((x) => x * x));
const R = LA.diag(NOISE.map((x) => x * x));

/** One bearing-range reading turned into x = r cos(theta): samples and what each method believes. */
function bend(sigma) {
  const rng = LA.random(3);
  const samples = UI.range(700, () => {
    const [r, a] = [20 + rng.normal(0.3), rng.normal(sigma)];
    return [r * Math.cos(a), r * Math.sin(a)];
  });
  const { points, weights } = Estimation.sigmaPoints([20, 0], LA.diag([0.09, sigma ** 2]), 1);
  const moved = points.map(([r, a]) => [r * Math.cos(a), r * Math.sin(a)]);
  return { samples, moved, exact: 20 * Math.exp(-(sigma ** 2) / 2), ukf: Estimation.mean(moved, weights)[0] };
}

UI.page({
  title: _("EKF와 UKF: 휘어진 측정을 어떻게 직선처럼 다루는가?"),
  doc: "04_estimation/02_ekf_ukf",
  lead: _("EKF는 비선형 함수를 접선으로 바꾸고, UKF는 몇 개의 점을 직접 통과시킨다. 처음 위치를 잘 모를수록 접선의 오차가 커진다."),
  state: { start: 10, angle: 30 },
  random: true,
  live: true,
  time: { step: DT, speed: 2 },
  sliders: [
    { key: "start", label: _("처음 위치의 불확실성"), min: 1, max: 20, step: 1, unit: "m", digits: 0, reset: true },
    { key: "angle", label: _("아래 오른쪽 그림의 방위각 불확실성"), min: 2, max: 60, step: 1, unit: "°", digits: 0 },
  ],
  compute(s, seed) {
    const rng = LA.random(seed);
    const std = [s.start, s.start, rad(30)];
    const first = std.map((x) => rng.normal(x));
    const now = Object.fromEntries(FILTERS.map(([f]) => [f, [first, LA.diag(std.map((x) => x * x))]]));
    let truth = [0, 0, 0];
    const rows = [];
    for (let k = 0; k < STEPS; k += 1) {
      const u = [3, rad(8) * Math.sin(0.3 * k * DT)];
      truth = Estimation.motion(truth, u.map((x, i) => x + rng.normal(INPUT_STD[i])), DT);
      const z = Estimation.measure(truth, LANDMARKS[k % 3]).map((x, i) => x + rng.normal(NOISE[i]));
      const row = { t: (k + 1) * DT, truth, landmark: k % 3 };
      for (const [f] of FILTERS) {
        let [x, P] = Estimation[f].predict(...now[f], u, DT, inputCov);
        [x, P] = Estimation[f].update(x, P, z, LANDMARKS[k % 3], R);
        now[f] = [x, P];
        const error = [x[0] - truth[0], x[1] - truth[1], Estimation.wrap(x[2] - truth[2])];
        row[f] = { x, P, distance: Math.hypot(error[0], error[1]), nees: Estimation.quadratic(P, error) };
      }
      rows.push(row);
    }
    return { rows, first, end: STEPS * DT, bend: bend(rad(s.angle)) };
  },
  at: (v) => v.d.rows[UI.clip(Math.floor(v.t / DT + 1e-6) - 1, 0, STEPS - 1)],
  scene: {
    height: 400, ratio: 0.75, aria: _("표지 세 개와 실제 차, 두 필터의 추정"),
    keys: [["line", "gray", _("실제로 달린 길")], ["line", "red", _("EKF의 추정과 2σ")], ["line", "blue", _("UKF의 추정과 2σ")], ["dot", "ink", _("표지 (삼각형)")], ["line", "orange", _("지금 재는 표지")]],
    draw(c, v) {
      const m = c.view([-12, 88], [-16, 36]);
      const r = v.now;
      const past = v.d.rows.filter((q) => q.t <= v.t + 1e-9);
      m.line([[0, 0], ...past.map((q) => q.truth)], COLOR.gray, 2.5);
      for (const [f, , color] of FILTERS) {
        m.line(past.map((q) => q[f].x), color, 1.5);
        m.ellipse(r[f].x, r[f].P, 2, color);
      }
      m.line([r.truth, LANDMARKS[r.landmark]], COLOR.orange, 1, [4, 4]);
      LANDMARKS.forEach((p) => m.triangle(p, COLOR.ink));
      m.car({ x: r.truth[0], y: r.truth[1], yaw: r.truth[2] }, COLOR.gray);
      for (const [f, , color] of FILTERS) m.dot(r[f].x, 5, color);
      m.ruler(10);
      return m;
    },
  },
  stats: FILTERS.flatMap(([f, name]) => [
    { label: _("{0}의 위치 오차", name), value: (v) => [`${v.now[f].distance.toFixed(2)} m`, _("믿는 표준편차 {0} m", Math.sqrt(v.now[f].P[0][0] + v.now[f].P[1][1]).toFixed(2))] },
    { label: _("{0}의 NEES (처음 2초 평균)", name), value: (v) => {
      const mean = v.d.rows.slice(0, 20).reduce((sum, r) => sum + r[f].nees, 0) / 20;
      return [mean.toFixed(1), _("정직하면 평균 3"), mean > 10 ? "red" : undefined];
    } },
  ]),
  plots: [
    UI.timePlot({
      title: _("NEES: 자기 오차를 정직하게 아는가"), yLabel: _("NEES (로그)"), log: true, digits: 1, range: () => [0.1, 1e4], keys: [["line", "red", "EKF"], ["line", "blue", "UKF"], ["dash", "gray", _("정직할 때의 평균 3")]],
      series: (v) => [{ x: [0, v.d.end], y: [3, 3], color: COLOR.gray, dash: [6, 5] }, ...FILTERS.map(([f, name, color]) => ({ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r[f].nees), color, name }))],
    }),
    {
      title: _("거리와 방위각을 위치로 바꿀 때"), height: 260, keys: [["dot", "light", _("실제 분포의 표본")], ["dot", "ink", _("정확한 평균")], ["dot", "red", _("EKF가 믿는 평균")], ["dot", "blue", _("UKF가 믿는 평균")], ["dot", "green", _("UKF의 시그마 점")]],
      note: (v) => _("정확한 평균 {0} m, EKF 20.00 m, UKF {1} m. 방위각이 불확실하면 분포가 바나나처럼 휘어 평균이 안쪽으로 들어온다.", v.d.bend.exact.toFixed(2), v.d.bend.ukf.toFixed(2)),
      draw(c, v) {
        const m = c.view([2, 23], [-17, 17]);
        const { samples, moved, exact, ukf } = v.d.bend;
        samples.forEach((p) => m.dot(p, 2, COLOR.light, false));
        m.line([[0, 0], [21.5, 0]], COLOR.gray, 1, [4, 4]);
        moved.forEach((p) => m.dot(p, 4, COLOR.green));
        m.dot([20, 0], 6, COLOR.red);
        m.dot([exact, 0], 7, COLOR.ink);
        m.dot([ukf, 0], 4, COLOR.blue);
        m.ruler(5);
        return m;
      },
    },
  ],
  equationTitle: _("지금의 추정"),
  equation: ({ now }) => FILTERS.map(([f, name]) => _("{0}: ({1}, {2}) m, {3}° &nbsp; 실제와 {4} m 차이, NEES {5}", name, now[f].x[0].toFixed(2), now[f].x[1].toFixed(2), deg(now[f].x[2]).toFixed(1), now[f].distance.toFixed(2), now[f].nees.toFixed(1))),
  equationNote: _("NEES는 오차를 필터가 믿는 불확실성으로 나눈 값이다. 3보다 훨씬 크면 틀렸으면서 확신하는 것이다."),
  tries: [
    { text: _("처음 위치를 꽤 알고 시작하면?"), set: { start: 1 }, answer: _("두 필터의 결과가 거의 겹친다. 불확실한 범위가 좁으면 그 안에서 함수가 거의 직선이라 접선으로도 충분하다. 이때는 더 싼 EKF를 쓰면 된다.") },
    { text: _("처음 위치를 전혀 모르면?"), set: { start: 20 }, answer: _("처음 몇 걸음에서 EKF의 NEES가 크게 튀기 쉽다. 틀린 곳에서 그은 접선을 믿고 불확실성을 너무 빨리 줄이기 때문이다. '새 잡음으로 다시'를 눌러 여러 번 비교해 보자. 시간이 지나면 둘 다 제자리를 찾는다.") },
    { text: _("한 번의 변환만 떼어 보면?"), set: { angle: 60 }, answer: _("방위각의 불확실성이 60°면 정확한 평균은 11.56 m인데 EKF는 20 m라고 답한다. 시그마 점 5개만 쓴 UKF는 11.73 m로 거의 맞힌다.") },
  ],
});
