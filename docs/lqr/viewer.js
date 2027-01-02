"use strict";

const _ = I18N.t;

const { COLOR, deg } = UI;
const P = ADLab.PARAMS;
const weights = (s) => [10 ** s.q, 10 ** s.r];
const gainOf = (s, r = 10 ** s.r) => Control.lqrGain(P, s.speed, 10 ** s.q, 1, r).gain;
const onset = (k) => (P.maxSteerRate * P.steerLag) / k;
const power = (value) => String(Number((10 ** value).toPrecision(2)));

Tracking.page({
  title: _("LQR: 이득을 손으로 맞추지 않으려면?"),
  doc: "02_control/04_lqr",
  lead: _("이득 대신 '오차가 얼마나 싫은가(q)'와 '핸들을 쓰는 것이 얼마나 싫은가(r)'를 정하면, 비용이 가장 작은 이득을 LQR이 계산한다."),
  state: { path: "arc", q: 0, r: 1, feedforward: "on", speed: 10, offset: 0 },
  controller: (s, params) => Control.lqr(params, s.speed, ...weights(s), 1, s.feedforward === "on"),
  extra: (s) => ({ gain: gainOf(s) }),
  choices: [{ key: "feedforward", label: _("피드포워드"), keep: true, options: [["on", _("곡률을 미리 반영")], ["off", _("피드백만")]] }],
  sliders: [
    { key: "q", label: _("횡오차의 비용 <i>q</i>"), min: -2, max: 2, step: 0.1, show: power },
    { key: "r", label: _("조향의 비용 <i>r</i>"), min: -2, max: 3, step: 0.1, show: power },
    Tracking.sliders.speed, Tracking.sliders.offset,
  ],
  stats: [
    { label: _("계산된 이득 K"), value: (v) => [v.d.gain.map((k) => k.toFixed(2)).join(", "), _("횡오차, 방향각 오차, 조향각")] },
    { label: _("조향 속도가 포화되는 횡오차"), value: (v) => [`${onset(v.d.gain[0]).toFixed(2)} m`, v.s.offset > onset(v.d.gain[0]) ? _("처음 횡오차가 더 크다") : _("이보다 작으면 설계대로 움직인다"), v.s.offset > onset(v.d.gain[0]) ? "red" : "green"] },
    ...Tracking.stats.slice(0, 2),
  ],
  plots: [
    Tracking.lateralPlot({
      keys: [["line", "blue", _("횡오차")], ["dash", "gray", _("피드백만 쓸 때 커브에서 남는 오차의 예측")]],
      series: (v) => {
        const [k1, , k3] = v.d.gain;
        const left = (-(1 + k3) * Math.atan(P.wheelbase / 50)) / k1;
        return [...(v.s.path === "arc" && v.s.feedforward === "off" ? [{ x: [0, v.d.end], y: [left, left], color: COLOR.gray, dash: [6, 5] }] : []),
          { x: v.d.log.map((r) => r.t), y: v.d.log.map((r) => r.lateral), color: COLOR.blue, name: _("횡오차 [m]") }];
      },
    }),
    Tracking.steerPlot(),
    {
      title: _("비용 r과 이득"), height: 240, keys: [["line", "blue", _("횡오차의 이득 K₁")], ["line", "green", _("방향각의 이득 K₂")], ["dot", "orange", _("지금")]],
      note: _("r을 키우면 이득이 모두 작아져 부드럽고 느린 제어기가 된다."),
      draw(c, v) {
        const at = UI.range(26, (i) => -2 + i / 5);
        const gains = at.map((r) => gainOf(v.s, 10 ** r));
        const m = c.axes({ x: [-2, 3], y: [0.01, 100], log: true, xLabel: _("r의 지수 (10의 거듭제곱)"), yLabel: _("이득") });
        m.inside(() => [[0, COLOR.blue], [1, COLOR.green]].forEach(([i, color]) => {
          m.line(at.map((r, k) => [r, gains[k][i]]), color);
          m.dot([v.s.r, v.d.gain[i]], 6, COLOR.orange);
        }));
        return m;
      },
    },
  ],
  equation: ({ now, d }) => [
    _("피드백: K·x = {0} × {1} + {2} × {3} + {4} × {5} = {6}", d.gain[0].toFixed(2), now.lateral.toFixed(3), d.gain[1].toFixed(2), now.heading.toFixed(3), d.gain[2].toFixed(2), (now.steer - now.feedforward).toFixed(3), now.parts.reduce((a, b) => a + b, 0).toFixed(4)),
    `δ = δ<sub>ff</sub> − K·x = ${deg(now.feedforward).toFixed(2)}° − (${deg(now.parts.reduce((a, b) => a + b, 0)).toFixed(2)}°) = <b>${deg(now.steerCmd).toFixed(2)}°</b>`,
  ],
  equationNote: _("δ<sub>ff</sub> = atan(Lκ)는 지금 커브를 오차 없이 도는 데 필요한 조향각이다. 이 값을 미리 더하면 피드백은 벗어난 만큼만 고치면 된다."),
  tries: [
    { text: _("피드포워드를 빼면?"), set: { feedforward: "off" }, answer: _("커브에서 약 0.36 m가 남는다. 최적 제어인데도 오차가 남는 까닭은 LQR이 '곡률이 없는 도로'의 문제를 풀었기 때문이다. 커브에 필요한 조향각은 비용 안에 들어 있지 않다.") },
    { text: _("오차를 아주 싫어하게 만들면 항상 좋은가?"), set: { path: "straight", r: -1, offset: 2 }, answer: _("q = 1, r = 0.1이면 이득이 커서 2 m 오차에 핸들을 확 꺾으려 한다. 실제 핸들은 초당 60°까지만 돌 수 있는데 LQR은 이것을 모른다. 명령(주황)과 실제(파랑)가 크게 벌어지고 차는 돌아오지 못한다.") },
    { text: _("같은 오차에서 r만 키우면?"), set: { path: "straight", r: 1, offset: 2 }, answer: _("r = 10에서는 문제없이 돌아온다. 제한을 모르는 LQR에서는 큰 오차가 올 수 있는 만큼 이득을 낮춰 잡아야 한다. 이득을 낮추지 않고 해결하는 방법이 MPC다.") },
  ],
});
