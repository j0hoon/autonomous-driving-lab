"use strict";

const _ = I18N.t;

// Critical gain for each speed, from 02_control/03_stanley.
const PYTHON_BOUNDARY = [[5, 23.95], [10, 12.61], [15, 7.48], [20, 5.61], [25, 4.66]];
const { COLOR, deg } = UI;
const L = ADLab.PARAMS.wheelbase;
const criticalGain = (v, s) => Control.boundary((k) => Control.stable([k / v, 1 + (k * L) / v, 0], v, Tracking.params(s)), 0.01, 100);

function overlay(c, m, row, v) {
  const i = ADLab.nearestIndex(v.d.road, row.front);
  const foot = [v.d.road.x[i], v.d.road.y[i]];
  m.line([[row.front.x, row.front.y], foot], COLOR.red, 3);
  const direction = row.yaw + row.steerCmd;
  m.line([[row.front.x, row.front.y], [row.front.x + 5 * Math.cos(direction), row.front.y + 5 * Math.sin(direction)]], COLOR.orange, 2.5);
}
overlay.top = (c, m, row) => m.dot([row.front.x, row.front.y], 6, COLOR.orange);

Tracking.page({
  title: _("Stanley: 왜 앞바퀴를 기준으로 삼는가?"),
  doc: "02_control/03_stanley",
  lead: _("Stanley는 앞축의 오차를 본다. 그러면 오차가 줄어드는 빠르기가 속도와 상관없이 이득 k 하나로 정해진다. 속도를 바꿔 가며 확인해 보자."),
  state: { path: "straight", gain: 0.5, speed: 10, lag: 0.2, offset: 0.5 },
  controller: (s) => Control.stanley(L, s.gain),
  overlay,
  sceneKeys: [["dot", "orange", _("앞축")], ["line", "red", _("앞축의 오차")], ["line", "orange", _("앞바퀴가 향할 방향")]],
  sliders: [{ key: "gain", label: _("이득 <i>k</i>"), min: 0.1, max: 30, step: 0.1, unit: "1/s" }, Tracking.sliders.speed, Tracking.sliders.lag, Tracking.sliders.offset],
  stats: [
    Tracking.verdict((v) => v.s.gain < criticalGain(v.s.speed, v.s), (v) => _("이득의 경계 {0} 1/s", criticalGain(v.s.speed, v.s).toFixed(1))),
    { label: _("오차가 37%로 줄어드는 시간"), value: (v) => {
      const hit = v.s.path === "straight" && v.d.log.find((r) => r.frontError < v.d.log[0].frontError / Math.E);
      return [hit ? `${hit.t.toFixed(2)} s` : "-", _("작은 오차에서 예측 1/k = {0} s (직선)", (1 / v.s.gain).toFixed(2))];
    } }, ...Tracking.stats.slice(0, 2),
  ],
  plots: [
    UI.timePlot({
      title: _("앞축과 뒤축의 오차"), yLabel: _("오차 [m]"), keys: [["line", "orange", _("앞축")], ["line", "blue", _("뒤축")], ["dash", "gray", _("예측 e^(−kt) (직선)")]],
      series: (v) => {
        const x = v.d.log.map((r) => r.t);
        return [...(v.s.path === "straight" ? [{ x, y: x.map((t) => v.s.offset * Math.exp(-v.s.gain * t)), color: COLOR.gray, dash: [6, 5] }] : []),
          { x, y: v.d.log.map((r) => r.lateral), color: COLOR.blue, name: _("뒤축 [m]") }, { x, y: v.d.log.map((r) => r.frontError), color: COLOR.orange, name: _("앞축 [m]") }];
      },
    }),
    Tracking.stabilityMap({
      title: _("안정성 지도"), note: _("점을 끌어 속도와 이득을 함께 바꿀 수 있다. Python 실험값은 τ = 0.2 s에서 잰 것이다."),
      x: { key: "speed", min: 3, max: 25, label: _("속도 v [m/s]") }, y: { key: "gain", min: 0, low: 0.1, max: 30, label: _("이득 k [1/s]") },
      curve: criticalGain, measured: PYTHON_BOUNDARY, measuredWhen: (s) => s.lag === 0.2,
    }),
  ],
  equation: ({ now, s }) => [
    _("방향 항: −θ<sub>e</sub> = {0}°, &nbsp; 위치 항: −atan(<i>k e<sub>f</sub></i> / <i>v</i>) = −atan({1} × {2} / {3}) = {4}°", deg(-now.frontHeading).toFixed(2), s.gain.toFixed(1), now.frontError.toFixed(3), s.speed.toFixed(1), deg(now.steerCmd + now.frontHeading).toFixed(2)),
    _("δ = 방향 항 + 위치 항 = <b>{0}°</b> &nbsp; (실제 조향각 {1}°)", deg(now.steerCmd).toFixed(2), deg(now.steer).toFixed(2)),
  ],
  equationNote: _("앞바퀴가 향하는 방향과 경로의 각이 ψ이면 앞축의 오차는 v sin ψ로 변한다. 위 식은 v sin ψ가 대략 −k e가 되도록 ψ를 정하므로 오차가 e^(−kt)로 줄어든다."),
  tries: [
    { text: _("속도를 바꿔도 수렴 시간이 같은가?"), set: { speed: 5 }, answer: _("앞축의 오차가 37%로 줄어드는 시간은 속도 5, 10, 15 m/s에서 모두 약 2초(1/k)다. 속도가 빠를수록 위치 항의 각도를 작게 만들기 때문이다.") },
    { text: _("이득을 크게 올리면?"), set: { gain: 14, speed: 10 }, answer: _("조향 지연만 생각하면 10 m/s에서는 이득이 아무리 커도 안정하다. 그러나 제어 주기까지 넣으면 경계가 약 12다. 14에서는 작은 오차도 흔들림으로 바뀐다.") },
    { text: _("커브에서 뒷바퀴는 어디로 지나가는가?"), set: { path: "arc", gain: 1, offset: 0 }, answer: _("앞축은 경로 위에 있지만 뒤축은 안쪽으로 약 7 cm 들어간다. 반지름 R인 원을 앞축이 돌면 뒤축은 √(R² − L²)인 원을 돌기 때문이다. 기하학이 정한 값이라 이득을 바꿔도 거의 같다.") },
  ],
});
