"use strict";
const _ = I18N.t;

// Critical kd for each kp, from 02_control/01_pid.
const PYTHON_BOUNDARY = [[0.05, 0.014], [0.1, 0.025], [0.2, 0.049], [0.3, 0.074], [0.4, 0.1], [0.6, 0.156]];
const criticalKd = (kp, s) => Control.boundary((kd) => Control.stable([kp, kd * s.speed, 0], s.speed, Tracking.params(s)), 1.5, 0);

Tracking.page({
  title: _("PID: 미분 항이 없으면 왜 흔들리는가?"),
  doc: "02_control/01_pid",
  lead: _("P는 경로 쪽으로 당기고, D는 너무 빨리 다가가지 않게 막고, I는 남은 오차를 없앤다. 값을 하나씩 0으로 만들며 각 항의 일을 확인해 보자."),
  state: { path: "lane_change", kp: 0.4, ki: 0, kd: 0.24, speed: 10, lag: 0.2, offset: 1 },
  controller: (s) => Control.pid(s.kp, s.ki, s.kd),
  sliders: [
    { key: "kp", label: _("비례 이득 <i>k<sub>p</sub></i>"), min: 0.02, max: 0.8, step: 0.01, digits: 2 },
    { key: "ki", label: _("적분 이득 <i>k<sub>i</sub></i>"), min: 0, max: 0.2, step: 0.01, digits: 2 },
    { key: "kd", label: _("미분 이득 <i>k<sub>d</sub></i>"), min: 0, max: 0.5, step: 0.005, digits: 3 },
    Tracking.sliders.speed, Tracking.sliders.lag, Tracking.sliders.offset,
  ],
  stats: [Tracking.verdict((v) => v.s.kd > criticalKd(v.s.kp, v.s), (v) => v.s.ki ? _("미분 이득의 경계 {0} (적분 제외)", criticalKd(v.s.kp, v.s).toFixed(3)) : _("미분 이득의 경계 {0}", criticalKd(v.s.kp, v.s).toFixed(3))), ...Tracking.stats],
  plots: [
    Tracking.lateralPlot({
      keys: [["line", "blue", _("횡오차")], ["dash", "gray", _("커브에서 남는 오차의 예측 (적분이 없을 때)")]],
      series: (v) => {
        const x = v.d.log.map((r) => r.t);
        const left = -Math.atan(ADLab.PARAMS.wheelbase / 50) / v.s.kp;
        return [...(v.s.path === "arc" && !v.s.ki ? [{ x: [0, v.d.end], y: [left, left], color: UI.COLOR.gray, dash: [6, 5] }] : []),
          { x, y: v.d.log.map((r) => r.lateral), color: UI.COLOR.blue, name: _("횡오차 [m]") }];
      },
    }),
    Tracking.stabilityMap({
      title: _("안정성 지도"), note: _("점을 끌어 두 이득을 함께 바꿀 수 있다. Python 실험값은 10 m/s, τ = 0.2 s에서 잰 것이다."),
      x: { key: "kp", min: 0, low: 0.02, max: 0.8, label: _("비례 이득 kp") }, y: { key: "kd", min: 0, max: 0.5, label: _("미분 이득 kd") },
      curve: (kp, s) => criticalKd(Math.max(kp, 1e-4), s), unstableBelow: true, measured: PYTHON_BOUNDARY,
      measuredWhen: (s) => s.speed === 10 && s.lag === 0.2,
    }),
  ],
  equation: ({ now, s }) => [
    `P: <i>k<sub>p</sub>e</i> = ${s.kp.toFixed(2)} × ${now.lateral.toFixed(3)} = ${now.parts[0].toFixed(4)}, &nbsp; I: ${now.parts[1].toFixed(4)}, &nbsp; D: <i>k<sub>d</sub>v</i> sin θ<sub>e</sub> = ${now.parts[2].toFixed(4)}`,
    _("δ = −(P + I + D) = <b>{0}°</b> &nbsp; (실제 조향각 {1}°)", UI.deg(now.steerCmd).toFixed(2), UI.deg(now.steer).toFixed(2)),
  ],
  equationNote: _("P와 D의 부호가 반대일 때가 중요하다. 경로로 빠르게 돌아오는 동안 D가 미리 핸들을 풀어 지나치지 않게 한다."),
  tries: [
    { text: _("D를 없애면?"), set: { path: "straight", kp: 0.2, kd: 0, offset: 0.5 }, answer: _("차는 좌우로 점점 크게 흔들리다가 도로를 벗어난다. 조향각은 위치가 아니라 위치의 가속도를 바꾸므로, P만으로는 용수철에 매단 추와 같다. 조향 지연까지 있어 진동이 커진다. k<sub>d</sub>를 0.05보다 키우면 멈춘다.") },
    { text: _("커브에서 오차가 남는 까닭은?"), set: { path: "arc", kp: 0.2, kd: 0.15, offset: 0 }, answer: _("커브를 돌려면 조향각이 계속 필요한데, P 제어기는 오차가 있어야만 조향각을 만든다. 그래서 약 −0.27 m가 남는다. k<sub>p</sub>를 두 배로 올리면 남는 오차가 반으로 줄어든다.") },
    { text: _("I를 넣으면 남은 오차가 사라지는가?"), set: { path: "arc", kp: 0.2, ki: 0.05, kd: 0.15, offset: 0 }, answer: _("사라진다. 대신 몇 초가 걸리고, 커브에 들어갈 때의 오차는 그대로다. 적분은 이미 쌓인 오차에만 반응하기 때문이다. 곡률을 미리 알려 주는 방법은 LQR 뷰어의 피드포워드에서 볼 수 있다.") },
  ],
});
