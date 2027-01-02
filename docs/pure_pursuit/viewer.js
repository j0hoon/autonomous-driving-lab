"use strict";

const _ = I18N.t;

// Critical lookahead for each speed, from 02_control/02_pure_pursuit.
const PYTHON_BOUNDARY = [[5, 1.31], [7.5, 1.98], [10, 2.61], [12.5, 3.34], [15, 4.01], [20, 5.31]];
const { COLOR, deg } = UI;
const critical = (s) => ADLab.criticalLookaheadTime(s.lag) * s.speed;

/** Arc from the rear axle, tangent to the car, through the goal point chosen at the last control step. */
function overlay(c, m, row) {
  const chord = Math.hypot(row.goal.x - row.x, row.goal.y - row.y);
  const arc = UI.range(41, (i) => {
    const s = (i / 40) * 2 * row.alpha;
    const reach = Math.abs(row.alpha) < 5e-7 ? (i / 40) * chord : (Math.sin(s / 2) * 2) / row.curvature;
    return [row.x + reach * Math.cos(row.yaw + s / 2), row.y + reach * Math.sin(row.yaw + s / 2)];
  });
  m.line(arc, COLOR.orange, 3);
  m.line([[row.x, row.y], [row.goal.x, row.goal.y]], COLOR.orange, 1, [4, 4]);
}
overlay.top = (c, m, row) => m.dot([row.goal.x, row.goal.y], 7, COLOR.orange);

Tracking.page({
  title: _("Pure Pursuit: 얼마나 앞을 봐야 하는가?"),
  doc: "02_control/02_pure_pursuit",
  lead: _("전방 주시 거리를 바꿔 보자. 너무 가까우면 핸들이 흔들리고, 너무 멀면 코너를 가로지른다. 그 경계는 식으로 미리 알 수 있다."),
  state: { path: "lane_change", lookahead: 5, speed: 10, lag: 0.2, offset: 0 },
  controller: (s) => ADLab.purePursuit(ADLab.PARAMS.wheelbase, s.lookahead),
  span: (s) => Math.max(30, s.lookahead + 18),
  overlay,
  sceneKeys: [["line", "orange", _("따라갈 원호")], ["dot", "orange", _("목표점")]],
  sliders: [
    { key: "lookahead", label: _("전방 주시 거리 <i>l<sub>d</sub></i>"), min: 0.5, max: 20, step: 0.1, unit: "m" },
    { ...Tracking.sliders.speed, max: 20 }, Tracking.sliders.lag, Tracking.sliders.offset,
  ],
  stats: [Tracking.verdict((v) => v.s.lookahead > critical(v.s), (v, stable) => (stable ? _("경계 {0} m보다 멀다", critical(v.s).toFixed(1)) : _("경계 {0} m보다 가깝다", critical(v.s).toFixed(1)))), ...Tracking.stats],
  plots: [
    Tracking.lateralPlot(),
    Tracking.stabilityMap({
      title: _("안정성 지도"), note: _("점을 끌어 속도와 거리를 함께 바꿀 수 있다. Python 실험값은 τ = 0.2 s에서 잰 것이다."),
      keys: [["dash", "gray", _("조향 지연만 넣은 경계 (τv)")]],
      x: { key: "speed", min: 0, low: 3, max: 20, label: _("속도 v [m/s]") }, y: { key: "lookahead", min: 0, low: 0.5, max: 20, label: _("전방 주시 거리 [m]") },
      curve: (v, s) => ADLab.criticalLookaheadTime(s.lag) * v, unstableBelow: true, measured: PYTHON_BOUNDARY,
      measuredWhen: (s) => s.lag === 0.2, guide: (s) => [[0, 0], [20, 20 * s.lag]],
    }),
  ],
  equation: ({ now }) => [
    `κ = 2 sin α / <i>l<sub>d</sub></i> = 2 × sin(${deg(now.alpha).toFixed(2)}°) / ${Math.hypot(now.goal.x - now.x, now.goal.y - now.y).toFixed(2)} = <b>${now.curvature.toFixed(4)}</b> 1/m`,
    `δ = atan(<i>L</i>κ) = atan(2.7 × ${now.curvature.toFixed(4)}) = <b>${deg(now.steerCmd).toFixed(2)}°</b> &nbsp; (${_("실제 조향각")} ${deg(now.steer).toFixed(2)}°)`,
  ],
  equationNote: _("α는 차의 방향과 목표점 방향 사이의 각이다. 원호의 곡률 κ를 구해 조향각 δ로 바꾸는 것이 Pure Pursuit의 전부다."),
  tries: [
    { text: _("흔들림은 어디서 시작하는가?"), set: { path: "straight", lookahead: 2.5, offset: 0.5 }, answer: _("조향 지연만 생각하면 경계는 τv = 2.0 m이므로 2.5 m는 안전해 보인다. 하지만 진동이 점점 커지다가 차가 도로를 벗어난다. 제어 명령이 0.05초 동안 유지되는 지연까지 넣으면 경계가 2.7 m이기 때문이다. 거리를 3.5 m로 올리면 진동이 사라진다.") },
    { text: _("멀리 보면 왜 코너를 자르는가?"), set: { path: "s_curve", lookahead: 20 }, answer: _("원호는 목표점 하나만 지나면 된다. 그 사이의 경로가 휘어 있어도 모른다. 주황색 원호와 회색 경로가 벌어진 만큼 차가 안쪽으로 들어간다.") },
    { text: _("좋은 거리를 정한 뒤 속도만 올리면?"), set: { lookahead: 4, speed: 20 }, answer: _("10 m/s에서 잘 달리던 4 m가 20 m/s에서는 경계(5.4 m) 아래로 들어간다. 경계가 속도에 비례하므로 거리도 속도에 비례해 키워야 한다.") },
  ],
  footnote: _("불안정한 주행은 아주 작은 반올림에도 크게 갈라지므로 시간이 지나면 Python과 모양이 다를 수 있다."),
});
