"use strict";

const _ = I18N.t;

const { COLOR, deg } = UI;
const P = ADLab.PARAMS;
const power = (value) => String(Number((10 ** value).toPrecision(2)));

/** The offsets that MPC expects over its horizon, drawn from the current control step. */
function overlay(c, m, row, v) {
  if (!row.plan) return;
  const points = row.plan.map(({ lateral, s }) => {
    const [x, y, yaw] = ["x", "y", "yaw"].map((key) => ADLab.interp(s, v.d.road.s, v.d.road[key]));
    return [x - lateral * Math.sin(yaw), y + lateral * Math.cos(yaw)];
  });
  m.line([[row.x, row.y], ...points], COLOR.orange, 3);
  m.dot(points[points.length - 1], 5, COLOR.orange);
}

Tracking.page({
  title: _("MPC: 핸들의 한계를 미리 알면 무엇이 달라지는가?"),
  doc: "02_control/05_mpc",
  lead: _("MPC는 매 순간 앞으로 N걸음을 계획하고 첫 걸음만 실행한다. 계획 안에 '핸들은 이보다 빨리 못 돈다'를 넣을 수 있다는 점이 LQR과 다르다."),
  state: { path: "straight", mode: "full", horizon: 30, q: 1, r: 0, speed: 10, offset: 3 },
  slow: true,
  controller(s, params) {
    if (s.mode === "lqr") return Control.lqr(params, s.speed, 10 ** s.q, 10 ** s.r);
    return Control.mpc(s.mode === "full" ? params : { ...params, maxSteerRate: Infinity }, s.speed, 10 ** s.q, 10 ** s.r, 1, s.horizon);
  },
  overlay,
  sceneKeys: [["line", "orange", _("지금 세운 계획")]],
  choices: [{ key: "mode", label: _("제어기"), options: [["full", _("MPC: 조향각과 조향 속도 제약")], ["angle", _("MPC: 조향각 제약만")], ["lqr", "LQR"]] }],
  sliders: [
    { key: "horizon", label: _("예측 걸음 수 <i>N</i>"), min: 3, max: 40, step: 1, show: (n) => `${n} (${(n * 0.05).toFixed(2)} s)`, hidden: (s) => s.mode === "lqr" },
    { key: "q", label: _("횡오차의 비용 <i>q</i>"), min: -2, max: 2, step: 0.5, show: power },
    { key: "r", label: _("조향의 비용 <i>r</i>"), min: -1, max: 3, step: 0.5, show: power },
    { ...Tracking.sliders.speed, min: 5, max: 20 }, Tracking.sliders.offset,
  ],
  stats: [
    { label: _("제약이 걸린 시간"), value: (v) => [v.s.mode === "lqr" ? "-" : `${(v.d.log.filter((r) => r.limited).length * 0.05).toFixed(2)} s`, v.s.mode === "lqr" ? _("LQR은 제약을 모른다") : _("이때만 LQR과 다른 답을 낸다")] },
    { label: _("마지막 2초의 횡오차"), value: (v) => {
      const left = Math.max(...v.d.log.slice(-40).map((r) => Math.abs(r.lateral)));
      return [`${left.toFixed(3)} m`, left > 0.1 ? _("✕ 돌아오지 못함") : _("✓ 돌아옴"), left > 0.1 ? "red" : "green"];
    } }, ...Tracking.stats.slice(0, 2),
  ],
  plots: [Tracking.lateralPlot(), Tracking.steerPlot({ note: _("MPC의 명령은 핸들이 따라올 수 있는 만큼만 앞서 나간다. 명령과 실제의 차이가 곧 조향 속도이기 때문이다.") })],
  equation: ({ now, s }) => [
    _("지금 횡오차 {0} m, 방향각 오차 {1}°, 조향각 {2}°", now.lateral.toFixed(3), deg(now.heading).toFixed(2), deg(now.steer).toFixed(2)),
    _("보낼 명령 <b>{0}°</b>, &nbsp; 명령 − 조향각 = {1}° (한계 ±{2}°){3}",
      deg(now.steerCmd).toFixed(2),
      deg(now.steerCmd - now.steer).toFixed(2),
      deg(P.maxSteerRate * P.steerLag).toFixed(0),
      s.mode === "lqr" ? "" : ` &nbsp; ${now.limited ? _("제약이 걸림") : _("제약 없음")}`),
  ],
  equationNote: _("조향 속도는 (명령 − 조향각) / τ다. 그래서 속도 제한 60°/s는 '명령이 조향각보다 12° 넘게 앞서지 않는다'는 선형 제약이 되고, 문제는 QP로 남는다."),
  tries: [
    { text: _("같은 비용의 LQR은 어떻게 되는가?"), set: { mode: "lqr" }, answer: _("3 m 오차에서 LQR은 도로를 벗어난다. 핸들이 늦게 따라온다는 사실을 모른 채 계속 큰 명령을 내기 때문이다. 1 m에서도 실패한다.") },
    { text: _("조향각 제약만 넣으면 충분한가?"), set: { mode: "angle" }, answer: _("충분하지 않다. 조향각은 35° 안에 있어도 속도 제한에 걸려 계획대로 움직이지 못한다. 실제로 걸리는 제약을 모델에 넣어야 한다.") },
    { text: _("짧게 내다보면?"), set: { path: "s_curve", horizon: 5, offset: 0, q: 0 }, answer: _("N = 5(0.25초)이면 지금 핸들을 꺾은 결과가 계획 안에 거의 나타나지 않아 추종이 느슨하다. N = 30이면 제약이 걸리지 않을 때 LQR의 이득과 0.02%만 다르다.") },
  ],
});
