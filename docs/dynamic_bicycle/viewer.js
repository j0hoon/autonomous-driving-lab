"use strict";

const _ = I18N.t;

const { COLOR, deg, rad } = UI;
const DURATION = 8;
const DT = 0.02;
const L = 2.7;
const G = 9.81;

/** Integrate the path of the centre of gravity from sideways speed and yaw rate. */
function drive(vx, states, every) {
  const rows = [{ x: 0, y: 0, yaw: 0, vy: 0, r: 0 }];
  let [x, y, yaw] = [0, 0, 0];
  for (let k = 0; k + 1 < states.length; k += 1) {
    const [vy, r] = states[k];
    const heading = yaw + r * 0.001;
    x += (vx * Math.cos(heading) - vy * Math.sin(heading)) * 0.002;
    y += (vx * Math.sin(heading) + vy * Math.cos(heading)) * 0.002;
    yaw += r * 0.002;
    if ((k + 1) % every === 0) rows.push({ x, y, yaw, vy: states[k + 1][0], r: states[k + 1][1] });
  }
  return rows;
}

UI.page({
  title: _("Dynamic Bicycle: 빠르게 달리면 왜 덜 도는가?"),
  doc: "01_vehicle_models/02_dynamic_bicycle",
  lead: _("Kinematic 모델(회색)은 바퀴가 향하는 대로 차가 간다고 믿는다. 실제 타이어는 옆으로 미끄러져야 힘을 낸다. 속도와 조향각을 올려 두 차가 갈라지는 것을 보자."),
  state: { speed: 15, steer: 4, friction: 0.9 },
  time: { step: DT },
  live: true,
  sliders: [
    { key: "speed", label: _("속도 <i>v</i>"), min: 3, max: 35, step: 1, unit: "m/s", digits: 0 },
    { key: "steer", label: _("조향각 <i>δ</i>"), min: 0.5, max: 12, step: 0.5, unit: "°" },
    { key: "friction", label: _("마찰 계수 <i>μ</i>"), min: 0.1, max: 1, step: 0.05, digits: 2 },
  ],
  compute(s) {
    const car = { ...Basics.CAR, friction: s.friction };
    const steer = rad(s.steer);
    const every = Math.round(DT / 0.002);
    const real = drive(s.speed, Basics.holdSteer(steer, s.speed, car, Basics.tires.magic, DURATION, 0.002), every);
    // The kinematic rear axle moves along its heading; shift it to the centre of gravity.
    const rate = (s.speed * Math.tan(steer)) / L;
    const ideal = drive(s.speed, UI.range(DURATION / 0.002 + 1, () => [rate * car.rear, rate]), every);
    return { car, steer, real, ideal, rate, end: DURATION, t: UI.range(real.length, (k) => k * DT) };
  },
  at(v) {
    const i = Math.min(Math.floor(v.t / DT + 1e-6), v.d.real.length - 1);
    const row = v.d.real[i];
    const { car, steer } = v.d;
    const load = (car.mass * G) / L;
    const front = Math.atan2(row.vy + car.front * row.r, v.s.speed) - steer;
    const rear = Math.atan2(row.vy - car.rear * row.r, v.s.speed);
    const loads = [load * car.rear, load * car.front];
    const force = Basics.tires.magic(front, car.frontStiffness, loads[0], car) * Math.cos(steer) + Basics.tires.magic(rear, car.rearStiffness, loads[1], car);
    return { i, row, slips: [-front, -rear], loads, accel: force / car.mass };
  },
  scene: {
    height: 380, aria: _("같은 조향각으로 도는 두 차"), keys: [["line", "gray", _("Kinematic 모델")], ["line", "blue", _("Dynamic 모델")]],
    note: _("차의 방향과 지나온 길이 어긋난 만큼이 옆미끄러짐이다."),
    draw(c, v) {
      const shown = [...v.d.real.slice(0, v.now.i + 1), ...v.d.ideal.slice(0, v.now.i + 1)];
      const limit = (key, f) => f(...shown.map((p) => p[key]));
      const m = c.view([limit("x", Math.min) - 8, Math.max(limit("x", Math.max) + 8, 30)], [limit("y", Math.min) - 6, Math.max(limit("y", Math.max) + 6, 10)]);
      for (const [rows, color] of [[v.d.ideal, COLOR.gray], [v.d.real, COLOR.blue]]) {
        m.line(rows.slice(0, v.now.i + 1).map((p) => [p.x, p.y]), color, 2.5);
        const p = rows[v.now.i];
        m.car({ x: p.x - 1.5 * Math.cos(p.yaw), y: p.y - 1.5 * Math.sin(p.yaw), yaw: p.yaw, steer: v.d.steer }, color);
      }
      m.ruler(10);
      return m;
    },
  },
  stats: [
    { label: _("요 각속도"), value: (v) => [`${deg(v.now.row.r).toFixed(2)} °/s`, `Kinematic ${deg(v.d.rate).toFixed(2)} °/s`] },
    { label: _("Kinematic의 과대평가"), value: (v) => {
      const last = v.d.real[v.d.real.length - 1].r;
      return [`${(100 * (v.d.rate / last - 1)).toFixed(0)}%`, _("{0}초 뒤의 값으로 비교", DURATION)];
    } },
    { label: _("횡가속도"), value: (v) => {
      const limit = v.s.friction * G;
      return [`${v.now.accel.toFixed(2)} m/s²`, _("마찰 한계 μg = {0} m/s²", limit.toFixed(2)), v.now.accel > 0.9 * limit ? "red" : undefined];
    } },
    { label: _("작은 조향각에서의 예측"), value: (v) => {
      const k = Basics.understeer(v.d.car);
      return [`${deg((v.s.speed * v.d.steer) / (L + k * v.s.speed ** 2)).toFixed(2)} °/s`, _("언더스티어 계수 {0} s²/m", k.toFixed(5))];
    } },
  ],
  plots: [
    UI.timePlot({
      title: _("요 각속도"), yLabel: _("각속도 [°/s]"), digits: 2, keys: [["line", "blue", "Dynamic"], ["dash", "gray", "Kinematic"]],
      series: (v) => [{ x: [0, DURATION], y: [deg(v.d.rate), deg(v.d.rate)], color: COLOR.gray, dash: [6, 5] }, { x: v.d.t, y: v.d.real.map((p) => deg(p.r)), color: COLOR.blue, name: "Dynamic [°/s]" }],
      range: (v) => [0, deg(Math.max(v.d.rate, ...v.d.real.map((p) => p.r))) * 1.1],
    }),
    {
      title: _("타이어가 내는 힘"), keys: [["line", "blue", _("앞 타이어")], ["line", "green", _("뒤 타이어")], ["dash", "gray", _("선형 타이어 (앞)")]],
      note: _("점이 곡선의 평평한 곳에 닿으면 핸들을 더 꺾어도 힘이 늘지 않는다. 그 높이가 마찰 한계다."),
      draw(c, v) {
        const { car } = v.d;
        const m = c.axes({ x: [0, 15], y: [0, 9], xLabel: _("미끄럼각 [°]"), yLabel: _("옆 방향 힘 [kN]") });
        const force = (slip, axle) => -Basics.tires.magic(-rad(slip), [car.frontStiffness, car.rearStiffness][axle], v.now.loads[axle], car) / -1000;
        m.inside(() => {
          m.line([[0, 0], [15, (car.frontStiffness * rad(15)) / 1000]], COLOR.gray, 1.5, [6, 5]);
          [COLOR.blue, COLOR.green].forEach((color, axle) => {
            m.line(UI.range(76, (i) => [i / 5, force(i / 5, axle)]), color);
            m.dot([deg(Math.abs(v.now.slips[axle])), force(deg(Math.abs(v.now.slips[axle])), axle)], 6, color);
          });
        });
        return m;
      },
    },
  ],
  tries: [
    { text: _("핸들을 아주 조금만 꺾고 빨리 달리면?"), set: { speed: 30, steer: 0.5 }, answer: _("Kinematic 모델은 실제보다 87%나 더 돈다고 말한다. 마찰 한계보다 한참 아래인데도 그렇다. 앞뒤 타이어의 강성과 무게 배분 때문에 생기는 언더스티어이고, 속도의 제곱에 비례해 커진다.") },
    { text: _("느리게 달리면 Kinematic으로 충분한가?"), set: { speed: 5, steer: 3 }, answer: _("차이가 약 2%다. 주차나 골목길에서는 Kinematic 모델이면 충분하다는 뜻이다.") },
    { text: _("눈길에서 핸들을 꺾으면?"), set: { speed: 15, steer: 8, friction: 0.3 }, answer: _("횡가속도가 μg(약 2.9 m/s²)에서 멈춘다. 앞 타이어가 힘 곡선의 평평한 곳에 닿아 핸들을 더 꺾어도 거의 돌지 않는다. 선형 타이어 모델은 이 한계를 전혀 모른다.") },
  ],
});
