// Shared parts of the viewers that drive a car along a path. Needs ui.js and adlab.js.
"use strict";

const Tracking = (() => {
  const T = (str, ...args) => (typeof I18N !== "undefined" ? I18N.t(str, ...args) : str);
  const { COLOR, clip, deg } = UI;
  const DT = ADLab.CONTROL_DT;
  const roads = Object.fromEntries(Object.entries(ADLab.paths).map(([name, make]) => [name, make()]));
  const roadChoice = { key: "path", label: T("도로"), options: [["lane_change", T("차선 변경")], ["s_curve", T("S자 도로")], ["straight", T("직선 도로")], ["arc", T("일정한 커브")]] };
  const sliders = {
    speed: { key: "speed", label: T("속도 <i>v</i>"), min: 3, max: 25, step: 0.5, unit: "m/s" },
    lag: { key: "lag", label: T("조향 지연 <i>τ</i>"), min: 0.05, max: 0.5, step: 0.01, unit: "s", digits: 2 },
    offset: { key: "offset", label: T("처음 횡오차"), min: 0, max: 4, step: 0.1, unit: "m", reset: true },
  };
  const params = (s) => ({ ...ADLab.PARAMS, steerLag: s.lag ?? ADLab.PARAMS.steerLag });

  const rowAt = (log, t) => log[clip(Math.floor(t / DT + 1e-6), 0, log.length - 1)];
  /** Pose between two control steps, for smooth drawing. */
  function poseAt(log, t) {
    const i = clip(Math.floor(t / DT + 1e-6), 0, log.length - 1);
    const [a, b] = [log[i], log[Math.min(i + 1, log.length - 1)]];
    const w = clip(t / DT - i, 0, 1);
    const mix = (key) => a[key] + (b[key] - a[key]) * w;
    return { x: mix("x"), y: mix("y"), yaw: a.yaw + ADLab.wrapAngle(b.yaw - a.yaw) * w, steer: mix("steer"), lateral: mix("lateral") };
  }

  /** View that follows the car and zooms out when it leaves the road. */
  function follow(c, car, span = 30) {
    const scale = Math.min(c.width / span, c.height / (2.3 * Math.abs(car.lateral ?? 0) + 6));
    const [w, h] = [c.width / scale, c.height / scale];
    return c.view([car.x - 0.28 * w, car.x + 0.72 * w], [car.y - h / 2, car.y + h / 2], 0);
  }
  function drawRoad(c, m, road, halfWidth = 1.75) {
    const shown = UI.range(road.x.length).filter((i) => m.X(road.x[i]) > -200 && m.X(road.x[i]) < c.width + 200);
    const side = (d) => shown.map((i) => [road.x[i] - d * Math.sin(road.yaw[i]), road.y[i] + d * Math.cos(road.yaw[i])]);
    for (const d of [-halfWidth, halfWidth]) m.line(side(d), COLOR.light, 2);
    m.line(side(0), COLOR.gray, 2, [8, 6]);
  }
  const trail = (log, t, car) => [...log.filter((row) => row.t <= t).map((row) => [row.x, row.y]), [car.x, car.y]];

  const lateralPlot = (extra = {}) => UI.timePlot({
    title: T("횡오차"), yLabel: T("횡오차 [m] (왼쪽이 +)"), keys: [["line", "blue", T("횡오차")]],
    series: (v) => [{ x: v.d.log.map((r) => r.t), y: v.d.log.map((r) => r.lateral), color: COLOR.blue, name: T("횡오차 [m]") }], ...extra,
  });
  const steerPlot = (extra = {}) => UI.timePlot({
    title: T("조향각"), yLabel: T("각도 [°]"), digits: 1, keys: [["line", "blue", T("실제 조향각")], ["dash", "orange", T("명령")]],
    series: (v) => [
      { x: v.d.log.map((r) => r.t), y: v.d.log.map((r) => clip(deg(r.steerCmd), -40, 40)), color: COLOR.orange, name: T("명령 [°]"), dash: [5, 4], width: 1.5 },
      { x: v.d.log.map((r) => r.t), y: v.d.log.map((r) => deg(r.steer)), color: COLOR.blue, name: T("조향각 [°]") }], ...extra,
  });
  const stats = [
    { label: T("횡오차 RMS"), value: (v) => [`${v.d.metrics.lateralRms.toFixed(3)} m`, T("전체 주행")] },
    { label: T("횡오차 최대"), value: (v) => [`${v.d.metrics.lateralMax.toFixed(3)} m`, T("전체 주행")] },
    { label: T("조향 속도 RMS"), value: (v) => [`${deg(v.d.metrics.steerRateRms).toFixed(1)} °/s`, T("작을수록 부드럽다")] },
  ];
  const verdict = (isStable, why) => ({ label: T("안정성 (식의 예측)"), value: (v) => {
    const stable = isStable(v);
    return [stable ? T("✓ 안정") : T("✕ 불안정"), why(v, stable), stable ? "green" : "red"];
  } });

  /** Plane of two settings with the unstable side of a predicted curve shaded; the point can be dragged. */
  function stabilityMap({ title, note, keys = [], x, y, curve, unstableBelow, measured, measuredWhen, guide }) {
    return {
      title, keys: [["line", "red", T("제어 주기까지 넣은 경계")], ["dot", "green", T("Python 실험값")], ...keys], height: 240, note, reach: 1e9, nudge: 0.1,
      draw(c, v) {
        const m = c.axes({ x: [x.min, x.max], y: [y.min, y.max], xLabel: x.label, yLabel: y.label });
        const points = UI.range(33, (i) => x.min + ((x.max - x.min) * i) / 32).map((at) => [at, curve(at, v.s)]);
        m.inside(() => {
          const far = unstableBelow ? y.min : y.max;
          m.fill([...points.map(([a, b]) => [a, clip(b, y.min, y.max)]), [x.max, far], [x.min, far]], UI.faded(COLOR.red, 0.1));
          m.line(points.map(([a, b]) => [a, clip(b, y.min, y.max)]), COLOR.red, 2);
          if (guide) m.line(guide(v.s), COLOR.gray, 2, [6, 5]);
          if (measuredWhen(v.s)) measured.forEach((point) => m.dot(point, 4.5, COLOR.green));
        });
        m.dot([v.s[x.key], v.s[y.key]], 8, COLOR.blue);
        return m;
      },
      handles: (v) => [{ at: [v.s[x.key], v.s[y.key]], move: ([a, b]) => {
        v.s[x.key] = clip(Number(a.toFixed(3)), x.low ?? x.min, x.max);
        v.s[y.key] = clip(Number(b.toFixed(3)), y.low ?? y.min, y.max);
      } }],
    };
  }

  /** Page with one controller. controller(s, params) builds it and overlay(c, m, row, v) draws what it looks at. */
  function page({ controller, overlay, sceneKeys = [], height = 300, span, extra = () => ({}), choices = [], ...config }) {
    return UI.page({
      time: { step: DT },
      onChoice: (s, key) => { if (key === "path" && s.path === "straight" && !s.offset) s.offset = 0.5; },
      ...config,
      choices: [roadChoice, ...choices],
      compute(s) {
        const road = roads[s.path];
        const log = ADLab.simulate(controller(s, params(s)), road, { y: s.offset ?? 0, v: s.speed }, params(s), 20, road.s[road.s.length - 1] / s.speed + 4);
        const d = { road, log, end: log[log.length - 1].t, metrics: ADLab.metrics(log) };
        return Object.assign(d, extra(s, d, params(s)));
      },
      at: (v) => rowAt(v.d.log, v.t),
      scene: {
        height, aria: T("경로를 따라가는 차량"),
        keys: [["dash", "gray", T("기준 경로")], ["line", "blue", T("지나온 길")], ...sceneKeys],
        draw(c, v) {
          const car = poseAt(v.d.log, v.t);
          const m = follow(c, car, span ? span(v.s) : 30);
          drawRoad(c, m, v.d.road);
          m.line(trail(v.d.log, v.t, car), COLOR.blue, 2.5);
          if (overlay) overlay(c, m, v.now, v);
          m.car(car);
          if (overlay && overlay.top) overlay.top(c, m, v.now, v);
          m.ruler(5);
          return m;
        },
      },
    });
  }

  return { DT, roads, roadChoice, sliders, params, rowAt, poseAt, follow, drawRoad, trail, lateralPlot, steerPlot, stats, verdict, stabilityMap, page };
})();
