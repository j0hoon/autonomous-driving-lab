"use strict";

const $ = (id) => document.getElementById(id);
const COLOR = { ink: "#111827", muted: "#4b5563", grid: "#e5e7eb", gray: "#6b7280", blue: "#2563eb", orange: "#ea580c", red: "#dc2626", green: "#059669" };
const PYTHON_BOUNDARY = [[5, 1.31], [7.5, 1.98], [10, 2.61], [12.5, 3.34], [15, 4.01], [20, 5.31]];
const SLIDERS = ["lookahead", "speed", "lag", "offset"];
const UNITS = { lookahead: "m", speed: "m/s", lag: "s", offset: "m" };
const roads = Object.fromEntries(Object.entries(ADLab.paths).map(([name, make]) => [name, make()]));

const setting = { path: "lane_change", lookahead: 5, speed: 10, lag: 0.2, offset: 0 };
let log = [];
let time = 0;
let playing = false;
let hover = null;

// ---- helpers ---------------------------------------------------------------

function prepare(canvas) {
  const scale = window.devicePixelRatio || 1;
  const width = canvas.clientWidth;
  const height = Number(canvas.dataset.height || (canvas.dataset.height = canvas.getAttribute("height")));
  canvas.style.height = `${height}px`;
  canvas.width = Math.round(width * scale);
  canvas.height = Math.round(height * scale);
  const ctx = canvas.getContext("2d");
  ctx.setTransform(scale, 0, 0, scale, 0, 0);
  ctx.clearRect(0, 0, width, height);
  ctx.font = '12px "Noto Sans KR", "Malgun Gothic", system-ui, sans-serif';
  return { ctx, width, height };
}

function line(ctx, points, color, width = 2, dash = []) {
  ctx.beginPath();
  points.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
  Object.assign(ctx, { strokeStyle: color, lineWidth: width, lineJoin: "round" });
  ctx.setLineDash(dash);
  ctx.stroke();
  ctx.setLineDash([]);
}

function dot(ctx, x, y, radius, color) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
  Object.assign(ctx, { fillStyle: color, strokeStyle: "#fff", lineWidth: 2 });
  ctx.fill();
  ctx.stroke();
}

/** Draw axes and return the data-to-pixel mapping. */
function axes(ctx, width, height, xRange, yRange, xLabel, yLabel, xTicks, yTicks) {
  const box = { left: 46, right: width - 12, top: 22, bottom: height - 36 };
  const X = (x) => box.left + ((x - xRange[0]) / (xRange[1] - xRange[0])) * (box.right - box.left);
  const Y = (y) => box.bottom - ((y - yRange[0]) / (yRange[1] - yRange[0])) * (box.bottom - box.top);
  ctx.fillStyle = COLOR.muted;
  ctx.textAlign = "center";
  for (const x of xTicks) {
    line(ctx, [[X(x), box.top], [X(x), box.bottom]], COLOR.grid, 1);
    ctx.fillText(String(x), X(x), box.bottom + 15);
  }
  ctx.textAlign = "right";
  for (const y of yTicks) {
    line(ctx, [[box.left, Y(y)], [box.right, Y(y)]], COLOR.grid, 1);
    ctx.fillText(String(Number(y.toPrecision(6))), box.left - 6, Y(y) + 4);
  }
  ctx.textAlign = "left";
  ctx.fillText(yLabel, 4, 12);
  ctx.textAlign = "right";
  ctx.fillText(xLabel, box.right, height - 4);
  return { X, Y, box };
}

function ticks(low, high, count) {
  const raw = (high - low) / count;
  const power = 10 ** Math.floor(Math.log10(raw));
  const size = power * [1, 2, 5, 10].find((m) => m * power >= raw);
  const first = Math.ceil(low / size - 1e-9);
  return Array.from({ length: Math.floor(high / size + 1e-9) - first + 1 }, (_, i) => (first + i) * size);
}

const rowAt = (t) => log[ADLab.clip(Math.floor(t / ADLab.CONTROL_DT + 1e-6), 0, log.length - 1)];

/** Car pose between two control steps, for smooth drawing. */
function poseAt(t) {
  const i = ADLab.clip(Math.floor(t / ADLab.CONTROL_DT + 1e-6), 0, log.length - 1);
  const [a, b] = [log[i], log[Math.min(i + 1, log.length - 1)]];
  const w = ADLab.clip(t / ADLab.CONTROL_DT - i, 0, 1);
  const mix = (key) => a[key] + (b[key] - a[key]) * w;
  const turn = Math.atan2(Math.sin(b.yaw - a.yaw), Math.cos(b.yaw - a.yaw));
  return { x: mix("x"), y: mix("y"), yaw: a.yaw + turn * w, steer: mix("steer") };
}

// ---- drawings --------------------------------------------------------------

function drawScene() {
  const { ctx, width, height } = prepare($("scene"));
  const road = roads[setting.path];
  const car = poseAt(time);
  // Zoom out when the car leaves the road so that the path stays in view.
  const scale = Math.min(width / Math.max(30, setting.lookahead + 18), height / (2.3 * Math.abs(rowAt(time).lateral) + 6));
  const X = (x) => width * 0.28 + (x - car.x) * scale;
  const Y = (y) => height * 0.52 - (y - car.y) * scale;
  const visible = (p) => X(p[0]) > -200 && X(p[0]) < width + 200;

  for (const side of [-1.75, 1.75]) {
    const edge = road.x.map((x, i) => [x - side * Math.sin(road.yaw[i]), road.y[i] + side * Math.cos(road.yaw[i])]);
    line(ctx, edge.filter(visible).map(([x, y]) => [X(x), Y(y)]), "#d1d5db", 2);
  }
  line(ctx, road.x.map((x, i) => [x, road.y[i]]).filter(visible).map(([x, y]) => [X(x), Y(y)]), COLOR.gray, 2, [8, 6]);
  const passed = log.filter((row) => row.t <= time).map((row) => [row.x, row.y]);
  line(ctx, [...passed, [car.x, car.y]].map(([x, y]) => [X(x), Y(y)]), COLOR.blue, 2.5);

  // Arc from the rear axle, tangent to the car, through the goal point chosen at the last control step.
  const row = rowAt(time);
  const sweep = 2 * row.alpha;
  const arc = Array.from({ length: 41 }, (_, i) => {
    const s = (i / 40) * sweep;
    const chord = Math.hypot(row.goal.x - row.x, row.goal.y - row.y);
    const reach = Math.abs(sweep) < 1e-6 ? (i / 40) * chord : Math.sin(s / 2) * 2 / row.curvature;
    return [X(row.x + reach * Math.cos(row.yaw + s / 2)), Y(row.y + reach * Math.sin(row.yaw + s / 2))];
  });
  line(ctx, arc, COLOR.orange, 3);
  line(ctx, [[X(row.x), Y(row.y)], [X(row.goal.x), Y(row.goal.y)]], COLOR.orange, 1, [4, 4]);
  drawCar(ctx, X(car.x), Y(car.y), car, scale);
  dot(ctx, X(row.goal.x), Y(row.goal.y), 7, COLOR.orange);

  const metres = 5;
  line(ctx, [[width - 16 - metres * scale, height - 14], [width - 16, height - 14]], COLOR.ink, 2);
  Object.assign(ctx, { fillStyle: COLOR.ink, textAlign: "right" });
  ctx.fillText(`${metres} m`, width - 16, height - 20);
}

function drawCar(ctx, x, y, car, scale) {
  const wheelbase = ADLab.PARAMS.wheelbase;
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate(-car.yaw);
  ctx.beginPath();
  ctx.roundRect(-0.9 * scale, -0.9 * scale, (wheelbase + 1.8) * scale, 1.8 * scale, 0.3 * scale);
  Object.assign(ctx, { fillStyle: "rgba(37, 99, 235, .15)", strokeStyle: COLOR.blue, lineWidth: 2 });
  ctx.fill();
  ctx.stroke();
  for (const [along, angle] of [[0, 0], [wheelbase, car.steer]]) {
    for (const side of [-0.72, 0.72]) {
      ctx.save();
      ctx.translate(along * scale, side * scale);
      ctx.rotate(-angle);
      ctx.fillStyle = COLOR.ink;
      ctx.fillRect(-0.35 * scale, -0.12 * scale, 0.7 * scale, 0.24 * scale);
      ctx.restore();
    }
  }
  ctx.restore();
}

let errorPlot = null;
function drawError() {
  const { ctx, width, height } = prepare($("error"));
  const end = log[log.length - 1].t;
  const size = Math.max(0.05, ...log.map((row) => Math.abs(row.lateral))) * 1.1;
  errorPlot = axes(ctx, width, height, [0, end], [-size, size], "시간 [s]", "횡오차 [m] (왼쪽이 +)", ticks(0, end, 6), ticks(-size, size, 5));
  const { X, Y, box } = errorPlot;
  line(ctx, [[box.left, Y(0)], [box.right, Y(0)]], COLOR.gray, 1);
  line(ctx, log.map((row) => [X(row.t), Y(row.lateral)]), COLOR.blue, 2);
  const now = rowAt(time);
  line(ctx, [[X(now.t), box.top], [X(now.t), box.bottom]], COLOR.orange, 1.5);
  dot(ctx, X(now.t), Y(now.lateral), 5, COLOR.orange);
  if (hover !== null) {
    const row = rowAt(hover);
    line(ctx, [[X(row.t), box.top], [X(row.t), box.bottom]], COLOR.gray, 1, [3, 3]);
    dot(ctx, X(row.t), Y(row.lateral), 5, COLOR.blue);
    $("errorNote").textContent = `${row.t.toFixed(2)} s: 횡오차 ${row.lateral.toFixed(3)} m, 조향각 ${deg(row.steer).toFixed(1)}°`;
  } else {
    $("errorNote").textContent = "그래프를 가리키면 값이 보이고, 누르면 그 시각으로 이동한다.";
  }
}

let mapPlot = null;
function drawMap() {
  const { ctx, width, height } = prepare($("map"));
  mapPlot = axes(ctx, width, height, [0, 21], [0, 20], "속도 v [m/s]", "전방 주시 거리 [m]", [0, 5, 10, 15, 20], [0, 5, 10, 15, 20]);
  const { X, Y } = mapPlot;
  const slope = ADLab.criticalLookaheadTime(setting.lag);
  const edge = Math.min(21, 20 / slope);
  const corner = [[0, 0], [edge, slope * edge]];
  ctx.beginPath();
  [...corner, [21, slope * edge], [21, 0]].forEach(([x, y], i) => (i ? ctx.lineTo(X(x), Y(y)) : ctx.moveTo(X(x), Y(y))));
  ctx.fillStyle = "rgba(220, 38, 38, .10)";
  ctx.fill();
  line(ctx, corner.map(([x, y]) => [X(x), Y(y)]), COLOR.red, 2);
  line(ctx, [[X(0), Y(0)], [X(21), Y(setting.lag * 21)]], COLOR.gray, 2, [6, 5]);
  const measured = Math.abs(setting.lag - 0.2) < 1e-9;
  $("pythonKey").hidden = !measured;
  if (measured) PYTHON_BOUNDARY.forEach(([v, d]) => dot(ctx, X(v), Y(d), 4.5, COLOR.green));
  Object.assign(ctx, { fillStyle: COLOR.ink, textAlign: "left" });
  ctx.fillText("안정", X(1), Y(17.5));
  ctx.textAlign = "right";
  ctx.fillText("흔들림이 커짐", X(20.7), Y(Math.min(1, slope * 3)));
  dot(ctx, X(setting.speed), Y(setting.lookahead), 8, COLOR.blue);
}

const deg = (angle) => (angle * 180) / Math.PI;

function drawNumbers() {
  const row = rowAt(time);
  const chord = Math.hypot(row.goal.x - row.x, row.goal.y - row.y);
  $("eq1").innerHTML = `κ = 2 sin α / <i>l<sub>d</sub></i> = 2 × sin(${deg(row.alpha).toFixed(2)}°) / ${chord.toFixed(2)} = <b>${row.curvature.toFixed(4)}</b> 1/m`;
  $("eq2").innerHTML = `δ = atan(<i>L</i>κ) = atan(2.7 × ${row.curvature.toFixed(4)}) = <b>${deg(row.steerCmd).toFixed(2)}°</b> &nbsp; (실제 조향각 ${deg(row.steer).toFixed(2)}°)`;
  $("clock").textContent = `${time.toFixed(2)} s`;
  $("timeline").value = time;
}

function drawFrame() {
  drawScene();
  drawError();
  drawNumbers();
}

// ---- state -----------------------------------------------------------------

function update({ keepTime = false } = {}) {
  for (const name of SLIDERS) {
    $(name).value = setting[name];
    $(`${name}Out`).textContent = `${setting[name].toFixed(name === "lag" ? 2 : 1)} ${UNITS[name]}`;
  }
  document.querySelectorAll("[data-path]").forEach((b) => b.setAttribute("aria-pressed", b.dataset.path === setting.path));
  const params = { ...ADLab.PARAMS, steerLag: setting.lag };
  log = ADLab.simulate(ADLab.purePursuit(params.wheelbase, setting.lookahead), roads[setting.path], { y: setting.offset, v: setting.speed }, params);
  const end = log[log.length - 1].t;
  time = keepTime ? Math.min(time, end) : 0;
  Object.assign($("timeline"), { max: end, step: ADLab.CONTROL_DT });

  const result = ADLab.metrics(log);
  $("rms").textContent = `${result.lateralRms.toFixed(3)} m`;
  $("max").textContent = `${result.lateralMax.toFixed(3)} m`;
  $("rate").textContent = `${deg(result.steerRateRms).toFixed(1)} °/s`;
  const boundary = ADLab.criticalLookaheadTime(setting.lag) * setting.speed;
  const stable = setting.lookahead > boundary;
  $("verdict").textContent = stable ? "✓ 안정" : "✕ 불안정";
  $("verdict").style.color = stable ? "#047857" : COLOR.red;
  $("verdictWhy").textContent = `경계 ${boundary.toFixed(1)} m${stable ? "보다 멀다" : "보다 가깝다"}`;
  drawMap();
  drawFrame();
}

function play(on) {
  playing = on;
  $("play").textContent = on ? "멈춤" : "재생";
  if (!on) return;
  if (time >= log[log.length - 1].t) time = 0;
  let before = performance.now();
  requestAnimationFrame(function tick(now) {
    if (!playing) return;
    time += Math.min(Math.max(now - before, 0) / 1000, 0.1);
    before = now;
    const end = log[log.length - 1].t;
    if (time >= end) {
      time = end;
      play(false);
    }
    drawFrame();
    if (playing) requestAnimationFrame(tick);
  });
}

function seek(t) {
  time = ADLab.clip(t, 0, log[log.length - 1].t);
  drawFrame();
}

for (const name of SLIDERS) {
  $(name).addEventListener("input", (event) => {
    setting[name] = Number(event.target.value);
    update({ keepTime: true });
  });
}
document.querySelectorAll("[data-path]").forEach((button) => button.addEventListener("click", () => {
  setting.path = button.dataset.path;
  if (setting.path === "straight" && setting.offset === 0) setting.offset = 0.5;
  update();
}));
document.querySelectorAll("[data-try]").forEach((button) => button.addEventListener("click", () => {
  play(false);
  Object.assign(setting, JSON.parse(button.dataset.try));
  update();
  $("scene").scrollIntoView({ block: "center" });
  play(true);
}));
$("play").addEventListener("click", () => play(!playing));
$("restart").addEventListener("click", () => seek(0));
$("stepOnce").addEventListener("click", () => {
  play(false);
  seek(rowAt(time).t + ADLab.CONTROL_DT);
});
$("timeline").addEventListener("input", (event) => {
  play(false);
  seek(Number(event.target.value));
});

const errorTime = (event) => {
  const { box } = errorPlot;
  return ADLab.clip((event.offsetX - box.left) / (box.right - box.left), 0, 1) * log[log.length - 1].t;
};
$("error").addEventListener("pointermove", (event) => { hover = errorTime(event); drawError(); });
$("error").addEventListener("pointerleave", () => { hover = null; drawError(); });
$("error").addEventListener("click", (event) => { play(false); seek(errorTime(event)); });

function dragMap(event) {
  const { box } = mapPlot;
  const v = ((event.offsetX - box.left) / (box.right - box.left)) * 21;
  const d = ((box.bottom - event.offsetY) / (box.bottom - box.top)) * 20;
  setting.speed = ADLab.clip(Math.round(v * 2) / 2, 3, 20);
  setting.lookahead = ADLab.clip(Math.round(d * 10) / 10, 0.5, 20);
  update({ keepTime: true });
}
$("map").addEventListener("pointerdown", (event) => { $("map").setPointerCapture(event.pointerId); dragMap(event); });
$("map").addEventListener("pointermove", (event) => { if (event.buttons) dragMap(event); });

new ResizeObserver(() => { drawMap(); drawFrame(); }).observe($("scene"));
update();
if (!window.matchMedia("(prefers-reduced-motion: reduce)").matches) play(true);
