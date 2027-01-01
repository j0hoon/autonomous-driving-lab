// JavaScript port of adlab/ and the controllers. tests/test_viewer.py checks it against the Python code.
"use strict";

const ADLab = (() => {
  const CONTROL_DT = 0.05;
  const PHYSICS_STEPS = 10;
  const PARAMS = { wheelbase: 2.7, steerLag: 0.2, maxSteer: (35 * Math.PI) / 180, maxSteerRate: (60 * Math.PI) / 180 };

  const clip = (value, low, high) => Math.min(Math.max(value, low), high);
  const wrapAngle = (angle) => {
    const turn = 2 * Math.PI;
    return ((((angle + Math.PI) % turn) + turn) % turn) - Math.PI;
  };

  // ---- paths ---------------------------------------------------------------

  function interpolate(at, xs, ys) {
    let j = 0;
    return at.map((x) => {
      while (j < xs.length - 2 && xs[j + 1] <= x) j += 1;
      return ys[j] + ((ys[j + 1] - ys[j]) / (xs[j + 1] - xs[j])) * (x - xs[j]);
    });
  }

  /** Value at one point, held constant beyond the ends like np.interp. */
  function interp(x, xs, ys) {
    if (x <= xs[0]) return ys[0];
    if (x >= xs[xs.length - 1]) return ys[ys.length - 1];
    let [low, high] = [0, xs.length - 1];
    while (high - low > 1) {
      const middle = (low + high) >> 1;
      if (xs[middle] <= x) low = middle;
      else high = middle;
    }
    return ys[low] + ((ys[high] - ys[low]) / (xs[high] - xs[low])) * (x - xs[low]);
  }

  function gradient(values, s) {
    const n = values.length;
    return values.map((_, i) => {
      if (i === 0) return (values[1] - values[0]) / (s[1] - s[0]);
      if (i === n - 1) return (values[n - 1] - values[n - 2]) / (s[n - 1] - s[n - 2]);
      const before = s[i] - s[i - 1];
      const after = s[i + 1] - s[i];
      return (before * before * values[i + 1] + (after * after - before * before) * values[i]
        - after * after * values[i - 1]) / (before * after * (before + after));
    });
  }

  function makePath(rawX, rawY, spacing = 0.1) {
    const along = [0];
    for (let i = 1; i < rawX.length; i += 1) {
      along.push(along[i - 1] + Math.hypot(rawX[i] - rawX[i - 1], rawY[i] - rawY[i - 1]));
    }
    const count = Math.ceil(along[along.length - 1] / spacing);
    const s = Array.from({ length: count }, (_, i) => i * spacing);
    const x = interpolate(s, along, rawX);
    const y = interpolate(s, along, rawY);
    const dx = gradient(x, s);
    const yaw = gradient(y, s).map((dy, i) => Math.atan2(dy, dx[i]));
    for (let i = 1; i < yaw.length; i += 1) yaw[i] = yaw[i - 1] + wrapAngle(yaw[i] - yaw[i - 1]);
    return { x, y, yaw, s, curvature: gradient(yaw, s) };
  }

  const grid = (length, count) => Array.from({ length: count }, (_, i) => (length * i) / (count - 1));

  const paths = {
    straight() {
      const x = grid(200, 2001);
      return makePath(x, x.map(() => 0));
    },
    lane_change() {
      const x = grid(160, 4001);
      return makePath(x, x.map((value) => {
        const t = clip((value - 40) / 40, 0, 1);
        return 3.5 * (10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5);
      }));
    },
    s_curve() {
      const x = grid(200, 4001);
      return makePath(x, x.map((value) => (6 * (1 - Math.cos((2 * Math.PI * value) / 100))) / 2));
    },
    arc() {
      const angle = grid(3, 3001);
      const x = [...Array.from({ length: 800 }, (_, i) => (40 * i) / 800), ...angle.map((a) => 40 + 50 * Math.sin(a))];
      return makePath(x, [...new Array(800).fill(0), ...angle.map((a) => 50 * (1 - Math.cos(a)))]);
    },
  };

  function nearestIndex(path, state) {
    let best = 0;
    let bestDistance = Infinity;
    for (let i = 0; i < path.x.length; i += 1) {
      const distance = Math.hypot(path.x[i] - state.x, path.y[i] - state.y);
      if (distance < bestDistance) [best, bestDistance] = [i, distance];
    }
    return best;
  }

  // ---- vehicle -------------------------------------------------------------

  function step(state, steerCmd, params, dt) {
    const command = clip(steerCmd, -params.maxSteer, params.maxSteer);
    const rate = clip((command - state.steer) / params.steerLag, -params.maxSteerRate, params.maxSteerRate);
    const steer = state.steer + rate * dt;
    const yaw = state.yaw + (state.v / params.wheelbase) * Math.tan((state.steer + steer) / 2) * dt;
    const meanYaw = (state.yaw + yaw) / 2;
    return {
      x: state.x + state.v * Math.cos(meanYaw) * dt,
      y: state.y + state.v * Math.sin(meanYaw) * dt,
      yaw: wrapAngle(yaw),
      v: state.v,
      steer,
    };
  }

  // ---- controllers ---------------------------------------------------------

  function purePursuit(wheelbase, lookahead) {
    return (state, path, nearest) => {
      let i = nearest;
      const distance = (j) => Math.hypot(path.x[j] - state.x, path.y[j] - state.y);
      while (i < path.x.length - 1 && distance(i) < lookahead) i += 1;
      const goal = { x: path.x[i], y: path.y[i] };
      const alpha = Math.atan2(goal.y - state.y, goal.x - state.x) - state.yaw;
      const curvature = (2 * Math.sin(alpha)) / distance(i);
      return { steerCmd: Math.atan(wheelbase * curvature), goal, alpha: wrapAngle(alpha), curvature };
    };
  }

  /** Critical lookahead / speed for a steering lag plus a pure delay of half a control period. */
  function criticalLookaheadTime(lag, delay = CONTROL_DT / 2) {
    const time = (w) => Math.tan(Math.atan(w * lag) + w * delay) / w;
    const gain = (w) => (2 * Math.hypot(w / time(w), 1 / time(w) ** 2)) / (w * w * Math.hypot(1, w * lag));
    let [low, high] = [1e-3, 1e-3];
    while (Math.atan(high * lag) + high * delay < Math.PI / 2 - 1e-6 && gain(high) > 1) high *= 1.05;
    for (let i = 0; i < 60; i += 1) {
      const middle = (low + high) / 2;
      if (gain(middle) > 1) low = middle;
      else high = middle;
    }
    return time(low);
  }

  // ---- simulation ----------------------------------------------------------

  function simulate(controller, path, initial, params = PARAMS, endMargin = 20, maxTime = 60) {
    let state = { x: 0, y: 0, yaw: 0, v: 0, steer: 0, ...initial };
    const log = [];
    const last = path.s[path.s.length - 1] - endMargin;
    for (let k = 0; k < Math.trunc(maxTime / CONTROL_DT + 1e-9); k += 1) {
      const i = nearestIndex(path, state);
      if (path.s[i] > last) break;
      const control = controller(state, path, i);
      const dx = state.x - path.x[i];
      const dy = state.y - path.y[i];
      log.push({
        t: k * CONTROL_DT, ...state, ...control,
        lateral: -Math.sin(path.yaw[i]) * dx + Math.cos(path.yaw[i]) * dy,
        heading: wrapAngle(state.yaw - path.yaw[i]),
      });
      for (let j = 0; j < PHYSICS_STEPS; j += 1) state = step(state, control.steerCmd, params, CONTROL_DT / PHYSICS_STEPS);
    }
    return log;
  }

  function metrics(log) {
    const rms = (values) => Math.sqrt(values.reduce((sum, value) => sum + value * value, 0) / values.length);
    return {
      lateralRms: rms(log.map((row) => row.lateral)),
      lateralMax: Math.max(...log.map((row) => Math.abs(row.lateral))),
      steerRateRms: rms(log.slice(1).map((row, i) => (row.steer - log[i].steer) / CONTROL_DT)),
    };
  }

  return { CONTROL_DT, PARAMS, paths, makePath, step, interp, nearestIndex, wrapAngle, purePursuit, criticalLookaheadTime, simulate, metrics, clip };
})();

if (typeof module !== "undefined") module.exports = ADLab;
