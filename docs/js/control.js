// JavaScript port of 02_control/ (PID, Stanley, LQR, MPC). Needs linalg.js and adlab.js.
"use strict";

const Control = ((LA, ADLab) => {
  const DT = ADLab.CONTROL_DT;

  function errors(path, state, nearest) {
    const dx = state.x - path.x[nearest];
    const dy = state.y - path.y[nearest];
    return {
      lateral: -Math.sin(path.yaw[nearest]) * dx + Math.cos(path.yaw[nearest]) * dy,
      heading: ADLab.wrapAngle(state.yaw - path.yaw[nearest]),
    };
  }

  function errorModel(v, params) {
    const M = LA.zeros(5, 5);
    M[0][1] = v;
    M[1][2] = v / params.wheelbase;
    M[2][2] = -1 / params.steerLag;
    M[2][3] = 1 / params.steerLag;
    M[1][4] = -v;
    const D = LA.expm(LA.scale(M, DT));
    const part = (from, to) => D.slice(0, 3).map((row) => row.slice(from, to));
    return { a: part(0, 3), b: part(3, 4), d: part(4, 5) };
  }

  function pid(kp, ki, kd) {
    let integral = 0;
    return (state, path, nearest) => {
      const e = errors(path, state, nearest);
      integral += e.lateral * DT;
      const parts = [kp * e.lateral, ki * integral, kd * state.v * Math.sin(e.heading)];
      return { steerCmd: -(parts[0] + parts[1] + parts[2]), parts };
    };
  }

  function stanley(wheelbase, gain) {
    return (state, path) => {
      const front = { ...state, x: state.x + wheelbase * Math.cos(state.yaw), y: state.y + wheelbase * Math.sin(state.yaw) };
      const e = errors(path, front, ADLab.nearestIndex(path, front));
      return { steerCmd: -e.heading - Math.atan2(gain * e.lateral, state.v), front, frontError: e.lateral, frontHeading: e.heading };
    };
  }

  function lqrGain(params, v, qLateral, qHeading, r) {
    const { a, b } = errorModel(v, params);
    const P = LA.dare(a, b, LA.diag([qLateral, qHeading, 0]), [[r]]);
    const bp = LA.mul(LA.T(b), P);
    return { P, gain: LA.mul(bp, a)[0].map((value) => value / (r + LA.mul(bp, b)[0][0])) };
  }

  function lqr(params, v, qLateral, r, qHeading = 1, useFeedforward = true) {
    const { gain } = lqrGain(params, v, qLateral, qHeading, r);
    return (state, path, nearest) => {
      const e = errors(path, state, nearest);
      const feedforward = useFeedforward ? Math.atan(params.wheelbase * path.curvature[nearest]) : 0;
      const x = [e.lateral, e.heading, state.steer - feedforward];
      return { steerCmd: feedforward - LA.dot(gain, x), feedforward, parts: gain.map((k, i) => k * x[i]) };
    };
  }

  function mpc(params, v, qLateral, r, qHeading = 1, n = 30) {
    const { a, b, d } = errorModel(v, params);
    const powers = [LA.eye(3)];
    for (let k = 1; k <= n; k += 1) powers.push(LA.mul(a, powers[k - 1]));
    const fromInput = LA.zeros(3 * n, n);
    const fromCurvature = LA.zeros(3 * n, n);
    for (let row = 0; row < n; row += 1) {
      for (let col = 0; col <= row; col += 1) {
        const u = LA.mul(powers[row - col], b);
        const w = LA.mul(powers[row - col], d);
        for (let i = 0; i < 3; i += 1) [fromInput[3 * row + i][col], fromCurvature[3 * row + i][col]] = [u[i][0], w[i][0]];
      }
    }
    const weight = [qLateral, qHeading, 0];
    const weighted = LA.T(fromInput).map((row) => row.map((value, j) => value * weight[j % 3]));
    const hessian = LA.add(LA.mul(weighted, fromInput), LA.eye(n, r));
    const inverse = LA.inv(hessian);
    const decay = Array.from({ length: n }, (_, k) => a[2][2] ** k);
    const lead = LA.eye(n).map((row, k) => (k ? row.map((value, j) => value - fromInput[3 * k - 1][j]) : row));
    const rows = [...LA.eye(n), ...lead];
    const columns = LA.T(rows);
    const gram = LA.mul(columns, rows);
    const factors = new Map();
    const factor = (rho) => {
      if (!factors.has(rho)) factors.set(rho, LA.inv(LA.add(LA.add(hessian, LA.eye(n, 1e-6)), gram, rho)));
      return (rhs) => LA.mv(factors.get(rho), rhs);
    };
    const maxLead = params.maxSteerRate * params.steerLag;
    let warm = {};

    return (state, path, nearest) => {
      const e = errors(path, state, nearest);
      const s = path.s[nearest];
      const curvature = Array.from({ length: n }, (_, k) => ADLab.interp(s + v * DT * (k + 0.5), path.s, path.curvature));
      const x = [e.lateral, e.heading, state.steer];
      const bend = LA.mv(fromCurvature, curvature);
      const drift = bend.map((value, i) => value + LA.dot(powers[Math.floor(i / 3) + 1][i % 3], x));
      const q = LA.mv(weighted, drift).map((value, k) => value - r * Math.atan(params.wheelbase * curvature[k]));
      const upper = [...decay.map(() => params.maxSteer), ...decay.map((value) => value * state.steer + maxLead)];
      const lower = [...decay.map(() => -params.maxSteer), ...decay.map((value) => value * state.steer - maxLead)];
      let plan = LA.mv(inverse, q).map((value) => -value);
      const limited = LA.mv(rows, plan).some((value, i) => value > upper[i] || value < lower[i]);
      if (limited) {
        warm = LA.admm({ q, A: (z) => LA.mv(rows, z), At: (y) => LA.mv(columns, y), H: (z) => LA.mv(hessian, z), factor,
          l: lower, u: upper, x: warm.x, y: warm.y, rho: r });
        plan = warm.x;
      }
      const ahead = LA.mv(fromInput, plan).map((value, i) => value + drift[i]);
      return { steerCmd: plan[0], plan: Array.from({ length: n }, (_, k) => ({ lateral: ahead[3 * k], s: s + v * DT * (k + 1) })), limited };
    };
  }

  /** Jury test for steer_cmd = -gain @ [lateral error, heading error, steer] with the lag and the control period. */
  function stable(gain, v, params) {
    const { a, b } = errorModel(v, params);
    const M = a.map((row, i) => row.map((value, j) => value - b[i][0] * gain[j]));
    const minor = (i, j) => M[i][i] * M[j][j] - M[i][j] * M[j][i];
    const c2 = -(M[0][0] + M[1][1] + M[2][2]);
    const c1 = minor(0, 1) + minor(0, 2) + minor(1, 2);
    const c0 = -(M[0][0] * minor(1, 2) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]));
    return Math.abs(c0) < 1 && 1 + c2 + c1 + c0 > 0 && 1 - c2 + c1 - c0 > 0 && 1 - c0 * c0 > Math.abs(c0 * c2 - c1);
  }

  /** Value between good and bad at which holds() changes. */
  function boundary(holds, good, bad) {
    for (let k = 0; k < 40; k += 1) {
      const middle = (good + bad) / 2;
      if (holds(middle)) good = middle;
      else bad = middle;
    }
    return good;
  }

  return { stable, boundary, errors, errorModel, pid, stanley, lqrGain, lqr, mpc };
})(typeof LA === "undefined" ? require("./linalg.js") : LA, typeof ADLab === "undefined" ? require("./adlab.js") : ADLab);

if (typeof module !== "undefined") module.exports = Control;
