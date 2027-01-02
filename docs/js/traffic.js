// JavaScript port of 02_control/07_safety_filter, 03_planning/07_speed_planning and 06_prediction/. Needs linalg.js.
"use strict";

const Traffic = ((LA) => {
  const clip = (value, low, high) => Math.min(Math.max(value, low), high);
  const range = (count, f = (i) => i) => Array.from({ length: count }, (_, i) => f(i));

  // ---- safety filter -------------------------------------------------------------

  const LIMITS = { accel: 2, brake: 5, leadBrake: 8 };

  function rssDistance(v, vLead, delay, m = LIMITS) {
    const fastest = v + m.accel * delay;
    return v * delay + (m.accel * delay ** 2) / 2 + fastest ** 2 / (2 * m.brake) - vLead ** 2 / (2 * m.leadBrake);
  }
  const headwayBarrier = (headway) => (gap, v, vLead) => [gap - headway * v, vLead - v, headway];
  const rssBarrier = (delay, m = LIMITS) => (gap, v, vLead) => [gap - rssDistance(v, vLead, delay, m), -v, delay + (v + m.accel * delay) / m.brake];

  function safeCommand(wanted, [h, rate, weight], alpha, m = LIMITS) {
    return clip(Math.min(wanted, (alpha * h + rate) / Math.max(weight, 0.05)), -m.brake, m.accel);
  }

  /** Follow a car or approach a wall. Commands act after the delay; lead(t, v) gives the acceleration of the car ahead. */
  function follow({ gap, v, barrier, alpha, wanted, vLead = 0, lead = () => 0, delay = 0, seconds = 20, dt = 0.01 }) {
    const waiting = new Array(Math.round(delay / dt)).fill(null);
    const rows = [];
    for (let k = 0; k < Math.round(seconds / dt); k += 1) {
      const wish = wanted(v);
      const state = barrier && barrier(gap, v, vLead);
      waiting.push(barrier ? safeCommand(wish, state, alpha) : wish);
      const command = waiting.shift();
      const accel = command === null ? wish : command;
      rows.push({ t: k * dt, gap, v, accel, h: barrier ? state[0] : NaN, vLead, wish });
      const nextV = Math.max(v + accel * dt, 0);
      const nextLead = Math.max(vLead + lead(k * dt, vLead) * dt, 0);
      gap += ((vLead + nextLead - v - nextV) / 2) * dt;
      [v, vLead] = [nextV, nextLead];
    }
    return rows;
  }

  // ---- speed planning on the ST graph ----------------------------------------------

  const [HORIZON, KNOT, PER_STAGE, V_MAX] = [8, 0.25, 4, 18];
  const ACCELS = range(7, (i) => i - 4);
  const TIMES = range(HORIZON / KNOT + 1, (i) => i * KNOT);
  const WEIGHTS = { speed: 1, accel: 2, jerk: 2 };
  const bounds = (b, t) => {
    const move = (b.speed || 0) * (t - b.start);
    return [b.low + move, b.high + move, t >= b.start - 1e-9 && t <= b.end + 1e-9];
  };

  function rollOut(accels, vStart) {
    const [s, v] = [[0], [vStart]];
    accels.forEach((a, k) => {
      v.push(v[k] + KNOT * a);
      s.push(s[k] + (KNOT * (v[k] + v[k + 1])) / 2);
    });
    return { s, v };
  }

  const sidesOf = (s, blocked) => blocked.map((b) => (TIMES.some((t, k) => {
    const [low, high, active] = bounds(b, t);
    return active && s[k] > (low + high) / 2;
  }) ? 1 : -1));

  /** Exact dynamic programming over time, distance and speed on a lattice that never rounds a state. */
  function search(blocked, vStart, vWanted, weights = WEIGHTS, vMax = V_MAX) {
    const stages = HORIZON;
    const first = -Math.floor(vStart);
    const speeds = range(Math.floor(vMax - vStart) + 1 - first, (i) => vStart + first + i);
    const zero = -2 * first * stages;
    const cells = zero + 2 * (speeds.length - 1 + first) * stages + 1;
    const n = speeds.length;
    let cost = new Float64Array(cells * n).fill(Infinity);
    cost[zero * n - first] = 0;
    const parents = [];
    for (let k = 0; k < stages; k += 1) {
      const next = new Float64Array(cells * n).fill(Infinity);
      const parent = new Int8Array(cells * n).fill(-1);
      const walls = range(PER_STAGE, (i) => blocked.map((b) => bounds(b, k + (i + 1) * KNOT)).filter((w) => w[2]));
      ACCELS.forEach((accel, i) => {
        for (let j = 0; j < n; j += 1) {
          const to = j + accel;
          if (to < 0 || to >= n) continue;
          const v = speeds[j];
          let step = weights.accel * PER_STAGE * accel * accel;
          for (let q = 1; q <= PER_STAGE; q += 1) step += weights.speed * (v + accel * (q * KNOT - KNOT / 2) - vWanted) ** 2;
          step *= KNOT;
          const shift = 2 * (j + first) + accel;
          for (let c = Math.max(0, -shift); c < Math.min(cells, cells - shift); c += 1) {
            const before = cost[c * n + j];
            if (before === Infinity) continue;
            const target = (c + shift) * n + to;
            if (before + step >= next[target] - 1e-9) continue;
            const s = k * vStart + 0.5 * (c - zero);
            const hit = walls.some((list, q) => {
              const t = (q + 1) * KNOT;
              const at = s + v * t + (accel * t * t) / 2;
              return list.some(([low, high]) => at > low + 1e-9 && at < high - 1e-9);
            });
            if (hit) continue;
            next[target] = before + step;
            parent[target] = i;
          }
        }
      });
      parents.push(parent);
      cost = next;
    }
    let best = 0;
    cost.forEach((value, i) => { if (value < cost[best]) best = i; });
    if (cost[best] === Infinity) return null;
    let [cell, j] = [Math.floor(best / n), best % n];
    const stagesBack = [];
    for (const parent of [...parents].reverse()) {
      const accel = ACCELS[parent[cell * n + j]];
      stagesBack.push(accel);
      j -= accel;
      cell -= 2 * (j + first) + accel;
    }
    const accels = stagesBack.reverse().flatMap((a) => new Array(PER_STAGE).fill(a));
    return { accels, sides: sidesOf(rollOut(accels, vStart).s, blocked), cost: cost[best] };
  }

  function corridor(blocked, sides) {
    const [lower, upper] = [TIMES.map(() => 0), TIMES.map(() => 1000)];
    blocked.forEach((b, i) => TIMES.forEach((t, k) => {
      const [low, high, active] = bounds(b, t);
      if (active && sides[i] < 0) upper[k] = Math.min(upper[k], low);
      if (active && sides[i] > 0) lower[k] = Math.max(lower[k], high);
    }));
    return { lower, upper };
  }

  const smoother = (() => {
    const n = TIMES.length - 1;
    const toSpeed = range(n, (i) => range(n, (j) => (j <= i ? KNOT : 0)));
    const toMiddle = toSpeed.map((row, i) => row.map((v, j) => v - (i === j ? KNOT / 2 : 0)));
    const toDistance = LA.mul(toSpeed, toMiddle);
    const jumps = range(n, (i) => range(n, (j) => (i === j ? 1 : j === i - 1 ? -1 : 0) / KNOT));
    const rows = [...toDistance, ...toSpeed, ...LA.eye(n)];
    const gram = LA.mul(LA.T(rows), rows);
    /** rows * x and columns * y as running sums, which is far quicker than the matrices. */
    const A = (x) => {
      const out = new Array(3 * n);
      let [speed, distance] = [0, 0];
      for (let i = 0; i < n; i += 1) {
        speed += KNOT * x[i];
        distance += KNOT * (speed - (KNOT / 2) * x[i]);
        [out[i], out[n + i], out[2 * n + i]] = [distance, speed, x[i]];
      }
      return out;
    };
    const At = (y) => {
      const out = new Array(n);
      let [later, speed] = [0, 0];
      for (let i = n - 1; i >= 0; i -= 1) {
        later += KNOT * y[i];
        speed += KNOT * (later + y[n + i]);
        out[i] = speed - (KNOT / 2) * later + y[2 * n + i];
      }
      return out;
    };
    return { n, toMiddle, jumps, gram, A, At, cache: new Map() };
  })();

  const quick = (M) => {
    const [n, flat] = [M.length, Float64Array.from(M.flat())];
    return (x) => {
      const out = new Array(n);
      for (let i = 0, k = 0; i < n; i += 1) {
        let sum = 0;
        for (let j = 0; j < n; j += 1, k += 1) sum += flat[k] * x[j];
        out[i] = sum;
      }
      return out;
    };
  };

  /** Cost matrix for these weights, with a solver for every step size ADMM has asked for. */
  function smoothingCost(weights) {
    const { n, toMiddle, jumps, gram, cache } = smoother;
    const key = `${weights.speed} ${weights.accel} ${weights.jerk}`;
    if (!cache.has(key)) {
      const H = LA.scale(LA.add(LA.add(LA.scale(LA.mul(LA.T(toMiddle), toMiddle), weights.speed), LA.eye(n), weights.accel), LA.mul(LA.T(jumps), jumps), weights.jerk), 2 * KNOT);
      const solvers = new Map();
      const factor = (rho) => {
        if (!solvers.has(rho)) solvers.set(rho, quick(LA.inv(LA.add(LA.add(H, LA.eye(n, 1e-6)), gram, rho))));
        return solvers.get(rho);
      };
      if (cache.size > 20) cache.clear();
      cache.set(key, { H: quick(H), factor });
    }
    return cache.get(key);
  }

  /** QP over piecewise constant accelerations inside the corridor. */
  function smooth({ lower, upper }, vStart, vWanted, { weights = WEIGHTS, accelStart = 0, eps = 1e-7, vMax = V_MAX, limit = 6000 } = {}) {
    if (lower.some((v, i) => v > upper[i])) return null;
    const { n, toMiddle, A, At } = smoother;
    const { H, factor } = smoothingCost(weights);
    const gapV = vStart - vWanted;
    const q = range(n, (j) => 2 * KNOT * (weights.speed * gapV * toMiddle.reduce((sum, row) => sum + row[j], 0) - (j ? 0 : (weights.jerk * accelStart) / KNOT ** 2)));
    const constant = KNOT * (weights.speed * n * gapV ** 2 + weights.jerk * (accelStart / KNOT) ** 2);
    const travelled = TIMES.slice(1).map((t) => vStart * t);
    const l = [...travelled.map((s, k) => lower[k + 1] - s), ...range(n, () => -vStart), ...range(n, () => ACCELS[0])];
    const u = [...travelled.map((s, k) => upper[k + 1] - s), ...range(n, () => vMax - vStart), ...range(n, () => ACCELS[6])];
    const result = LA.admm({ q, l, u, eps, limit, H, A, At, factor });
    return result.solved ? { accels: result.x, cost: LA.dot(result.x, H(result.x)) / 2 + LA.dot(q, result.x) + constant } : null;
  }

  // ---- IMM ---------------------------------------------------------------------------

  function turning(rate, dt) {
    const [c, s] = [Math.cos(rate * dt), Math.sin(rate * dt)];
    const [along, across] = Math.abs(rate) < 1e-9 ? [dt, 0] : [s / rate, (1 - c) / rate];
    return [[1, 0, along, -across], [0, 1, across, along], [0, 0, c, -s], [0, 0, s, c]];
  }

  class IMM {
    constructor(x, P, rates, accelStd, dt, noise, change) {
      const n = rates.length;
      const G = [[(dt * dt) / 2, 0], [0, (dt * dt) / 2], [dt, 0], [0, dt]];
      Object.assign(this, { rates, r: noise ** 2, F: rates.map((rate) => turning(rate, dt)), Q: LA.scale(LA.mul(G, LA.T(G)), accelStd ** 2) });
      this.stay = range(n, (i) => range(n, (j) => (i === j ? 1 - (n > 1 ? change : 0) : change / (n - 1))));
      this.x = rates.map(() => [...x]);
      this.P = rates.map(() => P.map((row) => [...row]));
      this.weights = rates.map(() => 1 / n);
    }

    blend(w) {
      const mean = range(4, (k) => LA.dot(w, this.x.map((x) => x[k])));
      const cov = LA.zeros(4, 4);
      w.forEach((weight, i) => {
        const d = this.x[i].map((v, k) => v - mean[k]);
        for (let a = 0; a < 4; a += 1) for (let b = 0; b < 4; b += 1) cov[a][b] += weight * (this.P[i][a][b] + d[a] * d[b]);
      });
      return [mean, cov];
    }

    step(z) {
      const n = this.rates.length;
      const expected = range(n, (j) => LA.dot(this.weights, this.stay.map((row) => row[j])));
      const mixed = range(n, (j) => this.blend(this.weights.map((w, i) => (w * this.stay[i][j]) / expected[j])));
      const logs = mixed.map(([mean, cov], j) => {
        const x = LA.mv(this.F[j], mean);
        const P = LA.add(LA.mul(this.F[j], cov, LA.T(this.F[j])), this.Q);
        const S = [[P[0][0] + this.r, P[0][1]], [P[1][0], P[1][1] + this.r]];
        const K = LA.mul(P.map((row) => row.slice(0, 2)), LA.inv(S));
        const gap = [z[0] - x[0], z[1] - x[1]];
        const left = LA.eye(4).map((row, a) => row.map((v, b) => v - (b < 2 ? K[a][b] : 0)));
        this.x[j] = x.map((v, a) => v + K[a][0] * gap[0] + K[a][1] * gap[1]);
        this.P[j] = LA.add(LA.mul(left, P, LA.T(left)), LA.mul(K, LA.T(K)), this.r);
        return -0.5 * (LA.dot(gap, LA.solveVec(S, gap)) + Math.log(S[0][0] * S[1][1] - S[0][1] * S[1][0]));
      });
      const top = Math.max(...logs);
      const weights = logs.map((value, j) => expected[j] * Math.exp(value - top));
      const total = weights.reduce((a, b) => a + b, 0);
      this.weights = weights.map((w) => w / total);
      return this.blend(this.weights);
    }

    forecast(seconds) {
      const ends = this.rates.map((rate, j) => LA.mv(turning(rate, seconds), this.x[j]));
      return [0, 1].map((k) => LA.dot(this.weights, ends.map((x) => x[k])));
    }
  }

  // ---- IDM and MOBIL --------------------------------------------------------------------

  const DRIVER = { wanted: 30, headway: 1.2, accel: 1, brake: 1.5, minGap: 2 };
  const CAR_LENGTH = 4.5;

  function idm(v, gap, vLead, p = DRIVER) {
    const wish = p.minGap + Math.max(0, v * p.headway + (v * (v - vLead)) / (2 * Math.sqrt(p.accel * p.brake)));
    return p.accel * (1 - (v / p.wanted) ** 4 - (wish / gap) ** 2);
  }
  const equilibriumGap = (v, p = DRIVER) => (p.minGap + v * p.headway) / Math.sqrt(1 - (v / p.wanted) ** 4);

  function sensitivities(v, p = DRIVER) {
    const gap = equilibriumGap(v, p);
    const wish = p.minGap + v * p.headway;
    return { toGap: (2 * p.accel * wish ** 2) / gap ** 3, toClosing: (-p.accel * wish * v) / (Math.sqrt(p.accel * p.brake) * gap ** 2),
      toSpeed: (-4 * p.accel * v ** 3) / p.wanted ** 4 - (2 * p.accel * wish * p.headway) / gap ** 2 };
  }
  function waveGain(v, omega, p = DRIVER) {
    const { toGap, toSpeed, toClosing } = sensitivities(v, p);
    return Math.sqrt((toGap ** 2 + (toClosing * omega) ** 2) / ((toGap - omega ** 2) ** 2 + ((toSpeed + toClosing) * omega) ** 2));
  }
  function criticalAccel(v, p = DRIVER) {
    let [low, high] = [0.01, 20];
    for (let k = 0; k < 50; k += 1) {
      const middle = (low + high) / 2;
      const { toGap, toSpeed, toClosing } = sensitivities(v, { ...p, accel: middle });
      if (toSpeed ** 2 + 2 * toSpeed * toClosing - 2 * toGap > 0) high = middle;
      else low = middle;
    }
    return high;
  }
  function equilibriumSpeed(gap, p = DRIVER) {
    let [low, high] = [0, p.wanted * 0.999];
    for (let k = 0; k < 60; k += 1) {
      const middle = (low + high) / 2;
      if (equilibriumGap(middle, p) < gap) low = middle;
      else high = middle;
    }
    return low;
  }

  /** One lane closed to a ring. Returns positions and speeds at every step. */
  function ring(cars, length, seconds, p = DRIVER, nudge = 1, dt = 0.05) {
    const mod = (x) => x - length * Math.floor(x / length);
    const steady = equilibriumSpeed(length / cars - CAR_LENGTH, p);
    let x = range(cars, (i) => (i * length) / cars + (i ? 0 : nudge));
    let v = range(cars, () => steady);
    const rows = [];
    for (let k = 0; k < Math.round(seconds / dt); k += 1) {
      const next = v.map((now, i) => {
        const j = (i + 1) % cars;
        return Math.max(now + idm(now, mod(x[j] - x[i]) - CAR_LENGTH, v[j], p) * dt, 0);
      });
      x = x.map((at, i) => at + ((v[i] + next[i]) / 2) * dt);
      v = next;
      rows.push({ x, v });
    }
    return { rows, steady };
  }

  /** Two lanes closed to a ring; MOBIL decides the lane changes. */
  class RingRoad {
    constructor(length, x, lane, v, wanted, { politeness = 0.2, threshold = 0.2, safeBrake = 3 } = {}, driver = DRIVER) {
      Object.assign(this, { length, x: [...x], lane: [...lane], v: [...v], rule: { politeness, threshold, safeBrake }, changes: 0, forced: [] });
      this.drivers = wanted.map((speed) => ({ ...driver, wanted: speed }));
      this.resting = x.map(() => 0);
    }

    mod(x) { return x - this.length * Math.floor(x / this.length); }

    accel(i, lead) {
      if (i === null) return 0;
      if (lead === null || lead === i) return idm(this.v[i], 1e6, this.v[i], this.drivers[i]);
      return idm(this.v[i], Math.max(this.mod(this.x[lead] - this.x[i]) - CAR_LENGTH, 0.1), this.v[lead], this.drivers[i]);
    }

    neighbours(i, lane) {
      let [lead, follower, near, far] = [null, null, Infinity, -Infinity];
      this.x.forEach((x, j) => {
        if (j === i || this.lane[j] !== lane) return;
        const ahead = this.mod(x - this.x[i]);
        if (ahead < near) [lead, near] = [j, ahead];
        if (ahead > far) [follower, far] = [j, ahead];
      });
      return [lead, follower];
    }

    wantsToChange(i) {
      const [lead, follower] = this.neighbours(i, this.lane[i]);
      const [newLead, newFollower] = this.neighbours(i, 1 - this.lane[i]);
      if (newLead !== null && (this.mod(this.x[newLead] - this.x[i]) < CAR_LENGTH + 0.5 || this.mod(this.x[i] - this.x[newFollower]) < CAR_LENGTH + 0.5)) return [false, 0];
      const pushed = this.accel(newFollower, i);
      if (pushed < -this.rule.safeBrake) return [false, pushed];
      const gain = this.accel(i, newLead) - this.accel(i, lead);
      const others = pushed - this.accel(newFollower, newLead) + this.accel(follower, lead) - this.accel(follower, i);
      return [gain + this.rule.politeness * others > this.rule.threshold, pushed];
    }

    step(dt, rest = 3) {
      const accel = this.x.map((_, i) => this.accel(i, this.neighbours(i, this.lane[i])[0]));
      const v = this.v.map((now, i) => Math.max(now + accel[i] * dt, 0));
      this.x = this.x.map((x, i) => this.mod(x + ((this.v[i] + v[i]) / 2) * dt));
      this.v = v;
      this.resting = this.resting.map((t) => Math.max(t - dt, 0));
      const ready = this.resting.map((t) => t === 0);
      ready.forEach((able, i) => {
        if (!able) return;
        const [change, pushed] = this.wantsToChange(i);
        if (!change) return;
        this.lane[i] = 1 - this.lane[i];
        this.resting[i] = rest;
        this.changes += 1;
        this.forced.push(-pushed);
      });
      return accel;
    }
  }

  return { LIMITS, rssDistance, headwayBarrier, rssBarrier, safeCommand, follow, KNOT, TIMES, V_MAX, bounds, rollOut, search, corridor, smooth,
    turning, IMM, DRIVER, CAR_LENGTH, idm, equilibriumGap, equilibriumSpeed, sensitivities, waveGain, criticalAccel, ring, RingRoad };
})(typeof LA === "undefined" ? require("./linalg.js") : LA);

if (typeof module !== "undefined") module.exports = Traffic;
