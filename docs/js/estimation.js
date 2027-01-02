// JavaScript port of 04_estimation/. Needs linalg.js.
"use strict";

const Estimation = ((LA) => {
  const wrap = (a) => a - 2 * Math.PI * Math.floor((a + Math.PI) / (2 * Math.PI));
  const symmetric = (P) => LA.scale(LA.add(P, LA.T(P)), 0.5);
  const quadratic = (P, e) => LA.dot(e, LA.solveVec(P, e));

  // ---- Kalman filter -----------------------------------------------------------

  const kalman = {
    model(dt, accelStd) {
      const G = [[(dt * dt) / 2], [dt]];
      return { F: [[1, dt], [0, 1]], Q: LA.scale(LA.mul(G, LA.T(G)), accelStd ** 2) };
    },
    predict: (x, P, F, Q) => [LA.mv(F, x), LA.add(LA.mul(F, P, LA.T(F)), Q)],
    /** Position measurement with variance r. */
    update(x, P, z, r) {
      const s = P[0][0] + r;
      const K = [P[0][0] / s, P[1][0] / s];
      const M = [[1 - K[0], 0], [-K[1], 1]];
      const noise = [[K[0] * K[0] * r, K[0] * K[1] * r], [K[0] * K[1] * r, K[1] * K[1] * r]];
      return [x.map((v, i) => v + K[i] * (z - x[0])), LA.add(LA.mul(M, P, LA.T(M)), noise), K];
    },
  };

  // ---- EKF and UKF ---------------------------------------------------------------

  const WHEELBASE = 2.7;
  function motion(x, [v, steer], dt) {
    const turn = (v / WHEELBASE) * Math.tan(steer) * dt;
    const middle = x[2] + turn / 2;
    return [x[0] + v * dt * Math.cos(middle), x[1] + v * dt * Math.sin(middle), x[2] + turn];
  }
  const measure = (x, m) => [Math.hypot(m[0] - x[0], m[1] - x[1]), wrap(Math.atan2(m[1] - x[1], m[0] - x[0]) - x[2])];
  function inputNoise(x, [v, steer], dt, cov) {
    const B = LA.scale([[Math.cos(x[2]), 0], [Math.sin(x[2]), 0], [Math.tan(steer) / WHEELBASE, v / WHEELBASE / Math.cos(steer) ** 2]], dt);
    return LA.mul(B, cov, LA.T(B));
  }
  function correct(x, P, innovation, S, cross) {
    const K = LA.T(LA.solve(S, LA.T(cross)));
    const shift = LA.mv(K, innovation);
    return [x.map((v, i) => v + shift[i]), symmetric(LA.add(P, LA.mul(K, S, LA.T(K)), -1))];
  }
  function sigmaPoints(x, P, kappa = 0) {
    const n = x.length;
    const L = LA.cholesky(LA.scale(P, n + kappa));
    const columns = LA.T(L);
    const points = [x, ...columns.map((c) => x.map((v, i) => v + c[i])), ...columns.map((c) => x.map((v, i) => v - c[i]))];
    return { points, weights: points.map((_, i) => (i ? 0.5 : kappa) / (n + kappa)) };
  }
  const mean = (points, w) => points[0].map((_, j) => points.reduce((sum, p, i) => sum + w[i] * p[j], 0));
  const outer = (a, b, w) => a[0].map((_, i) => b[0].map((__, j) => a.reduce((sum, p, k) => sum + w[k] * p[i] * b[k][j], 0)));
  const minus = (points, m) => points.map((p) => p.map((v, i) => v - m[i]));

  const ekf = {
    predict(x, P, u, dt, cov) {
      const middle = x[2] + ((u[0] / WHEELBASE) * Math.tan(u[1]) * dt) / 2;
      const F = [[1, 0, -u[0] * dt * Math.sin(middle)], [0, 1, u[0] * dt * Math.cos(middle)], [0, 0, 1]];
      return [motion(x, u, dt), LA.add(LA.mul(F, P, LA.T(F)), inputNoise(x, u, dt, cov))];
    },
    update(x, P, z, m, R) {
      const [dx, dy] = [m[0] - x[0], m[1] - x[1]];
      const r = Math.hypot(dx, dy);
      const H = [[-dx / r, -dy / r, 0], [dy / r ** 2, -dx / r ** 2, -1]];
      const guess = measure(x, m);
      const cross = LA.mul(P, LA.T(H));
      return correct(x, P, [z[0] - guess[0], wrap(z[1] - guess[1])], LA.add(LA.mul(H, cross), R), cross);
    },
  };
  const ukf = {
    predict(x, P, u, dt, cov) {
      const { points, weights } = sigmaPoints(x, P);
      const moved = points.map((p) => motion(p, u, dt));
      const m = mean(moved, weights);
      const spread = minus(moved, m);
      return [m, LA.add(outer(spread, spread, weights), inputNoise(x, u, dt, cov))];
    },
    update(x, P, z, landmark, R) {
      const { points, weights } = sigmaPoints(x, P);
      const centre = measure(x, landmark);
      const offsets = points.map((p) => measure(p, landmark)).map((r) => [r[0] - centre[0], wrap(r[1] - centre[1])]);
      const m = mean(offsets, weights);
      const spread = minus(offsets, m);
      const innovation = [z[0] - centre[0] - m[0], wrap(z[1] - centre[1]) - m[1]];
      return correct(x, P, innovation, LA.add(outer(spread, spread, weights), R), outer(minus(points, x), spread, weights));
    },
  };

  // ---- particle filter -------------------------------------------------------------

  class ParticleFilter {
    /** rng has uniform(low, high) and normal(std). */
    constructor(count, low, high, rng) {
      this.rng = rng;
      this.particles = Array.from({ length: count }, () => low.map((v, i) => rng.uniform(v, high[i])));
      this.weights = new Array(count).fill(1 / count);
    }
    predict(distance, turn, distanceStd, turnStd) {
      const along = this.particles.map(() => distance + this.rng.normal(distanceStd));
      const turns = this.particles.map(() => turn + this.rng.normal(turnStd));
      this.particles = this.particles.map(([x, y, yaw], i) => {
        const middle = yaw + turns[i] / 2;
        return [x + along[i] * Math.cos(middle), y + along[i] * Math.sin(middle), yaw + turns[i]];
      });
    }
    update(ranges, landmarks, std, outlierRate = 0, maxRange = 100) {
      const count = this.weights.length;
      const logs = this.particles.map((p, i) => landmarks.reduce((sum, m, j) => {
        const error = (ranges[j] - Math.hypot(p[0] - m[0], p[1] - m[1])) / std;
        let hit = -0.5 * error * error - Math.log(std * Math.sqrt(2 * Math.PI));
        if (outlierRate > 0) {
          const [a, b] = [Math.log(1 - outlierRate) + hit, Math.log(outlierRate / maxRange)];
          hit = Math.max(a, b) + Math.log1p(Math.exp(-Math.abs(a - b)));
        }
        return sum + hit;
      }, Math.log(this.weights[i] + 1e-300)));
      const top = logs.reduce((m, v) => Math.max(m, v), -Infinity);
      const raw = logs.map((v) => Math.exp(v - top));
      const total = raw.reduce((sum, v) => sum + v, 0);
      this.weights = raw.map((v) => v / total);
      this.effective = 1 / this.weights.reduce((sum, v) => sum + v * v, 0);
      this.resampled = this.effective < count / 2;
      if (this.resampled) {
        const first = this.rng.uniform(0, 1);
        const old = this.particles;
        let [i, sum] = [0, this.weights[0]];
        this.particles = old.map((_, k) => {
          while (sum < (first + k) / count && i < count - 1) sum += this.weights[i += 1];
          return old[i].slice();
        });
        this.weights = new Array(count).fill(1 / count);
      }
    }
    estimate() {
      const total = (f) => this.particles.reduce((sum, p, i) => sum + this.weights[i] * f(p), 0);
      return [total((p) => p[0]), total((p) => p[1]), Math.atan2(total((p) => Math.sin(p[2])), total((p) => Math.cos(p[2])))];
    }
  }

  // ---- ESKF --------------------------------------------------------------------------

  const GRAVITY = [0, 0, -9.81];
  const skew = (w) => [[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]];
  function exp(phi) {
    const angle = Math.hypot(...phi);
    const K = skew(phi);
    if (angle < 1e-8) return LA.add(LA.eye(3), K);
    return LA.add(LA.add(LA.eye(3), K, Math.sin(angle) / angle), LA.mul(K, K), (1 - Math.cos(angle)) / angle ** 2);
  }
  function log(R) {
    const angle = Math.acos(Math.min(Math.max((R[0][0] + R[1][1] + R[2][2] - 1) / 2, -1), 1));
    const k = angle < 1e-8 ? 0.5 : angle / (2 * Math.sin(angle));
    return [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]].map((v) => v * k);
  }
  const DEG = Math.PI / 180;
  const NOISE = { accel: 0.05, gyro: 0.1 * DEG, accelBias: 1e-3, gyroBias: 1e-3 * DEG };

  class ESKF {
    constructor(p, v, R, cov) {
      Object.assign(this, { p, v, R, cov, ba: [0, 0, 0], bg: [0, 0, 0] });
    }
    predict(accel, gyro, dt) {
      const a = accel.map((value, i) => value - this.ba[i]);
      const w = gyro.map((value, i) => value - this.bg[i]);
      const world = LA.mv(this.R, a).map((value, i) => value + GRAVITY[i]);
      const turn = exp(w.map((value) => value * dt));
      const RA = LA.mul(this.R, skew(a));
      const F = LA.eye(15);
      for (let i = 0; i < 3; i += 1) {
        F[i][3 + i] = dt;
        F[6 + i][12 + i] = -dt;
        for (let j = 0; j < 3; j += 1) {
          F[3 + i][6 + j] = -RA[i][j] * dt;
          F[3 + i][9 + j] = -this.R[i][j] * dt;
          F[6 + i][6 + j] = turn[j][i];
        }
      }
      this.cov = LA.mul(F, this.cov, LA.T(F));
      const q = [0, (NOISE.accel * dt) ** 2, (NOISE.gyro * dt) ** 2, NOISE.accelBias ** 2 * dt, NOISE.gyroBias ** 2 * dt];
      for (let i = 0; i < 15; i += 1) this.cov[i][i] += q[Math.floor(i / 3)];
      this.p = this.p.map((value, i) => value + this.v[i] * dt + 0.5 * world[i] * dt * dt);
      this.v = this.v.map((value, i) => value + world[i] * dt);
      this.R = LA.mul(this.R, turn);
    }
    updatePosition(z, std) {
      const S = this.cov.slice(0, 3).map((row, i) => row.slice(0, 3).map((v, j) => v + (i === j ? std * std : 0)));
      const K = LA.T(LA.solve(S, this.cov.slice(0, 3)));
      const dx = LA.mv(K, z.map((v, i) => v - this.p[i]));
      this.cov = symmetric(LA.add(this.cov, LA.mul(K, S, LA.T(K)), -1));
      const [p, v, th, ba, bg] = [0, 3, 6, 9, 12].map((i) => dx.slice(i, i + 3));
      const plus = (a, b) => a.map((value, i) => value + b[i]);
      [this.p, this.v, this.ba, this.bg] = [plus(this.p, p), plus(this.v, v), plus(this.ba, ba), plus(this.bg, bg)];
      this.R = LA.mul(this.R, exp(th));
      const G = LA.eye(15);
      const half = skew(th);
      for (let i = 0; i < 3; i += 1) for (let j = 0; j < 3; j += 1) G[6 + i][6 + j] -= half[i][j] / 2;
      this.cov = LA.mul(G, this.cov, LA.T(G));
    }
    error(p, v, R, ba, bg) {
      const minusVec = (a, b) => a.map((value, i) => value - b[i]);
      return [...minusVec(p, this.p), ...minusVec(v, this.v), ...log(LA.mul(LA.T(this.R), R)), ...minusVec(ba, this.ba), ...minusVec(bg, this.bg)];
    }
  }

  /** Poses and noise-free IMU readings of a drive whose yaw is curving * 0.6 sin(0.3 t). */
  function imuDrive(duration, curving, dt = 0.01, speed = 10) {
    const steps = Math.round(duration / dt);
    const R = Array.from({ length: steps + 1 }, (_, k) => {
      const t = k * dt;
      const [yaw, pitch, roll] = [0.6 * Math.sin(0.3 * t), 0.04 * Math.sin(0.2 * t), 0.03 * Math.sin(0.5 * t)].map((v) => v * curving);
      return LA.mul(exp([0, 0, yaw]), exp([0, pitch, 0]), exp([roll, 0, 0]));
    });
    const v = R.map((M) => M.map((row) => speed * row[0]));
    const p = [[0, 0, 0]];
    const [accel, gyro] = [[], []];
    for (let k = 0; k < steps; k += 1) {
      const world = v[k].map((value, i) => (v[k + 1][i] - value) / dt);
      p.push(p[k].map((value, i) => value + v[k][i] * dt + 0.5 * world[i] * dt * dt));
      accel.push(LA.mv(LA.T(R[k]), world.map((value, i) => value - GRAVITY[i])));
      gyro.push(log(LA.mul(LA.T(R[k]), R[k + 1])).map((value) => value / dt));
    }
    return { p, v, R, accel, gyro };
  }

  return { wrap, quadratic, kalman, motion, measure, correct, sigmaPoints, mean, ekf, ukf, ParticleFilter, ESKF, NOISE, exp, log, imuDrive };
})(typeof LA === "undefined" ? require("./linalg.js") : LA);

if (typeof module !== "undefined") module.exports = Estimation;
