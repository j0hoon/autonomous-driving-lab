// JavaScript port of 00_foundations/, 01_vehicle_models/ and adlab/tracking_env.py. Needs linalg.js, adlab.js and control.js.
"use strict";

const Basics = ((LA, ADLab, Control) => {
  // ---- Frenet --------------------------------------------------------------

  function circle(radius, spacing, length) {
    const s = Array.from({ length: Math.ceil(length / spacing - 1e-9) }, (_, i) => i * spacing);
    return { x: s.map((v) => radius * Math.sin(v / radius)), y: s.map((v) => radius * (1 - Math.cos(v / radius))),
      yaw: s.map((v) => v / radius), curvature: s.map(() => 1 / radius), s };
  }
  const at = (path, s) => ["x", "y", "yaw"].map((key) => ADLab.interp(s, path.s, path[key]));

  const project = {
    nearest(path, x, y) {
      const i = ADLab.nearestIndex(path, { x, y });
      return [path.s[i], -Math.sin(path.yaw[i]) * (x - path.x[i]) + Math.cos(path.yaw[i]) * (y - path.y[i])];
    },
    chord(path, x, y) {
      let best = [0, 0, Infinity];
      for (let i = 0; i < path.x.length - 1; i += 1) {
        const [bx, by] = [path.x[i + 1] - path.x[i], path.y[i + 1] - path.y[i]];
        const [dx, dy] = [x - path.x[i], y - path.y[i]];
        const ratio = ADLab.clip((dx * bx + dy * by) / (bx * bx + by * by), 0, 1);
        const distance = Math.hypot(ratio * bx - dx, ratio * by - dy);
        if (distance < best[2]) best = [path.s[i] + ratio * (path.s[i + 1] - path.s[i]), Math.sign(bx * dy - by * dx) * distance, distance];
      }
      return [best[0], best[1]];
    },
    /** Returns every iterate of s in steps, starting from the nearest sample. */
    newton(path, x, y, iterations = 5) {
      let [s, d] = project.nearest(path, x, y);
      const steps = [s];
      for (let k = 0; k < iterations; k += 1) {
        const [rx, ry, yaw] = at(path, s);
        const along = Math.cos(yaw) * (x - rx) + Math.sin(yaw) * (y - ry);
        d = -Math.sin(yaw) * (x - rx) + Math.cos(yaw) * (y - ry);
        s += along / (1 - ADLab.interp(s, path.s, path.curvature) * d);
        steps.push(s);
      }
      return [s, d, steps];
    },
  };

  // ---- QP in two variables -------------------------------------------------

  /** Bowl with curvatures 1 and condition, turned by angle, whose bottom is at center. */
  function bowl(condition, angle, center) {
    const [c, s] = [Math.cos(angle), Math.sin(angle)];
    const R = [[c, -s], [s, c]];
    const P = LA.mul(R, LA.diag([1, condition]), LA.T(R));
    return { P, g: LA.mv(P, center).map((v) => -v) };
  }
  function projectedGradient(P, g, condition, lower, upper, iterations = 200) {
    const step = 2 / (1 + condition);
    const clamp = (u) => u.map((v, i) => ADLab.clip(v, lower[i], upper[i]));
    const iterates = [clamp([0, 0])];
    for (let k = 0; k < iterations; k += 1) {
      const u = iterates[k];
      iterates.push(clamp(LA.mv(P, u).map((v, i) => u[i] - step * (v + g[i]))));
    }
    return iterates;
  }

  // ---- integrators ---------------------------------------------------------

  const plus = (a, b, k = 1) => a.map((v, i) => v + k * b[i]);
  const bicycle = (v, steer, L) => (p) => [v * Math.cos(p[2]), v * Math.sin(p[2]), (v / L) * Math.tan(steer)];
  const integrators = {
    euler: (f, p, dt) => plus(p, f(p), dt),
    midpoint: (f, p, dt) => plus(p, f(plus(p, f(p), dt / 2)), dt),
    rk4(f, p, dt) {
      const k1 = f(p);
      const k2 = f(plus(p, k1, dt / 2));
      const k3 = f(plus(p, k2, dt / 2));
      const k4 = f(plus(p, k3, dt));
      return p.map((v, i) => v + (dt / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
    },
  };

  // ---- dynamic bicycle -----------------------------------------------------

  const CAR = { mass: 1500, inertia: 2500, front: 1.2, rear: 1.5, frontStiffness: 90000, rearStiffness: 100000, friction: 0.9, shape: 1.3 };
  const understeer = (p) => (p.mass / (p.front + p.rear)) * (p.rear / p.frontStiffness - p.front / p.rearStiffness);
  const tires = {
    linear: (slip, stiffness) => -stiffness * slip,
    magic(slip, stiffness, load, p) {
      const peak = p.friction * load;
      return -peak * Math.sin(p.shape * Math.atan((stiffness / (p.shape * peak)) * slip));
    },
  };
  /** state = [lateral velocity, yaw rate] at constant longitudinal speed. */
  const dynamics = (steer, vx, p, tire) => ([vy, r]) => {
    const load = (p.mass * 9.81) / (p.front + p.rear);
    const front = tire(Math.atan2(vy + p.front * r, vx) - steer, p.frontStiffness, load * p.rear, p) * Math.cos(steer);
    const rear = tire(Math.atan2(vy - p.rear * r, vx), p.rearStiffness, load * p.front, p);
    return [(front + rear) / p.mass - vx * r, (p.front * front - p.rear * rear) / p.inertia];
  };
  function holdSteer(steer, vx, p, tire, duration = 8, dt = 0.001) {
    const f = dynamics(steer, vx, p, tire);
    const states = [[0, 0]];
    for (let k = 0; k < Math.round(duration / dt); k += 1) states.push(integrators.midpoint(f, states[k], dt));
    return states;
  }

  // ---- learning environment and networks -----------------------------------

  const COST = { lateral: 1, heading: 1, steer: 10 };
  const OBS_SCALE = [1, 0.2, 0.2];
  const MAX_STEER = ADLab.PARAMS.maxSteer;

  /** One control period of the training car; x = [lateral error, heading error, steering angle]. */
  function envStep([e, heading, steer], command, speed = 10) {
    const p = ADLab.PARAMS;
    for (let k = 0; k < 10; k += 1) {
      const rate = ADLab.clip((command - steer) / p.steerLag, -p.maxSteerRate, p.maxSteerRate);
      e += speed * Math.sin(heading) * 0.005;
      heading += (speed / p.wheelbase) * Math.tan(steer) * 0.005;
      steer += rate * 0.005;
    }
    return [e, heading, steer];
  }
  const stageCost = (x, command) => COST.lateral * x[0] ** 2 + COST.heading * x[1] ** 2 + COST.steer * command ** 2;
  /** policy maps the state to a steering command in radians. */
  function rollout(policy, start, steps = 100) {
    const rows = [];
    let [x, cost] = [start, 0];
    for (let k = 0; k < steps; k += 1) {
      const command = ADLab.clip(policy(x), -MAX_STEER, MAX_STEER);
      cost += stageCost(x, command);
      rows.push({ x, command, cost });
      x = envStep(x, command);
    }
    return rows;
  }

  function decode(text, scale) {
    const bytes = typeof atob === "function" ? Uint8Array.from(atob(text), (c) => c.charCodeAt(0)) : Uint8Array.from(Buffer.from(text, "base64"));
    return Float64Array.from(new Int16Array(bytes.buffer), (v) => v * scale);
  }
  /** layers: [[rows, columns, scale, base64 of int16 weights then biases], ...]. */
  function network(layers, activation) {
    const act = activation === "tanh" ? Math.tanh : (v) => Math.max(v, 0);
    const parts = layers.map(([rows, columns, scale, text]) => ({ rows, columns, w: decode(text, scale) }));
    return (input) => parts.reduce((values, { rows, columns, w }, k) => Array.from({ length: rows }, (_, i) => {
      let sum = w[rows * columns + i];
      for (let j = 0; j < columns; j += 1) sum += w[i * columns + j] * values[j];
      return k < parts.length - 1 ? act(sum) : sum;
    }), input);
  }
  const ACTIONS = Array.from({ length: 9 }, (_, i) => (-1 + i / 4) ** 3);
  function learnedPolicy(name, layers) {
    const net = network(layers, name === "ppo" ? "tanh" : "relu");
    const output = (x) => net(x.map((v, i) => v / OBS_SCALE[i]));
    const action = {
      dqn: (out) => ACTIONS[out.indexOf(Math.max(...out))],
      ppo: (out) => ADLab.clip(out[0], -1, 1),
      sac: (out) => Math.tanh(out[0]),
    }[name];
    return { output, policy: (x) => action(output(x)) * MAX_STEER };
  }
  function lqrPolicy() {
    const { gain } = Control.lqrGain(ADLab.PARAMS, 10, COST.lateral, COST.heading, COST.steer);
    return (x) => -LA.dot(gain, x);
  }

  return { circle, at, project, bowl, projectedGradient, bicycle, integrators, CAR, understeer, tires, dynamics, holdSteer,
    OBS_SCALE, MAX_STEER, ACTIONS, envStep, rollout, learnedPolicy, lqrPolicy };
})(typeof LA === "undefined" ? require("./linalg.js") : LA, typeof ADLab === "undefined" ? require("./adlab.js") : ADLab,
  typeof Control === "undefined" ? require("./control.js") : Control);

if (typeof module !== "undefined") module.exports = Basics;
