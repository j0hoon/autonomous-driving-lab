// Runs the viewer code on the inputs sent by test_viewer_ports.py and prints the results as JSON.
"use strict";

const path = (name) => `${__dirname}/../docs/js/${name}.js`;
const [LA, ADLab, Control, Planning, Estimation, Basics] = ["linalg", "adlab", "control", "planning", "estimation", "basics"].map((n) => require(path(n)));
const Traffic = require(path("traffic"));
const Stack = require(path("stack"));
const POLICIES = require(path("policies"));

/** Returns the numbers that NumPy drew, in order, so that random algorithms can be compared step by step. */
function replay(stream) {
  let i = 0;
  const next = () => {
    if (i >= stream.length) throw new Error("random stream is exhausted");
    return stream[i++];
  };
  return { uniform: next, normal: next };
}

const controllers = {
  pid: (c) => Control.pid(...c.gains),
  stanley: (c) => Control.stanley(2.7, c.gains[0]),
  lqr: (c) => Control.lqr(ADLab.PARAMS, c.v, ...c.gains),
  mpc: (c) => Control.mpc(ADLab.PARAMS, c.v, ...c.gains, 1, c.horizon),
};

const tasks = {
  control: (c) => ADLab.simulate(controllers[c.name](c), ADLab.paths[c.path](), { y: c.y0, v: c.v })
    .map((r) => [r.x, r.y, r.yaw, r.steer, r.lateral, r.heading]),
  lqrGain: (c) => Control.lqrGain(ADLab.PARAMS, c.v, c.q, 1, c.r).gain,
  boundary: (c) => c.values.map((x) => (c.name === "pid"
    ? Control.boundary((kd) => Control.stable([x, kd * 10, 0], 10, ADLab.PARAMS), 0.3, 0)
    : Control.boundary((k) => Control.stable([k / x, 1 + (k * 2.7) / x, 0], x, ADLab.PARAMS), 0.1, 60))),
  shortest: (c) => c.goals.map((goal) => Planning.shortestPath(Planning.twoWalls(), [5, 5], goal)),
  frenet: (c) => {
    const road = Basics.circle(c.radius, c.spacing, 100);
    return c.points.map(([x, y]) => ["nearest", "chord", "newton"].flatMap((m) => Basics.project[m](road, x, y).slice(0, 2)));
  },
  qp: (c) => {
    const { P, g } = Basics.bowl(c.condition, c.angle, c.center);
    return Basics.projectedGradient(P, g, c.condition, [-1, -1], [1, 1], 300);
  },
  integrate: (c) => {
    const f = Basics.bicycle(10, Math.atan(2.7 / 25), 2.7);
    const poses = [[0, 0, 0]];
    for (let k = 0; k < c.steps; k += 1) poses.push(Basics.integrators[c.method](f, poses[k], c.dt));
    return poses;
  },
  dynamic: (c) => Basics.holdSteer(c.steer, c.v, Basics.CAR, Basics.tires[c.tire], 3).filter((_, k) => k % 100 === 0),
  astar: (c) => {
    const world = Planning.twoWalls();
    const r = Planning.astar({ columns: Math.floor(60 / c.size) + 1, rows: Math.floor(40 / c.size) + 1, start: [5 / c.size, 5 / c.size],
      goal: [Math.round(53 / c.size), 34 / c.size], heuristic: c.heuristic, weight: c.weight, free: (i, j) => Planning.isFree(world, i * c.size, j * c.size) });
    if (c.heuristic === "euclidean") return [[r.expanded.length, r.cost * c.size]];
    return [r.path.flat(), r.expanded.flat(), [r.cost * c.size]];
  },
  hybrid: (c) => {
    const r = Planning.hybridAstar(Planning.twoWalls(), c.start, [53, 34, 0], { reverse: c.reverse, obstacleHeuristic: c.aware });
    return r.path && [r.path.flat(), [r.expanded.length, r.length]];
  },
  rrt: (c) => {
    const r = Planning.rrt(Planning.twoWalls(), [5, 5], [53, 34], c.samples, replay(c.stream), c.star);
    return [r.nodes.flat(), r.parent, r.events.map((e) => (e.cost === Infinity ? -1 : e.cost))];
  },
  lattice: (c) => {
    const offsets = Array.from({ length: c.count }, (_, i) => -4 + (8 * i) / (c.count - 1));
    const r = Planning.driveLattice(Planning.obstacleRoad(), 170, { offsets });
    return r.frames.map((f) => [f.s[0], f.d[0]]);
  },
  pathQp: (c) => {
    const road = Planning.obstacleRoad();
    const s = Array.from({ length: 340 }, (_, i) => i * 0.5);
    const { lower, upper } = Planning.corridor(road, s, c.sides);
    const r = Planning.smoothPath(lower, upper, 0.5);
    return r && [r.d, [r.cost]];
  },
  kalman: (c) => {
    const { F, Q } = Estimation.kalman.model(0.1, c.accelStd);
    let [x, P] = [[0, 10], [[1e-6, 0], [0, 1]]];
    return c.readings.map((z) => {
      let K;
      [x, P] = Estimation.kalman.predict(x, P, F, Q);
      [x, P, K] = Estimation.kalman.update(x, P, z, 2.25);
      return [...x, ...P.flat(), ...K];
    });
  },
  nonlinear: (c) => {
    const filter = Estimation[c.name];
    let [x, P] = [c.x, c.P];
    return c.z.map((z, k) => {
      [x, P] = filter.predict(x, P, c.u[k], 0.1, c.inputCov);
      [x, P] = filter.update(x, P, z, c.landmarks[k % 3], c.R);
      return [...x, ...P.flat()];
    });
  },
  particles: (c) => {
    const filter = new Estimation.ParticleFilter(c.count, c.low, c.high, replay(c.stream));
    return c.ranges.map((ranges, k) => {
      filter.predict(1.5, c.turns[k], 0.1, Math.PI / 180);
      filter.update(ranges, c.landmarks, 0.5, c.outlierRate);
      return filter.estimate();
    });
  },
  eskf: (c) => {
    const f = new Estimation.ESKF(c.p, c.v, c.R, c.cov);
    const rows = [];
    c.accel.forEach((a, k) => {
      f.predict(a, c.gyro[k], 0.01);
      if ((k + 1) % 100 === 0) {
        f.updatePosition(c.gps[(k + 1) / 100 - 1], 1);
        rows.push([...f.p, ...f.v, ...f.R.flat(), ...f.ba, ...f.bg, ...f.cov.map((row, i) => row[i])]);
      }
    });
    return rows;
  },
  imuDrive: (c) => {
    const r = Estimation.imuDrive(20, c.curving);
    return r.accel.map((a, k) => [...r.p[k], ...r.v[k], ...a, ...r.gyro[k]]);
  },
  learned: (c) => POLICIES[c.name].snapshots.map(({ layers }) => {
    const { policy } = Basics.learnedPolicy(c.name, layers);
    return [Math.log(c.starts.reduce((sum, x) => sum + Basics.rollout(policy, x)[99].cost, 0) / c.starts.length)];
  }),
  safety: (c) => {
    const barrier = c.headway ? Traffic.headwayBarrier(c.headway) : Traffic.rssBarrier(c.delay);
    return Traffic.follow({ ...c, barrier, wanted: (v) => Math.min(Math.max(c.cruise - v, -5), 2), lead: () => c.leadAccel, seconds: 12 })
      .map((r) => [r.gap, r.v, r.accel, r.h]);
  },
  speedPlan: (c) => {
    const found = Traffic.search(c.blocked, c.v, 12);
    if (!found) return null;
    const plan = Traffic.smooth(Traffic.corridor(c.blocked, found.sides), c.v, 12);
    return [found.accels, found.sides, [found.cost], plan ? plan.accels : [], [plan ? plan.cost : -1]];
  },
  imm: (c) => {
    const filter = new Traffic.IMM(c.x, LA.diag([0.16, 0.16, 1, 1]), c.rates, 0.3, 0.1, 0.4, c.change);
    return c.z.map((z) => {
      const [x, P] = filter.step(z);
      return [...x, ...P.flat(), ...filter.weights, ...filter.forecast(2)];
    });
  },
  fullStack: (c) => {
    const names = { gps_std: "gpsStd", smooth_frame: "smoothFrame" };
    const settings = Object.fromEntries(Object.entries(c.settings).map(([key, value]) => [names[key] || key, value]));
    const road = Stack.sCurve();
    const actors = [Stack.crossing(road, 60, ...c.walker), Stack.turningIn(road, 135, ...c.other)];
    return Stack.drive(road, actors, { ...settings, eps: 1e-9, limit: 200000 }, c, { steps: c.steps })
      .map((r) => [...r.truth, ...r.estimate, r.v, r.steer, r.accel, r.gap]);
  },
  ring: (c) => Traffic.ring(22, 260, 200, { ...Traffic.DRIVER, accel: c.accel }).rows.filter((_, k) => k % 200 === 0).flatMap((r) => [r.x, r.v]),
  waves: (c) => c.speeds.map((v) => [Traffic.waveGain(v, 0.15), Traffic.criticalAccel(v)]),
  lanes: (c) => {
    const road = new Traffic.RingRoad(900, c.x, c.lane, c.x.map(() => 15), c.wanted, { politeness: c.politeness }, { ...Traffic.DRIVER, accel: 1.5 });
    return Array.from({ length: 400 }, () => { road.step(0.25); return [...road.x, ...road.v, ...road.lane]; });
  },
  lqrCost: (c) => [c.starts.reduce((sum, x) => sum + Basics.rollout(Basics.lqrPolicy(), x)[99].cost, 0) / c.starts.length],
};

const cases = JSON.parse(require("fs").readFileSync(0, "utf8"));
console.log(JSON.stringify(cases.map(([name, input]) => tasks[name](input))));
