// JavaScript port of 07_integration/01_full_stack: the world and the whole stack. Needs linalg.js, adlab.js, control.js, estimation.js and traffic.js.
"use strict";

const Stack = ((LA, ADLab, Control, Estimation, Traffic) => {
  const { clip, CONTROL_DT: DT, PARAMS } = ADLab;
  const { TIMES, KNOT, LIMITS } = Traffic;
  const HORIZON = 8;
  const range = (count, f = (i) => i) => Array.from({ length: count }, (_, i) => f(i));

  // ---- world -----------------------------------------------------------------------

  const [FRONT, REAR, HALF_WIDTH, HALF_LANE] = [3.6, 0.9, 0.9, 1.75];
  const [CAR, PEDESTRIAN] = [[2.25, 0.9], [0.3, 0.3]];

  class Actor {
    constructor(route, profile, halfSize, trigger = -1) {
      Object.assign(this, { route, halfSize, trigger, times: profile.map((p) => p[0]), speeds: profile.map((p) => p[1]), started: Infinity, distance: 0 });
    }

    speed(t) { return t >= this.started ? ADLab.interp(t - this.started, this.times, this.speeds) : 0; }

    advance(t, ourS, dt) {
      if (ourS > this.trigger && this.started === Infinity) this.started = t;
      this.distance += (dt * (this.speed(t) + this.speed(t + dt))) / 2;
    }

    pose() { return ["x", "y", "yaw"].map((key) => ADLab.interp(this.distance, this.route.s, this.route[key])); }
  }

  const indexOf = (road, s) => road.s.findIndex((value) => value >= s);

  function crossing(road, s, speed, start, side = 8) {
    const i = indexOf(road, s);
    const normal = [-Math.sin(road.yaw[i]), Math.cos(road.yaw[i])];
    const at = range(200, (k) => -side + (2 * side * k) / 199);
    const route = ADLab.makePath(at.map((d) => road.x[i] + d * normal[0]), at.map((d) => road.y[i] + d * normal[1]));
    return new Actor(route, [[0, 0], [start, 0], [start + 0.1, speed]], PEDESTRIAN);
  }

  function turningIn(road, s, trigger, cruise = 8, brakeAfter = 9, brake = 6, approach = 25, radius = 9) {
    const i = indexOf(road, s);
    const along = [Math.cos(road.yaw[i]), Math.sin(road.yaw[i])];
    const left = [-along[1], along[0]];
    const place = (a, b) => [road.x[i] + a * along[0] + b * left[0], road.y[i] + a * along[1] + b * left[1]];
    const arc = range(200, (k) => { const angle = ((Math.PI / 2) * k) / 199; return place(-radius * Math.cos(angle), radius * (Math.sin(angle) - 1)); });
    const lead = range(300, (k) => place(-radius, -radius - approach * (1 - k / 300)));
    const points = [...lead, ...arc, ...range(road.x.length - i - 1, (k) => [road.x[i + 1 + k], road.y[i + 1 + k]])];
    const stop = brakeAfter + cruise / brake;
    const profile = [[0, 6], [7, 6], [brakeAfter, cruise], [stop, 0], [stop + 2, 0], [stop + 7, cruise]];
    return new Actor(ADLab.makePath(points.map((p) => p[0]), points.map((p) => p[1])), profile, CAR, trigger);
  }

  function sCurve(length = 300) {
    const x = range(4001, (i) => (length * i) / 4000);
    return ADLab.makePath(x, x.map((value) => (6 * (1 - Math.cos((2 * Math.PI * value) / 100))) / 2));
  }

  function drawNoise(rng, steps, actors) {
    const pairs = () => range(steps, () => [rng.normal(), rng.normal()]);
    return { start: range(3, () => rng.normal()), wheel: pairs(), gps: pairs(), sight: range(steps, () => range(Math.max(actors, 1), () => [rng.normal(), rng.normal()])) };
  }

  function corners(x, y, yaw, [halfLength, halfWidth]) {
    const [c, s] = [Math.cos(yaw), Math.sin(yaw)];
    return [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([a, b]) => [x + a * halfLength * c - b * halfWidth * s, y + a * halfLength * s + b * halfWidth * c]);
  }
  function toBox(points, x, y, yaw, [halfLength, halfWidth]) {
    const [c, s] = [Math.cos(yaw), Math.sin(yaw)];
    return Math.min(...points.map(([px, py]) => Math.hypot(
      Math.max(Math.abs(c * (px - x) + s * (py - y)) - halfLength, 0), Math.max(Math.abs(-s * (px - x) + c * (py - y)) - halfWidth, 0))));
  }
  function clearance(car, actors) {
    const middle = (FRONT - REAR) / 2;
    const ours = [car.x + middle * Math.cos(car.yaw), car.y + middle * Math.sin(car.yaw), car.yaw, [(FRONT + REAR) / 2, HALF_WIDTH]];
    return Math.min(Infinity, ...actors.map((actor) => {
      const pose = actor.pose();
      if (actor.halfSize === PEDESTRIAN) return Math.max(toBox([pose.slice(0, 2)], ...ours) - PEDESTRIAN[0], 0);
      return Math.min(toBox(corners(...pose, actor.halfSize), ...ours), toBox(corners(...ours), ...pose, actor.halfSize));
    }));
  }

  // ---- stack -----------------------------------------------------------------------

  const [GPS_EVERY, SIGHT_EVERY, PLAN_EVERY] = [4, 2, 10];
  const [SPEED_STD, STEER_STD, SIGHT_STD, SIGHT_RANGE] = [0.2, (0.5 * Math.PI) / 180, 0.3, 60];
  const WHEEL_COV = LA.diag([SPEED_STD ** 2, STEER_STD ** 2]);
  const START_STD = [0.3, 0.3, Math.PI / 180];
  const [CRUISE, V_MAX, DELAY, ALPHA, STEER_COST] = [10, 12, 0.5, 2, 10];
  const [PEDESTRIAN_ACCEL, CAR_ACCEL, SIDE, LATE, COMFORT] = [1.5, 2, 0.5, 0.5, 3];
  const [FULL, TIGHT] = [[2, 1.5], [0.5, 0.2]];
  const SETTINGS = { gpsStd: 0.5, gpsBias: [0, 0], localise: "ekf", predict: true, guard: true, commit: true, smoothFrame: true, shared: false, cruise: CRUISE };

  class Localiser {
    constructor(start, gpsStd) {
      Object.assign(this, { x: start, P: LA.diag(START_STD.map((v) => v ** 2)), r: Math.max(gpsStd, 0.05) ** 2, odometry: [0, 0, 0] });
    }

    step(wheel, fix) {
      this.odometry = Estimation.motion(this.odometry, wheel, DT);
      [this.x, this.P] = Estimation.ekf.predict(this.x, this.P, wheel, DT, WHEEL_COV);
      if (!fix) return;
      const S = [[this.P[0][0] + this.r, this.P[0][1]], [this.P[1][0], this.P[1][1] + this.r]];
      [this.x, this.P] = Estimation.correct(this.x, this.P, [fix[0] - this.x[0], fix[1] - this.x[1]], S, this.P.map((row) => row.slice(0, 2)));
    }
  }

  class Track {
    constructor(z, kind) {
      const [rates, accel, change, speed] = kind === PEDESTRIAN ? [[0], PEDESTRIAN_ACCEL, 0, 2] : [[0, 0.6, -0.6], CAR_ACCEL, 0.02, 8];
      const P = LA.diag([SIGHT_STD ** 2, SIGHT_STD ** 2, speed ** 2, speed ** 2]);
      Object.assign(this, { kind, filter: new Traffic.IMM([...z, 0, 0], P, rates, accel, SIGHT_EVERY * DT, SIGHT_STD, change), mean: [...z, 0, 0], shift: [[0, 0, 0], [0, 0, 0]] });
    }

    see(z) { [this.mean] = this.filter.step(z); }

    onMap([x, y, vx, vy]) {
      const [before, after] = this.shift;
      const [c, s] = [Math.cos(after[2] - before[2]), Math.sin(after[2] - before[2])];
      const [dx, dy] = [x - before[0], y - before[1]];
      return [after[0] + c * dx - s * dy, after[1] + s * dx + c * dy, c * vx - s * vy, s * vx + c * vy];
    }

    now() { return this.onMap(this.mean); }

    future(seconds) {
      const { rates, x, weights } = this.filter;
      return seconds.map((t) => {
        const bend = Math.min(t, 2);
        const ends = rates.map((rate, j) => LA.mv(Traffic.turning(0, t - bend), LA.mv(Traffic.turning(rate, bend), x[j])));
        return this.onMap(range(4, (k) => LA.dot(weights, ends.map((end) => end[k]))));
      });
    }
  }

  function toLane(path, x, y) {
    let [i, best] = [0, Infinity];
    for (let j = 0; j < path.x.length; j += 1) {
      const distance = (path.x[j] - x) ** 2 + (path.y[j] - y) ** 2;
      if (distance < best) [i, best] = [j, distance];
    }
    const [dx, dy, yaw] = [x - path.x[i], y - path.y[i], path.yaw[i]];
    return { s: path.s[i] + Math.cos(yaw) * dx + Math.sin(yaw) * dy, d: -Math.sin(yaw) * dx + Math.cos(yaw) * dy, yaw, i };
  }

  function laneState(path, kind, [x, y, vx, vy]) {
    const at = toLane(path, x, y);
    const along = Math.cos(at.yaw) * vx + Math.sin(at.yaw) * vy;
    const across = -Math.sin(at.yaw) * vx + Math.cos(at.yaw) * vy;
    const speed = Math.hypot(along, across);
    const [c, s] = speed > 0.5 ? [Math.abs(along) / speed, Math.abs(across) / speed] : [1, 0];
    return { ...at, along, across, halfS: c * kind[0] + s * kind[1], halfD: s * kind[0] + c * kind[1] };
  }

  function toBlocked(path, track, ourS, v, predict, [gap, earlyBy]) {
    const now = laneState(path, track.kind, track.now());
    if (now.s + now.halfS < ourS - REAR) return null;
    if (predict && Math.abs(now.d) < HALF_LANE && Math.abs(now.across) < 0.6 * now.along) {
      const room = now.s - now.halfS - ourS - FRONT;
      const wanted = gap + Math.max(0, Traffic.rssDistance(now.along, now.along, DELAY));
      const closing = Math.max(v - now.along, 0) ** 2 / 8;
      const first = Math.max(room - wanted, Math.min(closing + 0.3, room - 0.5));
      return { start: 0, end: HORIZON, low: first, high: first + 500, speed: now.along + (room - wanted - first) / HORIZON };
    }
    const states = predict ? track.future(TIMES).map((x) => laneState(path, track.kind, x)) : TIMES.map(() => now);
    const inside = states.map((one) => Math.abs(one.d) < HALF_WIDTH + one.halfD + SIDE);
    const [a, b] = [inside.indexOf(true), inside.lastIndexOf(true)];
    if (a < 0) return null;
    const speed = (states[b].s - states[a].s) / Math.max(TIMES[b] - TIMES[a], KNOT);
    const early = predict ? Math.min(earlyBy, TIMES[a]) : 0;
    return { start: TIMES[a] - early, end: TIMES[b] + LATE, low: states[a].s - states[a].halfS - gap - ourS - FRONT - early * speed,
      high: states[a].s + states[a].halfS + gap - ourS + REAR - early * speed, speed };
  }

  function planSpeed(path, tracks, goingFirst, ourS, speed, accel, settings) {
    const v = clip(speed, 0, V_MAX - 0.01);
    const options = new Map();
    for (const [i, one] of tracks) {
      const pair = [FULL, TIGHT].map((margins) => toBlocked(path, one, ourS, v, settings.predict, margins));
      if (pair[0]) options.set(i, pair);
    }
    const bound = new Set([...options].filter(([i, [, tight]]) => settings.commit && goingFirst.has(i) && tight && tight.low < v ** 2 / (2 * COMFORT)).map(([i]) => i));
    let blocked = [];
    for (let attempt = 0; attempt < (settings.commit ? 3 : 2); attempt += 1) {
      let regions = [];
      for (const [i, [full, tight]] of options) {
        if (bound.has(i) || (attempt && tight)) regions.push([i, bound.has(i) ? tight : { ...tight, high: tight.high + 500 }]);
        else if (!attempt) regions.push([i, full]);
      }
      let [gone, cruise] = [[], settings.cruise];
      if (attempt === 2) {
        const late = ([, one]) => one.start > 0 && one.low < v ** 2 / (2 * LIMITS.brake);
        gone = regions.filter(late).map(([i]) => i);
        regions = regions.filter((one) => !late(one));
        cruise = V_MAX;
      }
      blocked = regions.map(([, one]) => one);
      const found = blocked.length ? Traffic.search(blocked, v, cruise, undefined, V_MAX) : { accels: new Array(TIMES.length - 1).fill(0), sides: [] };
      if (found) {
        const smoothed = Traffic.smooth(Traffic.corridor(blocked, found.sides), v, cruise, { accelStart: accel, vMax: V_MAX, eps: settings.eps ?? 1e-4, limit: settings.limit });
        return { accels: smoothed ? smoothed.accels : found.accels, first: new Set([...regions.filter((_, k) => found.sides[k] > 0).map(([i]) => i), ...gone]), blocked };
      }
    }
    return { accels: null, first: new Set(), blocked };
  }

  function guard(path, tracks, ourS, v, wanted) {
    let command = wanted;
    for (const track of tracks.values()) {
      const one = laneState(path, track.kind, track.now());
      if (Math.abs(one.d) >= HALF_WIDTH + one.halfD || one.s <= ourS) continue;
      const barrier = Traffic.rssBarrier(DELAY)(one.s - one.halfS - ourS - FRONT, v, Math.max(one.along, 0));
      command = Math.min(command, Traffic.safeCommand(wanted, barrier, ALPHA));
    }
    return command;
  }

  let gains = null;
  const gainFor = (v) => {
    gains = gains || range(V_MAX + 1, (k) => Control.lqrGain(PARAMS, k + 1, 1, 1, STEER_COST).gain);
    const even = Math.floor(v) + (v % 1 > 0.5 || (v % 1 === 0.5 && Math.floor(v) % 2) ? 1 : 0);  // Python rounds halves to even.
    return gains[clip(even, 1, V_MAX + 1) - 1];
  };

  function move(car, accel, steerCmd, dt) {
    const command = clip(steerCmd, -PARAMS.maxSteer, PARAMS.maxSteer);
    const steer = car.steer + clip((command - car.steer) / PARAMS.steerLag, -PARAMS.maxSteerRate, PARAMS.maxSteerRate) * dt;
    const v = car.v + accel * dt;
    const meanV = (car.v + v) / 2;
    const yaw = car.yaw + (meanV / PARAMS.wheelbase) * Math.tan((car.steer + steer) / 2) * dt;
    const meanYaw = (car.yaw + yaw) / 2;
    return { x: car.x + meanV * Math.cos(meanYaw) * dt, y: car.y + meanV * Math.sin(meanYaw) * dt, yaw: ADLab.wrapAngle(yaw), v: Math.max(v, 0), steer };
  }

  /** Run the loop; one row per control step. */
  function drive(road, actors, options, noise, { end = 270, steps = 1200, startSpeed = CRUISE } = {}) {
    const settings = { ...SETTINGS, ...options };
    let car = { x: road.x[0], y: road.y[0], yaw: road.yaw[0], v: startSpeed, steer: 0 };
    const localiser = new Localiser([car.x, car.y, car.yaw].map((value, i) => value + START_STD[i] * noise.start[i]), settings.gpsStd);
    const tracks = new Map();
    const rows = [];
    let [fix, goingFirst, accel, plan, blocked, plannedAt] = [null, new Set(), 0, null, [], 0];
    for (let k = 0; k < steps; k += 1) {
      const t = k * DT;
      const truth = toLane(road, car.x, car.y);
      if (truth.s > end) break;
      const wheel = [car.v + SPEED_STD * noise.wheel[k][0], car.steer + STEER_STD * noise.wheel[k][1]];
      const fresh = k % GPS_EVERY === 0;
      if (fresh) fix = [car.x + settings.gpsBias[0] + settings.gpsStd * noise.gps[k][0], car.y + settings.gpsBias[1] + settings.gpsStd * noise.gps[k][1]];
      if (k) localiser.step(wheel, fresh ? fix : null);
      const pose = { ekf: localiser.x, gps: [...fix, car.yaw], truth: [car.x, car.y, car.yaw] }[settings.localise];
      const view = settings.smoothFrame && !settings.shared ? localiser.odometry : pose;
      if (k % SIGHT_EVERY === 0) {
        actors.forEach((actor, i) => {
          const [x, y] = actor.pose();
          const [dx, dy] = [x - car.x, y - car.y];
          if (Math.hypot(dx, dy) > SIGHT_RANGE) { tracks.delete(i); return; }
          const turn = settings.shared ? 0 : view[2] - car.yaw;
          const origin = settings.shared ? [car.x, car.y] : view;
          const z = [origin[0] + Math.cos(turn) * dx - Math.sin(turn) * dy + SIGHT_STD * noise.sight[k][i][0],
            origin[1] + Math.sin(turn) * dx + Math.cos(turn) * dy + SIGHT_STD * noise.sight[k][i][1]];
          if (tracks.has(i)) tracks.get(i).see(z);
          else tracks.set(i, new Track(z, actor.halfSize));
        });
      }
      for (const one of tracks.values()) one.shift = [view, pose];
      const lane = toLane(road, pose[0], pose[1]);
      const v = wheel[0];
      if (k % PLAN_EVERY === 0) {
        ({ accels: plan, first: goingFirst, blocked } = planSpeed(road, tracks, goingFirst, lane.s, v, accel, settings));
        plannedAt = k;
      }
      const wanted = plan ? plan[Math.min(Math.floor(((k - plannedAt) * DT) / KNOT + 1e-9), plan.length - 1)] : -LIMITS.brake;
      accel = settings.guard ? guard(road, tracks, lane.s, v, wanted) : wanted;
      const feedforward = Math.atan(PARAMS.wheelbase * road.curvature[lane.i]);
      const steer = feedforward - LA.dot(gainFor(v), [lane.d, ADLab.wrapAngle(pose[2] - road.yaw[lane.i]), wheel[1] - feedforward]);
      rows.push({ t, truth: [car.x, car.y, car.yaw], estimate: [...pose], v: car.v, steer: car.steer, s: truth.s, lateral: truth.d, wanted, accel,
        gap: clearance(car, actors), actors: actors.map((one) => one.pose()), tracks: [...tracks].map(([i, one]) => [i, one.now()]), blocked, plan, plannedAt, first: goingFirst,
        futures: k === plannedAt ? [...tracks.values()].map((one) => (settings.predict ? one.future([0, 1, 2, 3, 4]) : [one.now()])) : rows[rows.length - 1].futures, ourS: k === plannedAt ? lane.s : rows[rows.length - 1].ourS });
      for (let j = 0; j < 10; j += 1) car = move(car, car.v > 0 || accel > 0 ? accel : 0, steer, DT / 10);
      for (const actor of actors) actor.advance(t, truth.s, DT);
    }
    return rows;
  }

  return { FRONT, REAR, HALF_WIDTH, HALF_LANE, CAR, PEDESTRIAN, SETTINGS, SIGHT_RANGE, Actor, crossing, turningIn, sCurve, drawNoise, corners, clearance, drive };
})(...(typeof module === "undefined" ? [LA, ADLab, Control, Estimation, Traffic]
  : ["linalg", "adlab", "control", "estimation", "traffic"].map((name) => require(`./${name}.js`))));

if (typeof module !== "undefined") module.exports = Stack;
