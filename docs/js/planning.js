// JavaScript port of 03_planning/ and adlab/world.py, adlab/road.py. Needs linalg.js and adlab.js.
"use strict";

const Planning = ((LA, ADLab) => {
  const DISCS = [0, 1.35, 2.7];
  const DISC_RADIUS = 1.3;
  const MOVES = [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];

  // ---- world of boxes ------------------------------------------------------

  const twoWalls = () => ({ bounds: [0, 0, 60, 40], boxes: [[18, 0, 20, 26], [38, 14, 40, 40]] });
  const inflated = (world, m) => ({
    bounds: world.bounds.map((v, i) => v + (i < 2 ? m : -m)),
    boxes: world.boxes.map((b) => b.map((v, i) => v + (i < 2 ? -m : m))),
  });
  function isFree(world, x, y) {
    const [x0, y0, x1, y1] = world.bounds;
    if (x < x0 || x > x1 || y < y0 || y > y1) return false;
    return !world.boxes.some((b) => x > b[0] && x < b[2] && y > b[1] && y < b[3]);
  }
  function segmentFree(world, [sx, sy], [ex, ey]) {
    const nudge = (v) => (Math.abs(v) < 1e-12 ? 1e-12 : v);
    const [dx, dy] = [nudge(ex - sx), nudge(ey - sy)];
    return !world.boxes.some((b) => {
      const [lx, ly] = [(b[0] + 1e-9 - sx) / dx, (b[1] + 1e-9 - sy) / dy];
      const [hx, hy] = [(b[2] - 1e-9 - sx) / dx, (b[3] - 1e-9 - sy) / dy];
      const enter = Math.max(Math.min(lx, hx), Math.min(ly, hy));
      const leave = Math.min(Math.max(lx, hx), Math.max(ly, hy));
      return Math.max(enter, 0) < Math.min(leave, 1);
    });
  }
  function distance(world, x, y) {
    const [x0, y0, x1, y1] = world.bounds;
    let nearest = Math.min(x - x0, x1 - x, y - y0, y1 - y);
    for (const b of world.boxes) {
      const dx = Math.max(b[0] - x, x - b[2]);
      const dy = Math.max(b[1] - y, y - b[3]);
      nearest = Math.min(nearest, Math.hypot(Math.max(dx, 0), Math.max(dy, 0)) + Math.min(Math.max(dx, dy), 0));
    }
    return nearest;
  }
  const carClearance = (world, x, y, yaw) =>
    Math.min(...DISCS.map((o) => distance(world, x + o * Math.cos(yaw), y + o * Math.sin(yaw)))) - DISC_RADIUS;

  // ---- priority queue ordered by (key, tie) ----------------------------------

  class Heap {
    constructor() { this.items = []; }
    get size() { return this.items.length; }
    less(i, j) {
      const [a, b] = [this.items[i], this.items[j]];
      return a[0] < b[0] || (a[0] === b[0] && a[1] < b[1]);
    }
    swap(i, j) { [this.items[i], this.items[j]] = [this.items[j], this.items[i]]; }
    push(item) {
      let i = this.items.push(item) - 1;
      while (i && this.less(i, (i - 1) >> 1)) { this.swap(i, (i - 1) >> 1); i = (i - 1) >> 1; }
    }
    pop() {
      const top = this.items[0];
      const last = this.items.pop();
      if (this.items.length) {
        this.items[0] = last;
        for (let i = 0; ;) {
          let small = i;
          for (const c of [2 * i + 1, 2 * i + 2]) if (c < this.items.length && this.less(c, small)) small = c;
          if (small === i) break;
          this.swap(i, small);
          i = small;
        }
      }
      return top;
    }
  }

  // ---- A* ------------------------------------------------------------------

  const heuristics = {
    zero: () => 0,
    euclidean: (dx, dy) => Math.hypot(dx, dy),
    octile: (dx, dy) => Math.max(Math.abs(dx), Math.abs(dy)) + (Math.SQRT2 - 1) * Math.min(Math.abs(dx), Math.abs(dy)),
  };

  /** free(i, j) tells whether a cell is open. Returns cells in the order they were expanded. */
  function astar({ columns, rows, free, start, goal, heuristic = "octile", weight = 1, diagonal = true }) {
    const h = heuristics[heuristic];
    const id = ([i, j]) => i * rows + j;
    const cost = new Float64Array(columns * rows).fill(Infinity);
    const parent = new Int32Array(columns * rows).fill(-1);
    const closed = new Uint8Array(columns * rows);
    const expanded = [];
    const queue = new Heap();
    let count = 0;
    cost[id(start)] = 0;
    queue.push([0, 0, start]);
    while (queue.size) {
      const [, , node] = queue.pop();
      const n = id(node);
      if (closed[n]) continue;
      closed[n] = 1;
      expanded.push(node);
      if (n === id(goal)) break;
      for (const [dx, dy] of diagonal ? MOVES : MOVES.slice(0, 4)) {
        const [i, j] = [node[0] + dx, node[1] + dy];
        if (i < 0 || i >= columns || j < 0 || j >= rows || !free(i, j)) continue;
        if (dx && dy && !(free(i, node[1]) && free(node[0], j))) continue;
        const next = cost[n] + Math.hypot(dx, dy);
        if (next < cost[id([i, j])] - 1e-12) {
          cost[id([i, j])] = next;
          parent[id([i, j])] = n;
          count -= 1;
          queue.push([next + weight * h(goal[0] - i, goal[1] - j), count, [i, j]]);
        }
      }
    }
    if (!closed[id(goal)]) return { path: null, cost: Infinity, expanded };
    const path = [];
    for (let n = id(goal); n >= 0; n = parent[n]) path.push([Math.floor(n / rows), n % rows]);
    return { path: path.reverse(), cost: cost[id(goal)], expanded };
  }

  // ---- Hybrid A* -------------------------------------------------------------

  const RADIUS = 2.7 / Math.tan((30 * Math.PI) / 180);
  const YAW_BINS = 24;
  const ARC = 1.5;
  const roundEven = (x) => {
    const r = Math.round(x);
    return Math.abs(x % 1) === 0.5 && r % 2 ? r - 1 : r;
  };
  const mod = (a, n) => ((a % n) + n) % n;

  function advance([x, y, yaw], curvature, length) {
    const turn = curvature * length;
    const chord = length * (turn ? Math.sin(turn / 2) / (turn / 2) : 1);
    return [x + chord * Math.cos(yaw + turn / 2), y + chord * Math.sin(yaw + turn / 2), yaw + turn];
  }

  function dubins(start, goal, radius) {
    const d = Math.hypot(goal[0] - start[0], goal[1] - start[1]) / radius;
    const direction = Math.atan2(goal[1] - start[1], goal[0] - start[0]);
    const [a, b] = [start[2] - direction, goal[2] - direction];
    const [sa, ca, sb, cb] = [Math.sin(a), Math.cos(a), Math.sin(b), Math.cos(b)];
    const same = 2 + d * d - 2 * Math.cos(a - b);
    const cross = -2 + d * d + 2 * Math.cos(a - b);
    return [
      [[1, 0, 1], same + 2 * d * (sa - sb), () => Math.atan2(cb - ca, d + sa - sb)],
      [[-1, 0, -1], same + 2 * d * (sb - sa), () => Math.atan2(ca - cb, d - sa + sb)],
      [[1, 0, -1], cross + 2 * d * (sa + sb), (p) => Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p)],
      [[-1, 0, 1], cross - 2 * d * (sa + sb), (p) => Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p)],
    ].filter(([, squared]) => squared >= 0).map(([signs, squared, towards]) => {
      const p = Math.sqrt(squared);
      const heading = towards(p);
      const lengths = [mod(signs[0] * (heading - a), 2 * Math.PI), p, mod(signs[2] * (b - heading), 2 * Math.PI)].map((v) => v * radius);
      return { signs, lengths, total: lengths[0] + lengths[1] + lengths[2] };
    });
  }

  function sampleDubins(start, { signs, lengths }, radius, spacing = 0.25) {
    const poses = [start];
    signs.forEach((sign, k) => {
      const pose = poses[poses.length - 1];
      const count = Math.max(2, Math.ceil(lengths[k] / spacing) + 1);
      for (let i = 1; i < count; i += 1) poses.push(advance(pose, sign / radius, (lengths[k] * i) / (count - 1)));
    });
    return poses;
  }

  function obstacleDistance(world, goal) {
    const [columns, rows] = [Math.floor(world.bounds[2]) + 1, Math.floor(world.bounds[3]) + 1];
    const table = Array.from({ length: columns }, () => new Float64Array(rows).fill(Infinity));
    const queue = new Heap();
    const first = [roundEven(goal[0]), roundEven(goal[1])];
    table[first[0]][first[1]] = 0;
    queue.push([0, 0, first]);
    while (queue.size) {
      const [cost, , [i, j]] = queue.pop();
      if (cost > table[i][j]) continue;
      for (const [dx, dy] of MOVES) {
        const [a, b] = [i + dx, j + dy];
        const next = cost + Math.hypot(dx, dy);
        if (a >= 0 && a < columns && b >= 0 && b < rows && next < table[a][b] && distance(world, a, b) > 0.5) {
          table[a][b] = next;
          queue.push([next, 0, [a, b]]);
        }
      }
    }
    return table.map((row) => row.map((v) => v * Math.cos(Math.PI / 8)));
  }

  function hybridAstar(world, start, goal, { reverse = true, obstacleHeuristic = true, limit = 40000 } = {}) {
    const table = obstacleHeuristic ? obstacleDistance(world, goal) : null;
    const h = (p) => {
      const straight = Math.hypot(goal[0] - p[0], goal[1] - p[1]);
      return table ? Math.max(straight, table[roundEven(p[0])][roundEven(p[1])] - 1) : straight;
    };
    const key = (p) => (roundEven(p[0]) * 1000 + roundEven(p[1])) * YAW_BINS + mod(roundEven(p[2] / ((2 * Math.PI) / YAW_BINS)), YAW_BINS);
    const nodes = [{ pose: start, parent: -1, arc: [start], cost: 0, direction: 1, turn: 0 }];
    const queue = new Heap();
    const closed = new Set();
    const best = new Map([[key(start), 0]]);
    const expanded = [];
    queue.push([h(start), 0]);
    while (queue.size && expanded.length < limit) {
      const [, index] = queue.pop();
      const node = nodes[index];
      if (closed.has(key(node.pose))) continue;
      closed.add(key(node.pose));
      expanded.push(index);
      if (expanded.length % 5 === 1) {
        for (const word of dubins(node.pose, goal, RADIUS).sort((a, b) => a.total - b.total)) {
          const poses = sampleDubins(node.pose, word, RADIUS);
          if (!poses.every((p) => carClearance(world, ...p) > 0)) continue;
          const pieces = [poses];
          for (let i = index; i >= 0; i = nodes[i].parent) pieces.push(nodes[i].arc);
          const path = pieces.reverse().flat();
          const length = path.slice(1).reduce((sum, p, i) => sum + Math.hypot(p[0] - path[i][0], p[1] - path[i][1]), 0);
          return { path, length, expanded, nodes };
        }
      }
      for (const direction of reverse ? [1, -1] : [1]) {
        for (const turn of [-1, 0, 1]) {
          const arc = [0.5, 1, ARC].map((s) => advance(node.pose, turn / RADIUS, direction * s));
          if (!arc.every((p) => carClearance(world, ...p) > 0)) continue;
          const end = arc[2];
          const changed = direction !== node.direction || turn !== node.turn;
          const cost = node.cost + ARC * (direction > 0 ? 1 : 2) + (changed ? 0.3 : 0);
          const k = key(end);
          if (!closed.has(k) && cost < (best.get(k) ?? Infinity)) {
            best.set(k, cost);
            nodes.push({ pose: end, parent: index, arc, cost, direction, turn });
            queue.push([cost + h(end), nodes.length - 1]);
          }
        }
      }
    }
    return { path: null, length: Infinity, expanded, nodes };
  }

  // ---- RRT and RRT* ----------------------------------------------------------

  /** rng has uniform(low, high). Each event records the tree after one sample so that it can be replayed. */
  function rrt(world, start, goal, samples, rng, star = true) {
    const STEP = 5;
    const [x0, y0, x1, y1] = world.bounds;
    const area = (x1 - x0) * (y1 - y0) - world.boxes.reduce((sum, b) => sum + (b[2] - b[0]) * (b[3] - b[1]), 0);
    const gamma = 2 * Math.sqrt(1.5) * Math.sqrt(area / Math.PI);
    const nodes = [[start[0], start[1]]];
    const target = [goal[0], goal[1]];
    const [cost, parent, children, finish, events] = [[0], [-1], [[]], [], []];
    const gapTo = (p) => nodes.map((n) => Math.hypot(n[0] - p[0], n[1] - p[1]));
    const argmin = (values) => values.reduce((best, v, i) => (v < values[best] ? i : best), 0);
    let bestCost = Infinity;
    for (let k = 0; k < samples; k += 1) {
      const aim = rng.uniform(0, 1) < 0.05 ? target : [rng.uniform(x0, x1), rng.uniform(y0, y1)];
      const away = gapTo(aim);
      const nearest = argmin(away);
      const event = { changes: [] };
      if (away[nearest] > 1e-9) {
        const reach = Math.min(1, STEP / away[nearest]);
        const fresh = nodes[nearest].map((v, i) => v + (aim[i] - v) * reach);
        if (isFree(world, ...fresh) && segmentFree(world, fresh, nodes[nearest])) {
          const gap = gapTo(fresh);
          let best = nearest;
          let near = [];
          if (star) {
            const radius = Math.min(STEP, gamma * Math.sqrt(Math.log(nodes.length + 1) / (nodes.length + 1)));
            near = gap.flatMap((g, i) => (g <= radius && segmentFree(world, fresh, nodes[i]) ? [i] : []));
            if (near.length) {
              const candidate = near[argmin(near.map((i) => cost[i] + gap[i]))];
              if (cost[candidate] + gap[candidate] < cost[nearest] + gap[nearest]) best = candidate;
            }
          }
          const index = nodes.length;
          nodes.push(fresh);
          parent.push(best);
          cost.push(cost[best] + gap[best]);
          children.push([]);
          children[best].push(index);
          event.changes.push([index, best]);
          for (const other of near) {
            const change = cost[index] + gap[other] - cost[other];
            if (change < -1e-9) {
              children[parent[other]].splice(children[parent[other]].indexOf(other), 1);
              parent[other] = index;
              children[index].push(other);
              event.changes.push([other, index]);
              const stack = [other];
              while (stack.length) {
                const node = stack.pop();
                cost[node] += change;
                stack.push(...children[node]);
              }
            }
          }
          if (Math.hypot(fresh[0] - target[0], fresh[1] - target[1]) <= STEP && segmentFree(world, fresh, target)) finish.push(index);
        }
      }
      if (finish.length) {
        const totals = finish.map((i) => cost[i] + Math.hypot(nodes[i][0] - target[0], nodes[i][1] - target[1]));
        const winner = argmin(totals);
        bestCost = totals[winner];
        event.finish = finish[winner];
      }
      event.cost = bestCost;
      events.push(event);
    }
    return { nodes, parent, cost: bestCost, events };
  }

  /** Exact shortest path for a point among boxes, through the box corners. */
  function shortestPath(world, start, goal) {
    const corners = world.boxes.flatMap(([a, b, c, d]) => [[a, b], [a, d], [c, b], [c, d]]).filter((p) => isFree(world, ...p));
    const points = [[start[0], start[1]], [goal[0], goal[1]], ...corners];
    const cost = points.map((_, i) => (i ? Infinity : 0));
    const open = new Set(points.keys());
    while (open.has(1)) {
      const i = [...open].reduce((best, j) => (cost[j] < cost[best] ? j : best));
      if (cost[i] === Infinity) break;
      open.delete(i);
      points.forEach((p, j) => {
        if (segmentFree(world, points[i], p)) cost[j] = Math.min(cost[j], cost[i] + Math.hypot(p[0] - points[i][0], p[1] - points[i][1]));
      });
    }
    return cost[1];
  }

  // ---- road, lattice ---------------------------------------------------------

  const obstacleRoad = () => ({ path: ADLab.paths.s_curve(), halfWidth: 4, obstacles: [[45, 0.5, 0.8], [85, -0.8, 0.8], [125, 0.6, 0.8]] });
  function toXY(road, s, d) {
    const [x, y, yaw] = ["x", "y", "yaw"].map((k) => ADLab.interp(s, road.path.s, road.path[k]));
    return [x - d * Math.sin(yaw), y + d * Math.cos(yaw)];
  }
  function roadClearance(road, x, y, yaw, centres = road.obstacles.map((o) => toXY(road, o[0], o[1]))) {
    let gap = Infinity;
    for (const o of DISCS) {
      centres.forEach((c, i) => {
        gap = Math.min(gap, Math.hypot(x + o * Math.cos(yaw) - c[0], y + o * Math.sin(yaw) - c[1]) - road.obstacles[i][2]);
      });
    }
    return gap - DISC_RADIUS;
  }

  function quintic([p0, v0, a0], [p1, v1, a1], t) {
    const h = p1 - p0 - v0 * t - 0.5 * a0 * t * t;
    const [dv, da] = [(v1 - v0 - a0 * t) * t, (a1 - a0) * t * t];
    return [p0, v0, a0 / 2, (10 * h - 4 * dv + da / 2) / t ** 3, (-15 * h + 7 * dv - da) / t ** 4, (6 * h - 3 * dv + da / 2) / t ** 5];
  }
  function quartic([p0, v0, a0], v1, t) {
    const [dv, da] = [v1 - v0 - a0 * t, -a0 * t];
    return [p0, v0, a0 / 2, (3 * dv - da) / (3 * t * t), (-2 * dv + da) / (4 * t ** 3), 0];
  }
  function evaluate(c, t, order = 0) {
    let sum = 0;
    for (let i = order; i < 6; i += 1) {
      let factor = 1;
      for (let k = 0; k < order; k += 1) factor *= i - k;
      sum += factor * c[i] * t ** (i - order);
    }
    return sum;
  }
  function slope(values, dt) {
    const n = values.length;
    return values.map((_, i) => {
      if (i === 0) return (-3 * values[0] + 4 * values[1] - values[2]) / (2 * dt);
      if (i === n - 1) return (3 * values[n - 1] - 4 * values[n - 2] + values[n - 3]) / (2 * dt);
      return (values[i + 1] - values[i - 1]) / (2 * dt);
    });
  }

  function lattice(road, sState, dState, { offsets, durations = [3, 4, 5], speeds = [7, 8.5, 10], target = 10, margin = 0.3, points = 41 }) {
    const centres = road.obstacles.map((o) => toXY(road, o[0], o[1]));
    const candidates = [];
    for (const offset of offsets) for (const duration of durations) for (const speed of speeds) {
      const [s, d] = [quartic(sState, speed, duration), quintic(dState, [offset, 0, 0], duration)];
      const dt = duration / (points - 1);
      const xy = Array.from({ length: points }, (_, i) => toXY(road, evaluate(s, i * dt), evaluate(d, i * dt)));
      const [vx, vy] = [0, 1].map((k) => slope(xy.map((p) => p[k]), dt));
      const [ax, ay] = [slope(vx, dt), slope(vy, dt)];
      let [curvature, accel, gap, jerk] = [0, 0, Infinity, 0];
      for (let i = 0; i < points; i += 1) {
        const v = Math.hypot(vx[i], vy[i]);
        const k = Math.abs(vx[i] * ay[i] - vy[i] * ax[i]) / v ** 3;
        curvature = Math.max(curvature, k);
        accel = Math.max(accel, v * v * k);
        gap = Math.min(gap, roadClearance(road, xy[i][0], xy[i][1], Math.atan2(vy[i], vx[i]), centres));
        jerk += (evaluate(s, i * dt, 3) ** 2 + evaluate(d, i * dt, 3) ** 2) * dt * (i && i < points - 1 ? 1 : 0.5);
      }
      const reason = gap <= margin ? "collision" : curvature >= Math.tan(Math.PI / 6) / 2.7 ? "curvature" : accel >= 4 ? "accel" : null;
      candidates.push({ s, d, duration, xy, reason, offset, speed, gap,
        cost: 0.1 * jerk + 0.1 * duration + offset ** 2 + (speed - target) ** 2 });
    }
    const best = candidates.reduce((b, c) => (!c.reason && (!b || c.cost < b.cost) ? c : b), null);
    return { candidates, best };
  }

  /** Replan every 0.2 s and follow each plan perfectly; one frame per replan. */
  function driveLattice(road, distanceToGo, options, keepPrevious = true) {
    let [s, d, plan, age] = [[0, options.target ?? 10, 0], [0, 0, 0], null, 0];
    const frames = [];
    while (s[0] < distanceToGo) {
      const { candidates, best } = lattice(road, s, d, options);
      if (best) [plan, age] = [best, 0];
      else if (!keepPrevious || !plan || age + 0.2 > plan.duration) return { frames, stopped: true };
      const state = (c, t) => [0, 1, 2].map((k) => evaluate(c, t, k));
      frames.push({ candidates, plan, age, fresh: Boolean(best), s, d, t: frames.length * 0.2 });
      age += 0.2;
      [s, d] = [state(plan.s, age), state(plan.d, age)];
    }
    return { frames, stopped: false };
  }

  // ---- path QP ---------------------------------------------------------------

  /** Solver for a symmetric positive definite matrix with entries only within 3 diagonals. */
  function bandedSolver(band) {
    const n = band.length;
    const L = band.map(() => [0, 0, 0, 0]);
    for (let i = 0; i < n; i += 1) {
      for (let k = Math.min(3, i); k >= 0; k -= 1) {
        const j = i - k;
        let sum = band[i][k];
        for (let m = k + 1; m <= Math.min(3, i); m += 1) if (m - k <= 3 && i - m >= 0) sum -= L[i][m] * L[j][m - k];
        L[i][k] = k ? sum / L[j][0] : Math.sqrt(sum);
      }
    }
    return (rhs) => {
      const x = rhs.slice();
      for (let i = 0; i < n; i += 1) {
        for (let k = 1; k <= Math.min(3, i); k += 1) x[i] -= L[i][k] * x[i - k];
        x[i] /= L[i][0];
      }
      for (let i = n - 1; i >= 0; i -= 1) {
        for (let k = 1; k <= 3 && i + k < n; k += 1) x[i] -= L[i + k][k] * x[i + k];
        x[i] /= L[i][0];
      }
      return x;
    };
  }

  function corridor(road, s, sides, margin = 0.3) {
    const lower = s.map(() => -road.halfWidth);
    const upper = s.map(() => road.halfWidth);
    road.obstacles.forEach(([so, d, radius], k) => {
      const reach = radius + DISC_RADIUS + margin;
      s.forEach((value, i) => {
        if (value <= so - reach - 2.7 || value >= so + reach) return;
        if (sides[k] > 0) lower[i] = Math.max(lower[i], d + reach);
        else upper[i] = Math.min(upper[i], d - reach);
      });
    });
    return { lower, upper };
  }

  function smoothPath(lower, upper, h, { second = 200, third = 2000, maxSecond = 0.1 } = {}) {
    const n = lower.length;
    if (lower.some((v, i) => v > upper[i])) return null;
    const stencils = [[1], [1, -2, 1], [-1, 3, -3, 1]];
    const gram = (order, weight, rowsBand) => {
      const c = stencils[order];
      for (let r = 0; r + c.length <= n; r += 1) {
        for (let i = 0; i < c.length; i += 1) for (let j = 0; j <= i; j += 1) rowsBand[r + i][i - j] += weight * c[i] * c[j];
      }
      return rowsBand;
    };
    const blank = () => Array.from({ length: n }, () => [0, 0, 0, 0]);
    const H = gram(2, (2 * h * third) / h ** 6, gram(1, (2 * h * second) / h ** 4, gram(0, 2 * h, blank())));
    const AtA = gram(1, 1, gram(0, 1, blank()));
    const multiply = (band, x) => x.map((v, i) => {
      let sum = band[i][0] * v;
      for (let k = 1; k <= 3; k += 1) sum += (i - k >= 0 ? band[i][k] * x[i - k] : 0) + (i + k < n ? band[i + k][k] * x[i + k] : 0);
      return sum;
    });
    const low = [0, 0, ...lower.slice(2), ...new Array(n - 2).fill(-h * h * maxSecond)];
    const high = [0, 0, ...upper.slice(2), ...new Array(n - 2).fill(h * h * maxSecond)];
    const result = LA.admm({
      q: new Array(n).fill(0), l: low, u: high, rho: 100, limit: 8000, eps: 1e-5,
      H: (x) => multiply(H, x),
      A: (x) => [...x, ...x.slice(2).map((v, i) => v - 2 * x[i + 1] + x[i])],
      At: (y) => {
        const out = y.slice(0, n);
        for (let i = 0; i < n - 2; i += 1) {
          out[i] += y[n + i];
          out[i + 1] -= 2 * y[n + i];
          out[i + 2] += y[n + i];
        }
        return out;
      },
      factor: (rho) => bandedSolver(H.map((row, i) => row.map((v, k) => v + rho * AtA[i][k] + (k ? 0 : 1e-6)))),
    });
    return result.solved ? { d: result.x, cost: LA.dot(result.x, multiply(H, result.x)) / 2 } : null;
  }

  return { twoWalls, inflated, isFree, distance, carClearance, astar, hybridAstar, advance, rrt, shortestPath, RADIUS,
    obstacleRoad, toXY, roadClearance, lattice, driveLattice, evaluate, corridor, smoothPath };
})(typeof LA === "undefined" ? require("./linalg.js") : LA, typeof ADLab === "undefined" ? require("./adlab.js") : ADLab);

if (typeof module !== "undefined") module.exports = Planning;
