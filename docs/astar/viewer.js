"use strict";

const _ = I18N.t;

const { COLOR } = UI;
const [COLUMNS, ROWS] = [61, 41];
const world = Planning.twoWalls();
const cells = (blocked) => UI.range(COLUMNS * ROWS, (n) => blocked(Math.floor(n / ROWS), n % ROWS));
const TWO_WALLS = cells((i, j) => !Planning.isFree(world, i, j));
const TRAP = cells((i, j) => (i === 38 && j > 6 && j < 34) || ((j === 7 || j === 33) && i > 20 && i < 39));
const HEURISTICS = { zero: "Dijkstra (h = 0)", euclidean: _("직선거리"), octile: "Octile" };
const snap = ([x, y]) => [UI.clip(Math.round(x), 0, COLUMNS - 1), UI.clip(Math.round(y), 0, ROWS - 1)];

UI.page({
  title: _("A*: 휴리스틱은 탐색을 얼마나 줄이는가?"),
  doc: "03_planning/01_astar",
  lead: _("A*는 '지금까지 온 거리 + 목표까지 남았을 거리'가 작은 칸부터 살펴본다. 빈 곳을 눌러 벽을 그리고, 시작점과 목표를 끌어 옮기며 어디를 살펴보는지 확인하자."),
  state: { heuristic: "octile", weight: 1, diagonal: "yes", walls: TWO_WALLS, start: [5, 5], goal: [53, 34] },
  time: { step: 1, speed: (v) => v.d.end / 6, unit: _("번째 칸"), digits: 0 },
  choices: [
    { key: "heuristic", label: _("휴리스틱 h"), options: Object.entries(HEURISTICS) },
    { key: "diagonal", label: _("대각선 이동"), options: [["yes", _("허용")], ["no", _("금지")]] },
  ],
  sliders: [{ key: "weight", label: _("휴리스틱의 가중치 <i>w</i>"), min: 1, max: 10, step: 0.5, reset: true }],
  buttons: [
    { label: _("벽 모두 지우기"), run: (s) => { s.walls = TWO_WALLS.map(() => false); } },
    { label: _("두 벽 지도"), run: (s) => { s.walls = TWO_WALLS; } },
    { label: _("막다른 골목 지도"), run: (s) => Object.assign(s, { walls: TRAP, start: [5, 20], goal: [55, 20] }) },
  ],
  restartOnDrag: true,
  compute(s) {
    const search = (heuristic, weight) => Planning.astar({ columns: COLUMNS, rows: ROWS, free: (i, j) => !s.walls[i * ROWS + j],
      start: s.start, goal: s.goal, heuristic, weight, diagonal: s.diagonal === "yes" });
    const result = search(s.heuristic, s.weight);
    return { ...result, dijkstra: search("zero", 1), end: result.expanded.length };
  },
  scene: {
    height: 420, ratio: 0.7, reach: 16, nudge: 1, aria: _("격자 지도와 살펴본 칸"),
    keys: [["area", "ink", _("벽")], ["area", "#bfdbfe", _("먼저 살펴본 칸")], ["area", "#2563eb", _("나중에 살펴본 칸")], ["line", "orange", _("찾은 경로")], ["dot", "green", _("시작")], ["dot", "red", _("목표")]],
    note: _("빈 칸을 누르고 끌면 벽이 생기고, 벽에서 시작해 끌면 지워진다. 한 칸은 1 m다."),
    draw(c, v) {
      const m = c.view([-0.5, COLUMNS - 0.5], [-0.5, ROWS - 0.5], 4);
      const { expanded, path } = v.d;
      const square = ([i, j], color) => m.rect(i - 0.5, j - 0.5, i + 0.5, j + 0.5, color);
      m.rect(-0.5, -0.5, COLUMNS - 0.5, ROWS - 0.5, "#f3f4f6");
      const done = Math.floor(v.t + 1e-6);
      expanded.slice(0, done).forEach((cell, k) => {
        const w = k / expanded.length;
        square(cell, `rgb(${191 - 154 * w}, ${219 - 120 * w}, ${254 - 19 * w})`);
      });
      v.s.walls.forEach((wall, n) => wall && square([Math.floor(n / ROWS), n % ROWS], COLOR.ink));
      if (path && done >= expanded.length) m.line(path, COLOR.orange, 4);
      m.dot(v.s.start, 9, COLOR.green);
      m.dot(v.s.goal, 9, COLOR.red);
      return m;
    },
    handles: (v) => ["start", "goal"].map((key) => ({ at: v.s[key], move(at) {
      const [i, j] = snap(at);
      if (!v.s.walls[i * ROWS + j]) v.s[key] = [i, j];
    } })),
    paint(v, at, held, first) {
      const [i, j] = snap(at);
      const n = i * ROWS + j;
      if (first) held.value = !v.s.walls[n];
      if ([v.s.start, v.s.goal].some(([a, b]) => a === i && b === j)) return;
      v.s.walls = v.s.walls.with ? v.s.walls.with(n, held.value) : v.s.walls.map((wall, k) => (k === n ? held.value : wall));
    },
  },
  stats: [
    { label: _("살펴본 칸"), value: (v) => [`${v.d.expanded.length}`, _("Dijkstra는 {0}칸", v.d.dijkstra.expanded.length)] },
    { label: _("경로의 길이"), value: (v) => (v.d.path ? [`${v.d.cost.toFixed(2)} m`, _("이 격자의 최단 {0} m", v.d.dijkstra.cost.toFixed(2))] : [_("길이 없다"), _("벽이 길을 막았다"), "red"]) },
    { label: _("최단 대비 비율"), value: (v) => (v.d.path ? [(v.d.cost / v.d.dijkstra.cost).toFixed(3), _("보장된 상한은 w = {0}", v.s.heuristic === "zero" ? 1 : v.s.weight)] : ["-", ""]) },
    { label: _("줄어든 탐색"), value: (v) => [`${(100 * (1 - v.d.expanded.length / v.d.dijkstra.expanded.length)).toFixed(0)}%`, _("Dijkstra와 비교")] },
  ],
  tries: [
    { text: _("휴리스틱이 없으면?"), set: { heuristic: "zero" }, answer: _("시작점에서 사방으로 둥글게 퍼져 거의 모든 칸을 살펴본다. 목표가 어느 쪽인지 전혀 쓰지 않기 때문이다. 경로의 길이는 A*와 같다.") },
    { text: _("휴리스틱을 세 배로 부풀리면?"), set: { weight: 3 }, answer: _("살펴보는 칸이 크게 줄고 경로는 조금 길어진다. 길이는 최단의 w배를 넘지 않는다고 보장되는데, 실제로는 그보다 훨씬 작다.") },
    { text: _("막다른 골목에 빠지면?"), set: { walls: TRAP, start: [5, 20], goal: [55, 20] }, answer: _("휴리스틱이 벽을 모르기 때문에 목표 쪽인 골목 안을 수백 칸 살펴본 뒤에야 돌아 나온다. 휴리스틱의 효과는 지도에 따라 크게 다르다.") },
  ],
  footnote: _("문서의 실험은 0.5 m 격자를 쓰므로 살펴본 칸의 수가 이 화면보다 많다."),
});
