"use strict";

const { COLOR, deg, rad } = UI;
const METHODS = { dqn: "DQN", ppo: "PPO", sac: "SAC" };
const LQR_COST = 12.65;
const DT = 0.05;
const lqr = Basics.lqrPolicy();
const cache = {};
const snapshotOf = (s) => Math.min(s.snapshot, POLICIES[s.algo].snapshots.length - 1);
function learned(s) {
  const key = `${s.algo} ${snapshotOf(s)}`;
  cache[key] ??= Basics.learnedPolicy(s.algo, POLICIES[s.algo].snapshots[snapshotOf(s)].layers);
  return cache[key];
}
const limit = (command) => UI.clip(command, -Basics.MAX_STEER, Basics.MAX_STEER);

UI.page({
  title: "강화학습: 시행착오만으로 LQR만큼 운전할 수 있는가?",
  doc: ["05_learning/01_dqn", "05_learning/02_ppo", "05_learning/03_sac"],
  lead: "DQN, PPO, SAC는 차의 모델을 모른 채 비용만 보고 배운다. 학습 단계를 옮기며 처음에는 엉망이던 정책이 LQR을 닮아 가는 과정을 보자.",
  state: { algo: "ppo", snapshot: 8, lateral: 1.2, heading: 0, view: "position" },
  live: true,
  time: { step: DT },
  choices: [{ key: "algo", label: "방법", options: Object.entries(METHODS) }],
  sliders: [
    { key: "snapshot", label: "학습 단계", min: 0, max: 8, step: 1, show: (_, v) => `${POLICIES[v.s.algo].snapshots[snapshotOf(v.s)].steps.toLocaleString()} 걸음`, reset: true },
    { key: "lateral", label: "처음 횡오차", min: -3, max: 3, step: 0.1, unit: "m", reset: true },
    { key: "heading", label: "처음 방향각 오차", min: -20, max: 20, step: 1, unit: "°", digits: 0, reset: true },
  ],
  compute(s) {
    const { policy, output } = learned(s);
    const start = [s.lateral, rad(s.heading), 0];
    const place = (rows) => {
      let x = 0;
      return rows.map((r, k) => {
        if (k) x += 10 * Math.cos(rows[k - 1].x[1]) * DT;
        return { ...r, t: k * DT, along: x };
      });
    };
    return { output, policy, own: place(Basics.rollout(policy, start)), base: place(Basics.rollout(lqr, start)), end: 99 * DT };
  },
  at(v) {
    const i = Math.min(Math.floor(v.t / DT + 1e-6), 99);
    return { own: v.d.own[i], base: v.d.base[i], out: v.d.output(v.d.own[i].x) };
  },
  scene: {
    height: 260, aria: "직선 도로에서 학습한 차와 LQR 차",
    keys: [["dash", "gray", "도로의 가운데"], ["line", "gray", "LQR"], ["line", "blue", "학습한 정책"]],
    draw(c, v) {
      const { own, base } = v.now;
      const reach = Math.max(4, Math.abs(own.x[0]) + 2.5, Math.abs(base.x[0]) + 2.5);
      const wide = Math.max(28, (2 * reach * c.width) / c.height);
      const x0 = base.along - 0.25 * wide;
      const m = c.view([x0, x0 + wide], [-reach, reach], 0);
      for (const d of [-1.75, 1.75]) m.line([[x0, d], [x0 + wide, d]], COLOR.light, 2);
      m.line([[x0, 0], [x0 + wide, 0]], COLOR.gray, 2, [8, 6]);
      for (const [rows, row, color] of [[v.d.base, base, COLOR.gray], [v.d.own, own, COLOR.blue]]) {
        m.line(rows.filter((r) => r.t <= v.t + 1e-9).map((r) => [r.along, r.x[0]]), color, 2.5);
        m.car({ x: row.along, y: row.x[0], yaw: row.x[1], steer: row.x[2] }, color);
      }
      m.ruler(5);
      return m;
    },
  },
  stats: [
    { label: "이번 주행의 비용", value: (v) => [v.d.own[99].cost.toFixed(1), `LQR은 ${v.d.base[99].cost.toFixed(1)}`, v.d.own[99].cost > 2 * v.d.base[99].cost ? "red" : undefined] },
    { label: "200가지 출발의 평균 비용", value: (v) => {
      const run = POLICIES[v.s.algo];
      const { steps } = run.snapshots[snapshotOf(v.s)];
      const hit = run.curve.find(([at]) => at === steps);
      return [hit ? hit[1].toFixed(1) : "학습 전", `Python에서 잰 값, LQR은 ${LQR_COST}`];
    } },
    { label: "지금의 조향 명령", value: (v) => [`${deg(v.now.own.command).toFixed(1)}°`, `같은 상태에서 LQR은 ${deg(limit(lqr(v.now.own.x))).toFixed(1)}°`] },
  ],
  plots: [
    {
      title: "정책의 모양: 횡오차에 따른 조향 명령", height: 250, keys: [["line", "gray", "LQR"], ["line", "blue", "학습한 정책"], ["dot", "orange", "지금"]],
      note: "지금의 방향각 오차와 조향각에서 횡오차만 바꿨을 때의 명령이다. DQN은 9가지 각도만 고를 수 있어 계단 모양이 된다.",
      draw(c, v) {
        const m = c.axes({ x: [-3, 3], y: [-36, 36], xLabel: "횡오차 [m]", yLabel: "조향 명령 [°]" });
        const [, heading, steer] = v.now.own.x;
        const at = UI.range(121, (i) => -3 + i / 20);
        m.inside(() => {
          m.line(at.map((e) => [e, deg(limit(lqr([e, heading, steer])))]), COLOR.gray);
          m.line(at.map((e) => [e, deg(limit(v.d.policy([e, heading, steer])))]), COLOR.blue);
          m.dot([v.now.own.x[0], deg(v.now.own.command)], 6, COLOR.orange);
        });
        return m;
      },
    },
    {
      title: "학습 곡선", height: 250, keys: [["line", "blue", "평균 비용"], ["dash", "gray", "LQR"], ["dot", "orange", "지금 보는 학습 단계"]], note: "점을 누르면 가장 가까운 학습 단계로 옮겨 간다. 시드 하나(0번)의 결과이므로 여러 시드의 비교는 문서를 보자.",
      draw(c, v) {
        const { curve, snapshots } = POLICIES[v.s.algo];
        const top = curve[curve.length - 1][0];
        const m = c.axes({ x: [0, top / 1000], y: [9, 2000], log: true, xLabel: "주행 걸음 [천]", yLabel: "비용 (로그)" });
        m.inside(() => {
          m.line([[0, LQR_COST], [top / 1000, LQR_COST]], COLOR.gray, 1.5, [6, 5]);
          m.line(curve.map(([x, y]) => [x / 1000, y]), COLOR.blue);
          const { steps } = snapshots[snapshotOf(v.s)];
          const hit = curve.find(([x]) => x === steps);
          if (hit) m.dot([steps / 1000, hit[1]], 7, COLOR.orange);
        });
        return m;
      },
      click(v, [x], api) {
        const gaps = POLICIES[v.s.algo].snapshots.map((s) => Math.abs(s.steps / 1000 - x));
        v.s.snapshot = gaps.indexOf(Math.min(...gaps));
        api.update({ keepTime: false });
      },
    },
    {
      title: "신경망의 출력", height: 250, keys: [["area", "#93c5fd", "행동의 가치 (DQN)"], ["area", "blue", "고른 행동"]],
      note: (v) => ({ dqn: "막대는 9가지 조향각의 가치 Q다(가장 낮은 값을 0으로 맞췄다). 가장 높은 막대를 고른다. 이웃한 막대의 차이가 아주 작아 조금만 틀려도 다른 각도를 고른다.", ppo: "PPO의 신경망은 조향 명령의 평균을 바로 낸다. 파란 점이 그 값이다. 학습할 때는 이 평균 주변에서 무작위로 뽑아 시도한다.", sac: "SAC도 조향 명령의 평균을 내지만 마지막에 tanh를 통과시켜 항상 한계 안에 들어오게 한다." }[v.s.algo]),
      draw(c, v) {
        const q = v.s.algo === "dqn";
        const values = q ? v.now.out.map((x) => x - Math.min(...v.now.out)) : [1];
        const top = Math.max(...values, 1e-3) * 1.1;
        const m = c.axes({ x: q ? [-0.6, 8.6] : [-36, 36], y: [0, top], xLabel: "조향 명령 [°]", yLabel: q ? "가치의 차이" : "", xTicks: q ? [] : undefined, yTicks: q ? undefined : [] });
        if (q) {
          const best = values.indexOf(Math.max(...values));
          values.forEach((value, i) => {
            m.rect(i - 0.35, 0, i + 0.35, value, i === best ? COLOR.blue : "#93c5fd");
            m.text(deg(Basics.ACTIONS[i] * Basics.MAX_STEER).toFixed(1), [i, 0], "center", COLOR.muted, [0, 15]);
          });
        } else {
          const command = deg(v.now.own.command);
          m.line([[0, 0.5], [command, 0.5]], COLOR.blue, 6);
          m.dot([command, 0.5], 9, COLOR.blue);
          m.line([[deg(limit(lqr(v.now.own.x))), 0], [deg(limit(lqr(v.now.own.x))), top]], COLOR.gray, 2, [6, 5]);
          m.text("점선은 LQR의 명령", [-34, 0.95], "left", COLOR.muted);
        }
        return m;
      },
    },
  ],
  tries: [
    { text: "배우기 전의 정책은 어떤가?", set: { algo: "ppo", snapshot: 0 }, answer: "신경망의 값이 거의 0이라 핸들을 움직이지 않는다. 횡오차가 그대로 남아 비용이 쌓인다. 학습 단계를 하나씩 올리면 정책의 모양이 LQR의 직선에 가까워진다." },
    { text: "각도를 9개만 쓸 수 있으면?", set: { algo: "dqn" }, answer: "정책이 계단 모양이다. 경로 근처에서도 두 각도 사이를 오가며 조금씩 흔들린다. 학습 곡선도 끝까지 출렁인다. 행동의 가치 차이가 학습 오차보다 작기 때문이다." },
    { text: "처음 보는 큰 오차를 주면?", set: { algo: "sac", lateral: 3, heading: 15 }, answer: "학습할 때의 출발은 횡오차 ±1.5 m, 방향각 약 ±11° 안이었다. 그 바깥에서는 정책이 무엇을 할지 아무도 보장하지 않는다. 여러 값을 넣어 LQR과 달라지는 곳을 찾아보자." },
  ],
  footnote: "학습은 Python에서 했고, 저장한 신경망을 브라우저에서 실행한다.",
});
