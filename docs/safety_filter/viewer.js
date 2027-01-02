"use strict";
const _ = I18N.t;

const { COLOR } = UI;
const DT = 0.01;
const M = Traffic.LIMITS;
const BARRIERS = {
  none: { name: _("필터 없음"), make: () => null },
  headway: { name: _("시간 간격 장벽"), make: (s) => Traffic.headwayBarrier(s.headway) },
  stopping: { name: _("제동거리 장벽"), make: () => Traffic.rssBarrier(0) },
  rss: { name: _("RSS 장벽"), make: (s) => Traffic.rssBarrier(s.delay) },
};

UI.page({
  title: _("안전 필터: CBF와 RSS는 언제 대신 브레이크를 밟는가?"),
  doc: "02_control/07_safety_filter",
  lead: _("운전자(또는 플래너)는 속도를 지키려고만 한다. 안전 필터는 평소에 손대지 않다가, 늦기 전에 꼭 필요한 만큼만 브레이크를 밟는다. '늦기 전'을 어떻게 정의하느냐에 따라 결과가 갈린다."),
  state: { scene: "wall", barrier: "stopping", speed: 20, alpha: 1, headway: 1, delay: 0, brake: 8 },
  live: true,
  time: { step: 0.05, speed: 1 },
  choices: [
    { key: "scene", label: _("상황"), options: [["wall", _("벽이 있다")], ["lead", _("앞차가 급제동한다")]] },
    { key: "barrier", label: _("안전의 기준"), options: Object.entries(BARRIERS).map(([key, { name }]) => [key, name]) },
  ],
  sliders: [
    { key: "speed", label: _("처음 속도"), min: 5, max: 30, step: 1, unit: "m/s", digits: 0 },
    { key: "alpha", label: _("α (클수록 늦게 개입)"), min: 0.3, max: 10, step: 0.1, unit: "1/s", hidden: (s) => s.barrier === "none" },
    { key: "headway", label: _("시간 간격 T"), min: 0.5, max: 3, step: 0.1, unit: "s", hidden: (s) => s.barrier !== "headway" },
    { key: "delay", label: _("반응 지연 (실제)"), min: 0, max: 1, step: 0.05, unit: "s", digits: 2, hidden: (s) => s.barrier === "none" },
    { key: "brake", label: _("앞차의 감속"), min: 2, max: 8, step: 0.5, unit: "m/s²", hidden: (s) => s.scene !== "lead" },
  ],
  compute(s) {
    const seconds = 14;
    const lead = s.scene === "lead";
    const gap = lead ? 20 + 1.8 * s.speed : 30 + 3.5 * s.speed;
    const rows = Traffic.follow({ gap, v: s.speed, barrier: BARRIERS[s.barrier].make(s), alpha: s.alpha, delay: s.delay, seconds, dt: DT,
      wanted: (v) => UI.clip(s.speed - v, -M.brake, M.accel), vLead: lead ? s.speed : 0, lead: (t) => (lead && t >= 2 ? -s.brake : 0) });
    let [own, other] = [0, gap];
    rows.forEach((r, k) => {
      if (k) own += ((rows[k - 1].v + r.v) / 2) * DT;
      other = own + r.gap;
      Object.assign(r, { own, other });
    });
    const hit = rows.findIndex((r) => r.gap < -0.05);
    const first = rows.findIndex((r) => r.accel < r.wish - 1e-6);
    return { rows, hit, first, end: hit >= 0 ? rows[hit].t : seconds, smallest: Math.min(...rows.map((r) => r.gap)) };
  },
  at: (v) => v.d.rows[UI.clip(Math.round(v.t / DT), 0, v.d.rows.length - 1)],
  scene: {
    height: 170, aria: _("벽이나 앞차에 다가가는 차"),
    keys: [["area", "blue", _("내 차")], ["area", "gray", _("앞차")], ["area", "red", _("벽")]],
    note: (v) => (v.d.hit >= 0 && v.now.t >= v.d.end - 0.02 ? _("<b>부딪혔다.</b> 그 순간의 속도는 {0} m/s다.", v.now.v.toFixed(1)) : _("화면은 내 차를 따라간다. 간격은 내 앞범퍼부터 잰다.")),
    draw(c, v) {
      const r = v.now;
      const m = c.view([-15, 95], [-7, 7]);
      m.rect(-20, -2.2, 100, 2.2, "#f3f4f6");
      for (let x = -(r.own % 10) - 10; x < 100; x += 10) m.line([[x, -2.2], [x, -1.8]], COLOR.light, 2);
      m.rect(-4.5, -0.95, 0, 0.95, COLOR.blue);
      if (v.s.scene === "wall") m.rect(r.gap, -3, r.gap + 2, 3, COLOR.red);
      else m.rect(r.gap, -0.95, r.gap + 4.5, 0.95, COLOR.gray);
      m.text(`${r.v.toFixed(1)} m/s`, [-2.2, 3.4], "center", COLOR.blue);
      if (v.s.scene === "lead") m.text(`${r.vLead.toFixed(1)} m/s`, [r.gap + 2.2, 3.4], "center", COLOR.muted);
      m.line([[0, -4], [Math.max(r.gap, 0), -4]], COLOR.orange, 2);
      m.text(_("간격 {0} m", Math.max(r.gap, 0).toFixed(1)), [Math.max(r.gap, 0) / 2, -4], "center", COLOR.ink, [0, 16]);
      return m;
    },
  },
  stats: [
    { label: _("결과"), value: (v) => (v.d.hit >= 0 ? [_("✕ 충돌"), _("부딪힌 속도 {0} m/s", v.d.rows[v.d.hit].v.toFixed(1)), "red"] : [_("✓ 안전"), _("최소 간격 {0} m", Math.max(v.d.smallest, 0).toFixed(2)), "green"]) },
    { label: _("필터가 처음 개입한 간격"), value: (v) => (v.d.first >= 0 ? [`${v.d.rows[v.d.first].gap.toFixed(1)} m`, _("시각 {0} s", v.d.rows[v.d.first].t.toFixed(1))] : ["-", _("개입하지 않았다")]) },
    { label: _("지금의 가속도"), value: (v) => [`${v.now.accel.toFixed(1)} m/s²`, v.now.accel <= -M.brake + 1e-6 ? _("브레이크의 한계") : _("운전자의 뜻은 {0} m/s²", v.now.wish.toFixed(1)), v.now.accel <= -M.brake + 1e-6 ? "red" : undefined] },
    { label: _("장벽의 값 h"), value: (v) => (Number.isFinite(v.now.h) ? [`${v.now.h.toFixed(1)} m`, _("0보다 크면 아직 늦지 않았다"), v.now.h < -0.01 ? "red" : undefined] : ["-", _("기준이 없다")]) },
  ],
  plots: [
    {
      title: _("속도와 간격"), height: 280, keys: [["line", "blue", _("차의 움직임")], ["dash", "orange", _("전력으로 밟아 겨우 서는 선")], ["area", "#fee2e2", _("이미 늦은 곳")]],
      note: _("차는 오른쪽 위에서 시작해 왼쪽 아래로 온다. 붉은 곳에 들어가면 브레이크를 다 밟아도 부딪힌다. 앞차 상황에서는 앞차의 지금 속도에 맞춰 경계가 움직인다."),
      draw(c, v) {
        const top = Math.max(v.d.rows[0].gap, 40);
        const m = c.axes({ x: [0, v.s.speed * 1.1], y: [0, top], xLabel: _("내 속도 [m/s]"), yLabel: _("간격 [m]") });
        const edge = UI.range(60, (i) => (i / 59) * v.s.speed * 1.1).map((speed) => [speed, Math.max(Traffic.rssDistance(speed, v.now.vLead, 0), 0)]);
        m.inside(() => {
          m.fill([...edge, [v.s.speed * 1.1, 0], [0, 0]], "#fee2e2");
          m.line(edge, COLOR.orange, 2, [6, 5]);
          m.line(v.d.rows.slice(0, Math.round(v.d.end / DT) + 1).map((r) => [r.v, r.gap]), COLOR.blue, 2);
        });
        m.dot([v.now.v, Math.max(v.now.gap, 0)], 5, COLOR.blue);
        return m;
      },
    },
    UI.timePlot({
      title: _("가속도"), yLabel: _("가속도 [m/s²]"), height: 280, digits: 2, keys: [["line", "blue", _("실제 가속도")], ["dash", "gray", _("운전자의 뜻")]],
      range: () => [-5.6, 2.6],
      series: (v) => [{ x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.wish), color: COLOR.gray, dash: [6, 5] }, { x: v.d.rows.map((r) => r.t), y: v.d.rows.map((r) => r.accel), color: COLOR.blue, name: _("가속도") }],
    }),
  ],
  equation: ({ now, s }) => {
    const barrier = BARRIERS[s.barrier].make(s);
    if (!barrier) return [_("필터가 없으므로 운전자의 뜻 <b>{0}</b> m/s²를 그대로 쓴다.", now.wish.toFixed(2))];
    const [h, rate, weight] = barrier(now.gap, now.v, now.vLead);
    const bound = (s.alpha * h + rate) / Math.max(weight, 0.05);
    return [
      _("허용하는 가속도 = (α h + 변화율) / 민감도 = ({0} × {1} + ({2})) / {3} = <b>{4}</b> m/s²", s.alpha.toFixed(1), h.toFixed(1), rate.toFixed(1), Math.max(weight, 0.05).toFixed(2), bound.toFixed(2)),
      _("명령 = min(운전자의 뜻 {0}, 허용 {1})를 {2} ~ {3}로 자른 값 = <b>{4}</b> m/s²", now.wish.toFixed(2), bound.toFixed(2), -M.brake, M.accel, UI.clip(Math.min(now.wish, bound), -M.brake, M.accel).toFixed(2)),
    ];
  },
  equationNote: _("h는 안전까지 남은 여유다. 필터는 h가 줄어드는 빠르기를 α h 이하로 묶는다. 여유가 많으면 아무 일도 하지 않고, 여유가 줄면 점점 세게 막는다."),
  tries: [
    { text: _("1초 간격만 지키면 안전한가?"), set: { barrier: "headway", headway: 1 }, answer: _("20 m/s에서는 부딪힌다. 1초 간격은 20 m인데, 서는 데는 40 m가 필요하다. 속도를 15 m/s로 낮추면 안전하다. 시간 간격은 속도에 비례하지만 제동거리는 속도의 제곱에 비례하기 때문이다.") },
    { text: _("α를 키우면?"), set: { alpha: 10 }, answer: _("필터가 마지막 순간까지 기다렸다가 한계까지 밟는다. 그래도 벽 앞에서 선다. α는 안전이 아니라 승차감을 정한다.") },
    { text: _("브레이크가 0.5초 늦게 듣는다면?"), set: { delay: 0.5, alpha: 10 }, answer: _("제동거리 장벽은 지연을 모르므로 벽에 부딪힌다. 이제 기준을 'RSS 장벽'으로 바꿔 보자. 반응 시간 동안 가는 거리까지 미리 더해 두므로 다시 안전해진다.") },
    { text: _("앞차가 급제동하면?"), set: { scene: "lead", barrier: "rss", delay: 0.5, speed: 25 }, answer: _("앞차가 멈추기 전부터 충분한 간격을 벌려 두었으므로 안전하다. '앞차의 감속'을 낮추면 간격이 더 많이 남는다. RSS는 앞차가 가장 세게 밟을 때를 기준으로 삼기 때문이다.") },
  ],
});
