import pathlib
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

from adlab.animation import save_gif
from speed_planner import (ACCELS, HORIZON, KNOT, PASS, TIMES, YIELD, Blocked, best_of_all, corridor, plan, roll_out, search, smooth)

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
V_MAX, WANTED, CAR = 18.0, 12.0, 4.5
NAMES = {YIELD: "양보", PASS: "먼저"}
SCENE = [Blocked(3.0, 5.0, 30.0, 40.0), Blocked(5.0, 8.0, 60.0, 72.0, 6.0)]  # A pedestrian, then a slow car that merges.


def farthest(v, t):
    rise = min(t, (V_MAX - v) / ACCELS[-1])
    return v * rise + ACCELS[-1] * rise**2 / 2.0 + V_MAX * (t - rise)


def nearest(v, t):
    fall = min(t, v / -ACCELS[0])
    return v * fall + ACCELS[0] * fall**2 / 2.0


def dilemma_experiment():
    """Where can the car neither stop in time nor get past? Crossing of 10 m (with our length), blocked from 2 to 5 s."""
    start, end, width, rows = 2.0, 5.0, 10.0, []

    def edge(v, side, low, high):
        """Distance at which the plan that keeps this side starts or stops being possible."""
        for _ in range(14):
            middle = (low + high) / 2.0
            possible = smooth(*corridor([Blocked(start, end, middle, middle + width)], (side,)), v, v) is not None
            low, high = (middle, high) if possible == (side == PASS) else (low, middle)
        return (low + high) / 2.0

    for v in (6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0):
        rows.append((v, nearest(v, end), edge(v, YIELD, 0.0, 80.0), farthest(v, start) - width, edge(v, PASS, -10.0, 80.0)))
    fig, ax = plt.subplots(figsize=(7, 4.4))
    v = np.linspace(5.0, 18.0, 100)
    stop, go = np.array([nearest(x, end) for x in v]), np.array([farthest(x, start) - width for x in v])
    ax.fill_between(v, stop, 45.0, color=BLUE, alpha=0.12, label="can wait")
    ax.fill_between(v, 0.0, go, color=GREEN, alpha=0.15, label="can go first")
    ax.fill_between(v, go, stop, where=stop > go, color=RED, alpha=0.35, label="dilemma zone: neither")
    data = np.array(rows)
    ax.plot(data[:, 0], data[:, 2], "o", color=BLUE, label="measured with the planner")
    ax.plot(data[:, 0], data[:, 4], "o", color=GREEN)
    ax.set(xlabel="speed [m/s]", ylabel="distance to the crossing [m]", ylim=(0, 45), title="Crossing blocked from 2 s to 5 s")
    save(fig, "dilemma.png")
    return ["| 속도 [m/s] | 예측: 기다릴 수 있는 최소 거리 [m] | 측정 [m] | 예측: 먼저 갈 수 있는 최대 거리 [m] | 측정 [m] | 딜레마 존의 길이 [m] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: |",
            *(f"| {r[0]:g} | {r[1]:.1f} | {r[2]:.1f} | {r[3]:.1f} | {r[4]:.1f} | {max(r[2] - r[4], 0.0):.1f} |" for r in rows)]


def random_scene(rng, count):
    blocked = []
    for _ in range(count):
        start, low = rng.uniform(1.0, 6.0), rng.uniform(15.0, 90.0)
        blocked.append(Blocked(start, start + rng.uniform(0.5, 2.0), low, low + rng.uniform(6.0, 10.0), rng.choice([0.0, 0.0, 5.0])))
    return blocked, rng.uniform(5.0, 15.0)


def search_experiment():
    """Does the search pick the same order as trying every order, and when is it cheaper?"""
    rng, lines, times = np.random.default_rng(0), [], []
    for count, scenes in [(1, 100), (2, 100), (4, 100), (6, 60), (8, 20), (10, 8)]:
        solved = same = missed = 0
        losses, spent, tried = [], [], []
        for _ in range(scenes):
            blocked, v = random_scene(rng, count)
            begin = time.perf_counter()
            found = search(blocked, v, WANTED)
            middle = time.perf_counter()
            every = {sides: one[1] for sides, one in best_of_all(blocked, v, WANTED, eps=1e-4).items() if one}
            spent.append(1e3 * (middle - begin))
            tried.append(1e3 * (time.perf_counter() - middle))
            if not every:
                continue
            if found is None or found[1] not in every:
                missed += 1
                continue
            best = min(every, key=every.get)
            solved += 1
            same += best == found[1]
            losses.append(every[found[1]] / every[best] - 1.0)
        times.append((count, np.median(spent), np.median(tried)))
        lines.append(f"| {count} | {solved + missed} | {same} | {missed} | {100.0 * max(losses):.1f} | {times[-1][1]:.0f} | {times[-1][2]:.0f} |")
    times = np.array(times)
    fig, ax = plt.subplots(figsize=(6.5, 4))
    ax.semilogy(times[:, 0], times[:, 1], "o-", color=BLUE, label="search on the ST graph")
    ax.semilogy(times[:, 0], times[:, 2], "o-", color=ORANGE, label="one QP for every order")
    ax.set(xlabel="number of blocked regions", ylabel="time [ms]", title="Trying every order doubles with each region")
    save(fig, "time.png")
    return ["| 막힌 구간의 수 | 풀 수 있는 장면 | 같은 순서를 고름 | 탐색이 놓침 | 비용 손해의 최댓값 [%] | 탐색 시간 [ms] | 전수 비교 시간 [ms] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |", *lines]


def smoothing_experiment():
    v_start = 10.0
    raw, sides, _ = search(SCENE, v_start, WANTED)
    lower, upper = corridor(SCENE, sides)
    plans = {"탐색 결과 그대로": raw, "QP로 다듬은 결과": smooth(lower, upper, v_start, WANTED)[0]}
    fig, axes = plt.subplots(1, 3, figsize=(13, 4))
    draw_blocked(axes[0], SCENE)
    lines = []
    for (name, accels), color, label in zip(plans.items(), (ORANGE, BLUE), ("search", "after the QP")):
        s, v = roll_out(accels, v_start)
        jerk = np.diff(np.r_[0.0, accels]) / KNOT
        gap = min(np.min(np.where(side == YIELD, one.bounds(TIMES)[0] - s, s - one.bounds(TIMES)[1])[one.bounds(TIMES)[2]]) for one, side in zip(SCENE, sides))
        lines.append(f"| {name} | {np.abs(accels).max():.2f} | {np.abs(jerk).max():.1f} | {np.sqrt(np.mean(jerk**2)):.2f} | {s[-1]:.1f} | {gap:.2f} |")
        axes[0].plot(TIMES, s, color=color, label=label)
        axes[1].plot(TIMES, v, color=color, label=label)
        axes[2].step(TIMES, np.r_[accels, accels[-1]], where="post", color=color, label=label)
    axes[0].plot(TIMES, v_start * TIMES, "--", color=GRAY, label="constant speed")
    axes[0].set(xlabel="t [s]", ylabel="s [m]", title="ST graph", ylim=(0, 95))
    axes[1].set(xlabel="t [s]", ylabel="speed [m/s]", title="Speed")
    axes[2].set(xlabel="t [s]", ylabel="acceleration [m/s²]", title="Acceleration")
    save(fig, "smoothing.png")
    return ["| 계획 | 최대 가감속 [m/s²] | 최대 저크 [m/s³] | 저크 RMS [m/s³] | 8초 동안 간 거리 [m] | 막힌 구간까지의 여유 [m] |",
            "| --- | ---: | ---: | ---: | ---: | ---: |", *lines]


def draw_blocked(ax, scene):
    for i, one in enumerate(scene):
        t = np.array([one.start, one.end])
        low, high, _ = one.bounds(t)
        ax.fill(np.r_[t, t[::-1]], np.r_[low, high[::-1]], color=RED, alpha=0.25, label=None if i else "blocked")


def timing_experiment():
    """The pedestrian enters earlier or later; only the order of passing decides which plan is best."""
    lines = []
    for start in (2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0):
        every = best_of_all([Blocked(start, start + 2.0, 30.0, 40.0)], 10.0, WANTED)
        cost = {sides[0]: one[1] if one else np.inf for sides, one in every.items()}
        chosen = plan([Blocked(start, start + 2.0, 30.0, 40.0)], 10.0, WANTED)[1][0]
        show = lambda value: f"{value:.0f}" if np.isfinite(value) else "불가능"
        lines.append(f"| {start:g} | {show(cost[YIELD])} | {show(cost[PASS])} | {NAMES[chosen]} |")
    return ["| 보행자가 들어오는 시각 [s] | 양보의 비용 | 먼저 가는 비용 | 탐색의 선택 |", "| ---: | ---: | ---: | --- |", *lines]


def animation():
    accels, _, _ = plan(SCENE, 10.0, WANTED)
    fine = np.arange(0.0, HORIZON, 0.1)
    s, _ = roll_out(accels, 10.0)
    smooth_s = np.interp(fine, TIMES, s)
    cases = [("constant speed", GRAY, 10.0 * fine), ("speed plan", BLUE, smooth_s)]
    fig, axes = plt.subplots(3, 1, figsize=(8, 6), gridspec_kw={"height_ratios": [1, 1, 3.2]})
    cars = []
    for ax, (_, color, _) in zip(axes, cases):
        ax.set(xlim=(-5, 95), ylim=(-5, 5), yticks=[], aspect="equal")
        ax.axhspan(-2.0, 2.0, color="#F3F4F6")
        me = ax.add_patch(Rectangle((0, -0.9), CAR, 1.8, color=color, zorder=5))
        other = ax.add_patch(Rectangle((0, -0.9), CAR, 1.8, color=ORANGE, zorder=4))
        cars.append((me, other, ax.plot([], [], "o", color=RED, markersize=8, zorder=6)[0]))
    draw_blocked(axes[2], SCENE)
    for name, color, line in cases:
        axes[2].plot(fine, line, color=color, alpha=0.35, label=name)
    dots = [axes[2].plot([], [], "o", color=color, markersize=9)[0] for _, color, _ in cases]
    axes[2].set(xlabel="t [s]", ylabel="s [m]", xlim=(0, HORIZON), ylim=(0, 95))
    axes[2].legend(loc="upper left")
    axes[2].grid(alpha=0.3)
    hits = [next((i for i, (t, x) in enumerate(zip(fine, line)) if any(b.bounds(t)[2] and b.bounds(t)[0] < x - 0.1 and x + 0.1 < b.bounds(t)[1] for b in SCENE)), len(fine))
            for _, _, line in cases]

    def draw(k):
        for ax, (me, other, walker), (name, _, line), dot, hit in zip(axes, cars, cases, dots, hits):
            i = min(k, hit)
            me.set_x(line[i] - CAR)
            merge = np.clip((fine[i] - 4.0) / 1.0, 0.0, 1.0)
            other.set_xy((62.0 + 6.0 * (fine[i] - 5.0), 3.0 * (1.0 - merge) - 0.9))
            walker.set_data([33.0], [-2.0 + 2.0 * (fine[i] - 3.0)])
            dot.set_data([fine[i]], [line[i]])
            ax.set_title(f"{name}: " + ("enters the blocked zone" if k >= hit else f"t = {fine[k]:.1f} s"), loc="left", fontsize=10, color=RED if k >= hit else "#111827")

    save_gif(fig, draw, range(len(fine)), RESULTS / "animation.gif")


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 딜레마 존 (2~5초에 막히는 길이 10 m의 횡단보도)", "", *dilemma_experiment(), "", "## 보행자의 시각과 선택 (10 m/s)", "", *timing_experiment(), "",
              "## 탐색과 전수 비교 (무작위 장면)", "", *search_experiment(), "", "## 다듬기 (보행자 뒤에 끼어드는 차)", "", *smoothing_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
