import pathlib
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import save_gif
from idm import Driver, critical_accel, equilibrium_gap, idm, sensitivities, wave_gain
from mobil import CAR_LENGTH, Changing, RingRoad

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
DT = 0.05


def platoon(lead_speed, cars, p=Driver()):
    """Speeds of a line of cars behind a leader with the given speed history, starting at equilibrium."""
    v = np.full(cars, lead_speed[0])
    gap = np.full(cars, equilibrium_gap(lead_speed[0], p))
    speeds = []
    for now, after in zip(lead_speed[:-1], lead_speed[1:]):
        ahead = np.r_[now, v[:-1]]
        new = np.maximum(v + idm(v, gap, ahead, p) * DT, 0.0)
        gap = gap + (ahead + np.r_[after, new[:-1]] - v - new) / 2.0 * DT
        v = new
        speeds.append(v)
    return np.array(speeds)


def ring(cars, length, seconds, p=Driver(), nudge=0.1):
    """Cars on a closed road, evenly spaced except for a small nudge. Returns positions and speeds over time."""
    gap0 = length / cars - CAR_LENGTH
    low, high = 0.0, p.wanted_speed * 0.999
    for _ in range(60):  # Speed whose equilibrium gap fills the ring.
        middle = (low + high) / 2.0
        low, high = (middle, high) if equilibrium_gap(middle, p) < gap0 else (low, middle)
    x = np.arange(cars) * length / cars
    x[0] += nudge
    v, xs, vs = np.full(cars, low), [], []
    for _ in range(round(seconds / DT)):
        gap = (np.roll(x, -1) - x) % length - CAR_LENGTH
        new = np.maximum(v + idm(v, gap, np.roll(v, -1), p) * DT, 0.0)
        x = x + (v + new) / 2.0 * DT
        v = new
        xs.append(x)
        vs.append(v)
    return np.array(xs), np.array(vs), low


def gain_experiment():
    """A leader oscillates by 0.05 m/s; how much larger is the oscillation of each following car?"""
    speed, hesitant, lines, measured = 10.0, Driver(accel=0.6), [], []
    for period in (10.0, 20.0, 30.0, 45.0, 60.0, 90.0):
        omega = 2.0 * np.pi / period
        t = np.arange(0.0, 12.0 * period + 300.0, DT)
        speeds = platoon(speed + 0.05 * np.sin(omega * t), 3, hesitant)
        last = speeds[-round(4.0 * period / DT):]
        size = np.sqrt(2.0) * last.std(axis=0)
        measured.append((period, size[2] / size[1]))
        lines.append(f"| {period:g} | {wave_gain(speed, omega, hesitant):.4f} | {measured[-1][1]:.4f} |")
    period = np.linspace(6.0, 100.0, 300)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    axes[0].plot(period, wave_gain(speed, 2.0 * np.pi / period, hesitant), color=GRAY, label="predicted, a = 0.6")
    axes[0].plot(period, wave_gain(speed, 2.0 * np.pi / period, Driver(accel=2.0)), "--", color=GREEN, label="predicted, a = 2")
    axes[0].plot(*np.array(measured).T, "o", color=BLUE, label="measured, a = 0.6")
    axes[0].axhline(1.0, color=RED, linewidth=1)
    axes[0].set(xlabel="period of the oscillation [s]", ylabel="gain per car", title="Above 1, every car makes it worse")
    t = np.arange(0.0, 240.0, DT)
    lead = speed - 1.0 * np.exp(-0.5 * ((t - 30.0) / 5.0) ** 2)
    speeds = platoon(lead, 40, hesitant)
    for car, color in [(0, "#93C5FD"), (9, BLUE), (19, ORANGE), (39, RED)]:
        axes[1].plot(t[1:], speeds[:, car], color=color, label=f"car {car + 1}")
    axes[1].plot(t, lead, color="#111827", label="leader")
    axes[1].set(xlabel="time [s]", ylabel="speed [m/s]", title="A 1 m/s dip grows along the line")
    save(fig, "gain.png")
    dips = [f"| {car} | {speed - speeds[:, car - 1].min():.2f} |" for car in (1, 5, 10, 20, 40)]
    return ["| 흔들림의 주기 [s] | 예측: 한 대마다 커지는 배율 | 측정 |", "| ---: | ---: | ---: |", *lines], ["| 몇 번째 차 | 속도가 떨어진 폭 [m/s] |", "| ---: | ---: |", *dips]


def grows(task):
    speed, accel = task
    p = Driver(accel=accel)
    cars = 100
    length = cars * (equilibrium_gap(speed, p) + CAR_LENGTH)
    _, v, _ = ring(cars, length, 2400.0, p, nudge=0.01)
    spread = v.std(axis=1)
    return spread[-2000:].mean() > spread[len(spread) // 2 : len(spread) // 2 + 2000].mean()


def measured_critical(speed):
    low, high = 0.3, 4.0
    for _ in range(9):
        middle = (low + high) / 2.0
        low, high = (middle, high) if grows((speed, middle)) else (low, middle)
    return (low + high) / 2.0


def stability_experiment(pool):
    speeds = (5.0, 10.0, 15.0, 20.0, 25.0)
    measured = list(pool.map(measured_critical, speeds))
    v = np.linspace(1.0, 29.0, 150)
    critical = np.array([critical_accel(x) for x in v])
    fig, ax = plt.subplots(figsize=(6.5, 4))
    ax.fill_between(v, 0.0, critical, color=RED, alpha=0.12, label="waves grow")
    ax.fill_between(v, critical, 3.0, color=GREEN, alpha=0.12, label="waves fade")
    ax.plot(v, critical, color=GRAY, label="predicted")
    ax.plot(speeds, measured, "o", color=BLUE, label="measured on a ring of 100 cars")
    ax.set(xlabel="speed [m/s]", ylabel="acceleration parameter a [m/s²]", ylim=(0, 3), title="Hesitant drivers make stop-and-go waves")
    save(fig, "stability.png")
    return ["| 속도 [m/s] | 예측: 안정해지는 a [m/s²] | 측정 [m/s²] |", "| ---: | ---: | ---: |",
            *(f"| {s:g} | {critical_accel(s):.2f} | {m:.2f} |" for s, m in zip(speeds, measured))]


def ring_experiment():
    cars, length, rows = 22, 260.0, []
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.4), sharey=True)
    for ax, accel in zip(axes, (0.6, 2.5)):
        p = Driver(accel=accel)
        x, v, steady = ring(cars, length, 600.0, p, nudge=1.0)
        late = v[-round(200.0 / DT):]
        to_gap, to_speed, _ = sensitivities(steady, p)
        wave = "-"
        if late.std() > 0.1:  # Follow the slowest car of the wave around the ring.
            jam = np.unwrap(x[-round(200.0 / DT):][np.arange(len(late)), late.argmin(axis=1)] % length, period=length)
            wave = f"{np.polyfit(DT * np.arange(len(jam)), jam, 1)[0]:.1f}"
        rows.append(f"| {accel:g} | {critical_accel(steady, p):.2f} | {steady:.2f} | {late.mean():.2f} | {late.min():.2f} ~ {late.max():.2f} | {wave} |")
        keep = slice(0, round(400.0 / DT), 20)
        t = DT * np.arange(len(v))[keep]
        picture = ax.scatter(np.repeat(t, cars), (x[keep] % length).ravel(), c=v[keep].ravel(), s=1, cmap="RdYlBu", vmin=0, vmax=10)
        ax.set(xlabel="time [s]", title=f"a = {accel:g}: " + ("a jam appears from nothing" if late.std() > 0.1 else "the nudge fades away"))
    axes[0].set_ylabel("position on the ring [m]")
    fig.tight_layout()
    fig.colorbar(picture, ax=axes, label="speed [m/s]")
    fig.savefig(RESULTS / "ring.png", dpi=150)
    plt.close(fig)
    return ["| a [m/s²] | 예측: 안정해지는 a | 모두 똑같이 달릴 때의 속도 [m/s] | 실제 평균 속도 [m/s] | 속도의 범위 [m/s] | 정체가 움직이는 속도 [m/s] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: |", *rows]


def mixed_road(seed, changing, cars=24, length=900.0):
    """Two lanes with slow trucks (18 m/s) among cars that want 30 m/s."""
    rng = np.random.default_rng(seed)
    wanted = np.where(rng.permutation(cars) < cars // 4, 18.0, 30.0)
    return RingRoad(length, np.arange(cars) * length / cars, np.arange(cars) % 2, np.full(cars, 15.0), wanted, changing, Driver(accel=1.5))


def lane_run(task):
    seed, politeness, safe, allowed = task
    road = mixed_road(seed, Changing(politeness, 0.2 if allowed else np.inf, safe))
    speeds, smallest = [], np.inf
    for k in range(1200):
        accel = road.step(0.25)
        if k >= 400:
            speeds.append([road.v.mean(), road.v[road.wanted > 20.0].mean(), accel.min()])
            for lane in (0, 1):
                x = np.sort(road.x[road.lane == lane])
                smallest = min(smallest, np.min(np.diff(np.r_[x, x[0] + road.length])) - CAR_LENGTH)
    speeds = np.array(speeds)
    return speeds[:, 0].mean(), speeds[:, 1].mean(), road.changes, max(road.forced, default=0.0), -speeds[:, 2].min(), smallest


def lane_experiment(pool):
    cases = [("차선 변경 없음", 0.0, 3.0, False), ("p = 0 (이기적)", 0.0, 3.0, True), ("p = 0.2", 0.2, 3.0, True), ("p = 1 (남을 나처럼)", 1.0, 3.0, True), ("p = 0, 안전 조건 9", 0.0, 9.0, True)]
    seeds = range(20)
    answers = list(pool.map(lane_run, [(seed, *case[1:]) for case in cases for seed in seeds]))
    lines = []
    for i, (name, _, safe, allowed) in enumerate(cases):
        runs = np.array(answers[i * len(seeds):(i + 1) * len(seeds)])
        lines.append(f"| {name} | {runs[:, 0].mean():.2f} ± {runs[:, 0].std() / np.sqrt(len(runs)):.2f} | {runs[:, 1].mean():.2f} | {runs[:, 2].mean():.0f} | "
                     + (f"{runs[:, 3].max():.2f}" if allowed else "-") + f" | {runs[:, 4].max():.2f} | {runs[:, 5].min():.1f} |")
    return ["| 규칙 | 평균 속도 [m/s] | 승용차의 평균 속도 [m/s] | 차선 변경 횟수 | 변경 순간 뒤차의 최대 감속 [m/s²] | 전체의 최대 감속 [m/s²] | 최소 간격 [m] |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: |", *lines]


def animation():
    """The same ring with hesitant and brisk drivers."""
    cars, length, radius = 22, 260.0, 260.0 / (2.0 * np.pi)
    cases = [(0.6, "a = 0.6 m/s²"), (2.5, "a = 2.5 m/s²")]
    runs = [ring(cars, length, 300.0, Driver(accel=accel), nudge=1.0) for accel, _ in cases]
    fig, axes = plt.subplots(1, 2, figsize=(8, 4.3))
    dots = []
    for ax in axes:
        ax.add_patch(plt.Circle((0, 0), radius, fill=False, color="#E5E7EB", linewidth=12))
        ax.set(xlim=(-50, 50), ylim=(-50, 50), aspect="equal", xticks=[], yticks=[])
        dots.append(ax.scatter(np.zeros(cars), np.zeros(cars), c=np.zeros(cars), cmap="RdYlBu", vmin=0, vmax=10, s=70, edgecolors="#111827", linewidths=0.6, zorder=5))

    def draw(k):
        for ax, dot, (_, name), (x, v, _) in zip(axes, dots, cases, runs):
            angle = x[k] / radius
            dot.set_offsets(np.column_stack([radius * np.cos(angle), radius * np.sin(angle)]))
            dot.set_array(v[k])
            ax.set_title(f"{name}, t = {k * DT:.0f} s\nslowest {v[k].min():.1f} m/s, fastest {v[k].max():.1f} m/s", fontsize=10)

    save_gif(fig, draw, range(0, round(300.0 / DT), 50), RESULTS / "animation.gif", fps=12)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    with ProcessPoolExecutor() as pool:
        stability, lanes = stability_experiment(pool), lane_experiment(pool)
    gains, dips = gain_experiment()
    tables = ["## 흔들림의 배율 (10 m/s, a = 0.6 m/s²)", "", *gains, "", "## 앞차가 1 m/s 늦췄다가 돌아올 때", "", *dips, "", "## 안정 경계", "", *stability, "",
              "## 둘레 260 m의 원형 도로에 22대", "", *ring_experiment(), "", "## 차선 변경 (900 m 두 차로에 24대, 4분의 1은 트럭)", "", *lanes, ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
