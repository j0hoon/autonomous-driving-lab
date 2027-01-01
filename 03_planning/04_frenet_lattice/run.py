import pathlib
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import trapezoid

from adlab.animation import Car, save_gif
from adlab.path import arc, straight
from adlab.road import Road, draw_road, obstacle_road
from lattice import LatticePlanner, drive, evaluate, quintic, to_cartesian

RESULTS = pathlib.Path(__file__).parent / "results"
BLUE, ORANGE, GREEN = "#2563EB", "#EA580C", "#059669"
SPEED, WIDTH = 10.0, 3.5
CURVE_RADIUS = 50.0


def lane_change_experiment():
    """One lane change of 3.5 m at 10 m/s on a straight and on a left curve."""
    none = np.zeros((0, 3))
    roads = {"straight": Road(straight(), 4.0, none), "curve": Road(arc(CURVE_RADIUS, 40.0, 150.0), 4.0, none)}
    rows, curves = [], {}
    for duration in (2.0, 3.0, 4.0, 5.0, 6.0):
        t = np.linspace(0.0, duration, 401)
        coefficients = quintic((0.0, 0.0, 0.0), (np.array(WIDTH), 0.0, 0.0), duration)
        jerk = trapezoid(evaluate(coefficients, t, 3) ** 2, t)
        coarse = np.linspace(0.0, duration, 41)
        peaks = {}
        for name, road in roads.items():
            _, _, _, curvature, speed = to_cartesian(road, coarse, 60.0 + SPEED * coarse, evaluate(coefficients, coarse))
            accel = speed**2 * curvature
            peaks[name] = np.abs(accel).max()
            curves[name, duration] = coarse, accel
        flat = 10.0 / np.sqrt(3.0) * WIDTH / duration**2
        rows.append(f"| {duration:g} | {flat:.2f} | {peaks['straight']:.2f} | {flat + SPEED**2 / CURVE_RADIUS:.2f} "
                    f"| {peaks['curve']:.2f} | {720.0 * WIDTH**2 / duration**5:.2f} | {jerk:.2f} |")
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.8), sharey=True)
    for ax, name in zip(axes, roads):
        for duration, color in ((3.0, ORANGE), (4.0, BLUE), (6.0, GREEN)):
            ax.plot(*curves[name, duration], color=color, label=f"T = {duration:g} s")
        ax.set(xlabel="t [s]", title={"straight": "straight road", "curve": f"left curve, R = {CURVE_RADIUS:g} m"}[name])
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("lateral acceleration [m/s²]")
    axes[0].legend()
    fig.tight_layout()
    fig.savefig(RESULTS / "lane_change.png", dpi=150)
    plt.close(fig)
    return ["| T [s] | 예측: 직선 [m/s²] | 측정: 직선 | 예측: 곡선 [m/s²] | 측정: 곡선 | 예측: jerk² 적분 | 측정: jerk² 적분 |",
            "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |", *rows]


def sampling_experiment():
    road = obstacle_road()
    rows, logs = [], {}
    for count in (3, 5, 9, 17, 33, 65):
        planner = LatticePlanner(road, np.linspace(-road.half_width, road.half_width, count))
        elapsed = []
        for _ in range(20):
            start = time.perf_counter()
            planner.plan((0.0, SPEED, 0.0), (0.0, 0.0, 0.0))
            elapsed.append(time.perf_counter() - start)
        log = drive(planner, 170.0)
        logs[count] = log
        head = f"| {count} | {len(planner.offset)} | {1e3 * np.median(elapsed):.1f} |"
        head += f" {'실패' if drive(planner, 170.0, keep_previous=False) is None else '완주'} |"
        if log is None:
            rows.append(f"{head} 실패 | - | - | - |")
            continue
        t, s, d, s_jerk, d_jerk = log.T
        x, y, yaw, _, _ = to_cartesian(road, t, s, d)
        rows.append(f"{head} {np.sqrt(np.mean(d**2)):.2f} | {np.sum(s_jerk**2 + d_jerk**2) * (t[1] - t[0]):.1f} "
                    f"| {s[-1] / t[-1]:.2f} | {road.car_clearance(x, y, yaw).min():.2f} |")

    planner = LatticePlanner(road, np.linspace(-road.half_width, road.half_width, 17))
    _, _, x, y, feasible, _ = planner.candidates((20.0, SPEED, 0.0), (0.0, 0.0, 0.0))
    fig, axes = plt.subplots(2, 1, figsize=(12, 6))
    draw_road(axes[0], road, 100.0)
    axes[0].set(xlim=(0.0, 100.0))
    for i in range(len(x)):
        axes[0].plot(x[i], y[i], color=GREEN if feasible[i] else "#FCA5A5", linewidth=0.6, zorder=2 if feasible[i] else 1)
    axes[0].set_title("candidates at s = 20 m (green: feasible, red: rejected)")
    draw_road(axes[1], road)
    for count, color in ((9, ORANGE), (33, BLUE)):
        if logs[count] is not None:
            axes[1].plot(*road.to_xy(logs[count][:, 1], logs[count][:, 2]), color=color, label=f"{count} offsets")
    axes[1].set_title("driven path, replanning every 0.2 s")
    axes[1].legend(loc="upper center", bbox_to_anchor=(0.5, -0.45), ncols=3)
    fig.tight_layout()
    fig.savefig(RESULTS / "avoidance.png", dpi=150)
    plt.close(fig)
    return ["| 횡방향 후보 | 전체 후보 | 계획 시간 [ms] | 직전 궤적을 안 쓸 때 | 횡위치 RMS [m] | jerk² 적분 | 평균 속도 [m/s] | 최소 여유 [m] |",
            "| ---: | ---: | ---: | --- | ---: | ---: | ---: | ---: |", *rows]


def animation():
    """Candidates at every replanning step: rejected, feasible and chosen."""
    from matplotlib.collections import LineCollection

    road = obstacle_road()
    planner = LatticePlanner(road, np.linspace(-road.half_width, road.half_width, 9))
    fig, ax = plt.subplots(figsize=(9, 3.2))
    draw_road(ax, road, 200.0)
    rejected, feasible = (ax.add_collection(LineCollection([], colors=c, linewidths=0.8)) for c in ("#FCA5A5", GREEN))
    chosen, = ax.plot([], [], color=ORANGE, linewidth=2.5)
    driven, = ax.plot([], [], color=BLUE, linewidth=2)
    car, track, memory = Car(ax, BLUE), [], {"s": (0.0, SPEED, 0.0), "d": (0.0, 0.0, 0.0), "plan": None, "age": 0.0}

    def draw(_):
        _, _, x, y, good, _ = planner.candidates(memory["s"], memory["d"])
        lines = np.stack([x, y], axis=-1)
        rejected.set_segments(lines[~good])
        feasible.set_segments(lines[good])
        new = planner.plan(memory["s"], memory["d"])
        if new is not None:
            memory.update(plan=new, age=0.0)
        plan, t = memory["plan"], np.linspace(memory["age"], memory["plan"].duration, 40)
        px, py, yaw, _, _ = to_cartesian(road, t, evaluate(plan.s, t), evaluate(plan.d, t))
        chosen.set_data(px, py)
        track.append((px[0], py[0]))
        driven.set_data(*np.array(track).T)
        car.set(px[0], py[0], yaw[0])
        ax.set(xlim=(px[0] - 12.0, px[0] + 58.0), title=f"{good.sum()} of {len(good)} candidates are feasible")
        memory["age"] += 0.2
        memory["s"], memory["d"] = plan.state(memory["age"])

    save_gif(fig, draw, range(72), RESULTS / "animation.gif", fps=8)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 차선 변경 시간과 횡가속도 (폭 3.5 m, 10 m/s)", "", *lane_change_experiment(), "",
              "## 후보 수 (장애물 3개, 0.2초마다 재계획)", "", *sampling_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
