import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle

from adlab.animation import save_gif
from safety_filter import Limits, headway_barrier, rss_barrier, rss_distance, safe_command

RESULTS = pathlib.Path(__file__).parent / "results"
LIMITS, DT = Limits(), 0.01
SHARP = 50.0  # alpha that waits until the last moment, still slow enough for the control period
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def drive(gap, v, barrier, alpha, wanted, v_lead=0.0, lead_accel=0.0, delay=0.0, seconds=20.0):
    """Follow a car (or approach a wall). Returns t, gap, v, acceleration and barrier value; a negative gap is a crash."""
    waiting, rows = [None] * round(delay / DT), []
    for k in range(round(seconds / DT)):
        command = wanted(v)
        if barrier:
            h = barrier(gap, v, v_lead)
            command = safe_command(command, h, alpha, LIMITS)
        waiting.append(command)
        command = waiting.pop(0)
        accel = wanted(v) if command is None else command
        rows.append((k * DT, gap, v, accel, h[0] if barrier else np.nan))
        next_v, next_lead = max(v + accel * DT, 0.0), max(v_lead + lead_accel * DT, 0.0)
        gap += (v_lead + next_lead - v - next_v) / 2.0 * DT
        v, v_lead = next_v, next_lead
    return np.array(rows).T


def cruise(speed):
    return lambda v: np.clip(speed - v, -LIMITS.brake, LIMITS.accel)


def wall_experiment():
    """A fixed headway asks for more braking than exists at high speed; the stopping distance never does."""
    headway, alpha, rows, lines = 1.0, 1.0, [], []
    for speed in (5.0, 10.0, 13.0, 15.0, 20.0, 25.0):
        predicted = speed / headway / np.e
        gap = 60.0 + speed * 3.0
        runs = [drive(gap, speed, b, alpha, cruise(speed), seconds=30.0) for b in (headway_barrier(headway), rss_barrier(0.0))]
        h, v = runs[0][4], runs[0][2]
        asked = np.max((v - alpha * h) / headway)
        rows.append((speed, predicted, asked, runs[0][1].min(), runs[1][1].min()))
        lines.append(f"| {speed:g} | {predicted:.2f} | {asked:.2f} | {rows[-1][3]:.2f} | {rows[-1][4]:.3f} |")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for name, barrier, color in [("headway barrier", headway_barrier(headway), ORANGE), ("stopping-distance barrier", rss_barrier(0.0), BLUE)]:
        t, d, v, a, _ = drive(80.0, 20.0, barrier, alpha, cruise(20.0), seconds=12.0)
        moving = np.arange(len(t)) <= np.argmax((v < 0.05) | (t == t[-1]))
        axes[0].plot(d[moving], v[moving], color=color, label=name)
        axes[1].plot(t[moving & (d >= 0.0)], a[moving & (d >= 0.0)], color=color, label=name)
    v = np.linspace(0.0, 21.0, 100)
    axes[0].plot(v**2 / (2.0 * LIMITS.brake), v, "--", color=GRAY, label="full braking just stops in time")
    axes[0].axvline(0.0, color=RED, label="wall")
    axes[0].set(xlabel="gap to the wall [m]", ylabel="speed [m/s]", title="Approaching a wall at 20 m/s", xlim=(80, -12))
    axes[1].axhline(-LIMITS.brake, color=RED, linestyle="--", label="braking limit")
    axes[1].set(xlabel="time [s]", ylabel="acceleration [m/s²]", title="The headway barrier hits the brake limit")
    save(fig, "wall.png")
    return ["| 속도 [m/s] | 예측: 필요한 감속 [m/s²] | 측정: 요구한 감속 [m/s²] | 시간 간격 장벽의 최소 간격 [m] | 제동거리 장벽의 최소 간격 [m] |",
            "| ---: | ---: | ---: | ---: | ---: |", *lines]


def alpha_experiment():
    speed, lines = 20.0, []
    fig, ax = plt.subplots(figsize=(7, 4))
    for alpha, color in [(0.3, GREEN), (0.5, GRAY), (1.0, BLUE), (3.0, ORANGE), (10.0, RED)]:
        predicted = speed**2 / (2.0 * LIMITS.brake) + speed / alpha
        t, gap, v, a, _ = drive(160.0, speed, rss_barrier(0.0), alpha, lambda v: 0.0, seconds=60.0)
        start = gap[np.argmax(a < -1e-6)]
        lines.append(f"| {alpha:g} | {predicted:.1f} | {start:.1f} | {-a.min():.2f} | {t[np.argmax(v < 0.5)] - t[np.argmax(a < -1e-6)]:.1f} |")
        ax.plot(gap, -a, color=color, label=f"alpha = {alpha:g}")
    ax.set(xlabel="gap to the wall [m]", ylabel="braking [m/s²]", xlim=(110, 0), title="alpha decides how early the filter steps in")
    save(fig, "alpha.png")
    return ["| $\\alpha$ [1/s] | 예측: 개입하는 간격 [m] | 측정 [m] | 최대 감속 [m/s²] | 개입부터 정지까지 [s] |", "| ---: | ---: | ---: | ---: | ---: |", *lines]


def delay_experiment():
    """A wall appears exactly at the distance that the barrier calls safe."""
    speed, lines = 20.0, []
    for delay in (0.0, 0.1, 0.3, 0.5, 1.0):
        short, full = (rss_distance(speed, 0.0, assumed, LIMITS) for assumed in (0.0, delay))
        flat = drive(short, speed, rss_barrier(0.0), SHARP, lambda v: 0.0, delay=delay)[1].min()
        honest = drive(full, speed, rss_barrier(delay), SHARP, lambda v: LIMITS.accel, delay=delay)[1].min()
        lines.append(f"| {delay:g} | {-speed * delay:.1f} | {flat:.2f} | {full:.1f} | {honest:.2f} |")
    return ["| 반응 지연 [s] | 예측: 지연을 무시한 장벽의 최소 간격 [m] | 측정 [m] | RSS 거리 [m] | RSS 장벽의 최소 간격 [m] |",
            "| ---: | ---: | ---: | ---: | ---: |", *lines]


def headway_limits():
    """Up to which speed does the headway barrier stay within the brakes, and when does the car hit the wall?"""
    headway, lines = 1.0, []

    def highest(holds):
        good, bad = 1.0, 60.0
        for _ in range(20):
            middle = (good + bad) / 2.0
            good, bad = (middle, bad) if holds(middle) else (good, middle)
        return good

    for alpha in (1.001, 3.0, 10.0, 50.0):
        def run(speed):
            return drive(headway * speed + speed / alpha + 5.0, speed, headway_barrier(headway), alpha, lambda v: 0.0, seconds=30.0)
        within = highest(lambda speed: run(speed)[3].min() > -0.999 * LIMITS.brake)
        safe = highest(lambda speed: run(speed)[1].min() > -0.05)
        x = alpha * headway
        lines.append(f"| {alpha:.3g} | {LIMITS.brake * headway * x ** (1.0 / (x - 1.0)):.1f} | {within:.1f} | {safe:.1f} |")
    return ["| $\\alpha$ [1/s] | 예측: 제동 한계에 닿는 속도 [m/s] | 측정 [m/s] | 벽에 부딪히기 시작하는 속도 [m/s] |", "| ---: | ---: | ---: | ---: |", *lines]


def left_over(speed, delay, brake):
    """Predicted smallest gap when we start at the RSS distance and the car ahead brakes more gently than assumed."""
    at_the_end = speed**2 / 2.0 * (1.0 / brake - 1.0 / LIMITS.lead_brake)
    if brake >= LIMITS.brake:
        return at_the_end
    # We brake harder than the car ahead, so the gap is smallest earlier, when both speeds are equal.
    closing = (LIMITS.accel + brake) * delay
    return rss_distance(speed, speed, delay, LIMITS) - closing * delay / 2.0 - closing**2 / (2.0 * (LIMITS.brake - brake))


def lead_experiment():
    """RSS response: the car ahead brakes, we still accelerate during the delay and then brake fully."""
    speed, delay, offsets, fig_rows = 25.0, 0.5, np.array([-10.0, -5.0, -2.0, 0.0, 5.0, 10.0]), []
    for brake in (8.0, 6.0, 4.0):
        respond = lambda gap, v, v_lead: (-np.inf, 0.0, 1.0)
        gaps = [drive(rss_distance(speed, speed, delay, LIMITS) + offset, speed, respond, 1.0, lambda v: LIMITS.accel,
                      v_lead=speed, lead_accel=-brake, delay=delay)[1].min() for offset in offsets]
        fig_rows.append((brake, gaps))
    fig, ax = plt.subplots(figsize=(7, 4))
    for i, (brake, _) in enumerate(fig_rows):
        ax.plot(offsets, offsets + left_over(speed, delay, brake), "--", color=GRAY, label=None if i else "predicted")
    for (brake, gaps), color in zip(fig_rows, (RED, ORANGE, BLUE)):
        ax.plot(offsets, gaps, "o", color=color, label=f"car ahead brakes at {brake:g} m/s²")
    ax.axhline(0.0, color="#111827", linewidth=1)
    ax.set(xlabel="starting gap minus RSS distance [m]", ylabel="smallest gap [m]", title="RSS is exactly enough, and only in the worst case")
    save(fig, "lead.png")
    return ["| 처음 간격 − RSS 거리 [m] | " + " | ".join(f"앞차 감속 {brake:g} m/s²" for brake, _ in fig_rows) + " |", "| ---: | ---: | ---: | ---: |",
            "| 0 (예측) | " + " | ".join(f"{left_over(speed, delay, brake):.2f}" for brake, _ in fig_rows) + " |",
            *(f"| {offset:g} | " + " | ".join(f"{gaps[i]:.2f}" for _, gaps in fig_rows) + " |" for i, offset in enumerate(offsets))]


def capacity_experiment():
    length, alpha, lines = 4.5, 1.0, []
    for delay in (0.3, 1.0):
        for speed in (5.0, 10.0, 20.0, 30.0):
            base = rss_distance(speed, speed, delay, LIMITS)
            predicted = base + speed / alpha
            gap = drive(predicted + 20.0, speed, rss_barrier(delay), alpha, cruise(speed + 5.0), v_lead=speed, delay=0.0, seconds=60.0)[1][-1]
            lines.append(f"| {delay:g} | {speed:g} | {base:.1f} | {predicted:.1f} | {gap:.1f} | {3600.0 * speed / (gap + length):.0f} |")
    return ["| 반응 시간 [s] | 속도 [m/s] | RSS 거리 [m] | 예측: 유지하는 간격 [m] | 측정 [m] | 차로당 교통량 [대/시] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: |", *lines]


def animation():
    """Three cars approach the same wall with the same wish to keep 20 m/s."""
    cases = [("no filter", GRAY, None), ("headway barrier", ORANGE, headway_barrier(1.0)), ("stopping-distance barrier", BLUE, rss_barrier(0.0))]
    runs = [drive(80.0, 20.0, barrier, 1.0, cruise(20.0), seconds=10.0) for _, _, barrier in cases]
    fig, axes = plt.subplots(3, 1, figsize=(8, 4.2), sharex=True)
    cars = []
    for ax, (_, color, _) in zip(axes, cases):
        ax.axvspan(0.0, 3.0, color=RED, alpha=0.8)
        ax.set(xlim=(-88, 3), ylim=(-2.2, 2.2), yticks=[], aspect="equal")
        cars.append(ax.add_patch(Rectangle((0, -0.9), 4.5, 1.8, color=color)))
    axes[-1].set_xlabel("position, the wall is at 0 [m]")

    def draw(k):
        for ax, car, (name, _, _), (_, gap, v, a, _) in zip(axes, cars, cases, runs):
            crashed = np.argmax(gap < 0.0) if gap.min() < -0.05 else len(gap)
            i = min(k, crashed)
            car.set_x(-max(gap[i], 0.0) - 4.5)
            state = f"hits the wall at {v[crashed]:.1f} m/s" if k >= crashed else f"{v[i]:4.1f} m/s, braking {abs(min(a[i], 0.0)):.1f} m/s²"
            ax.set_title(f"{name}: {state}", loc="left", fontsize=10, color=RED if k >= crashed else "#111827")

    save_gif(fig, draw, range(0, 1000, 10), RESULTS / "animation.gif")


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 벽 앞에서 멈추기 (시간 간격 1초, alpha = 1)", "", *wall_experiment(), "", "## 시간 간격 장벽의 한계 (시간 간격 1초)", "", *headway_limits(), "", "## alpha와 개입 시점 (20 m/s)", "", *alpha_experiment(), "",
              "## 반응 지연 (20 m/s에서 벽이 갑자기 나타난다)", "", *delay_experiment(), "", "## 앞차의 급제동 (25 m/s, 반응 지연 0.5초)", "", *lead_experiment(), "",
              "## 따라갈 때의 간격 (alpha = 1)", "", *capacity_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
