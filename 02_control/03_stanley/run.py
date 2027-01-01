import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import driving_gif
from adlab.path import arc, straight
from adlab.simulation import simulate
from adlab.stability import boundary, decays, spectral_radius
from adlab.vehicle import State, VehicleParams
from stanley import Stanley

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = VehicleParams()
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def front_error(log):
    return log.lateral_error + PARAMS.wheelbase * np.sin(log.heading_error)


def linear_gain(k, v):
    return [k / v, 1.0 + k * PARAMS.wheelbase / v, 0.0]


def convergence_experiment(ax):
    rows = []
    for v, color in [(5.0, GREEN), (10.0, BLUE), (15.0, ORANGE)]:
        log = simulate(Stanley(PARAMS.wheelbase, 0.5), straight(300.0), State(y=0.5, v=v), PARAMS)
        error = front_error(log)
        rows.append(f"| {v:g} | 2.00 | {log.t[np.argmax(error < 0.5 / np.e)]:.2f} |")
        ax.plot(log.t, error, color=color, label=f"v = {v:g} m/s")
    t = np.linspace(0.0, 10.0, 100)
    ax.plot(t, 0.5 * np.exp(-0.5 * t), "--", color=GRAY, label="predicted $e^{-kt}$")
    ax.set(xlabel="time [s]", ylabel="front axle error $e_f$ [m]", title="Straight road, k = 0.5 /s", xlim=(0, 10))
    return ["| v [m/s] | 예측 시간 상수 1/k [s] | 측정 [s] |", "| ---: | ---: | ---: |", *rows]


def stability_experiment(ax):
    speeds = np.array([5.0, 10.0, 15.0, 20.0, 25.0])
    margin = PARAMS.steer_lag * speeds - PARAMS.wheelbase
    lag_only = [v / m if m > 0 else np.inf for v, m in zip(speeds, margin)]
    sampled = [boundary(lambda k: spectral_radius(linear_gain(k, v), v, PARAMS) < 1.0, 0.1, 60.0, 1e-3)
               for v in speeds]
    measured = [boundary(lambda k: decays(Stanley(PARAMS.wheelbase, k), v, PARAMS), 0.5, 60.0, 0.02) for v in speeds]
    ax.plot(speeds, lag_only, "--", color=GRAY, label="predicted: lag only")
    ax.plot(speeds, sampled, "--", color=GREEN, label="predicted: lag + control period")
    ax.plot(speeds, measured, "o", color=BLUE, label="measured")
    ax.set(xlabel="speed v [m/s]", ylabel="critical gain k [1/s]", title="Stability boundary", ylim=(0, 60))
    return ["| v [m/s] | 예측: 조향 지연만 [1/s] | 예측: 제어 주기 포함 [1/s] | 측정 [1/s] |", "| ---: | ---: | ---: | ---: |",
            *(f"| {v:g} | {'항상 안정' if np.isinf(a) else f'{a:.1f}'} | {b:.2f} | {m:.2f} |"
              for v, a, b, m in zip(speeds, lag_only, sampled, measured))]


def curve_experiment():
    rows = []
    fig, ax = plt.subplots(figsize=(7, 4))
    for radius, color in [(25.0, RED), (50.0, ORANGE), (100.0, BLUE)]:
        path = arc(radius, length=min(150.0, 4.0 * radius))
        log = simulate(Stanley(PARAMS.wheelbase, 1.0), path, State(v=10.0), PARAMS)
        predicted = radius - np.sqrt(radius**2 - PARAMS.wheelbase**2)
        rows.append(f"| {radius:g} | {predicted:.3f} | {np.mean(log.lateral_error[-10:]):.3f} |")
        ax.plot(log.t, log.lateral_error, color=color, label=f"R = {radius:g} m")
    ax.set(xlabel="time [s]", ylabel="rear axle error e [m]", title="Constant curve, k = 1.0 /s, v = 10 m/s")
    save(fig, "curve.png")
    return ["| R [m] | 예측 뒷바퀴 오차 [m] | 측정 [m] |", "| ---: | ---: | ---: |", *rows]


def animation():
    cases = [(f"v = {v:g} m/s, k = 0.5 /s", color, simulate(Stanley(PARAMS.wheelbase, 0.5), straight(300.0), State(y=3.0, v=v), PARAMS))
             for v, color in [(5.0, GREEN), (10.0, BLUE), (15.0, ORANGE)]]
    driving_gif(RESULTS / "animation.gif", straight(300.0), cases, 9.0, (-2, 5))


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    tables = ["## 수렴 시간", "", *convergence_experiment(axes[0]), "",
              "## 안정 경계", "", *stability_experiment(axes[1]), "",
              "## 일정한 곡률에서의 정상 오차", "", *curve_experiment(), ""]
    save(fig, "stability.png")
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
