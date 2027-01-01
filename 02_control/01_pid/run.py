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
from pid import LateralPID

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = VehicleParams()
SPEED = 10.0
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def stability_experiment():
    kps = np.array([0.05, 0.1, 0.2, 0.3, 0.4, 0.6])
    lag_only = PARAMS.steer_lag * kps
    sampled = [boundary(lambda kd: spectral_radius([kp, kd * SPEED, 0.0], SPEED, PARAMS) < 1.0, 0.3, 0.0, 1e-4)
               for kp in kps]
    measured = [boundary(lambda kd: decays(LateralPID(kp, 0.0, kd), SPEED, PARAMS), 0.3, 0.0, 1e-3) for kp in kps]

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for kd, color in [(0.0, RED), (0.06, ORANGE), (0.15, BLUE)]:
        log = simulate(LateralPID(0.2, 0.0, kd), straight(), State(y=0.5, v=SPEED), PARAMS)
        axes[0].plot(log.t, log.lateral_error, color=color, label=f"$k_d$ = {kd:g}")
    axes[0].set(xlabel="time [s]", ylabel="lateral error e [m]", title="Straight road, $k_p$ = 0.2, v = 10 m/s",
                xlim=(0, 10), ylim=(-3, 3))
    axes[1].plot(kps, lag_only, "--", color=GRAY, label=r"predicted: lag only ($\tau k_p$)")
    axes[1].plot(kps, sampled, "--", color=GREEN, label="predicted: lag + control period")
    axes[1].plot(kps, measured, "o", color=BLUE, label="measured")
    axes[1].set(xlabel="$k_p$ [rad/m]", ylabel="critical $k_d$ [rad s/m]", title="Stability boundary, v = 10 m/s")
    save(fig, "stability.png")
    return ["| $k_p$ | 예측: 조향 지연만, $\\tau k_p$ | 예측: 제어 주기 포함 | 측정 |", "| ---: | ---: | ---: | ---: |",
            *(f"| {k:g} | {a:.3f} | {b:.3f} | {m:.3f} |" for k, a, b, m in zip(kps, lag_only, sampled, measured))]


def steady_error_experiment():
    path, radius = arc(), 50.0
    rows = []
    fig, ax = plt.subplots(figsize=(7, 4))
    for kp, ki, color in [(0.1, 0.0, RED), (0.2, 0.0, ORANGE), (0.4, 0.0, BLUE), (0.2, 0.05, GREEN)]:
        log = simulate(LateralPID(kp, ki, 0.15), path, State(v=SPEED), PARAMS)
        predicted = 0.0 if ki else -np.arctan(PARAMS.wheelbase / radius) / kp
        rows.append(f"| {kp:g} | {ki:g} | {predicted:.3f} | {np.mean(log.lateral_error[-40:]):.3f} |")
        ax.plot(log.t, log.lateral_error, color=color, label=f"$k_p$ = {kp:g}, $k_i$ = {ki:g}")
    ax.set(xlabel="time [s]", ylabel="lateral error e [m]", title="Constant curve, R = 50 m, v = 10 m/s")
    save(fig, "steady_error.png")
    return ["| $k_p$ | $k_i$ | 예측 정상 오차 [m] | 측정 [m] |", "| ---: | ---: | ---: | ---: |", *rows]


def animation():
    cases = [(f"$k_d$ = {kd:g}: {note}", color, simulate(LateralPID(0.2, 0.0, kd), straight(), State(y=1.0, v=SPEED), PARAMS))
             for kd, color, note in [(0.0, RED, "no damping, swings wider and wider"), (0.06, ORANGE, "slow to settle"), (0.15, BLUE, "settles")]]
    driving_gif(RESULTS / "animation.gif", straight(), cases, 9.0, (-5, 5))


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 안정 경계", "", *stability_experiment(), "",
              "## 일정한 곡률에서의 정상 오차", "", *steady_error_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
