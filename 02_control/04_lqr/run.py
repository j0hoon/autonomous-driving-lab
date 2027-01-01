import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import driving_gif
from adlab.path import arc, straight
from adlab.simulation import simulate
from adlab.vehicle import State, VehicleParams
from lqr import LQR

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = VehicleParams()
SPEED = 10.0
BLUE, ORANGE, RED, GREEN = "#2563EB", "#EA580C", "#DC2626", "#059669"


def without_feedforward(lqr):
    return lambda state, path: (0.0, float(-lqr.gain @ np.array([*path.errors(state), state.steer])))


def feedforward_experiment():
    path, radius = arc(), 50.0
    rows = []
    fig, ax = plt.subplots(figsize=(7, 4))
    for r, color in [(1.0, GREEN), (10.0, BLUE), (100.0, RED)]:
        lqr = LQR(PARAMS, SPEED, r=r)
        plain = simulate(without_feedforward(lqr), path, State(v=SPEED), PARAMS)
        full = simulate(lqr, path, State(v=SPEED), PARAMS)
        k1, k2, k3 = lqr.gain
        predicted = -(1.0 + k3) * np.arctan(PARAMS.wheelbase / radius) / k1
        rows.append(f"| {r:g} | {k1:.3f} | {k2:.3f} | {k3:.3f} | {predicted:.3f} "
                    f"| {np.mean(plain.lateral_error[-40:]):.3f} | {np.mean(full.lateral_error[-40:]):.3f} |")
        ax.plot(plain.t, plain.lateral_error, "--", color=color, label=f"r = {r:g}, feedback only")
        ax.plot(full.t, full.lateral_error, color=color, label=f"r = {r:g}, with feedforward")
    ax.set(xlabel="time [s]", ylabel="lateral error e [m]", title="Constant curve, R = 50 m, v = 10 m/s")
    save(fig, "feedforward.png")
    return ["| r | $K_1$ | $K_2$ | $K_3$ | 예측: 피드백만 [m] | 측정: 피드백만 [m] | 측정: 피드포워드 포함 [m] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |", *rows]


def recovers(lqr, y0):
    log = simulate(lqr, straight(), State(y=y0, v=SPEED), PARAMS)
    return np.max(np.abs(log.lateral_error[-40:])) < 0.1


def saturation_experiment():
    rows = []
    for r in (0.1, 1.0, 10.0, 100.0):
        lqr = LQR(PARAMS, SPEED, r=r)
        onset = PARAMS.max_steer_rate * PARAMS.steer_lag / lqr.gain[0]
        failed = [y0 for y0 in np.arange(0.1, 10.01, 0.1) if not recovers(lqr, y0)]
        rows.append(f"| {r:g} | {lqr.gain[0]:.3f} | {onset:.2f} | {f'{failed[0]:.1f}' if failed else '10까지 없음'} |")

    fig, ax = plt.subplots(figsize=(7, 4))
    for r, color in [(0.1, RED), (1.0, ORANGE), (10.0, BLUE)]:
        log = simulate(LQR(PARAMS, SPEED, r=r), straight(), State(y=2.0, v=SPEED), PARAMS)
        ax.plot(log.t, log.lateral_error, color=color, label=f"r = {r:g}")
    ax.set(xlabel="time [s]", ylabel="lateral error e [m]", title="Straight road, 2 m initial offset, v = 10 m/s",
           xlim=(0, 10))
    save(fig, "saturation.png")
    return ["| r | $K_1$ | 예측: 조향 속도 포화 시작 [m] | 측정: 복귀 실패 시작 [m] |", "| ---: | ---: | ---: | ---: |", *rows]


def animation():
    cases = [(f"r = {r:g}: {note}", color, simulate(LQR(PARAMS, SPEED, r=r), straight(), State(y=2.0, v=SPEED), PARAMS))
             for r, color, note in [(0.1, RED, "cheap steering, asks for more than the actuator can do"), (1.0, ORANGE, "fast"), (10.0, BLUE, "calm")]]
    driving_gif(RESULTS / "animation.gif", straight(), cases, 8.0, (-4, 4))


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 피드포워드와 정상 오차", "", *feedforward_experiment(), "",
              "## 초기 오차와 포화", "", *saturation_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
