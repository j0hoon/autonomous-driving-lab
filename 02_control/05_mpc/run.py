import pathlib
import sys
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "04_lqr"))

from adlab.animation import driving_gif
from adlab.path import s_curve, straight
from adlab.simulation import CONTROL_DT, metrics, simulate
from adlab.stability import spectral_radius
from adlab.vehicle import State, VehicleParams
from lqr import LQR
from mpc import MPC

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = VehicleParams()
SPEED = 10.0
BLUE, ORANGE, GREEN = "#2563EB", "#EA580C", "#059669"


def first_move_gain(mpc):
    """Feedback gain of the first command when no constraint is active."""
    hessian = mpc.weighted_input @ mpc.from_input + mpc.r * np.eye(mpc.horizon)
    return np.linalg.solve(hessian, mpc.weighted_input @ mpc.free)[0]


def horizon_experiment():
    lqr = LQR(PARAMS, SPEED)
    horizons = [3, 5, 10, 15, 20, 30, 50]
    rows, differences = [], []
    for n in horizons:
        mpc = MPC(PARAMS, SPEED, horizon=n)
        gain = first_move_gain(mpc)
        differences.append(100.0 * np.linalg.norm(gain - lqr.gain) / np.linalg.norm(lqr.gain))
        m = metrics(simulate(mpc, s_curve(), State(v=SPEED), PARAMS))
        rows.append(f"| {n} | {n * CONTROL_DT:g} | {differences[-1]:.2f} | {spectral_radius(gain, SPEED, PARAMS):.3f} "
                    f"| {m['lateral_rms_m']:.4f} | {m['compute_mean_ms']:.2f} |")
    m = metrics(simulate(lqr, s_curve(), State(v=SPEED), PARAMS))
    rows.append(f"| LQR | - | 0 | {spectral_radius(lqr.gain, SPEED, PARAMS):.3f} | {m['lateral_rms_m']:.4f} "
                f"| {m['compute_mean_ms']:.2f} |")
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.semilogy(horizons, differences, "o-", color=BLUE, label="gain difference from LQR")
    ax.set(xlabel="horizon N [steps]", ylabel="difference [%]", title="MPC approaches LQR, v = 10 m/s")
    save(fig, "horizon.png")
    return ["| N | 예측 시간 [s] | LQR 게인과의 차이 [%] | 최대 고윳값 크기 | S자 횡오차 RMS [m] | 계산 시간 평균 [ms] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: |", *rows]


def constraint_experiment():
    unaware = replace(PARAMS, max_steer_rate=np.inf)
    weights = {"q_lateral": 10.0, "r": 1.0}
    controllers = {
        "LQR": (LQR(PARAMS, SPEED, **weights), GREEN),
        "MPC, angle limit only": (MPC(unaware, SPEED, **weights), ORANGE),
        "MPC, angle + rate limits": (MPC(PARAMS, SPEED, **weights), BLUE),
    }
    rows = []
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for y0 in (0.5, 1.0, 2.0, 3.0):
        cells = []
        for name, (controller, color) in controllers.items():
            log = simulate(controller, straight(), State(y=y0, v=SPEED), PARAMS)
            failed = np.max(np.abs(log.lateral_error[-40:])) > 0.1
            cells.append("실패" if failed else f"{metrics(log)['lateral_rms_m']:.3f}")
            if y0 == 2.0:
                axes[0].plot(log.t, log.lateral_error, color=color, label=name)
                axes[1].plot(log.t, np.rad2deg(log.steer), color=color, label=name)
        rows.append(f"| {y0:g} | {' | '.join(cells)} |")
    axes[0].set(xlabel="time [s]", ylabel="lateral error e [m]", title="2 m initial offset, v = 10 m/s", xlim=(0, 6))
    axes[1].set(xlabel="time [s]", ylabel="steering angle [deg]", title="Steering", xlim=(0, 6))
    save(fig, "constraints.png")
    return ["| 초기 오차 [m] | LQR | MPC, 조향각 제약만 | MPC, 조향각과 조향 속도 제약 |", "| ---: | ---: | ---: | ---: |", *rows]


def animation():
    weights = {"q_lateral": 10.0, "r": 1.0}
    controllers = [("LQR: knows no limits", GREEN, LQR(PARAMS, SPEED, **weights)),
                   ("MPC: knows the angle limit only", ORANGE, MPC(replace(PARAMS, max_steer_rate=np.inf), SPEED, **weights)),
                   ("MPC: knows the angle and rate limits", BLUE, MPC(PARAMS, SPEED, **weights))]
    cases = [(title, color, simulate(controller, straight(), State(y=3.0, v=SPEED), PARAMS)) for title, color, controller in controllers]
    driving_gif(RESULTS / "animation.gif", straight(), cases, 8.0, (-5, 5))


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 예측 구간과 LQR", "", *horizon_experiment(), "",
              "## 제약의 효과 (횡오차 RMS [m])", "", *constraint_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
