import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import Car, save_gif
from dynamic_bicycle import GRAVITY, DynamicParams, linear_tire, magic_formula, simulate

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = DynamicParams()
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def kinematic_yaw_rate(steer, vx):
    return vx * np.tan(steer) / PARAMS.wheelbase


def speed_experiment():
    steer = np.deg2rad(0.5)
    speeds = np.array([5.0, 10.0, 15.0, 20.0, 25.0, 30.0])
    kinematic = kinematic_yaw_rate(steer, speeds)
    predicted = speeds * steer / (PARAMS.wheelbase + PARAMS.understeer * speeds**2)
    measured = np.array([simulate(steer, v, PARAMS, magic_formula)[-1, 1] for v in speeds])

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    axes[0].plot(speeds, np.rad2deg(kinematic), "--", color=GRAY, label="kinematic")
    axes[0].plot(speeds, np.rad2deg(predicted), "--", color=GREEN, label="predicted (understeer)")
    axes[0].plot(speeds, np.rad2deg(measured), "o", color=BLUE, label="dynamic, measured")
    axes[0].set(xlabel="speed [m/s]", ylabel="steady yaw rate [deg/s]", title="Steering angle 0.5 deg")
    for v, color in [(5.0, GREEN), (15.0, BLUE), (30.0, RED)]:
        history = simulate(steer, v, PARAMS, magic_formula, duration=2.0)[:, 1]
        axes[1].plot(np.linspace(0.0, 2.0, len(history)), history / kinematic_yaw_rate(steer, v), color=color,
                     label=f"v = {v:g} m/s")
    axes[1].set(xlabel="time [s]", ylabel="yaw rate / kinematic yaw rate", title="Step steering response")
    save(fig, "speed.png")
    return ["| v [m/s] | Kinematic [deg/s] | 예측 [deg/s] | 측정 [deg/s] | Kinematic의 과대평가 [%] |",
            "| ---: | ---: | ---: | ---: | ---: |",
            *(f"| {v:g} | {np.rad2deg(k):.2f} | {np.rad2deg(p):.2f} | {np.rad2deg(m):.2f} | {100 * (k / m - 1):.1f} |"
              for v, k, p, m in zip(speeds, kinematic, predicted, measured))]


def grip_experiment():
    vx = 15.0
    angles = np.array([1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0])
    results = {}
    for name, tire in [("linear", linear_tire), ("nonlinear", magic_formula)]:
        results[name] = np.array([vx * simulate(np.deg2rad(a), vx, PARAMS, tire)[-1, 1] for a in angles])
    kinematic = vx * kinematic_yaw_rate(np.deg2rad(angles), vx)
    limit = PARAMS.friction * GRAVITY

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    slip = np.deg2rad(np.linspace(0.0, 15.0, 200))
    load = PARAMS.mass * GRAVITY * PARAMS.rear / PARAMS.wheelbase
    for name, tire, color in [("linear", linear_tire, GREEN), ("magic formula", magic_formula, BLUE)]:
        axes[0].plot(np.rad2deg(slip), -tire(slip, PARAMS.front_stiffness, load, PARAMS) / 1000.0, color=color,
                     label=name)
    axes[0].axhline(PARAMS.friction * load / 1000.0, color=RED, linestyle="--", label="friction limit")
    axes[0].set(xlabel="slip angle [deg]", ylabel="lateral force magnitude [kN]", title="Front tire", ylim=(0, 15))
    axes[1].plot(angles, kinematic, "--", color=GRAY, label="kinematic")
    axes[1].plot(angles, results["linear"], "o-", color=GREEN, label="dynamic, linear tire")
    axes[1].plot(angles, results["nonlinear"], "o-", color=BLUE, label="dynamic, magic formula")
    axes[1].axhline(limit, color=RED, linestyle="--", label=r"friction limit $\mu g$")
    axes[1].set(xlabel="steering angle [deg]", ylabel="lateral acceleration [m/s$^2$]", title="v = 15 m/s",
                ylim=(0, 16))
    save(fig, "grip.png")
    return ["| 조향각 [deg] | Kinematic [m/s²] | 선형 타이어 [m/s²] | Magic formula [m/s²] |", "| ---: | ---: | ---: | ---: |",
            *(f"| {a:g} | {k:.2f} | {l:.2f} | {n:.2f} |"
              for a, k, l, n in zip(angles, kinematic, results["linear"], results["nonlinear"]))]


def animation():
    """Same steering angle and speed: the kinematic car asks for more grip than the tires have."""
    vx, steer, dt = 20.0, np.deg2rad(4.0), 0.001
    states = simulate(steer, vx, PARAMS, magic_formula, duration=6.0)
    time = dt * np.arange(len(states))
    motions = [("kinematic", GRAY, np.zeros(len(states)), np.full(len(states), kinematic_yaw_rate(steer, vx))),
               ("dynamic", BLUE, *states.T)]
    fig, axes = plt.subplots(1, 2, figsize=(9, 4.4), width_ratios=[1.2, 1])
    axes[0].set(xlim=(-10, 90), ylim=(-8, 88), aspect="equal", xlabel="x [m]", ylabel="y [m]", title="20 m/s, steering 4 deg")
    axes[1].axhline(PARAMS.friction * GRAVITY, color=RED, linestyle="--", label=r"friction limit $\mu g$")
    axes[1].set(xlim=(0, 6), ylim=(0, 12), xlabel="time [s]", ylabel="speed x yaw rate [m/s$^2$]")
    artists = []
    for name, color, vy, rate in motions:
        yaw = np.cumsum(rate) * dt
        x = np.cumsum(vx * np.cos(yaw) - vy * np.sin(yaw)) * dt
        y = np.cumsum(vx * np.sin(yaw) + vy * np.cos(yaw)) * dt
        artists.append((x, y, yaw, vx * rate, axes[0].plot([], [], color=color, label=name)[0], Car(axes[0], color),
                        axes[1].plot([], [], color=color, label=name)[0]))
    axes[0].legend(loc="upper left")
    axes[1].legend(loc="lower right")

    def draw(k):
        for x, y, yaw, accel, trail, car, curve in artists:
            trail.set_data(x[:k + 1:20], y[:k + 1:20])
            car.set(x[k], y[k], yaw[k], steer)
            curve.set_data(time[:k + 1:20], accel[:k + 1:20])

    save_gif(fig, draw, range(0, len(states), 100), RESULTS / "animation.gif")


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = [f"언더스티어 계수 {PARAMS.understeer:.5f} s²/m, 마찰 한계 {PARAMS.friction * GRAVITY:.2f} m/s²", "",
              "## 속도와 정상 요 각속도 (조향각 0.5 deg)", "", *speed_experiment(), "",
              "## 조향각과 정상 횡가속도 (v = 15 m/s)", "", *grip_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
