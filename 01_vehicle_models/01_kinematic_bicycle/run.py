import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import Car, save_gif
from adlab.vehicle import State, VehicleParams, step
from integrators import euler, midpoint, rk4

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = VehicleParams()
SPEED, RADIUS = 10.0, 25.0
STEER = np.arctan(PARAMS.wheelbase / RADIUS)
BLUE, RED, GREEN = "#2563EB", "#DC2626", "#059669"


def integrate(method, dt):
    """Drive one full circle and return the trajectory and its largest position error."""
    steps = round(2.0 * np.pi * RADIUS / SPEED / dt)
    poses = [np.zeros(3)]
    for _ in range(steps):
        poses.append(method(poses[-1], SPEED, STEER, PARAMS.wheelbase, dt))
    poses = np.array(poses)
    angle = SPEED / RADIUS * dt * np.arange(steps + 1)
    error = np.hypot(poses[:, 0] - RADIUS * np.sin(angle), poses[:, 1] - RADIUS * (1.0 - np.cos(angle)))
    return poses, error.max()


def integration_experiment():
    dts = np.array([0.005, 0.01, 0.05, 0.1, 0.2, 0.5])
    methods = [("Euler", euler, RED), ("midpoint", midpoint, BLUE), ("RK4", rk4, GREEN)]
    errors = {name: np.array([integrate(method, dt)[1] for dt in dts]) for name, method, _ in methods}
    rate = SPEED / RADIUS
    predicted = {"Euler": SPEED * dts, "midpoint": 2.0 * RADIUS * (rate * dts) ** 2 / 24.0}

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    angle = np.linspace(0.0, 2.0 * np.pi, 200)
    axes[0].plot(RADIUS * np.sin(angle), RADIUS * (1.0 - np.cos(angle)), "--", color="#6B7280", label="exact")
    for name, method, color in methods[:2]:
        poses, _ = integrate(method, 0.5)
        axes[0].plot(poses[:, 0], poses[:, 1], "o-", color=color, markersize=3, label=name)
    axes[0].set(xlabel="x [m]", ylabel="y [m]", title="One circle, dt = 0.5 s", aspect="equal")
    for name, _, color in methods:
        axes[1].loglog(dts, errors[name], "o", color=color, label=f"{name}, measured")
        if name in predicted:
            axes[1].loglog(dts, predicted[name], "--", color=color, label=f"{name}, predicted")
    axes[1].set(xlabel="time step dt [s]", ylabel="max position error [m]", title="R = 25 m, v = 10 m/s")
    save(fig, "integration.png")
    return ["| dt [s] | Euler 예측 [m] | Euler 측정 [m] | 중점법 예측 [m] | 중점법 측정 [m] | RK4 측정 [m] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: |",
            *(f"| {dt:g} | {predicted['Euler'][i]:.3f} | {errors['Euler'][i]:.3f} | {predicted['midpoint'][i]:.1e} "
              f"| {errors['midpoint'][i]:.1e} | {errors['RK4'][i]:.1e} |" for i, dt in enumerate(dts))]


def steer_lag_experiment():
    """Step the steering command and measure the 63 % rise time of the actual angle."""
    rows = []
    fig, ax = plt.subplots(figsize=(7, 4))
    limit = np.rad2deg(PARAMS.max_steer_rate * PARAMS.steer_lag)
    for command, color in [(5.0, GREEN), (12.0, BLUE), (30.0, RED)]:
        dt, state, angles = 0.001, State(v=SPEED), [0.0]
        for _ in range(1500):
            state = step(state, 0.0, np.deg2rad(command), PARAMS, dt)
            angles.append(np.rad2deg(state.steer))
        target = command * (1.0 - np.exp(-1.0))
        saturated = max(0.0, command - limit)
        if target <= saturated:
            predicted = target / np.rad2deg(PARAMS.max_steer_rate)
        else:
            predicted = (saturated / np.rad2deg(PARAMS.max_steer_rate)
                         + PARAMS.steer_lag * np.log((command - saturated) / (command - target)))
        rows.append(f"| {command:g} | {predicted:.3f} | {np.argmax(np.array(angles) >= target) * dt:.3f} |")
        ax.plot(dt * np.arange(len(angles)), angles, color=color, label=f"command {command:g} deg")
    ax.set(xlabel="time [s]", ylabel="steering angle [deg]", title="Steering actuator step response")
    save(fig, "steering.png")
    return ["| 조향 명령 [deg] | 예측 63% 도달 시간 [s] | 측정 [s] |", "| ---: | ---: | ---: |", *rows]


def animation():
    """One circle with a large time step: Euler spirals out, the midpoint method stays on the circle."""
    cases = [("Euler", euler, RED), ("midpoint", midpoint, BLUE)]
    runs, angle = [integrate(method, 0.5)[0] for _, method, _ in cases], np.linspace(0.0, 2.0 * np.pi, 200)
    fig, axes = plt.subplots(1, 2, figsize=(9, 4.6))
    artists = []
    for ax, (_, _, color) in zip(axes, cases):
        ax.plot(RADIUS * np.sin(angle), RADIUS * (1.0 - np.cos(angle)), "--", color="#6B7280")
        ax.set(xlim=(-38, 38), ylim=(-12, 66), aspect="equal", xlabel="x [m]")
        artists.append((ax.plot([], [], "o-", color=color, markersize=3)[0], Car(ax, color)))

    def draw(k):
        for ax, (name, _, _), poses, (trail, car) in zip(axes, cases, runs, artists):
            i = min(k, len(poses) - 1)
            turned = SPEED / RADIUS * 0.5 * i
            error = np.hypot(poses[i, 0] - RADIUS * np.sin(turned), poses[i, 1] - RADIUS * (1.0 - np.cos(turned)))
            trail.set_data(*poses[:i + 1, :2].T)
            car.set(*poses[i], STEER)
            ax.set_title(f"{name}, dt = 0.5 s: error {error:.2f} m")

    save_gif(fig, draw, range(len(runs[0]) + 6), RESULTS / "animation.gif", fps=5)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 적분 방법과 위치 오차", "", *integration_experiment(), "",
              "## 조향 액추에이터의 계단 응답", "", *steer_lag_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
