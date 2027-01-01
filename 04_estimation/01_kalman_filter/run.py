import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import save_gif
from kalman import constant_velocity, expected_error, predict, steady_gain, update

RESULTS = pathlib.Path(__file__).parent / "results"
DT, ACCEL_STD, GPS_STD = 0.1, 1.0, 1.5
H, R = np.array([[1.0, 0.0]]), np.array([[GPS_STD**2]])
RUNS, STEPS, SETTLE = 200, 600, 200
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def simulate(rng):
    """True states and GPS readings, with shapes (2, STEPS, RUNS) and (1, STEPS, RUNS)."""
    F, _ = constant_velocity(DT, ACCEL_STD)
    x = np.array([np.zeros(RUNS), 10.0 + rng.normal(size=RUNS)])
    states = []
    for _ in range(STEPS):
        x = F @ x + np.array([[DT**2 / 2.0], [DT]]) * rng.normal(0.0, ACCEL_STD, RUNS)
        states.append(x)
    states = np.stack(states, axis=1)
    return states, states[:1] + rng.normal(0.0, GPS_STD, (1, STEPS, RUNS))


def run_filter(states, readings, accel_std):
    """Filter all runs at once; they share one covariance because it ignores the readings."""
    F, Q = constant_velocity(DT, accel_std)
    x, P = np.array([np.zeros(RUNS), np.full(RUNS, 10.0)]), np.diag([1e-6, 1.0])
    errors, nees, stds, gains = [], [], [], []
    for k in range(STEPS):
        x, P = predict(x, P, F, Q)
        gains.append((P @ H.T / (H @ P @ H.T + R))[:, 0])
        x, P = update(x, P, readings[:, k], H, R)
        error = x - states[:, k]
        errors.append(error)
        nees.append(np.sum(error * np.linalg.solve(P, error), axis=0))
        stds.append(np.sqrt(np.diag(P)))
    return np.array(errors), np.array(nees), np.array(stds), np.array(gains), P


def gain_experiment(states, readings):
    errors, _, stds, gains, _ = run_filter(states, readings, ACCEL_STD)
    predicted = steady_gain(DT, ACCEL_STD, GPS_STD)
    measured = errors[SETTLE:].std(axis=(0, 2))
    t = DT * np.arange(STEPS)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    axes[0].plot(t, gains[:, 0], color=BLUE, label="position gain")
    axes[0].plot(t, gains[:, 1], color=GREEN, label="velocity gain")
    for value in predicted:
        axes[0].axhline(value, color=ORANGE, linestyle="--", label="closed form" if value == predicted[0] else None)
    axes[0].set(xlabel="time [s]", ylabel="Kalman gain", title="The gain settles without seeing any data")
    axes[1].plot(t, readings[0, :, 0] - states[0, :, 0], ".", color="#D1D5DB", markersize=4, label="GPS error")
    axes[1].plot(t, errors[:, 0, 0], color=BLUE, label="filter error")
    axes[1].fill_between(t, -2.0 * stds[:, 0], 2.0 * stds[:, 0], color=BLUE, alpha=0.15, label="filter's own 2 sigma")
    axes[1].set(xlabel="time [s]", ylabel="position error [m]", title="One run")
    save(fig, "gain.png")
    inside = np.mean(np.abs(errors[SETTLE:, 0]) < 2.0 * stds[SETTLE:, :1])
    return ["| 값 | 예측 | 측정 |", "| --- | ---: | ---: |",
            f"| 위치 이득 | {predicted[0]:.4f} | {gains[-1, 0]:.4f} |",
            f"| 속도 이득 [1/s] | {predicted[1]:.4f} | {gains[-1, 1]:.4f} |",
            f"| 위치 오차의 표준편차 [m] | {GPS_STD * np.sqrt(predicted[0]):.3f} | {measured[0]:.3f} |",
            f"| 2 sigma 안에 든 비율 | 0.954 | {inside:.3f} |"]


def consistency_experiment(states, readings):
    F, Q_true = constant_velocity(DT, ACCEL_STD)
    scales = np.array([0.03, 0.1, 0.3, 1.0, 3.0, 10.0, 30.0])
    rows, table = [], []
    for scale in scales:
        errors, nees, _, gains, P = run_filter(states, readings, ACCEL_STD * scale)
        real = expected_error(F, H, gains[-1][:, None], Q_true, R)
        rows.append((np.sqrt(real[0, 0]), np.sqrt(np.mean(errors[SETTLE:, 0] ** 2)),
                     np.trace(np.linalg.solve(P, real)), nees[SETTLE:].mean()))
        table.append(f"| {scale:g} | {rows[-1][0]:.3f} | {rows[-1][1]:.3f} | {rows[-1][2]:.2f} | {rows[-1][3]:.2f} |")
    rows = np.array(rows)
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, column, label in [(axes[0], 0, "position RMSE [m]"), (axes[1], 2, "mean NEES")]:
        ax.semilogx(scales, rows[:, column], "--", color=ORANGE, label="predicted")
        ax.semilogx(scales, rows[:, column + 1], "o", color=BLUE, label="measured")
        ax.set(xlabel="assumed / true acceleration noise", ylabel=label)
    axes[0].axhline(GPS_STD, color=GRAY, label="GPS only")
    axes[0].set(title="Accuracy", ylim=(0.0, None))
    axes[1].axhline(2.0, color=GRAY, label="consistent (n = 2)")
    axes[1].set(title="Honesty", yscale="log")
    save(fig, "consistency.png")
    return ["| 가정한 잡음 / 실제 잡음 | 예측 RMSE [m] | 측정 RMSE [m] | 예측 NEES | 측정 NEES |",
            "| ---: | ---: | ---: | ---: | ---: |", *table]


def animation(states, readings):
    """The same drive seen by three filters that assume different acceleration noise."""
    cases = [(0.03, RED, "trusts the model too much"), (1.0, BLUE, "knows the true noise"), (30.0, ORANGE, "trusts GPS too much")]
    runs = [run_filter(states, readings, ACCEL_STD * scale) for scale, _, _ in cases]
    gps, x = readings[0, :, 0] - states[0, :, 0], np.linspace(-5.0, 5.0, 400)
    fig, axes = plt.subplots(3, 1, figsize=(8, 5.4), sharex=True)
    artists = []
    for ax, (_, color, _) in zip(axes, cases):
        ax.axvline(0.0, color="#111827", linewidth=1)
        ax.set(xlim=(-5, 5), ylim=(0, 1.15), yticks=[])
        artists.append((ax.plot([], [], color=color, linewidth=2)[0], ax.plot([], [], "o", color=GRAY, markersize=6)[0]))
    axes[-1].set_xlabel("position relative to the real car [m]   (dot: GPS reading, curve: what the filter believes)")

    def draw(k):
        for ax, (scale, _, note), (errors, _, stds, _, _), (curve, dot) in zip(axes, cases, runs, artists):
            error, std = errors[k, 0, 0], stds[k, 0]
            curve.set_data(x, np.exp(-0.5 * ((x - error) / std) ** 2))
            dot.set_data([gps[k]], [0.05])
            ax.set_title(f"assumed noise x {scale:g}: {note}. error {error:+.2f} m = {abs(error) / std:.1f} sigma", loc="left", fontsize=10)

    save_gif(fig, draw, range(100, 200), RESULTS / "animation.gif", fps=8)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    data = simulate(np.random.default_rng(0))
    tables = ["## 정상 상태 이득", "", *gain_experiment(*data), "",
              "## 잡음을 잘못 가정했을 때", "", *consistency_experiment(*data), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation(*data)
