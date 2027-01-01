import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import save_gif
from eskf import BA, BG, ESKF, GRAVITY, P, TH, ImuNoise, exp_so3, log_so3

RESULTS = pathlib.Path(__file__).parent / "results"
DT, GPS_EVERY, GPS_STD, SPEED = 0.01, 100, 1.0, 10.0
NOISE, RUNS = ImuNoise(), 60
START_STD = np.repeat([1.0, 0.5, np.deg2rad(3.0), 0.05, np.deg2rad(0.1)], 3)
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def trajectory(duration, curving):
    """Poses and noise-free IMU readings that reproduce them exactly under discrete integration."""
    steps = round(duration / DT)
    t = DT * np.arange(steps + 1)
    yaw = 0.6 * np.sin(0.3 * t) * curving
    pitch, roll = 0.04 * np.sin(0.2 * t) * curving, 0.03 * np.sin(0.5 * t) * curving
    R = np.array([exp_so3([0, 0, a]) @ exp_so3([0, b, 0]) @ exp_so3([c, 0, 0]) for a, b, c in zip(yaw, pitch, roll)])
    v = SPEED * R[:, :, 0]
    world = np.diff(v, axis=0) / DT
    p = np.vstack([np.zeros(3), np.cumsum(v[:-1] * DT + 0.5 * world * DT**2, axis=0)])
    accel = np.einsum("kji,kj->ki", R[:-1], world - GRAVITY)
    gyro = np.array([log_so3(a.T @ b) / DT for a, b in zip(R[:-1], R[1:])])
    return p, v, R, accel, gyro


def estimate(truth, seed, outage_after=np.inf):
    """Run the filter from a random initial error; rows hold (error, own std, NEES) once per second."""
    rng = np.random.default_rng(seed)
    p, v, R, accel, gyro = truth
    start = START_STD * rng.normal(size=15)
    ba, bg = start[BA].copy(), start[BG].copy()
    eskf = ESKF(p[0] - start[:3], v[0] - start[3:6], R[0] @ exp_so3(-start[TH]), np.diag(START_STD**2), NOISE)
    rows = []
    for k in range(len(accel)):
        eskf.predict(accel[k] + ba + rng.normal(0.0, NOISE.accel, 3), gyro[k] + bg + rng.normal(0.0, NOISE.gyro, 3), DT)
        ba = ba + rng.normal(0.0, NOISE.accel_bias * np.sqrt(DT), 3)
        bg = bg + rng.normal(0.0, NOISE.gyro_bias * np.sqrt(DT), 3)
        if (k + 1) % GPS_EVERY == 0:
            if (k + 1) * DT <= outage_after:
                eskf.update_position(p[k + 1] + rng.normal(0.0, GPS_STD, 3), GPS_STD)
            error = eskf.error(p[k + 1], v[k + 1], R[k + 1], ba, bg)
            rows.append(np.concatenate([error, np.sqrt(np.diag(eskf.cov)), [error @ np.linalg.solve(eskf.cov, error)]]))
    return np.array(rows)


def drift_experiment():
    """Dead reckoning on a straight road with exactly one error switched on."""
    p, v, R, accel, gyro = trajectory(60.0, curving=0.0)
    tilt, accel_bias, gyro_bias, g = np.deg2rad(0.1), 0.01, np.deg2rad(0.01), 9.81
    cases = [("기울기 0.1 deg", "tilt 0.1 deg", tilt, 0.0, 0.0, lambda t: g * tilt * t**2 / 2, BLUE),
             ("가속도 편향 0.01 m/s²", "accel bias 0.01 m/s²", 0.0, accel_bias, 0.0, lambda t: accel_bias * t**2 / 2, GREEN),
             ("자이로 편향 0.01 deg/s", "gyro bias 0.01 deg/s", 0.0, 0.0, gyro_bias, lambda t: g * gyro_bias * t**3 / 6, RED)]
    t, rows = DT * np.arange(1, len(accel) + 1), []
    fig, ax = plt.subplots(figsize=(7, 4))
    for name, label, angle, ba, bg, formula, color in cases:
        eskf = ESKF(p[0], v[0], exp_so3(np.array([0.0, angle, 0.0])), np.eye(15))
        drift = []
        for k in range(len(accel)):
            eskf.predict(accel[k] + [ba, 0.0, 0.0], gyro[k] + [0.0, bg, 0.0], DT)
            drift.append(np.linalg.norm(eskf.p - p[k + 1]))
        ax.loglog(t, drift, color=color, label=label)
        ax.loglog(t, formula(t), "--", color=GRAY)
        rows += [f"| {name} | {s} | {formula(s):.2f} | {drift[round(s / DT) - 1]:.2f} |" for s in (10, 30, 60)]
    ax.set(xlabel="time without GPS [s]", ylabel="position error [m]", title="Dead reckoning (dashed: predicted)",
           xlim=(1, 60), ylim=(1e-3, None))
    save(fig, "drift.png")
    return ["| 오차의 원인 | 시간 [s] | 예측 [m] | 측정 [m] |", "| --- | ---: | ---: | ---: |", *rows]


def observability_experiment():
    rows, curves = [], {}
    for name, label, curving in [("직선, 등속", "straight, constant speed", 0.0), ("S자", "S-curve", 1.0)]:
        runs = np.array([estimate(trajectory(60.0, curving), seed) for seed in range(RUNS)])
        errors, stds, nees = runs[:, :, :15], runs[:, :, 15:30], runs[:, :, 30]
        curves[label] = runs
        last = lambda index: np.sqrt(np.mean(errors[:, -10:, index] ** 2))
        rows.append(f"| {name} | {last(P):.2f} | {np.rad2deg(last(8)):.2f} | {np.rad2deg(stds[:, -10:, 8].mean()):.2f} "
                    f"| {np.rad2deg(last(slice(6, 8))):.3f} | {last(BA):.4f} | {nees[:, 10:].mean():.1f} |")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    t = np.arange(1, 61)
    for (label, runs), color in zip(curves.items(), [RED, BLUE]):
        axes[0].plot(t, np.rad2deg(np.sqrt(np.mean(runs[:, :, 8] ** 2, axis=0))), color=color, label=label)
        axes[0].plot(t, np.rad2deg(runs[:, :, 23].mean(axis=0)), "--", color=color)
        axes[1].plot(t, runs[:, :, 30].mean(axis=0), color=color, label=label)
    axes[0].set(xlabel="time [s]", ylabel="yaw error RMS [deg]", title="Yaw (dashed: filter's own std)", ylim=(0, None))
    axes[1].axhline(15.0, color=GRAY, linestyle="--", label="consistent (n = 15)")
    axes[1].set(xlabel="time [s]", ylabel="mean NEES", title=f"Consistency over {RUNS} runs", ylim=(0, None))
    save(fig, "observability.png")
    return ["| 주행 | 위치 RMSE (축별) [m] | 방향각 RMSE [deg] | 필터가 믿는 방향각 표준편차 [deg] | 기울기 RMSE [deg] "
            "| 가속도 편향 RMSE [m/s²] | NEES 평균 (일관되면 15) |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: |", *rows]


def outage_experiment():
    truth, rows = trajectory(120.0, 1.0), []
    runs = np.array([estimate(truth, seed, outage_after=60.0) for seed in range(RUNS)])
    distance = np.linalg.norm(runs[:, :, :2], axis=2)
    own = np.sqrt(np.sum(runs[:, :, 15:17] ** 2, axis=2)).mean(axis=0)
    rms = np.sqrt(np.mean(distance**2, axis=0))
    for lost in (0, 5, 10, 30, 60):
        rows.append(f"| {lost} | {rms[59 + lost]:.2f} | {own[59 + lost]:.2f} |")
    return ["| GPS가 끊긴 시간 [s] | 수평 위치 RMSE [m] | 필터가 믿는 값 [m] |", "| ---: | ---: | ---: |", *rows]


def animation():
    """GPS stops after 60 s; the error and the filter's own 2 sigma grow together."""
    truth = trajectory(120.0, 1.0)
    rows = estimate(truth, 1, outage_after=60.0)
    real = truth[0][GPS_EVERY::GPS_EVERY, :2]
    guess, own = real - rows[:, :2], rows[:, 15:17]
    angle = np.linspace(0.0, 2.0 * np.pi, 60)
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2), width_ratios=[1.6, 1])
    line, = axes[0].plot([], [], color=GRAY, label="real")
    trail, = axes[0].plot([], [], color=BLUE, label="ESKF")
    ellipse, = axes[0].plot([], [], color=BLUE, linewidth=1, label="own 2 sigma")
    dot, = axes[0].plot([], [], "o", color=GRAY)
    axes[0].set(aspect="equal", xlabel="x [m]", ylabel="y [m]")
    axes[0].legend(loc="upper left")
    time, distance = np.arange(1, 121), np.hypot(*rows[:, :2].T)
    error, = axes[1].plot([], [], color=BLUE, label="error")
    belief, = axes[1].plot([], [], "--", color=GRAY, label="filter's own std")
    axes[1].axvline(60.0, color=RED, linewidth=1)
    axes[1].set(xlim=(30, 120), ylim=(0, 1.1 * max(distance.max(), np.hypot(*own.T).max())), xlabel="time [s]", ylabel="horizontal error [m]")
    axes[1].legend(loc="upper left")

    def draw(k):
        line.set_data(*real[:k + 1].T)
        trail.set_data(*guess[:k + 1].T)
        ellipse.set_data(guess[k, 0] + 2.0 * own[k, 0] * np.cos(angle), guess[k, 1] + 2.0 * own[k, 1] * np.sin(angle))
        dot.set_data(real[k:k + 1, 0], real[k:k + 1, 1])
        error.set_data(time[:k + 1], distance[:k + 1])
        belief.set_data(time[:k + 1], np.hypot(*own[:k + 1].T))
        axes[0].set(xlim=(real[k, 0] - 200.0, real[k, 0] + 200.0), ylim=(real[k, 1] - 120.0, real[k, 1] + 120.0),
                    title=f"t = {time[k]} s, " + ("GPS once per second" if time[k] <= 60 else f"no GPS for {time[k] - 60} s"))

    save_gif(fig, draw, range(40, 120), RESULTS / "animation.gif", fps=8)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## IMU만으로 달릴 때의 오차", "", *drift_experiment(), "",
              "## 주행 방식과 관측 가능성", "", *observability_experiment(), "",
              "## GPS가 끊겼을 때", "", *outage_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
