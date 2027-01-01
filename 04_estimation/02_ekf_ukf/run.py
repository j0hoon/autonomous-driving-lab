import pathlib
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import Car, save_gif
from adlab.vehicle import wrap_angle
from filters import EKF, UKF, motion, measure, sigma_points

RESULTS = pathlib.Path(__file__).parent / "results"
WHEELBASE, DT, STEPS, RUNS = 2.7, 0.1, 300, 100
INPUT_COV = np.diag([0.3**2, np.deg2rad(1.0) ** 2])
LANDMARKS = np.array([[20.0, 15.0], [45.0, -10.0], [60.0, 30.0]])
RANGE_STD, BEARING_STD, HEADING_STD = 0.3, np.deg2rad(2.0), np.deg2rad(30.0)
R = np.diag([RANGE_STD**2, BEARING_STD**2])
GRAY, BLUE, ORANGE, RED = "#6B7280", "#2563EB", "#EA580C", "#DC2626"
FILTERS = [("EKF", EKF(), RED), ("UKF", UKF(), BLUE)]


def transform_experiment():
    """Mean of x = r cos(theta) at r = 20 m for growing bearing uncertainty."""
    distance, degrees = 20.0, np.array([5.0, 10.0, 20.0, 30.0, 45.0, 60.0])
    rng, rows = np.random.default_rng(0), []
    for sigma in np.deg2rad(degrees):
        points, weights = sigma_points(np.array([distance, 0.0]), np.diag([RANGE_STD**2, sigma**2]), kappa=1.0)
        sampled = np.mean(rng.normal(distance, RANGE_STD, 10**6) * np.cos(rng.normal(0.0, sigma, 10**6)))
        rows.append((distance * np.exp(-(sigma**2) / 2.0), sampled, distance, weights @ (points[:, 0] * np.cos(points[:, 1]))))
    rows = np.array(rows)
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot(degrees, rows[:, 0], "--", color=GRAY, label="exact")
    ax.plot(degrees, rows[:, 1], "s", color=GRAY, label="1e6 samples")
    ax.plot(degrees, rows[:, 2], "o-", color=RED, label="EKF (tangent)")
    ax.plot(degrees, rows[:, 3], "o-", color=BLUE, label="UKF (sigma points)")
    ax.set(xlabel="bearing std [deg]", ylabel="mean of r cos(theta) [m]", title="One nonlinear transform, r = 20 m")
    save(fig, "transform.png")
    return ["| 방위각 표준편차 [deg] | 정확한 평균 [m] | 표본 평균 [m] | EKF [m] | UKF [m] |",
            "| ---: | ---: | ---: | ---: | ---: |",
            *(f"| {d:g} | {a:.3f} | {b:.3f} | {c:.3f} | {e:.3f} |" for d, (a, b, c, e) in zip(degrees, rows))]


def drive(estimator, position_std, seed, track=None):
    """One run on an S-shaped drive; landmarks are seen one at a time in turn."""
    rng = np.random.default_rng(seed)
    P = np.diag([position_std**2, position_std**2, HEADING_STD**2])
    truth, x = np.zeros(3), np.sqrt(np.diag(P)) * rng.normal(size=3)
    errors, nees, elapsed = [], [], 0.0
    for k in range(STEPS):
        command = np.array([3.0, np.deg2rad(8.0) * np.sin(0.3 * k * DT)])
        truth = motion(truth, command + rng.normal(size=2) * np.sqrt(np.diag(INPUT_COV)), WHEELBASE, DT)
        landmark = LANDMARKS[k % len(LANDMARKS)]
        z = measure(truth, landmark) + rng.normal(size=2) * [RANGE_STD, BEARING_STD]
        start = time.perf_counter()
        x, P = estimator.predict(x, P, command, WHEELBASE, DT, INPUT_COV)
        x, P = estimator.update(x, P, z, landmark, R)
        elapsed += time.perf_counter() - start
        error = x - truth
        error[2] = wrap_angle(error[2])
        errors.append(error)
        nees.append(error @ np.linalg.solve(P, error))
        if track is not None:
            track.append((truth, x, P))
    return np.array(errors), np.array(nees), elapsed / STEPS * 1e3


def position_experiment():
    table, curves = [], {}
    for position_std in [1, 2, 5, 10, 20]:
        for name, estimator, _ in FILTERS:
            runs = [drive(estimator, position_std, seed) for seed in range(RUNS)]
            position = np.array([np.hypot(errors[:, 0], errors[:, 1]) for errors, _, _ in runs])
            nees = np.array([n for _, n, _ in runs])
            curves[position_std, name] = nees.mean(axis=0)
            table.append(f"| {position_std} | {name} | {np.median(nees[:, :20]):.2f} | {nees[:, :20].mean():.1f} "
                         f"| {np.median(position[:, -50:]):.3f} | {nees[:, 225:250].mean():.2f} "
                         f"| {np.mean([e for _, _, e in runs]):.3f} |")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    for ax, position_std in zip(axes, [1, 10]):
        for name, _, color in FILTERS:
            ax.semilogy(DT * np.arange(1, STEPS + 1), curves[position_std, name], color=color, label=name)
        ax.axhline(3.0, color=GRAY, linestyle="--", label="consistent (n = 3)")
        ax.set(xlabel="time [s]", title=f"initial position std {position_std} m")
    axes[0].set_ylabel("mean NEES over 100 runs")
    save(fig, "nees.png")
    return ["| 초기 위치 표준편차 [m] | 필터 | 처음 2초 NEES 중앙값 | 처음 2초 NEES 평균 | 마지막 5초 위치 오차 중앙값 [m] "
            "| 표지를 스칠 때 (22.5~25초) NEES 평균 | 시간 [ms] |",
            "| ---: | --- | ---: | ---: | ---: | ---: | ---: |", *table]


def animation():
    """Both filters start from the same wrong guess; ellipses are their own 2 sigma."""
    tracks = {name: [] for name, _, _ in FILTERS}
    for name, estimator, _ in FILTERS:
        drive(estimator, 10.0, 3, tracks[name])
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.4))
    artists, angle = [], np.linspace(0.0, 2.0 * np.pi, 60)
    for ax, (_, _, color) in zip(axes, FILTERS):
        ax.plot(*LANDMARKS.T, "^", color="#111827")
        ax.set(xlim=(-25, 65), ylim=(-25, 35), aspect="equal", xlabel="x [m]")
        artists.append((ax.plot([], [], color=GRAY)[0], Car(ax, GRAY), ax.plot([], [], color=color)[0], Car(ax, color),
                        ax.plot([], [], color=color, linewidth=1.5)[0], ax.plot([], [], "--", color=ORANGE, linewidth=1)[0]))

    def draw(k):
        for ax, (name, _, _), (road, real, trail, car, ellipse, ray) in zip(axes, FILTERS, artists):
            truth, x, P = tracks[name][k]
            road.set_data(*np.array([row[0][:2] for row in tracks[name][:k + 1]]).T)
            trail.set_data(*np.array([row[1][:2] for row in tracks[name][:k + 1]]).T)
            real.set(*truth)
            car.set(*x)
            values, vectors = np.linalg.eigh(P[:2, :2])
            ellipse.set_data(*(x[:2, None] + vectors * 2.0 * np.sqrt(values) @ np.array([np.cos(angle), np.sin(angle)])))
            ray.set_data(*np.array([truth[:2], LANDMARKS[k % len(LANDMARKS)]]).T)
            error = np.append(x[:2] - truth[:2], wrap_angle(x[2] - truth[2]))
            ax.set_title(f"{name}, t = {(k + 1) * DT:.1f} s: error {np.hypot(*error[:2]):.2f} m, NEES {error @ np.linalg.solve(P, error):.0f}", fontsize=10)

    save_gif(fig, draw, range(70), RESULTS / "animation.gif", fps=6)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 비선형 변환 하나의 평균", "", *transform_experiment(), "",
              "## 초기 위치가 불확실할 때", "", *position_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
