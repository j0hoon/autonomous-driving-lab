import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import Car, save_gif
from particle_filter import ParticleFilter

RESULTS = pathlib.Path(__file__).parent / "results"
LOW, HIGH = np.array([0.0, 0.0, -np.pi]), np.array([60.0, 40.0, np.pi])
DT, SPEED, RANGE_STD = 0.5, 3.0, 0.5
DISTANCE_STD, TURN_STD = 0.1, np.deg2rad(1.0)
MIRROR_COUNT = 100_000
PAIR = np.array([[15.0, 20.0], [45.0, 20.0]])
TRIPLE = np.array([[10.0, 5.0], [50.0, 10.0], [25.0, 35.0]])
GRAY, BLUE, ORANGE, RED = "#6B7280", "#2563EB", "#EA580C", "#DC2626"


def move(pose, turn):
    middle = pose[2] + turn / 2.0
    return pose + np.array([SPEED * DT * np.cos(middle), SPEED * DT * np.sin(middle), turn])


def drive(start, turns, landmarks, count, seed, outlier_rate=0.0, modelled_rate=0.0, spread=None):
    """Run the filter along a drive; returns truth, filter snapshots, errors and NEES."""
    rng = np.random.default_rng(seed)
    low, high = (LOW, HIGH) if spread is None else (start - spread, start + spread)
    particle_filter = ParticleFilter(count, low, high, rng)
    pose, truth, clouds, errors, nees = np.array(start, float), [], [], [], []
    for turn in turns:
        pose = move(pose, turn)
        particle_filter.predict(SPEED * DT, turn, DISTANCE_STD, TURN_STD)
        ranges = np.hypot(*(landmarks - pose[:2]).T) + rng.normal(0.0, RANGE_STD, len(landmarks))
        bad = rng.random(len(landmarks)) < outlier_rate
        ranges = np.where(bad, rng.uniform(0.0, 100.0, len(landmarks)), ranges)
        particle_filter.update(ranges, landmarks, RANGE_STD, modelled_rate)
        cloud, weights = particle_filter.particles, particle_filter.weights
        error = particle_filter.estimate()[:2] - pose[:2]
        cov = np.cov(cloud[:, :2].T, aweights=weights, ddof=0) + 1e-9 * np.eye(2)
        truth.append(pose)
        clouds.append((cloud.copy(), weights.copy()))
        errors.append(np.hypot(*error))
        nees.append(error @ np.linalg.solve(cov, error))
    return np.array(truth), clouds, np.array(errors), np.array(nees)


def mirror_experiment():
    """Two landmarks on y = 20 leave a mirror image that only a turn can remove."""
    straight, turning = np.zeros(16), np.r_[np.zeros(8), np.full(8, np.deg2rad(8.0))]
    start, rows, shares = np.array([12.0, 10.0, 0.0]), [], {}
    for name, turns in [("직진", straight), ("4초 후 좌회전", turning)]:
        share = []
        for seed in range(30):
            _, clouds, _, _ = drive(start, turns, PAIR, MIRROR_COUNT, seed)
            share.append([weights[cloud[:, 1] > 20.0].sum() for cloud, weights in clouds])
        shares[name] = np.array(share)
        rows.append(f"| {name} | {np.mean(shares[name][:, 7]):.2f} | {np.mean(shares[name][:, 11]):.2f} "
                    f"| {np.mean(shares[name][:, 15]):.2f} |")
    truth, clouds, _, _ = drive(start, turning, PAIR, MIRROR_COUNT, 0)
    fig, axes = plt.subplots(1, 3, figsize=(14, 3.8), sharey=True)
    for ax, k in zip(axes, [0, 7, 15]):
        cloud, weights = clouds[k]
        shown = np.random.default_rng(0).choice(len(cloud), 1500, p=weights)
        ax.plot(cloud[shown, 0], cloud[shown, 1], ".", color=BLUE, markersize=3, alpha=0.3, label="particles")
        ax.plot(truth[: k + 1, 0], truth[: k + 1, 1], color=ORANGE, label="true path")
        ax.plot(truth[k, 0], truth[k, 1], "o", color=ORANGE)
        ax.plot(PAIR[:, 0], PAIR[:, 1], "^", color="#111827", label="landmarks")
        ax.set(xlim=(0, 60), ylim=(0, 40), aspect="equal", xlabel="x [m]", title=f"t = {(k + 1) * DT:g} s")
    axes[0].set_ylabel("y [m]")
    save(fig, "mirror.png", legend_axes=[axes[2]])
    animation(truth, clouds)
    return ["| 주행 | 거울상 쪽 가중치: 4초 | 6초 | 8초 |", "| --- | ---: | ---: | ---: |", *rows]


def count_experiment():
    """Success rate of global localization, against 1 - (1 - p)^N fitted at a single N."""
    counts, runs = np.array([50, 100, 200, 400, 800, 1600, 3200, 6400]), 200
    turns, success = np.deg2rad(6.0) * np.sin(0.5 * np.arange(20)), []
    for count in counts:
        hits = 0
        for seed in range(runs):
            start = np.random.default_rng(10_000 + seed).uniform([10.0, 10.0, -np.pi], [50.0, 30.0, np.pi])
            hits += drive(start, turns, TRIPLE, count, seed)[2][-4:].mean() < 1.5
        success.append(hits / runs)
    success = np.array(success)
    hit = 1.0 - (1.0 - success[2]) ** (1.0 / counts[2])
    predicted = 1.0 - (1.0 - hit) ** counts
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.semilogx(counts, predicted, "--", color=ORANGE, label="1 - (1 - p)^N, fitted at N = 200")
    ax.semilogx(counts, success, "o", color=BLUE, label="measured, 200 runs each")
    ax.set(xlabel="number of particles N", ylabel="success rate", title="Finding the pose from nothing")
    save(fig, "count.png")
    return [f"N = 200에서 맞춘 p = {hit:.5f}", "", "| 입자 수 | 예측 성공률 | 측정 성공률 |", "| ---: | ---: | ---: |",
            *(f"| {n} | {a:.2f} | {b:.2f} |" for n, a, b in zip(counts, predicted, success))]


def outlier_experiment():
    turns, spread = np.deg2rad(6.0) * np.sin(0.3 * np.arange(40)), np.array([2.0, 2.0, 0.2])
    start, rows, example = np.array([8.0, 15.0, 0.2]), [], {}
    for rate in [0.0, 0.05, 0.1, 0.2]:
        for name, modelled in [("정규분포", 0.0), ("혼합", 0.1)]:
            runs = [drive(start, turns, TRIPLE, 1000, seed, rate, modelled, spread) for seed in range(50)]
            errors, nees = np.array([r[2] for r in runs]), np.array([r[3] for r in runs])
            example[rate, name] = np.median(errors, axis=0)
            rows.append(f"| {rate:.0%} | {name} | {np.median(errors[:, 10:]):.2f} | {errors[:, 10:].max():.1f} "
                        f"| {np.median(nees[:, 10:]):.2f} | {np.mean(errors[:, -5:].mean(axis=1) > 3.0):.0%} |")
    fig, ax = plt.subplots(figsize=(7, 4))
    for name, label, color in [("정규분포", "Gaussian likelihood", RED), ("혼합", "Gaussian + uniform", BLUE)]:
        ax.semilogy(DT * np.arange(1, len(turns) + 1), example[0.1, name], color=color, label=label)
    ax.set(xlabel="time [s]", ylabel="median position error [m]", title="10 % of the ranges are wrong")
    save(fig, "outliers.png")
    return ["| 이상치 비율 | 가능도 | 위치 오차 중앙값 [m] | 최대 [m] | NEES 중앙값 (일관되면 1.39) | 실패율 |",
            "| ---: | --- | ---: | ---: | ---: | ---: |", *rows]


def animation(truth, clouds):
    """Two clouds survive the straight drive; the turn after 4 s removes the mirror image."""
    fig, ax = plt.subplots(figsize=(7.5, 5.2))
    dots, = ax.plot([], [], ".", color=BLUE, markersize=3, alpha=0.4)
    line, = ax.plot([], [], color=ORANGE)
    mean, = ax.plot([], [], "x", color="#059669", markersize=10, markeredgewidth=2.5, label="weighted mean")
    car = Car(ax, ORANGE)
    ax.plot(*PAIR.T, "^", color="#111827", label="landmarks")
    ax.set(xlim=(0, 60), ylim=(0, 40), aspect="equal", xlabel="x [m]", ylabel="y [m]")
    ax.legend(loc="lower right")

    def draw(k):
        k = min(k, len(truth) - 1)
        cloud, weights = clouds[k]
        dots.set_data(*cloud[np.random.default_rng(0).choice(len(cloud), 1500, p=weights), :2].T)
        line.set_data(*truth[:k + 1, :2].T)
        mean.set_data(*(weights @ cloud[:, :2])[:, None])
        car.set(*truth[k])
        ax.set_title(f"t = {(k + 1) * DT:.1f} s: {100 * weights[cloud[:, 1] > 20.0].sum():.0f} % of the weight is above y = 20 m")

    save_gif(fig, draw, range(len(truth) + 3), RESULTS / "animation.gif", fps=2)


def save(fig, name, legend_axes=None):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
    for ax in legend_axes or fig.axes:
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 거울상", "", *mirror_experiment(), "", "## 입자 수와 성공률", "", *count_experiment(), "",
              "## 이상치", "", *outlier_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
