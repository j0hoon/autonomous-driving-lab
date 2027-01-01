import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.path import Path
from frenet import chord_projection, nearest_sample, newton_projection

RESULTS = pathlib.Path(__file__).parent / "results"
RADIUS = 50.0
OFFSET = 5.0
GRAY, BLUE, RED, GREEN = "#6B7280", "#2563EB", "#DC2626", "#059669"


def circle(spacing, radius=RADIUS, length=100.0):
    s = np.arange(0.0, length, spacing)
    return Path(radius * np.sin(s / radius), radius * (1.0 - np.cos(s / radius)), s / radius,
                np.full_like(s, 1.0 / radius), s)


def circle_point(s, d, radius=RADIUS):
    return (radius - d) * np.sin(s / radius), radius - (radius - d) * np.cos(s / radius)


def spacing_experiment():
    spacings = np.array([0.1, 0.2, 0.5, 1.0, 2.0])
    methods = [("nearest sample", nearest_sample, RED), ("chord projection", chord_projection, BLUE),
               ("Newton", newton_projection, GREEN)]
    truth = np.random.default_rng(0).uniform(20.0, 80.0, 2000)
    errors = {}
    for name, method, _ in methods:
        errors[name] = np.array([
            max(abs(method(path, *circle_point(s, OFFSET))[0] - s) for s in truth)
            for path in map(circle, spacings)])
    predicted = {"nearest sample": spacings / 2.0, "chord projection": OFFSET * spacings / (2.0 * RADIUS)}

    fig, ax = plt.subplots(figsize=(7, 4))
    for name, _, color in methods:
        ax.loglog(spacings, errors[name], "o", color=color, label=f"{name}, measured")
        if name in predicted:
            ax.loglog(spacings, predicted[name], "--", color=color, label=f"{name}, predicted")
    ax.set(xlabel="path spacing h [m]", ylabel="max error of s [m]", title="Circle R = 50 m, d = 5 m")
    save(fig, "spacing.png")
    return ["| h [m] | 최근접점 예측 [m] | 최근접점 측정 [m] | 현 투영 예측 [m] | 현 투영 측정 [m] | Newton 측정 [m] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: |",
            *(f"| {h:g} | {predicted['nearest sample'][i]:.4f} | {errors['nearest sample'][i]:.4f} "
              f"| {predicted['chord projection'][i]:.5f} | {errors['chord projection'][i]:.5f} "
              f"| {errors['Newton'][i]:.1e} |" for i, h in enumerate(spacings))]


def speed_experiment():
    """Drive parallel to the path at constant speed and measure how fast s advances."""
    radius, speed, dt = 20.0, 10.0, 0.01
    path = circle(0.1, radius, 60.0)
    offsets = np.array([-10.0, -5.0, 0.0, 5.0, 10.0, 15.0])
    measured = []
    for d in offsets:
        step = speed * dt / (radius - d) * radius
        before, after = (newton_projection(path, *circle_point(s, d, radius))[0] for s in (30.0, 30.0 + step))
        measured.append((after - before) / dt)
    predicted = speed / (1.0 - offsets / radius)
    return ["| d [m] | 예측 [m/s] | 측정 [m/s] |", "| ---: | ---: | ---: |",
            *(f"| {d:g} | {p:.2f} | {m:.2f} |" for d, p, m in zip(offsets, predicted, measured))]


def sensitivity_experiment():
    """Move a point by 1 cm in every direction and measure how far s moves."""
    radius, shift = 20.0, 0.01
    path = circle(0.1, radius, 60.0)
    rows = []
    for d in (0.0, 10.0, 15.0, 18.0, 19.0, 19.9):
        x, y = circle_point(30.0, d, radius)
        changes = []
        for method in (newton_projection, chord_projection):
            moved = [method(path, x + shift * np.cos(a), y + shift * np.sin(a))[0]
                     for a in np.linspace(0.0, 2.0 * np.pi, 72)]
            changes.append(max(abs(np.array(moved) - method(path, x, y)[0])))
        rows.append(f"| {d:g} | {shift / (1.0 - d / radius):.3f} | {changes[0]:.3f} | {changes[1]:.3f} |")
    return ["| d [m] | 예측 [m] | Newton 측정 [m] | 현 투영 측정 [m] |", "| ---: | ---: | ---: | ---: |", *rows]


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 경로점 간격과 s의 최대 오차", "", *spacing_experiment(), "",
              "## 나란히 달릴 때 s의 변화율 (R = 20 m, v = 10 m/s)", "", *speed_experiment(), "",
              "## 위치가 1 cm 변할 때 s의 최대 변화 (R = 20 m)", "", *sensitivity_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
