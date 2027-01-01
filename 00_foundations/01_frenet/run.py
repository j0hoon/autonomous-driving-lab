import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from adlab.animation import Car, save_gif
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


def animation():
    """Three cars at the same speed on a left curve, seen on the map and in Frenet coordinates."""
    radius, speed, cases = 20.0, 10.0, [(10.0, RED), (0.0, GRAY), (-10.0, BLUE)]
    path = circle(0.1, radius, 64.0)
    fig, axes = plt.subplots(1, 2, figsize=(9, 4), width_ratios=[1, 1.3])
    for ax in axes:
        ax.set_aspect("equal")
    axes[0].plot(path.x, path.y, "--", color=GRAY)
    axes[0].set(xlim=(-5, 35), ylim=(-14, 44), xlabel="x [m]", ylabel="y [m]", title="map: same speed")
    axes[1].axhline(0.0, linestyle="--", color=GRAY)
    axes[1].set(xlim=(-3, 68), ylim=(-16, 16), xlabel="s [m]", ylabel="d [m]", title="Frenet: different ds/dt")
    artists = [[(ax.plot([], [], color=color)[0], Car(ax, color)) for ax in axes] for _, color in cases]
    tracks = [[] for _ in cases]

    def draw(k):
        for (d, _), track, ((trail, car), (straight, flat)) in zip(cases, tracks, artists):
            s = min(speed * 0.05 * k / (1.0 - d / radius), 58.0)
            x, y = circle_point(s, d, radius)
            track.append((x, y, *newton_projection(path, x, y)[:2]))
            trail.set_data(*np.array(track)[:, :2].T)
            straight.set_data(*np.array(track)[:, 2:].T)
            car.set(x, y, s / radius)
            flat.set(*track[-1][2:], 0.0)

    save_gif(fig, draw, range(60), RESULTS / "animation.gif")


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
    animation()
