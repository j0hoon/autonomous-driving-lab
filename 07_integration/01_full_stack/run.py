import os
import pathlib
from concurrent.futures import ProcessPoolExecutor

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")  # One drive per core; threads inside a drive would only get in the way.

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon

from adlab.animation import Car, save_gif
from adlab.lateral_model import discrete_error_model
from adlab.path import Path, straight
from stack import (CONTROL_DT, CRUISE, GAINS, GPS_EVERY, LIMITS, PARAMS, PLAN_EVERY, STEER_STD, Settings, drive, draw_noise, summary)
from world import CAR, FRONT, HALF_LANE, HALF_WIDTH, PEDESTRIAN, Actor, busy_road, corners, crossing

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN, INK = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669", "#111827"
RUNS, FIRST_SEED = 100, 5000  # Seeds below 1000 were used while designing the stack, so they are not counted here.
VARIANTS = [
    ("전체 스택", "full stack", Settings()),
    ("위치를 정확히 안다", "perfect localisation", Settings(localise="truth")),
    ("EKF 없이 GPS 그대로", "raw GPS", Settings(localise="gps")),
    ("GPS 그대로 + 지도 좌표에서 추적", "raw GPS, map-frame tracks", Settings(localise="gps", smooth_frame=False)),
    ("예측 없음", "no prediction", Settings(predict=False)),
    ("결정을 지키지 않음", "no commitment", Settings(commit=False)),
    ("안전 필터 없음", "no safety filter", Settings(guard=False)),
]


def one_drive(job):
    variant, seed = job
    return summary(drive(*busy_road(seed), VARIANTS[variant][2], seed))


def ablation(pool):
    jobs = [(i, FIRST_SEED + k) for i in range(len(VARIANTS)) for k in range(RUNS)]
    results = list(pool.map(one_drive, jobs))
    rows, crashes, lefts = [], [], []
    for i, (name, _, _) in enumerate(VARIANTS):
        runs = results[i * RUNS:(i + 1) * RUNS]
        middle = lambda key: np.median([r[key] for r in runs])
        crashes.append(sum(r["crash"] for r in runs))
        lefts.append(sum(r["left"] for r in runs))
        rows.append(f"| {name} | {sum(r['finished'] for r in runs)} | {crashes[-1]} | {lefts[-1]} | {middle('gap'):.2f} "
                    f"| {middle('lateral'):.2f} | {middle('time'):.1f} |")
    fig, ax = plt.subplots(figsize=(8, 4))
    y = np.arange(len(VARIANTS))[::-1]
    for shift, values, color, label in [(0.19, crashes, RED, "crash"), (-0.19, lefts, BLUE, "left the lane")]:
        ax.barh(y + shift, values, 0.34, color=color, label=label)
        for at, value in zip(y + shift, values):
            ax.text(value + 0.5, at, str(value), va="center", fontsize=9, color=INK)
    ax.set_yticks(y, [label for _, label, _ in VARIANTS])
    ax.set(xlabel=f"drives out of {RUNS}", title="Take one part away")
    ax.legend(loc="lower right")
    save(fig, "ablation.png")
    return [f"| 구성 | 완주 | 충돌 | 차선 이탈 | 최소 간격 중앙값 [m] | 최대 횡오차 중앙값 [m] | 주행 시간 중앙값 [s] |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: |", *rows]


def predicted_lateral(gps_std, v=CRUISE):
    """Steady RMS of (true error, estimation error, error the car sees) from the covariance of car and filter together."""
    dt, steps = CONTROL_DT, 4000
    a, b, _ = discrete_error_model(v, PARAMS, dt)
    F = np.array([[1.0, v * dt], [0.0, 1.0]])
    G = np.array([[(v * dt) ** 2 / (2.0 * PARAMS.wheelbase)], [v * dt / PARAMS.wheelbase]])
    joint, P = np.zeros((5, 5)), np.diag([1.0, 0.01])
    K, see = GAINS[round(v)].gain[None], np.hstack([np.eye(3), np.vstack([np.eye(2), np.zeros((1, 2))])])
    sums = np.zeros(3)
    for k in range(steps):
        # Estimation error with the reading of this step, then the GPS fix.
        move, push = np.eye(5), np.vstack([np.zeros((3, 1)), G])
        move[3:, 3:] = F
        P = F @ P @ F.T + STEER_STD**2 * G @ G.T
        fix = np.zeros((5, 1))
        if k % GPS_EVERY == 0:
            gain = P[:, :1] / (P[0, 0] + gps_std**2)
            keep = np.eye(5)
            keep[3:, 3] -= gain[:, 0]
            move, push, fix = keep @ move, keep @ push, np.vstack([np.zeros((3, 1)), gain])
            P = P - gain @ P[:1]
        reading = move @ joint @ move.T + STEER_STD**2 * push @ push.T + gps_std**2 * fix @ fix.T
        if k >= steps - GPS_EVERY:
            seen = reading[0, 0] + 2.0 * reading[0, 3] + reading[3, 3]
            sums += np.array([reading[0, 0], reading[3, 3], seen]) / GPS_EVERY
        # The command uses the same steering reading, so its noise is correlated with the estimate.
        act = np.eye(5)
        act[:3] = np.hstack([a, np.zeros((3, 2))]) - b @ K @ see
        noise = -np.vstack([b, np.zeros((2, 1))]) * K[0, 2]
        whole = act @ push + noise
        joint = act @ move @ joint @ move.T @ act.T + STEER_STD**2 * whole @ whole.T + gps_std**2 * act @ fix @ fix.T @ act.T
    return np.sqrt(sums)


def closed_form(gps_std, v=CRUISE):
    """Lateral standard deviation of the filter, equation (3)."""
    r = gps_std**2 * GPS_EVERY * CONTROL_DT
    q = (v / PARAMS.wheelbase * STEER_STD) ** 2 * CONTROL_DT
    return np.sqrt(np.sqrt(2.0) * r**0.75 * (v**2 * q) ** 0.25)


def one_lateral(job):
    gps_std, seed = job
    rows = drive(straight(1000.0), [], Settings(gps_std=gps_std), seed, end=900.0)[200:]
    e, p = np.array([r["lateral"] for r in rows]), np.array([r["estimate"][1] for r in rows])
    return np.mean(e**2), np.mean((p - e) ** 2), np.mean(p**2), np.mean(p * (p - e)), np.max(np.abs(e))


def lateral_experiment(pool):
    stds, seeds = [0.25, 0.5, 1.0, 2.0, 4.0], 20
    measured = np.array(list(pool.map(one_lateral, [(g, k) for g in stds for k in range(seeds)]))).reshape(len(stds), seeds, 5)
    rows, lines = [], []
    for g, runs in zip(stds, measured):
        true, filter_error, seen = np.sqrt(runs[:, :3].mean(axis=0))
        guess = predicted_lateral(g)
        lines.append([true, filter_error, guess[0], guess[1]])
        rows.append(f"| {g} | {closed_form(g):.3f} | {filter_error:.3f} | {seen:.3f} | {np.hypot(filter_error, seen):.3f} | {guess[0]:.3f} | {true:.3f} |")
    fine, lines = np.geomspace(0.2, 5.0, 30), np.array(lines)
    fig, ax = plt.subplots(figsize=(7, 4.2))
    ax.loglog(fine, [predicted_lateral(g)[0] for g in fine], color=BLUE, label="true lateral error, predicted")
    ax.loglog(stds, lines[:, 0], "o", color=BLUE, label="measured")
    ax.loglog(fine, [closed_form(g) for g in fine], "--", color=ORANGE, label="filter error, equation (3)")
    ax.loglog(stds, lines[:, 1], "s", color=ORANGE, label="measured")
    ax.set_xticks(stds, [str(g) for g in stds])
    ax.set_yticks([0.1, 0.2, 0.5, 1.0], ["0.1", "0.2", "0.5", "1.0"])
    ax.minorticks_off()
    ax.set(xlabel="GPS noise [m]", ylabel="RMS error [m]", title="How GPS noise reaches the lane")
    ax.grid(alpha=0.3)
    ax.legend()
    save(fig, "lateral.png")
    return ["| GPS 잡음 [m] | 식 (3)의 필터 오차 [m] | 필터 오차 [m] | 차가 보는 횡오차 [m] | 둘을 식 (2)로 합침 [m] | 미리 계산한 실제 횡오차 [m] | 실제 횡오차 [m] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |", *rows]


def parked(road, s):
    i = int(np.searchsorted(road.s, s))
    route = Path.from_xy(road.x[i] + np.linspace(0.0, 10.0, 101), np.zeros(101))
    return Actor(route, np.array([[0.0, 0.0], [1.0, 0.0]]), CAR)


def one_bias(job):
    shared, bias, seed = job
    road = straight(200.0)
    rows = drive(road, [parked(road, 120.0)], Settings(gps_bias=(-bias, 0.0), shared=shared), seed, steps=480)
    return rows[-1]["gap"]


def one_shift(job):
    bias, seed = job
    return np.mean([r["lateral"] for r in drive(straight(400.0), [], Settings(gps_bias=(0.0, bias)), seed, end=350.0)[200:]])


def bias_experiment(pool):
    """A GPS offset to the left moves the car in its lane; one backwards moves where it stops behind a parked car."""
    offsets, seeds = [0.0, 0.5, 1.0, 1.5, 2.0, 3.0], 10
    jobs = [(shared, b, k) for shared in (False, True) for b in offsets for k in range(seeds)]
    gap = np.array(list(pool.map(one_bias, jobs))).reshape(2, len(offsets), seeds).mean(axis=2)
    lateral = np.array(list(pool.map(one_shift, [(b, k) for b in offsets for k in range(seeds)]))).reshape(len(offsets), seeds).mean(axis=1)
    rows = [f"| {b} | {0.0 - b:.1f} | {lateral[i]:.2f} | {gap[0, 0]:.2f} | {gap[0, i]:.2f} | {gap[1, 0] - b:.2f} | {gap[1, i]:.2f} |" for i, b in enumerate(offsets)]
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot(offsets, gap[0], "o-", color=BLUE, label="seen by our own sensor")
    ax.plot(offsets, gap[1], "s-", color=RED, label="received in map coordinates")
    ax.plot(offsets, gap[1, 0] - np.array(offsets), "--", color=GRAY, label="predicted: shrinks by the offset")
    ax.set(xlabel="constant GPS offset along the road [m]", ylabel="gap after stopping [m]", title="Stopping behind a parked car", ylim=(0, None))
    ax.grid(alpha=0.3)
    ax.legend()
    save(fig, "bias.png")
    return ["| GPS 치우침 [m] | 횡오차 예측 [m] | 횡오차 [m] | 직접 본 차: 간격 예측 [m] | 간격 [m] | 전달받은 차: 간격 예측 [m] | 간격 [m] |",
            "| ---: | ---: | ---: | ---: | ---: | ---: | ---: |", *rows]


def one_pedestrian(job):
    predict, distance, seed = job
    road, reach = straight(250.0), 100.0
    enters = (reach - PEDESTRIAN[0] - FRONT - distance) / CRUISE  # When our front would be `distance` metres away.
    walker = crossing(road, reach, 1.5, enters - (8.0 - HALF_WIDTH - PEDESTRIAN[0] - 0.5) / 1.5)
    rows = drive(road, [walker], Settings(predict=predict), seed, end=130.0)
    return min(r["gap"] for r in rows) <= 0.0, -min(r["accel"] for r in rows)


def pedestrian_experiment(pool):
    distances, seeds = [3, 6, 9, 12, 15, 18, 21, 25, 30, 40], 20
    jobs = [(predict, d, k) for predict in (False, True) for d in distances for k in range(seeds)]
    crash, brake = np.moveaxis(np.array(list(pool.map(one_pedestrian, jobs)), dtype=float).reshape(2, len(distances), seeds, 2), 3, 0)
    rows = [f"| {d} | {crash[0, i].sum():.0f}/{seeds} | {np.median(brake[0, i]):.1f} | {crash[1, i].sum():.0f}/{seeds} | {np.median(brake[1, i]):.1f} |"
            for i, d in enumerate(distances)]
    limit = CRUISE**2 / (2.0 * LIMITS.brake) + CRUISE * PLAN_EVERY * CONTROL_DT / 2.0
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.axvspan(0.0, limit, color=RED, alpha=0.1, label=f"cannot stop any more, below {limit:.1f} m")
    ax.plot(distances, 100.0 * crash[0].mean(axis=1), "o-", color=ORANGE, label="no prediction")
    ax.plot(distances, 100.0 * crash[1].mean(axis=1), "s-", color=BLUE, label="with prediction")
    ax.set(xlabel="distance left when the pedestrian enters our way [m]", ylabel="crashes [%]", title="A pedestrian crosses", xlim=(0, 41), ylim=(-4, 104))
    ax.grid(alpha=0.3)
    ax.legend()
    save(fig, "pedestrian.png")
    return ["| 들어올 때 남은 거리 [m] | 예측 없음: 충돌 | 최대 감속 [m/s²] | 예측 있음: 충돌 | 최대 감속 [m/s²] |", "| ---: | ---: | ---: | ---: | ---: |", *rows]


def story(seed):
    """What happened along one drive of the full stack."""
    road, actors = busy_road(seed)
    rows = drive(road, actors, Settings(), seed)
    t = np.array([r["t"] for r in rows])
    fig, axes = plt.subplots(3, 1, figsize=(8, 7.5), sharex=True, height_ratios=[2, 1, 1])
    s = np.array([r["s"] for r in rows])
    axes[0].plot(t, s + FRONT, color=BLUE, label="our front bumper")
    for i, (label, color) in enumerate([("pedestrian", ORANGE), ("other car", RED)]):
        where = np.array([r["actors"][i][:2] for r in rows])
        near = np.argmin((where[:, :1] - road.x) ** 2 + (where[:, 1:] - road.y) ** 2, axis=1)
        side = -np.sin(road.yaw[near]) * (where[:, 0] - road.x[near]) + np.cos(road.yaw[near]) * (where[:, 1] - road.y[near])
        inside = np.abs(side) < HALF_LANE
        half = 0.3 if i == 0 else CAR[0]
        axes[0].fill_between(t, road.s[near] - half, road.s[near] + half, where=inside, color=color, alpha=0.5, label=f"{label} in our lane")
    axes[0].set(ylabel="distance along road [m]", title="One drive of the full stack")
    axes[1].plot(t, [r["v"] for r in rows], color=BLUE, label="speed [m/s]")
    guarded = np.array([r["accel"] < r["wanted"] - 0.05 for r in rows])
    axes[1].fill_between(t, 0, 11, where=guarded, color=RED, alpha=0.3, label="safety filter acts")
    axes[1].set(ylabel="speed [m/s]", ylim=(0, 11))
    axes[2].plot(t, [r["lateral"] for r in rows], color=BLUE, label="true lateral error")
    for side in (-1, 1):
        axes[2].axhline(side * (HALF_LANE - HALF_WIDTH), color=GRAY, linestyle="--", label="leaves the lane" if side > 0 else None)
    axes[2].set(xlabel="time [s]", ylabel="lateral [m]", ylim=(-1.1, 1.1))
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(loc="upper left" if ax is axes[0] else "lower right", fontsize=8)
    save(fig, "story.png")


def animate(seed, seconds=34.0):
    cases = [("full stack", BLUE, Settings()), ("no prediction", ORANGE, Settings(predict=False))]
    road = busy_road(seed)[0]
    runs = [drive(*busy_road(seed), settings, seed, end=180.0) for _, _, settings in cases]
    fig, axes = plt.subplots(2, 1, figsize=(8, 6))
    artists = []
    for ax, (title, color, _) in zip(axes, cases):
        for d, style in ((-HALF_LANE, "-"), (HALF_LANE, "-"), (0.0, "--")):
            ax.plot(road.x - d * np.sin(road.yaw), road.y + d * np.cos(road.yaw), style, color=GRAY, linewidth=1)
        ax.set(aspect="equal")
        ax.tick_params(labelsize=8)
        artists.append((Car(ax, color), ax.add_patch(Circle((0, 0), 0.6, color=RED, zorder=6)), ax.add_patch(Polygon(np.zeros((4, 2)), color=RED, alpha=0.6, zorder=5)),
                        ax.plot([], [], "x", color=INK, markersize=5, zorder=7)[0], ax.text(0.98, 0.93, "", transform=ax.transAxes, ha="right", va="top", color=RED, fontsize=11), title))

    def draw(k):
        for ax, rows, (car, walker, other, tracks, note, title) in zip(axes, runs, artists):
            hit = next((i for i, r in enumerate(rows) if r["gap"] <= 0.0), len(rows) - 1)
            r = rows[min(k, hit)]
            x, y, yaw = r["truth"]
            car.set(x, y, yaw, r["steer"])
            walker.center = r["actors"][0][:2]
            other.set_xy(corners(*r["actors"][1], *CAR))
            seen = np.array([m[:2] for m in r["tracks"].values()]).reshape(-1, 2)
            tracks.set_data(seen[:, 0], seen[:, 1])
            ax.set(xlim=(x - 12, x + 43), ylim=(y - 11, y + 9))
            ax.set_title(f"{title}   {r['v']:.0f} m/s", loc="left", fontsize=10, color=INK)
            note.set_text("crash" if r["gap"] <= 0.0 else "braking" if r["accel"] < -1.5 else "")

    save_gif(fig, draw, range(0, round(seconds / CONTROL_DT), 6), RESULTS / "animation.gif", fps=8, dpi=70)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    with ProcessPoolExecutor(min(os.cpu_count(), 32)) as pool:
        sections = {"부품을 하나씩 빼기": ablation(pool), "GPS 잡음과 횡오차": lateral_experiment(pool), "GPS 치우침": bias_experiment(pool), "보행자와 예측": pedestrian_experiment(pool)}
    story(5003)
    animate(5003)
    text = "\n\n".join(f"## {title}\n\n" + "\n".join(table) for title, table in sections.items()) + "\n"
    (RESULTS / "tables.md").write_text(text, encoding="utf-8")
    print(text)
