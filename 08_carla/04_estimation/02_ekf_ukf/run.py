"""Topic 04-02 in a CARLA town: EKF and UKF that see real poles with a laser. `--replot` needs no server."""
import argparse
import pathlib
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = pathlib.Path(__file__).parent
sys.path[:0] = [str(HERE), str(HERE.parents[2] / "04_estimation" / "02_ekf_ukf")]

from adlab.vehicle import wrap_angle
from filters import EKF, UKF, measure
from localiser import CAR

RESULTS = HERE / "results"
TOWN, DT, STEPS, RUNS = "Town10HD_Opt", 0.1, 300, 100
INPUT_COV, HEADING_STD = np.diag([0.3**2, np.deg2rad(1.0) ** 2]), np.deg2rad(30.0)  # As in the original topic.
COARSE = np.array([0.3, np.deg2rad(2.0)])  # Range and bearing noise of the original topic.
STARTS = (0.3, 1.0, 2.0, 5.0, 10.0, 20.0)
GATE = 0.5  # A detection belongs to a pole of the map when it is this close to it [m].
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
FILTERS = {"EKF": (EKF(), RED), "UKF": (UKF(), BLUE)}


def on_map(pose, seen):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    return pose[:2] + seen @ np.array([[c, s], [-s, c]])


def nearest(points, poles):
    gaps = np.linalg.norm(points[:, None] - poles, axis=2)
    return gaps.argmin(axis=1), gaps.min(axis=1)


def polar(points):
    return np.column_stack([np.hypot(*points.T), np.arctan2(points[:, 1], points[:, 0])])


def named(rows, seen, poles):
    """Per scan the detections that are poles of the map: number of the pole, distance and bearing."""
    out = []
    for row, found in zip(rows, seen):
        found = found[np.isfinite(found[:, 0])]
        which, gap = nearest(on_map(row[:3], found), poles)
        out.append((which[gap < GATE], polar(found[gap < GATE])))
    return out


def sensor_error(rows, sights, poles):
    """Error of every distance and bearing, with the true distance."""
    errors = []
    for row, (which, z) in zip(rows, sights):
        for w, (r, b) in zip(which, z):
            truth = measure(row[:3], poles[w])
            errors.append((r - truth[0], wrap_angle(b - truth[1]), truth[0]))
    return np.array(errors)


def in_turn(sights):
    """One pole per scan: the one that we have not used for the longest time, as the original takes its three in turn."""
    last, out = {}, []
    for k, (which, z) in enumerate(sights):
        best = min(range(len(which)), key=lambda i: (last.get(which[i], -1), z[i, 0]), default=None)
        if best is not None:
            last[which[best]] = k
        out.append(None if best is None else (which[best], z[best]))
    return out


def told_slip(rows, turn):
    """The same drive for a filter that estimates the direction of motion: the body, and the laser on it, points v r / (c g) further into the bend."""
    slip = CAR.slip(np.tan(rows[:, 4]) / CAR.wheelbase, rows[:, 3])
    moved = rows.copy()
    moved[:, 2] -= slip
    return moved, [s and (s[0], s[1] + [0.0, angle]) for s, angle in zip(turn, slip)], slip


def drive(job):
    """One run over the recorded drive. `extra` is noise added to the laser; `guess` lets the filter name the pole by itself."""
    rows, sights, poles, name, start_std, std, extra, seed, guess = job
    rng, estimator = np.random.default_rng(seed), FILTERS[name][0]
    P = np.diag([start_std**2, start_std**2, HEADING_STD**2])
    x, R = rows[0, :3] + np.sqrt(np.diag(P)) * rng.normal(size=3), np.diag(np.maximum(std, extra) ** 2)
    noise, out, elapsed = rng.normal(size=(STEPS + 1, 4)), [], 0.0
    for k in range(1, STEPS + 1):
        u = (rows[k - 1, 3:5] + rows[k, 3:5]) / 2.0 + noise[k, :2] * np.sqrt(np.diag(INPUT_COV))
        begin = time.perf_counter()
        x, P = estimator.predict(x, P, u, CAR.wheelbase, DT, INPUT_COV)
        if sights[k] is not None:
            which, z = sights[k]
            z = z + noise[k, 2:] * extra
            if guess:
                seen = x[:2] + z[0] * np.array([np.cos(z[1] + x[2]), np.sin(z[1] + x[2])])
                which = np.argmin(np.hypot(*(poles - seen).T))
            x, P = estimator.update(x, P, z, poles[which], R)
        elapsed += time.perf_counter() - begin
        error = x - rows[k, :3]
        error[2] = wrap_angle(error[2])
        out.append((*error, error @ np.linalg.solve(P, error), np.sqrt(np.trace(P[:2, :2]) / 2.0)))
    return np.array(out), 1e3 * elapsed / STEPS


def report(pool):
    data = np.load(RESULTS / "poles.npz")
    poles, rows = data["map"], {road: data[f"rows_{road}"] for road in ("side", "downtown")}
    sights = {road: named(rows[road], data[f"seen_{road}"], poles) for road in rows}
    lines = ["# 라이다로 잰 기둥의 오차", "", "| 길 | 찾은 물체 | 그중 지도의 기둥 | 거리 오차의 평균 [cm] | 표준편차 [cm] | 방위각 오차의 표준편차 [deg] | 가장 가까운 기둥 [m] |", "| --- " + "| ---: " * 6 + "|"]
    for road, label in (("side", "센서를 맞춘 길"), ("downtown", "시험한 길")):
        e, every = sensor_error(rows[road], sights[road], poles), np.isfinite(data[f"seen_{road}"][..., 0]).sum()
        lines.append(f"| {label} | {every} | {len(e)} ({100 * len(e) / every:.0f}%) | {100 * e[:, 0].mean():.1f} | {100 * e[:, 0].std():.1f} | {np.rad2deg(e[:, 1].std()):.3f} | {e[:, 2].min():.1f} |")
        if road == "side":
            std = np.sqrt(np.mean(e[:, :2] ** 2, axis=0))
    turn, drive_rows = in_turn(sights["downtown"]), rows["downtown"]
    first = np.median([z[0] for _, z in (s for s in turn[1:11] if s)])
    lines += ["", f"필터에 알려 준 센서 잡음: 거리 {100 * std[0]:.1f} cm, 방위각 {np.rad2deg(std[1]):.3f}도. 처음 1초에 본 기둥까지의 거리는 중앙값 {first:.1f} m다.", "",
              "# 접선이 깨지는 경계, 원래 문서의 식 (6)", "", "| 센서 | 거리 조건 [m] | 방위각 조건 [m] |", "| --- | ---: | ---: |"]
    for label, s in (("원래 실험의 잡음", np.maximum(std, COARSE)), ("라이다", std)):
        lines.append(f"| {label} | {np.sqrt(2.0 * first * s[0]):.2f} | {first * np.sqrt(s[1]):.2f} |")
    curves = {}
    for label, title, extra in (("원래 실험의 잡음을 더한 라이다", "coarse", COARSE), ("라이다 그대로", "laser", np.zeros(2))):
        lines += ["", f"# {label}", "", "| 초기 위치 표준편차 [m] | 필터 | 처음 2초 NEES 중앙값 | 처음 2초 NEES 평균 | 마지막 5초 위치 오차 중앙값 [m] | 전체 NEES 평균의 최댓값 (5초 이후) | 시간 [ms] |", "| ---: | --- " + "| ---: " * 5 + "|"]
        for start in STARTS:
            for name in FILTERS:
                runs, cost = zip(*pool.map(drive, [(drive_rows, turn, poles, name, start, std, extra, seed, False) for seed in range(RUNS)], chunksize=10))
                runs = np.array(runs)
                curves[title, start, name] = runs
                lines.append(f"| {start:g} | {name} | {np.median(runs[:, :20, 3]):.2f} | {runs[:, :20, 3].mean():.1f} | {np.median(np.hypot(runs[:, -50:, 0], runs[:, -50:, 1])):.3f} | {runs[:, 50:, 3].mean(axis=0).max():.1f} | {np.mean(cost):.2f} |")
    lines += ["", "# 어느 기둥인지 필터가 스스로 정하면 (라이다 그대로)", "", "마지막 5초의 평균 위치 오차가 1 m를 넘으면 길을 잃은 것으로 센다.", "", "| 초기 위치 표준편차 [m] | EKF가 길을 잃은 비율 | UKF | 길을 잃었을 때 필터가 믿는 위치 오차의 중앙값, UKF [m] |", "| ---: " * 4 + "|"]
    for start in STARTS:
        cells = []
        for name in FILTERS:
            runs = np.array([r for r, _ in pool.map(drive, [(drive_rows, turn, poles, name, start, std, np.zeros(2), seed, True) for seed in range(RUNS)], chunksize=10)])
            lost = np.hypot(runs[:, -50:, 0], runs[:, -50:, 1]).mean(axis=1) > 1.0
            cells.append(f"{lost.mean():.0%}")
        lines.append(f"| {start:g} | {cells[0]} | {cells[1]} | {f'{np.median(runs[lost, -50:, 4]):.3f}' if lost.any() else '-'} |")
    figure(curves, poles, drive_rows, first, std)
    return lines + bend(pool, poles, drive_rows, turn, std)


def bend(pool, poles, rows, turn, std):
    """What is left of the consistency in the bend, as the wrong parts of the model are repaired one by one."""
    moved, seen, slip = told_slip(rows, turn)
    ideal = [s and (s[0], measure(row[:3], poles[s[0]])) for row, s in zip(moved, seen)]
    cases = (("원래 필터", "as in topic 04-02", RED, rows, turn, np.zeros(2)), ("미끄럼각을 알려 줌", "slip angle told", ORANGE, moved, seen, np.zeros(2)),
             ("미끄럼각을 알려 줌 + 기둥의 오차를 매번 새로 뽑음", "slip told, fresh sensor noise", GREEN, moved, ideal, std))
    t, last = DT * np.arange(1, STEPS + 1), slice(-100, None)
    lines = ["", "# 커브에서 (초기 위치 표준편차 0.3 m, 마지막 10초)", "", f"미끄럼각은 평균 {np.rad2deg(slip[1:STEPS + 1][last]).mean():.2f}도다.", "",
             "| 조건 | 필터 | NEES 평균 (3이 정상) | 옆 방향 오차의 평균 [cm] | 위치 오차 중앙값 [cm] | 5초 이후 NEES 평균의 최댓값 |", "| --- | --- " + "| ---: " * 4 + "|"]
    fig, axes = plt.subplots(2, 1, figsize=(9, 5.6), sharex=True, height_ratios=(1, 2.2))
    axes[0].plot(t, np.rad2deg(slip[1:STEPS + 1]), color=BLUE, label="slip angle of the car [deg]")
    for label, title, color, truth, sights, extra in cases:
        for name in FILTERS:
            runs = np.array([r for r, _ in pool.map(drive, [(truth, sights, poles, name, 0.3, std, extra, seed, False) for seed in range(RUNS)], chunksize=10)])
            yaw = truth[1:STEPS + 1, 2]
            across = (np.cos(yaw) * runs[:, :, 1] - np.sin(yaw) * runs[:, :, 0])[:, last]
            lines.append(f"| {label} | {name} | {runs[:, last, 3].mean():.1f} | {100 * across.mean():.1f} | {100 * np.median(np.hypot(runs[:, last, 0], runs[:, last, 1])):.1f} | {runs[:, 50:, 3].mean(axis=0).max():.1f} |")
            if name == "EKF":
                axes[1].semilogy(t, runs[:, :, 3].mean(axis=0), color=color, label=title)
    axes[1].axhline(3.0, color=GRAY, linestyle="--", label="consistent (n = 3)")
    axes[1].set(xlabel="time [s]", ylabel="mean NEES of the EKF")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "bend.png", dpi=130)
    plt.close(fig)
    return lines


def figure(curves, poles, rows, first, std):
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.3))
    axes[0].plot(*poles.T, "^", color="#111827", markersize=5, label="poles of the map")
    axes[0].plot(rows[:STEPS, 0], rows[:STEPS, 1], color=BLUE, linewidth=2, label="drive")
    axes[0].set(aspect="equal", xlim=(rows[:, 0].min() - 45, rows[:, 0].max() + 45), ylim=(rows[:, 1].min() - 45, rows[:, 1].max() + 45), xlabel="x [m]", ylabel="y [m]", title="CARLA Town10HD")
    for ax, sensor, title, s in ((axes[1], "coarse", "noise of topic 04-02", np.maximum(std, COARSE)), (axes[2], "laser", "the laser as it is", std)):
        for name, (_, color) in FILTERS.items():
            ax.loglog(STARTS, [curves[sensor, start, name][:, :20, 3].mean() for start in STARTS], "o-", color=color, label=f"{name}, mean")
            ax.loglog(STARTS, [np.median(curves[sensor, start, name][:, :20, 3]) for start in STARTS], "s--", color=color, alpha=0.5, label=f"{name}, median")
        ax.axhline(3.0, color=GRAY, linewidth=1, label="consistent mean")
        ax.axvline(min(np.sqrt(2.0 * first * s[0]), first * np.sqrt(s[1])), color=ORANGE, label="limit, equation (6)")
        ax.set(xlabel="initial position std [m]", ylabel="NEES in the first 2 s", title=title)
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "nees.png", dpi=130)
    plt.close(fig)


def measure_poles(port):
    import scans
    import town
    from poles import survey
    data = {}
    scans.load(port, TOWN)
    with town.town_world(port, TOWN) as world:
        data["map"] = survey(world, scans.spots(world))[:, :2]
        for road, place, seed in (("side", town.Road(TOWN, -38.0, 16.1, 150.0, 90.0), 1), ("downtown", town.Road(TOWN, 22.0, -68.0, 200.0), 2)):
            data[f"rows_{road}"], data[f"seen_{road}"] = scans.record(world, place, seed)
    np.savez_compressed(RESULTS / "poles.npz", **data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        measure_poles(args.port)
    import heading
    with ProcessPoolExecutor(5) as pool:
        tables = [*report(pool), "", "---", "", "모델이 틀린 경우. 아래의 표는 GPS와 자이로로 달린 다른 기록(data.npz)에서 나온다.", "", *heading.report(np.load(RESULTS / "data.npz"), pool)]
    (RESULTS / "tables.md").write_text("\n".join(tables) + "\n", encoding="utf-8")
