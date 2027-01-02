"""Localise the CARLA car with its GPS and gyro. `--replot` redraws everything from results/data.npz without a server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from localiser import CAR, GPS_EVERY, GPS_STD, GYRO_STD, ROOT, SPEED_STD, WHEEL_STD, START_STD, Localised, Localiser

sys.path.insert(0, str(ROOT / "02_control" / "04_lqr"))

from adlab.animation import Car, save_gif
from adlab.path import Path
from adlab.simulation import CONTROL_DT
from adlab.vehicle import State, wrap_angle
from lqr import LQR
from twin import Compensated, Twin, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
SPEEDS, RUNS = {"DOWNTOWN": 10.0, "HIGHWAY": 15.0}, 100
ROAD_NAMES = {"DOWNTOWN": "도심", "HIGHWAY": "고속도로"}
FILTERS = {"wheel": Localiser("wheel"), "wheel_slip": Localiser("wheel", True), "gyro": Localiser("gyro"), "slip": Localiser("gyro", True)}
NAMES = {"wheel": "바퀴각", "wheel_slip": "바퀴각 + 미끄럼각과 지연", "gyro": "자이로", "slip": "자이로 + 미끄럼각"}
LABELS = {"wheel": "wheel angle", "wheel_slip": "wheel angle + slip + lag", "gyro": "gyro", "slip": "gyro + slip"}
COLORS = {"wheel": ORANGE, "wheel_slip": GREEN, "gyro": RED, "slip": BLUE}
LOOP_ROAD, LOOP_SPEED, LOOP_GPS, SEEDS = "HIGHWAY", 15.0, 0.1, 8  # A good GPS, so that the small offsets are visible.
LOOPS = {  # Filter and whether the controller knows the slip angle.
    "wheel": ("wheel", False, "바퀴각", "보정 없음", ORANGE, "wheel angle, plain controller"),
    "gyro": ("gyro", False, "자이로", "보정 없음", RED, "gyro, plain controller"),
    "half": ("slip", False, "자이로 + 미끄럼각", "보정 없음", GREEN, "gyro + slip, plain controller"),
    "both": ("slip", True, "자이로 + 미끄럼각", "미끄럼 보정", BLUE, "gyro + slip, compensated controller"),
    "truth": (None, True, "참값", "미끄럼 보정", GRAY, "true state, compensated controller"),
}


def controller(v, compensated=True):
    q, r = {10.0: (1.0, 10.0), 15.0: (0.1, 1.0)}[v]  # As tuned in topic 08-02.
    lqr = LQR(CAR.as_vehicle_params(v), v, q_lateral=q, r=r)
    return Compensated(lqr) if compensated else lqr


class Recorder:
    """Passes a car through and writes down state, wheel angle and sensors of every step."""

    def __init__(self, car, gps, gyro):
        self.car, self.gps, self.gyro, self.rows = car, gps, gyro, []
        self.start, self.wheel_angle, self.tick = car.start, car.wheel_angle, car.tick

    def state(self):
        s = self.car.state()
        self.rows.append((s.x, s.y, s.yaw, s.v, self.car.wheel_angle(), self.gyro(), *self.gps()))
        return s


def measure(port):
    import town
    from bridge import Vehicle
    from sensors import attached, gnss, imu, to_plane
    data = {}
    for road, v in SPEEDS.items():
        place = getattr(town, road)
        with town.town_world(port, place.town) as world:
            frame, path = town.lane(world, place)
            data[f"path_{road}"] = [path.x, path.y, path.yaw, path.curvature, path.s]
            car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
            with attached(gnss(car), imu(car)) as (clean, inertial):
                def gps():
                    return to_plane(clean.read(), car)

                def gyro():
                    return -inertial.read().gyroscope.z

                recorder = Recorder(car, gps, gyro)
                closed_loop(recorder, controller(v), path, 0.0, v)
                data[f"drive_{road}"] = recorder.rows
                if road == LOOP_ROAD:
                    for name in LOOPS:
                        for seed in range(1 if name == "truth" else SEEDS):
                            data[f"loop_{name}_{seed}"] = loop(car, path, name, seed, gps, gyro)
            car.actor.destroy()
    np.savez_compressed(RESULTS / "data.npz", **{k: np.array(v, dtype=np.float32) for k, v in data.items()})


def loop(car, path, name, seed, gps, gyro):
    """Lateral error of the real car when the controller uses this filter."""
    kind, compensated, *_ = LOOPS[name]
    if kind is None:
        return closed_loop(car, controller(LOOP_SPEED, compensated), path, 0.0, LOOP_SPEED).lateral_error
    rng = np.random.default_rng(seed)

    def sense(k):
        fix, noise = gps(), rng.normal(size=3)
        return (fix + LOOP_GPS * noise[:2] if k % GPS_EVERY == 0 else None), gyro() + GYRO_STD * noise[2]

    f = FILTERS[kind]
    localised = Localised(car, Localiser(f.turn, f.slip, LOOP_GPS), sense, rng)
    closed_loop(localised, controller(LOOP_SPEED, compensated), path, 0.0, LOOP_SPEED)
    return [path.errors(s)[0] for s in localised.truth]


def twin_loop(job):
    path, name, seed = job
    car = Twin()
    return loop(car, path, name, seed, lambda: np.array([car.x, car.y]), lambda: car.yaw_rate)


def estimate(rows, name, seed):
    """Run one filter over a recorded drive with fresh noise. Returns [x, y, yaw, NEES, NIS] of every step."""
    rng, f = np.random.default_rng(seed), FILTERS[name]
    one = Localiser(f.turn, f.slip)
    one.start(rows[0, :3] + START_STD * rng.normal(size=3))
    out = [np.r_[one.x, np.nan, np.nan]]
    noise = rng.normal(size=(len(rows), 5))
    for k in range(1, len(rows)):
        _, _, _, v, wheel, gyro, *fix = rows[k]
        n = noise[k]
        one.step(v + SPEED_STD * n[0], wheel + WHEEL_STD * n[1], gyro + GYRO_STD * n[2],
                 np.array(fix) + GPS_STD * n[3:] if k % GPS_EVERY == 0 else None)
        gap = one.x - rows[k, :3]
        gap[2] = wrap_angle(gap[2])
        out.append(np.r_[one.x, gap @ np.linalg.solve(one.P, gap), one.nis])
    return np.array(out)


def errors(job):
    rows, name, seed = job
    seen = estimate(rows, name, seed)
    gap = seen[:, :3] - rows[:, :3]
    return np.column_stack([np.hypot(gap[:, 0], gap[:, 1]), np.rad2deg(wrap_angle(gap[:, 2])), seen[:, 3:]])


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def curves(path):
    """Distance at which the first bend begins and ends."""
    bend = np.flatnonzero(path.curvature > 0.7 * path.curvature[:2500].max())
    last = bend[np.argmax(np.diff(np.r_[bend, 10**9]) > 1)]
    return path.s[bend[0]], path.s[last]


def report(data, pool):
    paths = {road: Path(*data[f"path_{road}"].astype(float)) for road in SPEEDS}
    lines = []
    fig, axes = plt.subplots(1, 2, figsize=(13, 4))
    for ax, (road, v) in zip(axes, SPEEDS.items()):
        rows, path = data[f"drive_{road}"].astype(float), paths[road]
        gps = np.hypot(*(rows[:, 6:8] - rows[:, :2]).T)
        rate_bias = -np.rad2deg(CAR.slip(1.0, v)) * np.interp(v * CONTROL_DT * np.arange(len(rows)), path.s, path.curvature)
        begin, end = (round(x / v / CONTROL_DT) for x in curves(path))
        late = slice((begin + end) // 2, end)
        lines += [f"# {ROAD_NAMES[road]}, {v:g} m/s (잡음 {RUNS}번)", "", f"잡음 없는 GPS와 참값의 차이는 최대 {100 * gps.max():.1f} cm다.", "",
                  "| 필터 | 첫 커브의 뒤쪽 절반: 식 (2)의 쏠림 [deg] | 측정 [deg] | 방향각 오차 RMS [deg] | 위치 오차 RMS [m] | 커브에서 NEES (3이 정상) | NIS (2가 정상) |", "| --- " + "| ---: " * 6 + "|"]
        for name in FILTERS:
            runs = np.array(list(pool.map(errors, [(rows, name, seed) for seed in range(RUNS)], chunksize=10)))
            expected = 0.0 if "slip" in name else rate_bias[late].mean()
            lines.append(f"| {NAMES[name]} | {expected:.2f} | {runs[:, late, 1].mean():.2f} | {np.sqrt(np.mean(runs[:, :, 1] ** 2)):.2f} | {np.sqrt(np.mean(runs[:, :, 0] ** 2)):.3f} | {runs[:, late, 2].mean():.1f} | {runs[:, late, 3].mean():.1f} |")
            ax.plot(v * CONTROL_DT * np.arange(len(rows)), runs[:, :, 1].mean(axis=0), color=COLORS[name], label=LABELS[name])
        ax.plot(v * CONTROL_DT * np.arange(len(rows)), rate_bias, "--", color=GRAY, label="equation (2)")
        ax.set(xlabel="distance [m]", ylabel="mean heading error [deg]", title=f"{road.lower()}, {v:g} m/s")
        lines.append("")
    save(fig, "heading.png")

    path = paths[LOOP_ROAD]
    begin, end = (round(x / LOOP_SPEED / CONTROL_DT) for x in curves(path))
    late = slice((begin + end) // 2, end)
    gain = controller(LOOP_SPEED, False).gain
    push = -100.0 * gain[1] / gain[0] * CAR.slip(np.interp(LOOP_SPEED * CONTROL_DT * np.arange(begin, end), path.s, path.curvature)[(end - begin) // 2:].mean(), LOOP_SPEED)
    lines += [f"# 추정값으로 조향할 때의 실제 횡오차 ({ROAD_NAMES[LOOP_ROAD]} {LOOP_SPEED:g} m/s, GPS 잡음 {LOOP_GPS:g} m, 시드 {SEEDS}번) [cm]", "",
              "| 위치 추정 | 제어기 | 커브 안, 식 | 모델 | CARLA (표준오차) | 커브를 나온 뒤 4초의 최대, 모델 | CARLA | 전체 RMS, 모델 | CARLA |", "| --- | --- " + "| ---: " * 7 + "|"]
    fig, ax = plt.subplots(figsize=(10, 4))
    for name, (_, _, kind, steering, color, label) in LOOPS.items():
        seeds = range(1 if name == "truth" else SEEDS)
        both = [[100.0 * np.array(run) for run in pool.map(twin_loop, [(path, name, seed) for seed in seeds])], [100.0 * data[f"loop_{name}_{seed}"] for seed in seeds]]
        cells = [[f"{f(runs):.1f}" for runs in both] for f in (
            lambda runs: np.mean([run[late].mean() for run in runs]), lambda runs: np.mean([np.abs(run[end:end + 80]).max() for run in runs]),
            lambda runs: np.sqrt(np.mean([np.mean(run**2) for run in runs])))]
        if name != "truth":
            cells[0][1] += f" ({np.std([run[late].mean() for run in both[1]], ddof=1) / np.sqrt(SEEDS):.1f})"
        lines.append(f"| {kind} | {steering} | {push if name == 'half' else 0.0:.1f} | " + " | ".join(c for pair in cells for c in pair) + " |")
        n = min(map(len, both[1]))
        ax.plot(LOOP_SPEED * CONTROL_DT * np.arange(n), np.mean([run[:n] for run in both[1]], axis=0), color=color, label=label)
    ax.axvspan(*curves(path), color="#E5E7EB", zorder=0, label="first bend")
    ax.set(xlabel="distance [m]", ylabel="real lateral error [cm]", title=f"CARLA highway, 15 m/s, mean of {SEEDS} drives")
    save(fig, "loop.png")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    animation(data[f"drive_{LOOP_ROAD}"].astype(float), path)


def animation(rows, path):
    """True heading and the heading of the gyro filter on the highway bend."""
    seen = estimate(rows, "gyro", 1)
    rng = np.random.default_rng(1)
    fixes = rows[::GPS_EVERY, 6:8] + GPS_STD * rng.normal(size=(len(rows[::GPS_EVERY]), 2))
    fig, ax = plt.subplots(figsize=(7, 4.6))
    ax.plot(path.x, path.y, "--", color=GRAY)
    dots, body = ax.plot([], [], ".", color=ORANGE, label="GPS")[0], Car(ax, BLUE)
    real, guess = ax.plot([], [], color=BLUE, label="true heading")[0], ax.plot([], [], color=RED, label="estimated heading")[0]
    ax.set(aspect="equal", xlabel="x [m]", ylabel="y [m]")
    ax.legend(loc="upper left")

    def draw(k):
        x, y, yaw, *_ = rows[k]
        body.set(x, y, yaw, rows[k, 4])
        first = max(0, k // GPS_EVERY - 12)
        dots.set_data(*fixes[first:k // GPS_EVERY + 1].T)
        for line, angle in ((real, yaw), (guess, seen[k, 2])):
            line.set_data([x, x + 14 * np.cos(angle)], [y, y + 14 * np.sin(angle)])
        ax.set(xlim=(x - 14, x + 14), ylim=(y - 9, y + 9), title=f"t = {k * CONTROL_DT:.1f} s, heading error {np.rad2deg(wrap_angle(seen[k, 2] - yaw)):.1f} deg")

    save_gif(fig, draw, range(0, min(len(rows), 260), 4), RESULTS / "animation.gif", fps=8)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        measure(args.port)
    with ProcessPoolExecutor(8) as pool:
        report(np.load(RESULTS / "data.npz"), pool)
