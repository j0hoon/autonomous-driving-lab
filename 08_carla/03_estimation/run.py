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
from adlab.path import arc
from adlab.simulation import CONTROL_DT
from adlab.vehicle import State, wrap_angle
from lqr import LQR
from twin import Twin, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
RADIUS, PATH = 50.0, arc(50.0, 40.0, 250.0)
SPEEDS, RUNS = [5.0, 10.0, 15.0], 100
FILTERS = {"wheel": Localiser("wheel"), "gyro": Localiser("gyro"), "slip": Localiser("gyro", True)}
NAMES = {"wheel": "바퀴각", "gyro": "자이로", "slip": "자이로 + 미끄럼각", "truth": "참값"}
LABELS = {"wheel": "wheel angle", "gyro": "gyro", "slip": "gyro + slip", "truth": "true state"}
COLORS = {"wheel": ORANGE, "gyro": RED, "slip": BLUE, "truth": GRAY}
LOOP_SPEED, LOOP_GPS, SEEDS = 15.0, 0.1, 6  # A good GPS, so that the small offsets are visible.
SPOTS = [(0.0, 0.0), (100.0, 0.0), (400.0, 0.0), (0.0, 40.0), (300.0, 90.0)]


def controller(v):
    return LQR(CAR.as_vehicle_params(v), v, q_lateral=100.0, r=1000.0)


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
    from bridge import Vehicle, plane_world
    from sensors import attached, gnss, imu, to_plane
    data = {}
    with plane_world(port) as world:
        car = Vehicle(world, origin=(100.0, -50.0))
        with attached(gnss(car), gnss(car, GPS_STD, seed=3), imu(car)) as (clean, noisy, inertial):
            def gps():
                return to_plane(clean.read(), car)

            def gyro():
                return -inertial.read().gyroscope.z

            spots = []
            for x, y in SPOTS:
                car.place(x, y)
                s, fix = car.state(), clean.read()
                spots.append((s.x, s.y, *to_plane(fix, car)))
            data["spots"] = spots
            noise = []
            for _ in range(400):
                world.tick()
                noise.append(to_plane(noisy.read(), car) - to_plane(clean.read(), car))
            data["noise"] = noise
            for v in SPEEDS:
                recorder = Recorder(car, gps, gyro)
                closed_loop(recorder, controller(v), PATH, 0.0, v)
                data[f"drive{v:g}"] = recorder.rows
            for name in ("truth", *FILTERS):
                for seed in range(1 if name == "truth" else SEEDS):
                    data[f"loop_{name}_{seed}"] = loop(car, name, seed, gps, gyro)
    np.savez_compressed(RESULTS / "data.npz", **{k: np.array(v, dtype=np.float32) for k, v in data.items()})


def loop(car, name, seed, gps, gyro):
    """Lateral error of the real car when the controller uses this filter."""
    if name == "truth":
        return closed_loop(car, controller(LOOP_SPEED), PATH, 0.0, LOOP_SPEED).lateral_error
    rng = np.random.default_rng(seed)

    def sense(k):
        fix, noise = gps(), rng.normal(size=3)
        return (fix + LOOP_GPS * noise[:2] if k % GPS_EVERY == 0 else None), gyro() + GYRO_STD * noise[2]

    f = FILTERS[name]
    localised = Localised(car, Localiser(f.turn, f.slip, LOOP_GPS), sense, rng)
    closed_loop(localised, controller(LOOP_SPEED), PATH, 0.0, LOOP_SPEED)
    return [PATH.errors(s)[0] for s in localised.truth]


def twin_loop(case):
    car = Twin()
    return loop(car, *case, lambda: np.array([car.x, car.y]), lambda: car.yaw_rate)


def estimate(rows, name, seed):
    """Run one filter over a recorded drive with fresh noise. Returns estimates [x, y, yaw] of every step."""
    rng, f = np.random.default_rng(seed), FILTERS[name]
    one = Localiser(f.turn, f.slip)
    one.start(rows[0, :3] + START_STD * rng.normal(size=3))
    out = [one.x]
    noise = rng.normal(size=(len(rows), 5))
    for k in range(1, len(rows)):
        _, _, _, v, wheel, gyro, *fix = rows[k]
        n = noise[k]
        one.step(v + SPEED_STD * n[0], wheel + WHEEL_STD * n[1], gyro + GYRO_STD * n[2],
                 np.array(fix) + GPS_STD * n[3:] if k % GPS_EVERY == 0 else None)
        out.append(one.x)
    return np.array(out)


def errors(job):
    rows, name, seed = job
    gap = estimate(rows, name, seed) - rows[:, :3]
    return np.column_stack([np.hypot(gap[:, 0], gap[:, 1]), np.rad2deg(wrap_angle(gap[:, 2]))])


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend()
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def report(data, pool):
    lines = ["# GPS 좌표 (잡음 없음)", "", "| 실제 위치 [m] | 그대로 바꾼 위치 [m] | 맞춰서 바꾼 위치의 오차 [cm] |", "| --- | --- | ---: |"]
    for x, y, a, b in data["spots"]:
        lines.append(f"| ({x:.1f}, {y:.1f}) | ({a * 0.9996:.2f}, {-b * 0.9996 + 0.0:.2f}) | {100 * np.hypot(a - x, b - y):.1f} |")
    noise = data["noise"]
    lines += ["", f"잡음을 {GPS_STD:g} m로 설정했을 때 측정한 표준편차: {noise[:, 0].std():.2f}, {noise[:, 1].std():.2f} m. "
              f"이웃한 측정끼리의 상관: {np.corrcoef(noise[1:, 0], noise[:-1, 0])[0, 1]:.2f}"]

    lines += ["", f"# 원에서의 추정 (반지름 {RADIUS:g} m, 잡음 {RUNS}번)", "",
              "| v [m/s] | 필터 | 예측: 방향각 쏠림 [deg] | 측정 [deg] | 방향각 오차 RMS [deg] | 위치 오차 RMS [m] |", "| ---: | --- " + "| ---: " * 4 + "|"]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    bias = {name: [] for name in FILTERS}
    for v in SPEEDS:
        rows = data[f"drive{v:g}"].astype(float)
        half = len(rows) // 2
        for name in FILTERS:
            runs = np.array(list(pool.map(errors, [(rows, name, seed) for seed in range(RUNS)], chunksize=10)))
            mean = runs[:, half:, 1].mean()
            bias[name].append(mean)
            expected = 0.0 if name == "slip" else -np.rad2deg(CAR.slip(1.0 / RADIUS, v))
            lines.append(f"| {v:g} | {NAMES[name]} | {expected:.2f} | {mean:.2f} | {np.sqrt(np.mean(runs[:, half:, 1] ** 2)):.2f} "
                         f"| {np.sqrt(np.mean(runs[:, half:, 0] ** 2)):.3f} |")
            if v == 15.0:
                axes[0].plot(CONTROL_DT * np.arange(len(rows)), runs[:, :, 1].mean(axis=0), color=COLORS[name], label=LABELS[name])
    axes[0].axhline(-np.rad2deg(CAR.slip(1.0 / RADIUS, 15.0)), color=GRAY, linestyle="--", label="predicted")
    axes[0].set(xlabel="time [s]", ylabel="mean heading error [deg]", title="15 m/s, circle from 2.7 s")
    fine = np.linspace(0.0, 16.0, 50)
    axes[1].plot(fine, -np.rad2deg(CAR.slip(1.0 / RADIUS, fine)), "--", color=GRAY, label="predicted")
    for name in FILTERS:
        axes[1].plot(SPEEDS, bias[name], "o", color=COLORS[name], label=LABELS[name])
    axes[1].set(xlabel="speed [m/s]", ylabel="heading bias [deg]", title="The bias grows with the square of the speed")
    save(fig, "heading.png")

    gain = controller(LOOP_SPEED).gain
    push = -100.0 * gain[1] / gain[0] * CAR.slip(1.0 / RADIUS, LOOP_SPEED)
    lines += ["", f"# 추정값으로 조향할 때의 실제 횡오차 ({LOOP_SPEED:g} m/s, GPS 잡음 {LOOP_GPS:g} m, 시드 {SEEDS}번) [cm]", "",
              "| 제어기가 쓰는 값 | 식으로 예측 | 측정 모델 | CARLA | CARLA, 시드 사이 표준편차 | CARLA, 커브에 들어갈 때 최대 |", "| --- | ---: | ---: | ---: | ---: | ---: |"]
    fig, ax = plt.subplots(figsize=(8, 4))
    for name in ("truth", *FILTERS):
        seeds = range(1 if name == "truth" else SEEDS)
        model = [100.0 * np.mean(run[len(run) // 2:]) for run in pool.map(twin_loop, [(name, seed) for seed in seeds])]
        real = [data[f"loop_{name}_{seed}"] * 100.0 for seed in seeds]
        tails = [run[len(run) // 2:].mean() for run in real]
        expected = push if name in ("truth", "slip") else 0.0
        lines.append(f"| {NAMES[name]} | {expected:.1f} | {np.mean(model):.1f} | {np.mean(tails):.1f} | {np.std(tails):.1f} | {np.mean([run.min() for run in real]):.1f} |")
        n = min(map(len, real))
        ax.plot(CONTROL_DT * np.arange(n), np.mean([run[:n] for run in real], axis=0), color=COLORS[name], label=LABELS[name])
    ax.axhline(push, color=GRAY, linestyle=":", label="predicted")
    ax.set(xlabel="time [s]", ylabel="real lateral error [cm]", title="A biased heading hides the steady offset but widens the turn-in")
    save(fig, "loop.png")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    animation(data["drive15"].astype(float))


def animation(rows):
    """True heading and the heading of the gyro filter on the circle at 15 m/s."""
    seen = estimate(rows, "gyro", 1)
    rng = np.random.default_rng(1)
    fixes = rows[::GPS_EVERY, 6:8] + GPS_STD * rng.normal(size=(len(rows[::GPS_EVERY]), 2))
    fig, ax = plt.subplots(figsize=(7, 4.6))
    ax.plot(PATH.x, PATH.y, "--", color=GRAY)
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

    save_gif(fig, draw, range(40, min(len(rows), 300), 4), RESULTS / "animation.gif", fps=8)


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
