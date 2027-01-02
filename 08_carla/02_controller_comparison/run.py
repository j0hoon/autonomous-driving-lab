"""Chapter 02 controllers on the CARLA car, on roads of CARLA's towns. `--replot` and `--tune` need no server."""
import argparse
import itertools
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
sys.path.insert(0, str(ROOT / "08_carla"))
for topic in ("01_pid", "02_pure_pursuit", "03_stanley", "04_lqr", "05_mpc"):
    sys.path.insert(0, str(ROOT / "02_control" / topic))

from adlab.animation import save_gif
from adlab.path import Path, lane_change
from adlab.simulation import CONTROL_DT, Log, metrics
from lqr import LQR
from mpc import MPC
from pid import LateralPID
from pure_pursuit import PurePursuit
from stanley import Stanley
from twin import Compensated, Twin, TwinParams, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
CAR = TwinParams()
COLORS = {"PID": "#9333EA", "Pure Pursuit": "#2563EB", "Stanley": "#EA580C", "LQR": "#059669", "MPC": "#DC2626"}
MAKE = {
    "PID": lambda car, v, kp, kd: LateralPID(kp, 0.0, kd),
    "Pure Pursuit": lambda car, v, ld: PurePursuit(car.wheelbase, ld),
    "Stanley": lambda car, v, k: Stanley(car.wheelbase, k),
    "LQR": lambda car, v, q, r: LQR(car, v, q_lateral=q, r=r),
    "MPC": lambda car, v, q, r: MPC(car, v, q_lateral=q, r=r),
}
# As chosen in 02_control/06_comparison for another car at 10 m/s.
OLD = {"PID": (0.4, 0.24), "Pure Pursuit": (6.0,), "Stanley": (2.0,), "LQR": (100.0, 1000.0), "MPC": (1.0, 10.0)}
# Chosen on the measured model with a lane change and a 60 m curve (`--tune`); neither is driven here.
TUNED = {
    5.0: {"PID": (0.3, 0.24), "Pure Pursuit": (4.0,), "Stanley": (2.0,), "LQR": (10.0, 100.0), "MPC": (10.0, 100.0)},
    10.0: {"PID": (0.2, 0.12), "Pure Pursuit": (5.0,), "Stanley": (2.0,), "LQR": (1.0, 10.0), "MPC": (10.0, 100.0)},
    15.0: {"PID": (0.2, 0.12), "Pure Pursuit": (8.0,), "Stanley": (3.0,), "LQR": (0.1, 1.0), "MPC": (1.0, 10.0)},
}
TOWNS = {5.0: "DOWNTOWN", 10.0: "DOWNTOWN", 15.0: "HIGHWAY"}
ROAD_NAMES = {"DOWNTOWN": "도심", "HIGHWAY": "고속도로"}
CASES = [(speed, kind, y0, name) for speed in TOWNS for kind in ("old", "tuned") for y0 in (0.0, 1.0) for name in MAKE]
NERVOUS, REPEATS = (100.0, 0.01), 4  # The LQR weights that won chapter 02 when every drive started on the path.


def controller(speed, kind, name):
    if kind == "old":
        return MAKE[name](CAR.as_vehicle_params(speed), speed, *OLD[name])
    return compensated(speed, name, TUNED[speed][name])


def compensated(speed, name, gains):
    car = CAR.as_vehicle_params(speed)
    if name == "MPC":  # Its rate limit is max_steer_rate * lag from the present angle; here the wheel, not the lag, sets the step.
        car = replace(car, max_steer_rate=car.max_steer_rate * CONTROL_DT / car.steer_lag)
    return Compensated(MAKE[name](car, speed, *gains), feedforward=name == "PID", lead=car.wheelbase if name == "Stanley" else 0.0)


WEIGHTS = list(itertools.product((0.1, 1.0, 10.0), (0.1, 0.3, 1.0, 3.0, 10.0, 30.0, 100.0, 300.0, 1000.0)))
GRID = {
    "PID": list(itertools.product((0.05, 0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 1.2), (0.02, 0.04, 0.08, 0.12, 0.16, 0.24, 0.36, 0.48, 0.7))),
    "Pure Pursuit": [(ld,) for ld in (2.0, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0, 12.0)],
    "Stanley": [(k,) for k in (0.1, 0.25, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0)],
    "LQR": WEIGHTS, "MPC": WEIGHTS,
}


def training_curve(radius=60.0, straight=40.0, entry=20.0, length=150.0, ds=0.02):
    """Straight, a piece whose curvature grows evenly, then a circle."""
    s = np.arange(0.0, length, ds)
    yaw = np.cumsum(np.clip((s - straight) / entry, 0.0, 1.0) / radius) * ds
    return Path.from_xy(np.cumsum(np.cos(yaw)) * ds, np.cumsum(np.sin(yaw)) * ds)


def score(job):
    """Chapter 02's score, summed over the training drives; infinite when the car is lost."""
    speed, name, gains = job
    total = 0.0
    for path, y0 in ((lane_change(), 0.0), (lane_change(), 1.0), (training_curve(), 0.0)):
        log = closed_loop(Twin(), compensated(speed, name, gains), path, y0, speed, max_time=45.0)
        size = np.abs(log.lateral_error)
        if size.max() > size[0] + 1.0 or size[-20:].max() > 0.5:
            return np.inf
        total += metrics(log)["lateral_rms_m"] + 0.005 * metrics(log)["steer_rate_rms_deg_s"]
    return total


def tune(pool):
    for speed, name in itertools.product(TOWNS, MAKE):
        scores = list(pool.map(score, [(speed, name, gains) for gains in GRID[name]]))
        best = int(np.argmin(scores))
        used = scores[GRID[name].index(TUNED[speed][name])]
        print(f"{speed:4g} m/s {name:13} best {GRID[name][best]} {scores[best]:.4f}, used {TUNED[speed][name]} {used:.4f}", flush=True)


def nervous():
    return LQR(CAR.as_vehicle_params(10.0), 10.0, q_lateral=NERVOUS[0], r=NERVOUS[1])


def drive(car, case, path):
    speed, kind, y0, name = case
    return closed_loop(car, controller(speed, kind, name), path, y0, speed)


def drive_twin(job):
    return drive(Twin(), *job)


def shorten(path, length):
    n = int(np.searchsorted(path.s, length))
    return Path(*(getattr(path, f)[:n] for f in ("x", "y", "yaw", "curvature", "s")))


def road_of(speed, path):
    return shorten(path, 220.0) if speed == 5.0 else path  # Long enough for the first bend.


def measure(port):
    import town
    from bridge import Vehicle
    arrays = {}
    for road in ("DOWNTOWN", "HIGHWAY"):
        place = getattr(town, road)
        with town.town_world(port, place.town) as world:
            frame, path = town.lane(world, place)
            arrays[f"path_{road}"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s])
            car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
            for i, case in enumerate(CASES):
                if TOWNS[case[0]] == road:
                    arrays[f"{i}"] = pack(drive(car, case, road_of(case[0], path)))
            if road == "DOWNTOWN":
                for k in range(REPEATS):
                    arrays[f"nervous_{k}"] = pack(closed_loop(car, nervous(), path, 0.0, 10.0, lost=5.0))
            car.actor.destroy()
    np.savez_compressed(RESULTS / "data.npz", **{k: a.astype(np.float32) for k, a in arrays.items()})


def pack(log):
    return np.array([getattr(log, f) for f in Log.__dataclass_fields__])


def load():
    with np.load(RESULTS / "data.npz") as data:
        paths = {road: Path(*data[f"path_{road}"].astype(float)) for road in ROAD_NAMES}
        return paths, {c: Log(*data[f"{i}"].astype(float)) for i, c in enumerate(CASES)}, [Log(*data[f"nervous_{k}"].astype(float)) for k in range(REPEATS)]


def front_error(log):
    return log.lateral_error + CAR.wheelbase * np.sin(log.heading_error)


def rms(error):
    return 100.0 * np.sqrt(np.mean(error**2))


def settled(log):
    """Seconds until the error stays below 10 cm for the first time during two seconds, and the swing to the other side [cm]."""
    size = np.abs(log.lateral_error)
    ok = [k for k in range(len(size) - 40) if size[k:k + 40].max() < 0.1]
    end = ok[0] if ok else len(size)
    return (f"{log.t[end]:.1f}" if ok else "-"), max(0.0, -100.0 * log.lateral_error[:60].min())


def settling_part(path, speed):
    """Curvature and steps of the last quarter of the first long bend."""
    bend = np.flatnonzero(np.abs(path.curvature) > 0.7 * np.abs(path.curvature).max())
    runs = np.split(bend, np.flatnonzero(np.diff(bend) > 1) + 1)
    first = next(r for r in runs if len(r) > 300)
    last = first[-len(first) // 4:]
    return path.curvature[last].mean(), slice(round(path.s[last[0]] / speed / CONTROL_DT), round(path.s[last[-1]] / speed / CONTROL_DT))


def offset(name, kind, speed, curvature):
    """Steady lateral error in a bend by equations (2) to (5) [cm]; none for MPC."""
    slip, length = CAR.slip(curvature, speed), CAR.wheelbase
    geometry = length**2 * curvature / 2.0
    if kind == "tuned":
        return None if name == "MPC" else 100.0 * (geometry - length * slip if name == "Stanley" else 0.0)
    if name == "LQR":
        gain = LQR(CAR.as_vehicle_params(speed), speed, q_lateral=OLD[name][0], r=OLD[name][1]).gain
        return -100.0 * gain[1] / gain[0] * slip
    return {"PID": lambda kp, kd: -100.0 * (np.arctan(length * curvature) + kd * speed * slip) / kp,
            "Pure Pursuit": lambda ld: -100.0 * ld * slip,
            "Stanley": lambda k: 100.0 * (geometry - (speed / k + length) * slip),
            "MPC": lambda q, r: None}[name](*OLD[name])


def report(pool):
    paths, real, lost = load()
    guesses = dict(zip(CASES, pool.map(drive_twin, [(c, road_of(c[0], paths[TOWNS[c[0]]])) for c in CASES])))
    lines = []
    for speed, road in TOWNS.items():
        lines += [f"# {speed:g} m/s, {ROAD_NAMES[road]}: 경로 위에서 출발", "",
                  "| 제어기 | 02장 그대로, 모델 [cm] | 02장 그대로, CARLA [cm] | 보정과 튜닝, 모델 [cm] | 보정과 튜닝, CARLA [cm] | CARLA 최대 [cm] | CARLA 앞바퀴 RMS [cm] |",
                  "| --- " + "| ---: " * 6 + "|"]
        for name in MAKE:
            pair = [(guesses[speed, kind, 0.0, name], real[speed, kind, 0.0, name]) for kind in ("old", "tuned")]
            cells = [f"{rms(log.lateral_error):.1f}" for two in pair for log in two]
            best = pair[1][1]
            lines.append(f"| {name} | " + " | ".join(cells) + f" | {100 * np.abs(best.lateral_error).max():.1f} | {rms(front_error(best)):.1f} |")
        lines += ["", f"## {speed:g} m/s: 커브 안에서 자리 잡는 횡오차", "", "| 제어기 | 02장 그대로, 식 [cm] | CARLA [cm] | 보정과 튜닝, 식 [cm] | CARLA [cm] |", "| --- " + "| ---: " * 4 + "|"]
        part = settling_part(road_of(speed, paths[road]), speed)
        for name in MAKE:
            cells = [f(kind) for kind in ("old", "tuned") for f in (
                lambda kind: offset(name, kind, speed, part[0]), lambda kind: 100 * real[speed, kind, 0.0, name].lateral_error[part[1]].mean())]
            lines.append(f"| {name} | " + " | ".join("-" if c is None else f"{c:.1f}" for c in cells) + " |")
        lines += ["", f"## {speed:g} m/s: 1 m 왼쪽에서 출발 (CARLA)", "",
                  "| 제어기 | 02장 그대로: 10 cm 안에 드는 시간 [s] | 반대쪽으로 넘어간 거리 [cm] | 보정과 튜닝: 시간 [s] | 넘어간 거리 [cm] |", "| --- " + "| ---: " * 4 + "|"]
        for name in MAKE:
            (a, b), (c, d) = (settled(real[speed, kind, 1.0, name]) for kind in ("old", "tuned"))
            lines.append(f"| {name} | {a} | {b:.0f} | {c} | {d:.0f} |")
        lines.append("")
    gaps = np.array([abs(rms(guesses[c].lateral_error) - rms(real[c].lateral_error)) for c in CASES])
    shares = gaps / [rms(real[c].lateral_error) for c in CASES]
    lines += ["# 예측이 얼마나 맞았나", "", f"- {len(CASES)}번의 주행에서 횡오차 RMS의 차이: 중앙값 {np.median(gaps):.2f} cm ({100 * np.median(shares):.1f}%), 최대 {gaps.max():.2f} cm",
              f"- 과하게 튜닝한 LQR (q = {NERVOUS[0]:g}, r = {NERVOUS[1]:g}, 10 m/s 도심): {REPEATS}번 중 {sum(np.abs(log.lateral_error).max() > 1.0 for log in lost)}번 이탈. "
              "처음 10 cm를 넘은 곳 [m]: " + ", ".join(f"{10.0 * log.t[np.argmax(np.abs(log.lateral_error) > 0.1)]:.0f}" if np.abs(log.lateral_error).max() > 0.1 else "없음" for log in lost)]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(paths, guesses, real)
    animation(paths["DOWNTOWN"], [("LQR, gains of chapter 02", "#6B7280", real[10.0, "old", 0.0, "LQR"]), ("LQR, slip compensated and tuned", COLORS["LQR"], real[10.0, "tuned", 0.0, "LQR"])])


def animation(path, drives):
    """The same LQR before and after, on the downtown road."""
    fig, (map_, plot) = plt.subplots(1, 2, figsize=(10, 4), gridspec_kw={"width_ratios": (1, 1.3)})
    map_.plot(path.x, path.y, color="#6B7280", linewidth=8, alpha=0.3)
    map_.set(aspect="equal", xlabel="x [m]", ylabel="y [m]", title="CARLA Town10HD, 10 m/s")
    plot.fill_between(path.s, -14, 10, where=np.abs(path.curvature) > 0.003, color="#E5E7EB")
    plot.set(xlim=(0, path.s[-1] - 20), ylim=(-14, 10), xlabel="distance [m]", ylabel="lateral error [cm]")
    car = map_.plot([], [], "o", color=drives[1][1], markersize=9)[0]
    lines = [plot.plot([], [], color=color, label=name, linewidth=2)[0] for name, color, _ in drives]
    plot.legend(loc="upper left", fontsize=9)
    fig.tight_layout()

    def draw(k):
        log = drives[1][2]
        car.set_data([log.x[k]], [log.y[k]])
        for line, (_, _, one) in zip(lines, drives):
            line.set_data(10.0 * one.t[:k], 100.0 * one.lateral_error[:k])

    save_gif(fig, draw, range(0, min(len(one.t) for _, _, one in drives), 8), RESULTS / "animation.gif", fps=10)



def figures(paths, guesses, real):
    fig, axes = plt.subplots(2, 2, figsize=(13, 7.5), sharex="row")
    for row, speed in zip(axes, (10.0, 15.0)):
        path = paths[TOWNS[speed]]
        for ax, kind, title in zip(row, ("old", "tuned"), ("gains of chapter 02", "slip compensated, tuned for this car")):
            top = 32 if kind == "old" else 14
            ax.fill_between(path.s, -top, top, where=np.abs(path.curvature) > 0.003, color="#E5E7EB", label="curve")
            for name in MAKE:
                for log, style in ((real[speed, kind, 0.0, name], "-"), (guesses[speed, kind, 0.0, name], "--")):
                    ax.plot(speed * log.t, 100 * log.lateral_error, style, color=COLORS[name], linewidth=1.6 if style == "-" else 1, label=name if style == "-" else None)
            ax.set(title=f"{speed:g} m/s {TOWNS[speed].lower()}: {title}", xlabel="distance [m]", ylabel="lateral error [cm]", ylim=(-top, top), xlim=(0, path.s[-1] - 20))
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8, ncol=2, loc="lower right")
    fig.tight_layout()
    fig.savefig(RESULTS / "comparison.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--tune", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if args.tune:
        with ProcessPoolExecutor(10) as pool:
            tune(pool)
        sys.exit()
    if not args.replot:
        measure(args.port)
    with ProcessPoolExecutor(10) as pool:
        report(pool)
