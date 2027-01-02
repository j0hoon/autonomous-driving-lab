"""LQR on the CARLA car: what feedforward is worth, and why high gains leave the road. `--replot` needs no server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from functools import partial

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "02_control" / "04_lqr")]

from adlab.path import Path, straight
from adlab.simulation import CONTROL_DT, Log
from lqr import LQR
from ramp import HeldStart, LateTwin, RampTwin
from twin import Compensated, Twin, TwinParams, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
CAR, SPEED = TwinParams(), 10.0
CURVE_RS, VARIANTS = (1.0, 10.0, 100.0), ("feedback", "feedforward", "slip")
WEIGHTS = ((1.0, 1.0), (1.0, 0.1), (1.0, 0.01), (1.0, 0.001), (100.0, 0.01))  # (q, r), from calm to nervous.
NERVOUS, TUNED = WEIGHTS[-1], (1.0, 10.0)
OFFSETS = (0.01, 0.02, 0.03, 0.05, 0.07, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.7, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5)
ANGLES, RATE_WEIGHTS = (40.0, 55.0, 70.0, 89.0), ((1.0, 0.01), (1.0, 0.001))  # Largest wheel angle of the car; the wheels turn faster in proportion.
STEPS, REPEATS = (1.0, 3.0, 12.0), 4
MODELS = {"twin": Twin, "late": LateTwin, "ramp": RampTwin}
PARTS = ("curve", "offset", "rate", "town")


def design(q, r):
    return LQR(CAR.as_vehicle_params(SPEED), SPEED, q_lateral=q, r=r)


def curve_controller(r, variant):
    lqr = design(1.0, r)
    if variant == "feedback":
        return lambda state, path: (0.0, float(-lqr.gain @ np.array([*path.errors(state), state.steer])))
    return lqr if variant == "feedforward" else Compensated(lqr)


def pack(log):
    return np.array([getattr(log, f) for f in Log.__dataclass_fields__])


def shorten(path, length):
    n = int(np.searchsorted(path.s, length))
    return Path(*(getattr(path, f)[:n] for f in ("x", "y", "yaw", "curvature", "s")))


def recovers(log):
    return len(log.t) > 150 and np.abs(log.lateral_error[-40:]).max() < 0.1


def climb(car, weights):
    """Start ever farther from the path until the car no longer comes back. Returns the offsets that were driven."""
    return [(y0, recovers(log)) for y0, log in drives_until_failure(car, design(*weights))]


def drives_until_failure(car, lqr):
    for y0 in OFFSETS:
        log = closed_loop(car, lqr, straight(100.0), y0, SPEED, lost=5.0)
        yield y0, log
        if not recovers(log):
            return


def step_response(car, degrees):
    """Angle the car turns with, per control period, for a step of the steering command at 10 m/s that ends after five periods."""
    car.start(0.0, SPEED)
    rows = []
    for k in range(5 + 10):  # Five periods straight on, to let the speed settle.
        state = car.state()
        rows.append((np.rad2deg(car.wheel_angle()), np.rad2deg(state.steer)))
        car.tick(2.0 * (SPEED - state.v), np.deg2rad(degrees) if 5 <= k < 10 else 0.0)
    return np.array(rows[5:]).T


def turn_faster(car, angle):
    """Change the largest wheel angle, and with it the speed of the wheels: CARLA moves them by a fixed share of it per second."""
    physics = car.actor.get_physics_control()
    wheels = physics.wheels
    for wheel in wheels[:2]:
        wheel.max_steer_angle = angle
    physics.wheels = wheels
    car.actor.apply_physics_control(physics)
    for _ in range(20):
        car.advance()
    car.max_wheel_angle = np.deg2rad(car.actor.get_physics_control().wheels[0].max_steer_angle)


def measure(port, part):
    import town
    from bridge import Vehicle
    place, arrays = town.DOWNTOWN if part in ("curve", "town") else town.STRAIGHT, {}
    with town.town_world(port, place.town) as world:
        frame, path = town.lane(world, place)
        for angle in ANGLES if part == "rate" else (70.0,):
            car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
            try:
                if part == "curve":
                    arrays["path"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s])
                    for r in CURVE_RS:
                        for variant in VARIANTS:
                            arrays[f"curve_{r:g}_{variant}"] = pack(closed_loop(car, curve_controller(r, variant), shorten(path, 185.0), 0.0, SPEED))
                elif part == "offset":
                    for i, weights in enumerate(WEIGHTS):
                        arrays[f"offset_{i}"] = np.array(climb(HeldStart(car), weights))
                elif part == "rate":
                    turn_faster(car, angle)
                    arrays[f"rate_{angle:g}_wheel"] = step_response(car, 30.0)
                    for i, weights in enumerate(RATE_WEIGHTS):
                        arrays[f"rate_{angle:g}_{i}"] = np.array(climb(HeldStart(car), weights))
                else:
                    for k in range(REPEATS):
                        arrays[f"nervous_{k}"] = pack(closed_loop(car, design(*NERVOUS), path, 0.0, SPEED, lost=5.0))
                    arrays["tuned"] = pack(closed_loop(car, Compensated(design(*TUNED)), path, 0.0, SPEED))
                    for degrees in STEPS:
                        arrays[f"step_{degrees:g}"] = step_response(car, degrees)
            finally:
                car.actor.destroy()
    np.savez_compressed(RESULTS / f"{part}.npz", **{k: np.asarray(a, dtype=np.float32) for k, a in arrays.items()})


def load():
    data = {}
    for part in PARTS:
        with np.load(RESULTS / f"{part}.npz") as file:
            data.update({k: file[k].astype(float) for k in file.files})
    return data


def settling_part(path):
    """Curvature and steps of the last quarter of the first bend."""
    bend = np.flatnonzero(np.abs(path.curvature) > 0.7 * np.abs(path.curvature).max())
    first = np.split(bend, np.flatnonzero(np.diff(bend) > 1) + 1)[0]
    last = first[-len(first) // 4:]
    return path.curvature[last].mean(), slice(*(round(path.s[i] / SPEED / CONTROL_DT) for i in (last[0], last[-1])))


def steady(r, variant, curvature):
    """Steady lateral error in a bend [m], equations (1) and (2)."""
    k1, k2, k3 = design(1.0, r).gain
    slip = CAR.slip(curvature, SPEED)
    if variant == "slip":
        return 0.0
    needed = (1.0 + k3) * np.arctan(CAR.wheelbase * curvature) if variant == "feedback" else 0.0
    return -(needed + k2 * slip) / k1


def first_failure(climbed):
    """First start that failed, or None."""
    return None if climbed[-1][1] else float(climbed[-1][0])


def say(offset):
    return f"{OFFSETS[-1]:g}까지 없음" if offset is None else f"{offset:g}"


def guess(job):
    kind, model, weights, path = job
    car = model()
    if kind == "climb":
        return first_failure(climb(car, weights))
    return closed_loop(car, design(*weights), path, 0.0, SPEED, lost=5.0)


def report(pool):
    data = load()
    path = Path(*data["path"])
    curvature, part = settling_part(path)
    lines = [f"# 커브 안에서 자리 잡는 횡오차 [cm] (도심, {SPEED:g} m/s, 반지름 {1 / curvature:.0f} m)", "",
             "| r | $K_1$ | $K_2$ | $K_3$ | 피드백만, 식 | CARLA | + 곡률 피드포워드, 식 | CARLA | + 미끄럼각 보정, 식 | CARLA |", "| ---: " * 10 + "|"]
    for r in CURVE_RS:
        cells = []
        for variant in VARIANTS:
            log = Log(*data[f"curve_{r:g}_{variant}"])
            cells += [f"{100 * steady(r, variant, curvature):.1f}", f"{100 * log.lateral_error[part].mean():.1f}"]
        lines.append(f"| {r:g} | " + " | ".join(f"{k:.3f}" for k in design(1.0, r).gain) + " | " + " | ".join(cells) + " |")
    lines += ["", "미끄럼각까지 보정했을 때 커브에서 가장 크게 벗어난 거리 [cm]: " + ", ".join(f"r = {r:g}에서 {100 * np.abs(data[f'curve_{r:g}_slip'][4]).max():.1f}" for r in CURVE_RS)]

    jobs = [("climb", model, w, None) for w in WEIGHTS for model in MODELS.values()]
    jobs += [("climb", partial(RampTwin, angle / 70.0), w, None) for angle in ANGLES for w in RATE_WEIGHTS]
    jobs += [("road", model, NERVOUS, path) for model in MODELS.values()]
    answers = iter(list(pool.map(guess, jobs)))

    lines += ["", f"# 직선에서 처음으로 돌아오지 못한 초기 오차 [m] ({SPEED:g} m/s, {OFFSETS[0]:g}~{OFFSETS[-1]:g} m의 {len(OFFSETS)}단계를 작은 것부터)", "",
              "| q | r | $K_1$ | 바퀴가 한 주기에 못 따라가기 시작, 식 | 측정한 모델 | 명령이 한 주기 늦은 모델 | 바퀴가 주기 안에서 서서히 도는 모델 | CARLA |", "| ---: " * 8 + "|"]
    for i, (q, r) in enumerate(WEIGHTS):
        k1 = design(q, r).gain[0]
        cells = [say(next(answers)) for _ in MODELS] + [say(first_failure(data[f"offset_{i}"]))]
        lines.append(f"| {q:g} | {r:g} | {k1:.2f} | {CAR.max_steer_rate * CONTROL_DT / k1:.3f} | " + " | ".join(cells) + " |")

    rates = {}
    lines += ["", "# 바퀴의 속도를 바꾸면: 처음으로 돌아오지 못한 초기 오차 [m]", "",
              "| 바퀴의 최대각 [deg] | 첫 주기에 돈 각 [deg] | " + " | ".join(f"r = {r:g}, 서서히 도는 모델 | r = {r:g}, CARLA" for _, r in RATE_WEIGHTS) + " |", "| ---: " * (2 + 2 * len(RATE_WEIGHTS)) + "|"]
    for angle in ANGLES:
        cells = []
        for i in range(len(RATE_WEIGHTS)):
            rates[angle, i] = next(answers), first_failure(data[f"rate_{angle:g}_{i}"])
            cells += [say(x) for x in rates[angle, i]]
        lines.append(f"| {angle:g} | {data[f'rate_{angle:g}_wheel'][0, 1]:.1f} | " + " | ".join(cells) + " |")

    roads = dict(zip(MODELS, answers))
    lines += ["", f"# 과하게 튜닝한 LQR (q = {NERVOUS[0]:g}, r = {NERVOUS[1]:g})의 도심 주행", "", "| 차 | 횡오차가 처음 10 cm를 넘은 곳 [m] | 도로에 남았나 |", "| --- | ---: | --- |"]
    names = {"twin": "측정한 모델", "late": "명령이 한 주기 늦은 모델", "ramp": "바퀴가 서서히 도는 모델"}
    for name, log in [*((names[k], log) for k, log in roads.items()), *((f"CARLA {k + 1}번째", Log(*data[f"nervous_{k}"])) for k in range(REPEATS))]:
        size = np.abs(log.lateral_error)
        lines.append(f"| {name} | {f'{SPEED * log.t[np.argmax(size > 0.1)]:.0f}' if size.max() > 0.1 else '없음'} | {'이탈' if size.max() > 1.0 else f'예 (최대 {100 * size.max():.1f} cm)'} |")
    tuned = Log(*data["tuned"])
    lines += ["", f"튜닝한 LQR (q = {TUNED[0]:g}, r = {TUNED[1]:g}, 미끄럼각 보정)은 같은 도로에서 RMS {100 * np.sqrt(np.mean(tuned.lateral_error**2)):.1f} cm, 최대 {100 * np.abs(tuned.lateral_error).max():.1f} cm다."]

    lines += ["", "# 핸들을 한 번에 꺾었을 때 차가 도는 각 [deg] (다섯 주기 뒤에 되돌림)", "", "| 꺾은 각 | 차 | " + " | ".join(f"{k}주기 뒤" for k in range(1, 8)) + " |", "| ---: | --- " + "| ---: " * 7 + "|"]
    steps = {}
    for degrees in STEPS:
        steps[degrees] = {"CARLA": data[f"step_{degrees:g}"][1], **{names[k]: step_response(MODELS[k](), degrees)[1] for k in ("twin", "late", "ramp")}}
        lines += [f"| {degrees:g} | {name} | " + " | ".join(f"{x + 0.0:.2f}" for x in row[1:8]) + " |" for name, row in steps[degrees].items()]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(data, path, rates, roads, steps)


def figures(data, path, rates, roads, steps):
    s = lambda log: SPEED * log.t
    fig, axes = plt.subplots(1, 3, figsize=(14, 4), sharey=True)
    titles = ("feedback only", "with curvature feedforward", "with feedforward and slip angle")
    for ax, variant, title in zip(axes, VARIANTS, titles):
        ax.fill_between(path.s, -125, 20, where=np.abs(path.curvature) > 0.003, color="#E5E7EB", label="bend")
        for r, color in zip(CURVE_RS, (GREEN, BLUE, RED)):
            log = Log(*data[f"curve_{r:g}_{variant}"])
            ax.plot(s(log), 100 * log.lateral_error, color=color, label=f"r = {r:g}")
            ax.axhline(100 * steady(r, variant, settling_part(path)[0]), color=color, linestyle=":", linewidth=1)
        ax.set(title=title, xlabel="distance [m]", xlim=(70, 165), ylim=(-125, 20))
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="lower left")
    axes[0].set_ylabel("lateral error [cm]")
    save(fig, "feedforward.png")

    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    periods = np.arange(8)
    for (name, row), color, style, label in zip(steps[12.0].items(), (BLUE, GRAY, ORANGE, GREEN), ("o-", "s--", "^--", "D--"), ("CARLA", "model: wheels jump", "model: one period late", "model: wheels ramp")):
        axes[0].plot(periods, row[:8], style, color=color, label=label)
    axes[0].set(title="12 deg step at 10 m/s", xlabel="control periods after the step", ylabel="angle the car turns with [deg]")
    for log, color, style, label in ((Log(*data["nervous_0"]), BLUE, "-", "CARLA"), (roads["twin"], GRAY, "--", "model: wheels jump"), (roads["late"], ORANGE, "--", "model: one period late (lost at 14 m)"), (roads["ramp"], GREEN, "--", "model: wheels ramp")):
        axes[1].plot(s(log), 100 * log.lateral_error, style, color=color, label=label)
    axes[1].axvspan(path.s[np.argmax(path.curvature > 0.003)], 110, color="#E5E7EB")
    axes[1].set(title="q = 100, r = 0.01 entering the bend", xlabel="distance [m]", ylabel="lateral error [cm]", xlim=(85, 110), ylim=(-60, 60))
    speeds = [data[f"rate_{a:g}_wheel"][0, 1] / CONTROL_DT for a in ANGLES]
    for i, color in enumerate((BLUE, RED)):
        for k, style, label in ((1, "o-", "CARLA"), (0, "--", "model: wheels ramp")):
            axes[2].plot(speeds, [rates[a, i][k] if rates[a, i][k] is not None else np.nan for a in ANGLES], style, color=color, label=f"{label}, r = {RATE_WEIGHTS[i][1]:g}")
    axes[2].set(title="Start that is too far to come back", xlabel="speed of the wheels [deg/s]", ylabel="lateral offset [m]", ylim=(0, None))
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    save(fig, "gain.png")


def save(fig, name):
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", nargs="+", choices=PARTS, help="drive only these parts and do not draw")
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        for part in args.part or PARTS:
            measure(args.port, part)
    if not args.part:
        with ProcessPoolExecutor(5) as pool:
            report(pool)
