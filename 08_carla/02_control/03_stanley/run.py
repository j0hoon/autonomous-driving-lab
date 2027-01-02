"""Stanley on the CARLA car: settling time, largest gain, and the rear axle in bends. `--replot` needs no server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "08_carla" / "01_vehicle_models" / "01_kinematic_bicycle"), str(ROOT / "02_control" / "04_lqr"),
                 str(ROOT / "08_carla" / "02_control" / "01_pid"), str(ROOT / "02_control" / "03_stanley")]

from adlab.path import Path, straight
from adlab.simulation import CONTROL_DT
from adlab.stability import boundary
from adlab.vehicle import State
from lqr import LQR
from margins import CAR, Slow, bend, calm, length_of, load, pack, radius, soften, test, unpack
from ramped import RampedTwin
from stanley import Stanley
from twin import Compensated, Twin, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
SETTLE_SPEEDS, SLOW_GAIN = (5.0, 10.0, 15.0), 0.5
SPEEDS, OFFSETS = (5.0, 10.0, 15.0, 20.0, 25.0), (0.05, 0.5)  # The first offset is the one of chapter 02.
SEARCH = [(v, y0) for v in SPEEDS for y0 in OFFSETS]
CAUSES = ("nominal", "soft tyres", "slow control")
CURVES = [("SIDE_STREET", 5.0), ("DOWNTOWN", 5.0), ("DOWNTOWN", 10.0), ("HIGHWAY", 15.0)]
KINDS = ("original", "compensated")
ROADS = {"SIDE_STREET": "교차로 좌회전", "DOWNTOWN": "도심", "HIGHWAY": "고속도로"}
SQUARES = (0.5, 2.0, 8.0)  # Steering jumps at 10 m/s [deg].
SHAKES, LOWER = (1.0, 2.0, 3.0, 4.0, 5.0), 0.45  # Frequencies of a 1.5 degree steering wave [Hz], and how far the centre of mass is lowered [m].
PARTS = ("settle", "square", "response", "v5", "v10", "v15", "v20", "v25", "causes", *ROADS)


def stanley(k, kind="original"):
    controller = Stanley(CAR.wheelbase, k)
    return Compensated(controller, lead=CAR.wheelbase) if kind == "compensated" else controller


def largest_gain(car, path, v, y0=OFFSETS[0], wrap=lambda c: c):
    """Largest gain with which both the car and its front wheels come to rest."""
    return boundary(lambda k: calm(test(car, wrap(stanley(k)), path, v, y0)), 0.5, 90.0, 0.3)


def shake(car, f):
    """Wheel angle and yaw rate while the steering command is a wave, at 10 m/s. A weak feedback keeps the car in its lane."""
    car.start(0.0, 10.0)
    rows = []
    for k in range(80):
        s = car.state()
        rows.append((car.wheel_angle(), car.yaw_rate() if callable(car.yaw_rate) else car.yaw_rate))
        car.tick(2.0 * (10.0 - s.v), np.deg2rad(1.5) * np.sin(2.0 * np.pi * f * k * CONTROL_DT) - 0.02 * s.y - 0.1 * s.yaw)
    return np.array(rows)


def response(rows, f):
    """Yaw rate over wheel angle at frequency f, as a complex number."""
    k = np.arange(20, len(rows))
    wave = 2.0 * np.pi * f * CONTROL_DT * k
    basis = np.column_stack([np.cos(wave), np.sin(wave), np.ones(len(k)), k])
    wheel, rate = (complex(fit[0], -fit[1]) for fit in np.linalg.lstsq(basis, rows[20:], rcond=None)[0].T)
    return rate / wheel


def measure(port, part):
    import town
    from bridge import Vehicle
    out = {}
    place = getattr(town, part if part in ROADS else "STRAIGHT")
    with town.town_world(port, place.town) as world:
        frame, path = town.lane(world, place)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            if part in ROADS:
                out[f"path_{part}"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s], dtype=np.float32)
                for road, v in CURVES:
                    if road == part:
                        for kind in KINDS:
                            out[f"curve_{road}_{v:g}_{kind}"] = pack(closed_loop(car, stanley(1.0, kind), path, 0.0, v, lost=5.0))
            elif part == "settle":
                out["path_STRAIGHT"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s], dtype=np.float32)
                for v in SETTLE_SPEEDS:
                    out[f"settle_{v:g}"] = pack(test(car, stanley(SLOW_GAIN), path, v, 0.5))
            elif part == "square":
                for angle in SQUARES:
                    car.start(0.0, 10.0)
                    rates = []
                    for _ in range(6):
                        rates.append(car.yaw_rate())
                        car.tick(2.0 * (10.0 - car.state().v), np.deg2rad(angle))
                    out[f"square_{angle:g}"] = np.array(rates)
            elif part == "response":
                for f in SHAKES:
                    out[f"shake_{f:g}"] = shake(car, f)
                physics = car.actor.get_physics_control()
                centre = physics.center_of_mass
                centre.z -= LOWER
                physics.center_of_mass = centre
                car.actor.apply_physics_control(physics)
                for _ in range(40):
                    car.advance()
                out["low_centre"] = largest_gain(car, path, 10.0)
            elif part == "causes":
                out["cause_nominal"] = largest_gain(car, path, 15.0)
                out["cause_slow control"] = largest_gain(car, path, 15.0, wrap=Slow)
                soften(car, 0.5)
                out["cause_soft tyres"] = largest_gain(car, path, 15.0)
            else:
                v = float(part[1:])
                for y0 in OFFSETS:
                    out[f"gain_{v:g}_{y0:g}"] = largest_gain(car, path, v, y0)
        finally:
            car.actor.destroy()
    np.savez_compressed(RESULTS / f"data_{part}.npz", **out)


def linear(k, v):
    return k / v, 1.0 + k * CAR.wheelbase / v


def paper(v, slip=True, **options):
    """Largest stable gain of the linear model."""
    return boundary(lambda k: radius(linear(k, v), v, slip, **options) < 1.0, 0.5, 120.0, 1e-3)


def lag_only(v):
    """Equation (4) of chapter 02 with the lag of this car."""
    margin = CAR.yaw_lag(v) * v - CAR.wheelbase
    return f"{v / margin:.1f}" if margin > 0.0 else "항상 안정"


def drive_gain(job):
    return [largest_gain(car(), straight(length_of(job[0])), *job) for car in (Twin, RampedTwin)]


def predict_cause(name):
    car = replace(CAR, grip_slope=CAR.grip_slope / 2.0) if name == "soft tyres" else CAR
    slow = name == "slow control"
    return [paper(15.0, car=car, period=CONTROL_DT * (2.0 if slow else 1.0)),
            *(largest_gain(model(car), straight(length_of(15.0)), 15.0, wrap=Slow if slow else lambda c: c) for model in (Twin, RampedTwin))]


def predict_curve(job):
    path, v, kind = job
    return closed_loop(Twin(), stanley(1.0, kind), path, 0.0, v)


def front_error(log, path):
    """Distance of the front axle from the path next to it; in a bend the path curves away from a straight line by L^2 kappa / 2."""
    x, y = log.x + CAR.wheelbase * np.cos(log.yaw), log.y + CAR.wheelbase * np.sin(log.yaw)
    return np.array([path.errors(State(a, b, c))[0] for a, b, c in zip(x, y, log.yaw)])


def time_constant(log, path):
    """Time at which the front error first drops below 1/e of its start, as in chapter 02."""
    error = front_error(log, path)
    return log.t[np.argmax(error < error[0] / np.e)]


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def report(pool):
    data = load(RESULTS, PARTS)
    paths = {road: Path(*data[f"path_{road}"].astype(float)) for road in (*ROADS, "STRAIGHT")}
    gains, causes = list(pool.map(drive_gain, SEARCH)), list(pool.map(predict_cause, CAUSES))
    lines = ["# 수렴 시간 (고속도로 직선, k = 0.5, 0.5 m 출발) [s]", "", "| v [m/s] | 예측: 1/k | 예측: 지연과 미끄럼 포함 | 모델 주행 | CARLA |", "| ---: " * 5 + "|"]
    for v in SETTLE_SPEEDS:
        slowest = -CONTROL_DT / np.log(radius(linear(SLOW_GAIN, v), v))
        model = test(Twin(), stanley(SLOW_GAIN), straight(length_of(v)), v, 0.5)
        lines.append(f"| {v:g} | {1 / SLOW_GAIN:.2f} | {slowest:.2f} | {time_constant(model, straight(length_of(v))):.2f} | {time_constant(unpack(data[f'settle_{v:g}']), paths['STRAIGHT']):.2f} |")
    lines += ["", "# 안정 경계: 가장 큰 게인 k [1/s] (고속도로 직선)", "",
              "| v [m/s] | 예측: 지연만 | 예측: 제어 주기 포함 | 예측: 미끄럼까지 포함 | 0.05 m 출발: 모델 | 고친 모델 | CARLA | 0.5 m 출발: 모델 | 고친 모델 | CARLA |", "| ---: " * 10 + "|"]
    for v in SPEEDS:
        cells = [paper(v, False), paper(v)]
        for y0 in OFFSETS:
            cells += [*gains[SEARCH.index((v, y0))], float(data[f"gain_{v:g}_{y0:g}"])]
        lines.append(f"| {v:g} | {lag_only(v)} | " + " | ".join(f"{c:.1f}" for c in cells) + " |")
    names = {"nominal": "그대로", "soft tyres": "타이어 강성 절반", "slow control": "제어 주기 0.1 s"}
    lines += ["", "# 경계를 움직이는 원인 (15 m/s, 0.05 m 출발) [1/s]", "", "| 조건 | 예측: 식 | 모델 주행 | 고친 모델 주행 | CARLA |", "| --- " + "| ---: " * 4 + "|"]
    lines += [f"| {names[c]} | " + " | ".join(f"{x:.1f}" for x in (*row, float(data[f"cause_{c}"]))) + " |" for c, row in zip(CAUSES, causes)]

    jobs = [(road, v, kind) for road, v in CURVES for kind in KINDS]
    guesses = dict(zip(jobs, pool.map(predict_curve, [(paths[road], v, kind) for road, v, kind in jobs])))
    real = {(road, v, kind): unpack(data[f"curve_{road}_{v:g}_{kind}"]) for road, v, kind in jobs}
    for kind, title in zip(KINDS, ("그대로", "보정")):
        lines += ["", f"# 커브에서 뒷바퀴의 횡오차, {title} (k = 1) [cm]", "",
                  "| 도로 | v [m/s] | R [m] | 원래 식 (5) | 미끄럼을 더한 식 | 모델 주행 | CARLA | CARLA 앞바퀴 |", "| --- " + "| ---: " * 7 + "|"]
        for road, v in CURVES:
            shortest = 60 if road == "SIDE_STREET" else 300
            log = real[road, v, kind]
            curvature, error = bend(paths[road], log, shortest)
            slip = CAR.slip(curvature, v)
            geometry = CAR.wheelbase**2 * curvature / 2.0
            formula = geometry - (CAR.wheelbase + (v if kind == "original" else 0.0)) * slip
            front = bend(paths[road], replace(log, lateral_error=front_error(log, paths[road])), shortest)[1]
            cells = (geometry, formula, bend(paths[road], guesses[road, v, kind], shortest)[1], error, front)
            lines.append(f"| {ROADS[road]} | {v:g} | {1 / abs(curvature):.0f} | " + " | ".join(f"{100 * c * np.sign(curvature):.1f}" for c in cells) + " |")
    lines += ["", "# 바퀴가 서서히 도는 것 (10 m/s, 사각파 조향의 첫 주기 뒤 요 각속도 / 명령) [1/s]", "", "| 명령 [deg] | 모델 | 고친 모델 | CARLA |", "| ---: " * 4 + "|"]
    for angle in SQUARES:
        firsts = []
        for car in (Twin(), RampedTwin()):
            car.start(0.0, 10.0)
            car.tick(0.0, np.deg2rad(angle))
            firsts.append(car.yaw_rate)
        lines.append(f"| {angle:g} | " + " | ".join(f"{x / np.deg2rad(angle):.2f}" for x in (*firsts, float(data[f"square_{angle:g}"][1]))) + " |")
    lines += ["", "# 1.5 deg 물결 조향에 대한 요 각속도 / 바퀴 각도 (10 m/s)", "", "| 주파수 [Hz] | 크기, 모델 [1/s] | CARLA [1/s] | 위상, 모델 [deg] | CARLA [deg] |", "| ---: " * 5 + "|"]
    for f in SHAKES:
        pair = [response(rows, f) for rows in (shake(Twin(), f), data[f"shake_{f:g}"])]
        lines.append(f"| {f:g} | " + " | ".join(f"{abs(z):.2f}" for z in pair) + " | " + " | ".join(f"{np.rad2deg(np.angle(z)):.1f}" for z in pair) + " |")
    on_road = largest_gain(Twin(), paths["STRAIGHT"], 10.0)
    lines += ["", f"10 m/s, 0.05 m 출발의 경계: CARLA에서 무게중심을 {LOWER:g} m 낮추면 {float(data['low_centre']):.1f}, 기존 모델을 CARLA의 실제 차로에서 달리면 {on_road:.1f}"]
    lines += ["", "# 과하게 튜닝한 LQR (제어기 비교 6.4절, 도심 10 m/s)", "", "| 모델 | 횡오차 최대 [m] | 처음 10 cm를 넘은 곳 [m] |", "| --- | ---: | ---: |"]
    for name, car in (("모델", Twin()), ("고친 모델", RampedTwin())):
        log = closed_loop(car, LQR(CAR.as_vehicle_params(10.0), 10.0, q_lateral=100.0, r=0.01), paths["DOWNTOWN"], 0.0, 10.0, lost=5.0)
        size = np.abs(log.lateral_error)
        lines.append(f"| {name} | {size.max():.2f} | " + (f"{10.0 * log.t[np.argmax(size > 0.1)]:.0f} |" if size.max() > 0.1 else "없음 |"))
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(data, gains, paths, real)


def figures(data, gains, paths, real):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for v, color in zip(SETTLE_SPEEDS, (GREEN, BLUE, ORANGE)):
        log = unpack(data[f"settle_{v:g}"])
        axes[0].plot(log.t, front_error(log, paths["STRAIGHT"]), color=color, label=f"CARLA, v = {v:g} m/s")
    t = np.linspace(0.0, 10.0, 100)
    axes[0].plot(t, 0.5 * np.exp(-SLOW_GAIN * t), "--", color=GRAY, label="predicted $e^{-kt}$")
    axes[0].set(xlabel="time [s]", ylabel="front axle error $e_f$ [m]", title="Highway, k = 0.5 /s", xlim=(0, 10))
    fine = np.linspace(5.0, 25.0, 40)
    axes[1].plot(fine, [paper(v, False) for v in fine], "--", color=GRAY, label="predicted: lag + control period")
    axes[1].plot(fine, [paper(v) for v in fine], "--", color=GREEN, label="predicted: lag + control period + slip")
    for y0, color, marker in zip(OFFSETS, (BLUE, RED), "os"):
        axes[1].plot(SPEEDS, [float(data[f"gain_{v:g}_{y0:g}"]) for v in SPEEDS], marker, color=color, label=f"CARLA, starting {y0:g} m off")
        axes[1].plot(SPEEDS, [gains[SEARCH.index((v, y0))][1] for v in SPEEDS], "-", color=color, linewidth=1, label="corrected model" if y0 == OFFSETS[0] else None)
    axes[1].set(xlabel="speed v [m/s]", ylabel="critical gain k [1/s]", title="Stability boundary", ylim=(0, 90))
    save(fig, "stability.png")

    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    for ax, (road, v) in zip(axes, [c for c in CURVES if c[1] >= 10.0]):
        path = paths[road]
        ax.fill_between(path.s, -40, 25, where=np.abs(path.curvature) > 0.003, color="#E5E7EB", label="curve")
        for kind, color in zip(KINDS, (RED, BLUE)):
            log = real[road, v, kind]
            ax.plot(v * log.t, 100 * log.lateral_error, color=color, label=f"rear axle, {kind}")
            ax.plot(v * log.t, 100 * front_error(log, path), ":", color=color, label=f"front axle, {kind}")
        ax.set(xlabel="distance [m]", ylabel="lateral error [cm]", title=f"CARLA {road.lower()}, {v:g} m/s, k = 1 /s", xlim=(0, path.s[-1] - 20))
    save(fig, "curve.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--part", choices=PARTS, help="measure only this part")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        for part in [args.part] if args.part else PARTS:
            measure(args.port, part)
    if not args.part:
        with ProcessPoolExecutor(5) as pool:
            report(pool)
