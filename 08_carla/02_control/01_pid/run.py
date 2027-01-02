"""PID on the CARLA car: where it starts to swing, and how far it is pushed out of a bend. `--replot` needs no server."""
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
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "08_carla" / "01_vehicle_models" / "01_kinematic_bicycle"),
                 str(ROOT / "02_control" / "01_pid")]

from adlab.path import Path, straight
from adlab.simulation import CONTROL_DT
from adlab.stability import boundary
from margins import CAR, Slow, bend, calm, decays, length_of, load, pack, radius, soften, test, unpack
from pid import LateralPID
from ramped import RampedTwin
from twin import GRAVITY, Compensated, Twin, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
SPEEDS, KPS = (5.0, 10.0, 15.0, 20.0), (0.1, 0.2, 0.4)
LOW = [(v, kp) for v in SPEEDS for kp in KPS]
HIGH_SPEEDS = (10.0, 15.0, 20.0)
SAFE = 0.15  # A kd inside the stable range at every speed used here; the drives confirm it.
EXAMPLES = (0.0, 0.02, 0.15)
CAUSES = ("nominal", "soft tyres", "slow control")
ROADS = {"DOWNTOWN": ("도심", 10.0), "HIGHWAY": ("고속도로", 15.0)}
GAINS = [(0.1, 0.0), (0.2, 0.0), (0.4, 0.0), (0.2, 0.05)]
FIXES = ("feedforward", "feedforward and slip")
PARTS = ("low5", "low", "high", "causes", "curves")


def pid(kp, kd):
    return LateralPID(kp, 0.0, kd)


def find_low(car, path, v, kp, wrap=lambda c: c):
    """Smallest kd that still settles. Returns NaN if even SAFE does not."""
    if not decays(test(car, wrap(pid(kp, SAFE)), path, v)):
        return np.nan
    return boundary(lambda kd: decays(test(car, wrap(pid(kp, kd)), path, v)), SAFE, 0.0, 1e-3)


def find_high(car, path, v, kp=0.2):
    """Largest kd that still settles."""
    return boundary(lambda kd: calm(test(car, pid(kp, kd), path, v)), SAFE, 2.0, 5e-3)


def curve_controller(case):
    if case in GAINS:
        return LateralPID(*case, SAFE)
    if case == "feedforward and slip":
        return Compensated(pid(0.2, SAFE), feedforward=True)
    return Compensated(pid(0.2, SAFE), feedforward=True, params=replace(CAR, grip_slope=1e9))  # Tyres that do not slip.


def measure(port, part):
    import town
    from bridge import Vehicle
    out = {}
    roads = ROADS if part == "curves" else ("STRAIGHT",)
    for road in roads:
        place = getattr(town, road)
        with town.town_world(port, place.town) as world:
            frame, path = town.lane(world, place)
            out[f"path_{road}"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s], dtype=np.float32)
            car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
            try:
                if part in ("low5", "low"):
                    for v, kp in LOW:
                        if (v == 5.0) == (part == "low5"):
                            out[f"low_{v:g}_{kp:g}"] = find_low(car, path, v, kp)
                elif part == "high":
                    for v in HIGH_SPEEDS:
                        out[f"high_{v:g}"] = find_high(car, path, v)
                    for kd in EXAMPLES:
                        out[f"example_{kd:g}"] = pack(test(car, pid(0.2, kd), path, 10.0))
                elif part == "causes":
                    out["cause_nominal"] = find_low(car, path, 10.0, 0.2)
                    out["cause_slow control"] = find_low(car, path, 10.0, 0.2, Slow)
                    soften(car, 0.5)
                    out["cause_soft tyres"] = find_low(car, path, 10.0, 0.2)
                else:
                    for case in (*GAINS, *FIXES):
                        out[f"curve_{road}_{case}"] = pack(closed_loop(car, curve_controller(case), path, 0.0, ROADS[road][1], lost=5.0))
            finally:
                car.actor.destroy()
    np.savez_compressed(RESULTS / f"data_{part}.npz", **out)


def paper(holds, good, bad):
    return boundary(holds, good, bad, 1e-5)


def predict_low(job):
    """Lower limit of kd: lag only, with the control period, with the tyre slip, and by driving the model."""
    v, kp = job
    steps = [paper(lambda kd: radius((kp, kd * v), v, slip) < 1.0, SAFE, 0.0) for slip in (False, True)]
    rough = ((1.0 + CAR.inertia_ratio) * v / (CAR.grip_slope * GRAVITY) + CONTROL_DT / 2.0) * kp  # Equation (1) of this document.
    return [CAR.yaw_lag(v) * kp, *steps, rough, *(find_low(car(), straight(length_of(v)), v, kp) for car in (Twin, RampedTwin))]


def predict_high(v):
    return [paper(lambda kd: radius((0.2, kd * v), v) < 1.0, SAFE, 3.0), *(find_high(car(), straight(length_of(v)), v) for car in (Twin, RampedTwin))]


def predict_cause(name):
    car = replace(CAR, grip_slope=CAR.grip_slope / 2.0) if name == "soft tyres" else CAR
    slow = name == "slow control"
    period = 2.0 * CONTROL_DT if slow else CONTROL_DT
    line = paper(lambda kd: radius((0.2, kd * 10.0), 10.0, car=car, period=period) < 1.0, SAFE, 0.0)
    return [line, find_low(Twin(car), straight(length_of(10.0)), 10.0, 0.2, Slow if slow else lambda c: c)]


def predict_curve(job):
    path, road, case = job
    return closed_loop(Twin(), curve_controller(case), path, 0.0, ROADS[road][1])


def steady(case, curvature, v):
    """Equation (5) of chapter 02, and equation (2) of this document [cm]."""
    wheel, slip = np.arctan(CAR.wheelbase * curvature), CAR.slip(curvature, v)
    if case in FIXES:
        return None, 0.0 if case.endswith("slip") else -100.0 * SAFE * v * slip / 0.2
    kp, ki = case
    return (0.0, 0.0) if ki else (-100.0 * wheel / kp, -100.0 * (wheel + SAFE * v * slip) / kp)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, ncol=2)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def report(pool):
    data = load(RESULTS, PARTS)
    lows, highs, causes = (list(pool.map(f, jobs)) for f, jobs in ((predict_low, LOW), (predict_high, HIGH_SPEEDS), (predict_cause, CAUSES)))
    lines = ["# 미분 게인의 아래쪽 경계 (고속도로 직선, 0.2 m 벗어난 출발)", "",
             "| v [m/s] | $k_p$ | 예측: 지연만, $\\tau k_p$ | 예측: 제어 주기 포함 | 예측: 미끄럼까지 포함 | 어림식 (1) | 모델 주행 | 고친 모델 주행 | CARLA |", "| ---: " * 9 + "|"]
    for (v, kp), row in zip(LOW, lows):
        lines.append(f"| {v:g} | {kp:g} | " + " | ".join(f"{x:.3f}" for x in (*row, float(data[f"low_{v:g}_{kp:g}"]))) + " |")
    lines += ["", "# 미분 게인의 위쪽 경계 ($k_p$ = 0.2)", "", "| v [m/s] | 예측: 식 | 모델 주행 | 고친 모델 주행 | CARLA |", "| ---: " * 5 + "|"]
    lines += [f"| {v:g} | " + " | ".join(f"{x:.2f}" for x in (*row, float(data[f"high_{v:g}"]))) + " |" for v, row in zip(HIGH_SPEEDS, highs)]
    names = {"nominal": "그대로", "soft tyres": "타이어 강성 절반", "slow control": "제어 주기 0.1 s"}
    lines += ["", "# 경계를 움직이는 원인 (10 m/s, $k_p$ = 0.2)", "", "| 조건 | 예측: 식 | 모델 주행 | CARLA |", "| --- " + "| ---: " * 3 + "|"]
    lines += [f"| {names[c]} | " + " | ".join(f"{x:.3f}" for x in (*row, float(data[f"cause_{c}"]))) + " |" for c, row in zip(CAUSES, causes)]

    paths = {road: Path(*data[f"path_{road}"].astype(float)) for road in ROADS}
    jobs = [(paths[road], road, case) for road in ROADS for case in (*GAINS, *FIXES)]
    guesses = {(road, case): log for (_, road, case), log in zip(jobs, pool.map(predict_curve, jobs))}
    real = {(road, case): unpack(data[f"curve_{road}_{case}"]) for _, road, case in jobs}
    for road, (name, v) in ROADS.items():
        curvature = bend(paths[road], real[road, GAINS[0]])[0]
        lines += ["", f"# 커브의 정상 오차: {name} {v:g} m/s, 반지름 {1 / abs(curvature):.0f} m, $k_d$ = {SAFE:g}", "",
                  "| 제어기 | 원래 식 (5) [cm] | 미끄럼을 더한 식 [cm] | 모델 주행 [cm] | CARLA [cm] | CARLA, 커브 안쪽으로 가장 멀리 [cm] |", "| --- " + "| ---: " * 5 + "|"]
        for case in (*GAINS, *FIXES):
            label = {"feedforward": "$k_p$ = 0.2, 곡률 조향을 더함", "feedforward and slip": "$k_p$ = 0.2, 곡률 조향과 미끄럼 보정"}.get(case) or f"$k_p$ = {case[0]:g}, $k_i$ = {case[1]:g}"
            old, new = steady(case, curvature, v)
            cells = (old, new, *(100 * bend(paths[road], log[road, case])[1] for log in (guesses, real)), 100 * real[road, case].lateral_error.max())
            lines.append(f"| {label} | " + " | ".join("-" if c is None else f"{c + 0.0:.1f}" for c in cells) + " |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(data, lows, paths, real, guesses)


def figures(data, lows, paths, real, guesses):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for kd, color in zip(EXAMPLES, (RED, ORANGE, BLUE)):
        log = unpack(data[f"example_{kd:g}"])
        axes[0].plot(log.t, log.lateral_error, color=color, label=f"$k_d$ = {kd:g}")
    axes[0].set(xlabel="time [s]", ylabel="lateral error e [m]", title="CARLA highway, $k_p$ = 0.2, v = 10 m/s", xlim=(0, 20), ylim=(-2, 2))
    for kp, color in zip(KPS, (GREEN, BLUE, ORANGE)):
        mine = [i for i, job in enumerate(LOW) if job[1] == kp]
        axes[1].plot(SPEEDS, [lows[i][0] for i in mine], ":", color=color, label="lag only" if kp == KPS[0] else None)
        axes[1].plot(SPEEDS, [lows[i][2] for i in mine], "--", color=color, label="lag + control period + slip" if kp == KPS[0] else None)
        axes[1].plot(SPEEDS, [float(data[f"low_{v:g}_{kp:g}"]) for v in SPEEDS], "o", color=color, label=f"CARLA, $k_p$ = {kp:g}")
    axes[1].set(xlabel="speed v [m/s]", ylabel="critical $k_d$ [rad s/m]", title="Smallest $k_d$ that settles", ylim=(0, 0.12))
    save(fig, "stability.png")

    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    shown = [((0.1, 0.0), RED, "$k_p$ = 0.1"), ((0.2, 0.0), ORANGE, "$k_p$ = 0.2"), ((0.4, 0.0), BLUE, "$k_p$ = 0.4"),
             ((0.2, 0.05), GREEN, "$k_p$ = 0.2, $k_i$ = 0.05"), ("feedforward and slip", "#111827", "$k_p$ = 0.2, curvature and slip known")]
    for ax, (road, (_, v)) in zip(axes, ROADS.items()):
        path = paths[road]
        ax.fill_between(path.s, -1.5, 0.4, where=np.abs(path.curvature) > 0.003, color="#E5E7EB", label="curve")
        for case, color, label in shown:
            for log, style in ((real[road, case], "-"), (guesses[road, case], "--")):
                ax.plot(v * log.t, log.lateral_error, style, color=color, linewidth=1.8 if style == "-" else 1, label=label if style == "-" else None)
        ax.set(xlabel="distance [m]", ylabel="lateral error e [m]", title=f"{road.lower()}, {v:g} m/s (dashed: model)", xlim=(0, path.s[-1] - 20), ylim=(-1.5, 0.4))
    save(fig, "steady_error.png")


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
