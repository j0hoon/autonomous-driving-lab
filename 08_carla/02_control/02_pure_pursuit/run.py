"""Pure Pursuit on the CARLA car: how close may it look, and how far is too far. `--replot` needs no server."""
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
                 str(ROOT / "08_carla" / "02_control" / "01_pid"), str(ROOT / "02_control" / "02_pure_pursuit")]

from adlab.path import Path, lane_change, straight
from adlab.simulation import CONTROL_DT, metrics
from adlab.stability import boundary
from margins import CAR, Slow, bend, decays, length_of, load, pack, radius, rms, soften, test, unpack
from pure_pursuit import PurePursuit
from ramped import RampedTwin
from twin import Compensated, Twin, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
SPEEDS, OFFSETS = (5.0, 10.0, 15.0, 20.0), (0.05, 0.5)  # The first offset is the one of chapter 02.
SEARCH = [(v, y0) for v in SPEEDS for y0 in OFFSETS]
EXAMPLES = (1.0, 2.0, 5.0)
CAUSES = ("nominal", "soft tyres", "slow control")
ROADS = {"LANE_CHANGE": ("차선 변경", 10.0), "DOWNTOWN": ("도심", 10.0), "HIGHWAY": ("고속도로", 15.0)}
LOOKAHEADS = (3.0, 5.0, 8.0, 12.0, 20.0)
DRIVES = [(road, ld, kind) for road in ROADS for ld in LOOKAHEADS for kind in ("original", "compensated")]
PARTS = ("v5", "v10", "v15", "v20", "causes", "LANE_CHANGE", "DOWNTOWN", "HIGHWAY")


def pursuit(lookahead, kind="original"):
    controller = PurePursuit(CAR.wheelbase, lookahead)
    return Compensated(controller) if kind == "compensated" else controller


def nearest_allowed(car, path, v, y0=OFFSETS[0], wrap=lambda c: c):
    """Smallest lookahead that still settles."""
    return boundary(lambda ld: decays(test(car, wrap(pursuit(ld)), path, v, y0)), 9.0, 0.2, 0.02)


def measure(port, part):
    import town
    from bridge import Vehicle
    out = {}
    place = getattr(town, part if part in ("DOWNTOWN", "HIGHWAY") else "STRAIGHT")
    with town.town_world(port, place.town) as world:
        frame, path = town.lane(world, place)
        if part == "LANE_CHANGE":
            path = lane_change()
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            if part in ROADS:
                out[f"path_{part}"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s], dtype=np.float32)
                for road, ld, kind in DRIVES:
                    if road == part:
                        out[f"drive_{road}_{ld:g}_{kind}"] = pack(closed_loop(car, pursuit(ld, kind), path, 0.0, ROADS[road][1], lost=5.0))
            elif part == "causes":
                out["cause_nominal"] = nearest_allowed(car, path, 10.0)
                out["cause_slow control"] = nearest_allowed(car, path, 10.0, wrap=Slow)
                soften(car, 0.5)
                out["cause_soft tyres"] = nearest_allowed(car, path, 10.0)
            else:
                v = float(part[1:])
                for y0 in OFFSETS:
                    out[f"near_{v:g}_{y0:g}"] = nearest_allowed(car, path, v, y0)
                if v == 10.0:
                    for ld in EXAMPLES:
                        out[f"example_{ld:g}"] = pack(test(car, pursuit(ld), path, v, 0.5))
        finally:
            car.actor.destroy()
    np.savez_compressed(RESULTS / f"data_{part}.npz", **out)


def paper(v, slip=True, **options):
    """Smallest stable lookahead of the linear model."""
    length = CAR.wheelbase
    return boundary(lambda ld: radius((2.0 * length / ld**2, 2.0 * length / ld), v, slip, **options) < 1.0, 9.0, 0.2, 1e-4)


def drive_near(job):
    return [nearest_allowed(car(), straight(length_of(job[0])), *job) for car in (Twin, RampedTwin)]


def predict_cause(name):
    car = replace(CAR, grip_slope=CAR.grip_slope / 2.0) if name == "soft tyres" else CAR
    slow = name == "slow control"
    return [paper(10.0, car=car, period=CONTROL_DT * (2.0 if slow else 1.0)),
            nearest_allowed(Twin(car), straight(length_of(10.0)), 10.0, wrap=Slow if slow else lambda c: c)]


def predict_drive(job):
    path, (road, ld, kind) = job
    return closed_loop(Twin(), pursuit(ld, kind), path, 0.0, ROADS[road][1])


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def report(pool):
    data = load(RESULTS, PARTS)
    near, causes = list(pool.map(drive_near, SEARCH)), list(pool.map(predict_cause, CAUSES))
    lines = ["# 안정 경계: 가장 짧은 전방 주시 거리 [m] (고속도로 직선)", "",
             "| v [m/s] | 예측: 지연만, $\\tau v$ | 예측: 제어 주기 포함 | 예측: 미끄럼까지 포함 | 0.05 m 출발: 모델 | 고친 모델 | CARLA | 0.5 m 출발: 모델 | 고친 모델 | CARLA |", "| ---: " * 10 + "|"]
    for v in SPEEDS:
        cells = [CAR.yaw_lag(v) * v, paper(v, False), paper(v)]
        for y0 in OFFSETS:
            cells += [*near[SEARCH.index((v, y0))], float(data[f"near_{v:g}_{y0:g}"])]
        lines.append(f"| {v:g} | " + " | ".join(f"{c:.2f}" for c in cells) + " |")
    names = {"nominal": "그대로", "soft tyres": "타이어 강성 절반", "slow control": "제어 주기 0.1 s"}
    lines += ["", "# 경계를 움직이는 원인 (10 m/s, 0.05 m 출발) [m]", "", "| 조건 | 예측: 식 | 모델 주행 | CARLA |", "| --- " + "| ---: " * 3 + "|"]
    lines += [f"| {names[c]} | " + " | ".join(f"{x:.2f}" for x in (*row, float(data[f"cause_{c}"]))) + " |" for c, row in zip(CAUSES, causes)]
    paths = {road: Path(*data[f"path_{road}"].astype(float)) for road in ROADS}
    guesses = dict(zip(DRIVES, pool.map(predict_drive, [(paths[d[0]], d) for d in DRIVES])))
    real = {d: unpack(data[f"drive_{d[0]}_{d[1]:g}_{d[2]}"]) for d in DRIVES}
    for road, (name, v) in ROADS.items():
        lines += ["", f"# 추종 성능: {name}, {v:g} m/s", "",
                  "| $l_d$ [m] | 그대로, 모델 RMS [cm] | 그대로, CARLA RMS [cm] | 최대 [cm] | 조향 속도 RMS [deg/s] | 보정, 모델 RMS [cm] | 보정, CARLA RMS [cm] | 최대 [cm] |", "| ---: " * 8 + "|"]
        for ld in LOOKAHEADS:
            cells = []
            for kind in ("original", "compensated"):
                log = real[road, ld, kind]
                cells += [100 * rms(guesses[road, ld, kind].lateral_error), 100 * rms(log.lateral_error), 100 * np.abs(log.lateral_error).max()]
                if kind == "original":
                    cells.append(metrics(log)["steer_rate_rms_deg_s"])
            lines.append(f"| {ld:g} | " + " | ".join(f"{c:.1f}" for c in cells) + " |")
    for road in [r for r in ROADS if r != "LANE_CHANGE"]:
        name, v = ROADS[road]
        curvature = bend(paths[road], real[road, 5.0, "original"])[0]
        lines += ["", f"# 커브 안에서 자리 잡는 횡오차: {name} {v:g} m/s, 반지름 {1 / abs(curvature):.0f} m [cm]", "",
                  "| $l_d$ [m] | 원래 모델 | 예측: $-l_d\\kappa v^2/(cg)$ | CARLA | 보정한 CARLA |", "| ---: " * 5 + "|"]
        for ld in LOOKAHEADS:
            lines.append(f"| {ld:g} | 0.0 | {-100 * ld * CAR.slip(curvature, v):.1f} | " + " | ".join(
                f"{100 * bend(paths[road], real[road, ld, kind])[1]:.1f}" for kind in ("original", "compensated")) + " |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(data, near, paths, real)


def figures(data, near, paths, real):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ld, color in zip(EXAMPLES, (RED, GREEN, BLUE)):
        log = unpack(data[f"example_{ld:g}"])
        axes[0].plot(log.t, log.lateral_error, color=color, label=f"$l_d$ = {ld:g} m")
    axes[0].set(xlabel="time [s]", ylabel="lateral error e [m]", title="CARLA highway, v = 10 m/s", xlim=(0, 10))
    fine = np.linspace(3.0, 21.0, 40)
    axes[1].plot(fine, [CAR.yaw_lag(v) * v for v in fine], "--", color=GRAY, label="predicted: lag only")
    axes[1].plot(fine, [paper(v) for v in fine], "--", color=GREEN, label="predicted: lag + control period + slip")
    axes[1].plot(fine, 0.27 * fine, ":", color=ORANGE, label="car of chapter 02 (0.27 v)")
    for y0, color, marker in zip(OFFSETS, (BLUE, RED), "os"):
        axes[1].plot(SPEEDS, [float(data[f"near_{v:g}_{y0:g}"]) for v in SPEEDS], marker, color=color, label=f"CARLA, starting {y0:g} m off")
        axes[1].plot(SPEEDS, [near[SEARCH.index((v, y0))][1] for v in SPEEDS], "-", color=color, linewidth=1, label="corrected model" if y0 == OFFSETS[0] else None)
    axes[1].set(xlabel="speed v [m/s]", ylabel="critical lookahead [m]", title="Stability boundary")
    save(fig, "stability.png")

    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=True)
    for ax, kind, title in zip(axes, ("original", "compensated"), ("as in chapter 02", "slip compensated")):
        path = paths["DOWNTOWN"]
        ax.fill_between(path.s, -60, 80, where=np.abs(path.curvature) > 0.003, color="#E5E7EB", label="curve")
        for ld, color in ((3.0, ORANGE), (5.0, BLUE), (12.0, GREEN), (20.0, RED)):
            log = real["DOWNTOWN", ld, kind]
            ax.plot(10.0 * log.t, 100 * log.lateral_error, color=color, label=f"$l_d$ = {ld:g} m")
        ax.set(xlabel="distance [m]", ylabel="lateral error e [cm]", title=f"CARLA downtown, 10 m/s: {title}", xlim=(0, path.s[-1] - 20))
    save(fig, "tracking.png")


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
