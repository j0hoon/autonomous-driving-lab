"""Let the kinematic model repeat drives of the CARLA car. `--replot` needs no server."""
import argparse
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "02_control" / "02_pure_pursuit"), str(ROOT / "01_vehicle_models" / "01_kinematic_bicycle")]

from adlab.path import Path
from adlab.simulation import CONTROL_DT, PHYSICS_DT
from integrators import euler, midpoint, rk4
from ramped import RampedTwin
from replay import CAR, drive, dynamic, inside, kinematic, sideways
from twin import GRAVITY

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
DRIVES = [("DOWNTOWN", 5.0), ("DOWNTOWN", 10.0), ("HIGHWAY", 15.0), ("HIGHWAY", 25.0)]
BEND = {5.0: 1, 10.0: 1, 15.0: 1, 25.0: 2}  # Which bend of the road is used; 25 m/s needs the whole run-up.
ROADS = {"DOWNTOWN": "도심", "HIGHWAY": "고속도로"}
METHODS = {"Euler": (euler, RED), "midpoint": (midpoint, BLUE), "RK4": (rk4, GREEN)}
HORIZON = 2.0  # How far ahead the model has to predict [s].
EVERY = (1, 2, 3, 5, 7, 10)  # Model step in control periods.
COMMANDS, STEP_SPEED = (5.0, 12.0, 30.0), 10.0
FINE_DT, HOLD, BACK = 0.01, 50, 30  # World step of the steering test, steps with the command, and steps with the opposite command.
PARTS = (*ROADS, "steering")


def step_response(car, command):
    """Wheel angle, yaw rate and speed in steps of FINE_DT: the command jumps, and later jumps to the other side."""
    car.start(0.0, STEP_SPEED)
    rows = []
    for k in range(HOLD + BACK + 1):
        rows.append((car.wheel_angle(), car.yaw_rate(), car.state().v))
        car.tick(2.0 * (STEP_SPEED - car.state().v), np.deg2rad(command if k < HOLD else -command))
    return np.array(rows)


def model_response(command):
    """Yaw rate of the measured model with gradually turning wheels, in physics steps."""
    car, rows = RampedTwin(period=PHYSICS_DT), []
    car.start(0.0, STEP_SPEED)
    for _ in range(round(HOLD * FINE_DT / PHYSICS_DT) + 1):
        rows.append(car.yaw_rate)
        car.tick(0.0, np.deg2rad(command))
    return np.array(rows)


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
                out[f"path_{part}"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s])
                for road, v in DRIVES:
                    if road == part:
                        out[f"drive_{road}_{v:g}"] = drive(car, path, v)
            else:
                settings = world.get_settings()
                settings.fixed_delta_seconds = FINE_DT
                world.apply_settings(settings)
                for command in COMMANDS:
                    out[f"steering_{command:g}"] = step_response(car, command)
        finally:
            car.actor.destroy()
    np.savez_compressed(RESULTS / f"data_{part}.npz", **out)


def load():
    data = {}
    for part in PARTS:
        with np.load(RESULTS / f"data_{part}.npz") as one:
            data.update({k: one[k] for k in one.files})
    return data


def signed(pose, truth):
    """Distance of the prediction to the left of the true final pose, across its heading."""
    dx, dy = pose[:2] - truth[:2]
    return -np.sin(truth[2]) * dx + np.cos(truth[2]) * dy


def errors(rows, starts, steps, every):
    """Mean distances [m] in the bend: RK4 in fine steps to CARLA, then for each method to fine RK4 and to CARLA, and the tyre model to CARLA."""
    slide, result = sideways(rows), []
    for first in starts:
        truth = rows[first + steps, :3]
        exact = kinematic(rk4, rows, first, steps, fine=10)
        own = [kinematic(method, rows, first, steps, every) for method, _ in METHODS.values()]
        tyre = dynamic(rows, first, steps, slide)
        gap = lambda a, b: np.hypot(*(a[:2] - b[:2]))
        result.append([gap(exact, truth), *(gap(p, exact) for p in own), *(gap(p, truth) for p in own), gap(tyre, truth), signed(exact, truth)])
    return np.mean(result, axis=0)


def rise_time(values, final, dt=FINE_DT):
    """Time at which the curve first reaches 63 % of `final`, with straight lines between the samples."""
    target, size = (1.0 - np.exp(-1.0)) * abs(final), np.abs(values)
    k = int(np.argmax(size >= target))
    return dt * (k - 1 + (target - size[k - 1]) / (size[k] - size[k - 1]))


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def report():
    data = load()
    steps, lines, table = round(HORIZON / CONTROL_DT), [], {}
    lines += [f"# 커브에서 {HORIZON:g}초 앞을 예측한 위치 오차 (모델 간격 0.05 s)", "",
              "| 도로 | v [m/s] | R [m] | 예측: 미끄럼이 만드는 오차 [m] | 운동학 모델과 CARLA [m] | 타이어 모델과 CARLA [m] | 예측: 오일러의 적분 오차 [m] | 오일러 적분 오차 [m] | 중점법 적분 오차 [m] | RK4 적분 오차 [m] |",
              "| --- " + "| ---: " * 9 + "|"]
    for road, v in DRIVES:
        rows, path = data[f"drive_{road}_{v:g}"], Path(*data[f"path_{road}"])
        starts, curvature = inside(rows, path, road, BEND[v], before=HORIZON * v)
        table[road, v] = {every: errors(rows, starts, steps, every) for every in EVERY}
        row, away = table[road, v][1], v * HORIZON
        euler_guess = abs(curvature) * v * CONTROL_DT / 2.0 * away
        lines.append(f"| {ROADS[road]} | {v:g} | {1 / abs(curvature):.0f} | {abs(CAR.slip(curvature, v)) * away:.2f} | {row[0]:.2f} | {row[7]:.3f} | {euler_guess:.3f} | {row[1]:.3f} | {row[2]:.1e} | {row[3]:.1e} |")
    lines += ["", f"# 모델 간격을 키우면: {HORIZON:g}초 뒤 CARLA와의 거리 [m]", "",
              "| 도로 | v [m/s] | 두 오차가 지워지는 간격 2v/(cg) [s] | 방법 | " + " | ".join(f"{e * CONTROL_DT:g} s" for e in EVERY) + " |", "| --- | ---: | ---: | --- " + "| ---: " * len(EVERY) + "|"]
    for road, v in DRIVES:
        for i, name in enumerate(METHODS):
            lines.append(f"| {ROADS[road]} | {v:g} | {2 * v / (CAR.grip_slope * GRAVITY):.3f} | {name} | " + " | ".join(f"{table[road, v][e][4 + i]:.2f}" for e in EVERY) + " |")
    lines += ["", "# 도로 전체를 한 번에 예측", "", "| 도로 | v [m/s] | 거리 [m] | 운동학 모델의 마지막 위치 오차 [m] | 타이어 모델 [m] |", "| --- " + "| ---: " * 4 + "|"]
    whole = {}
    for road, v in DRIVES:
        rows = data[f"drive_{road}_{v:g}"]
        n = len(rows) - 1
        ends = kinematic(midpoint, rows, 0, n), dynamic(rows, 0, n)
        whole[road, v] = rows
        gaps = [np.hypot(*(p[:2] - rows[-1, :2])) for p in ends]
        lines.append(f"| {ROADS[road]} | {v:g} | {np.hypot(*np.diff(rows[:, :2], axis=0).T).sum():.0f} | {gaps[0]:.2f} | {gaps[1]:.2f} |")
    lines += ["", f"# 조향 명령을 한 번에 바꾼 뒤 63%에 이르는 시간 ({STEP_SPEED:g} m/s) [s]", "",
              "| 명령 [deg] | 원래 차의 바퀴 | 예측: 이 차의 바퀴 | CARLA: 바퀴 | 예측: 차체의 회전 | CARLA: 차체의 회전 | 마지막 요 각속도 / 운동학 모델 |", "| ---: " * 7 + "|"]
    speeds = []
    for command in COMMANDS:
        real = data[f"steering_{command:g}"]
        held, model, angle = real[:HOLD + 1], model_response(command), np.deg2rad(command)
        full = held[-1, 2] * np.tan(held[-1, 0]) / CAR.wheelbase
        old = {5.0: 0.200, 12.0: 0.200, 30.0: 0.317}[command]  # 01_vehicle_models/01_kinematic_bicycle/results/tables.md
        lines.append(f"| {command:g} | {old:.3f} | {(1.0 - np.exp(-1.0)) * angle / CAR.max_steer_rate:.3f} | {rise_time(held[:, 0], angle):.3f} "
                     f"| {rise_time(model, model[-1], PHYSICS_DT):.3f} | {rise_time(held[:, 1], held[-1, 1]):.3f} | {held[-1, 1] / full:.2f} |")
        moves, before = np.diff(real[:, 0]) / FINE_DT, real[:-1, 0]
        out, back = np.abs(moves[:HOLD]).max(), np.abs(moves[HOLD:][before[HOLD:] * np.sign(command) > FINE_DT * 6.0]).max()
        speeds.append((command, *np.rad2deg((out, back))))
    lines += ["", "# 바퀴가 도는 속도 [deg/s]", "", "| 명령 [deg] | 가운데에서 멀어질 때 | 가운데로 돌아올 때 |", "| ---: " * 3 + "|"]
    lines += [f"| {c:g} | {a:.0f} | {b:.0f} |" for c, a, b in speeds]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(data, table)


def figures(data, table):
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.3))
    road, v = "HIGHWAY", 25.0
    rows, path = data[f"drive_{road}_{v:g}"], Path(*data[f"path_{road}"])
    first, n = inside(rows, path, road, 2)[0][0], round(4.0 / CONTROL_DT)
    marks, turn = range(0, n + 1, 4), rows[first, 2]
    seen = lambda poses: (np.array(poses)[:, :2] - rows[first, :2]) @ np.array([[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]])
    axes[0].plot(*seen(rows[first:first + n + 1]).T, color=BLUE, linewidth=3, label="CARLA")
    axes[0].plot(*seen([kinematic(midpoint, rows, first, k) for k in marks]).T, color=RED, label="kinematic model")
    axes[0].plot(*seen([dynamic(rows, first, k) for k in marks]).T, "--", color=GREEN, label="tyre model")
    axes[0].set(xlabel="ahead [m]", ylabel="to the left [m]", title="4 s ahead from one moment, highway, 25 m/s")
    for ax, (road, v) in zip(axes[1:], (("DOWNTOWN", 10.0), ("HIGHWAY", 25.0))):
        dts = CONTROL_DT * np.array(EVERY)
        for i, (name, (_, color)) in enumerate(METHODS.items()):
            ax.plot(dts, [table[road, v][e][4 + i] for e in EVERY], "o-" if i < 2 else "s--", color=color, label=name)
        ax.axvline(2 * v / (CAR.grip_slope * GRAVITY), color=GRAY, linestyle=":", label="predicted: errors cancel for Euler")
        ax.set(xlabel="model step [s]", ylabel=f"distance to CARLA after {HORIZON:g} s [m]", title=f"{road.lower()}, {v:g} m/s", ylim=(0, None))
    save(fig, "prediction.png")

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    t = FINE_DT * np.arange(HOLD + 1)
    for command, color in zip(COMMANDS, (GREEN, BLUE, RED)):
        real = data[f"steering_{command:g}"][:HOLD + 1]
        axes[0].plot(t, np.rad2deg(real[:, 0]), ".-", color=color, markersize=4, label=f"command {command:g} deg")
        axes[1].plot(t, real[:, 1] / (real[:, 2] * np.tan(np.deg2rad(command)) / CAR.wheelbase), ".-", color=color, markersize=4, label=f"command {command:g} deg")
    axes[0].set(xlabel="time [s]", ylabel="front wheel angle [deg]", title="The wheels", xlim=(0, 0.4))
    axes[0].axvline(CONTROL_DT, color=GRAY, linestyle=":", label="one control period")
    axes[1].set(xlabel="time [s]", ylabel="yaw rate / kinematic model at the command", title="The body", xlim=(0, 0.4))
    save(fig, "steering.png")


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
        report()
