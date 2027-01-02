"""Does the tyre model hold on CARLA's roads: slip against speed, and the friction limit. `--replot` needs no server."""
import argparse
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(pathlib.Path(__file__).parent), str(ROOT / "08_carla"), str(ROOT / "02_control" / "02_pure_pursuit"), str(ROOT / "01_vehicle_models" / "01_kinematic_bicycle"),
                str(ROOT / "08_carla" / "01_vehicle_models" / "01_kinematic_bicycle")]

from adlab.path import Path
from adlab.simulation import CONTROL_DT
from integrators import midpoint
from pure_pursuit import PurePursuit
from replay import CAR, drive, dynamic, inside, kinematic, sideways
from sliding import SlidingTwin
from twin import GRAVITY, Compensated, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
ROADS = {"DOWNTOWN": "도심", "HIGHWAY": "고속도로"}
DRIVES = [("DOWNTOWN", 5.0), ("DOWNTOWN", 10.0), ("DOWNTOWN", 15.0), *(("HIGHWAY", v) for v in (10.0, 15.0, 20.0, 25.0, 30.0))]
BEND = {"DOWNTOWN": 1, "HIGHWAY": 2}
HORIZON = 1.5  # How far ahead the models have to predict [s]; at 15 m/s the downtown piece is no longer than that.
DEFAULT, DRY = 3.5, 0.9  # Tyre friction set in CARLA, and that of a dry road.
ANGLES, STEP_SPEED, STEP_PERIODS, SETTLED = (1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0), 15.0, 20, 12
LIMIT_SPEEDS = (14.0, 16.0, 18.0, 20.0, 22.0, 24.0)
TIGHT, OUT = 40.0, 2.7  # Radius at the start of the downtown bend, and the error of a car that did not stay near its lane [m].
PARTS = (*ROADS, "steering", "limit")


def set_friction(car, friction):
    physics = car.actor.get_physics_control()
    wheels = physics.wheels
    for wheel in wheels:
        wheel.tire_friction = friction
    physics.wheels = wheels
    car.actor.apply_physics_control(physics)
    for _ in range(40):
        car.advance()


def turn(car, angle):
    """Hold a steering command at 15 m/s on the highway, from the right lane into the free lanes."""
    car.start(-3.5, STEP_SPEED)
    rows = []
    for _ in range(STEP_PERIODS + 1):
        s = car.state()
        rows.append((s.x, s.y, s.yaw, s.v, car.yaw_rate(), car.wheel_angle()))
        car.tick(2.0 * (STEP_SPEED - s.v), np.deg2rad(angle))
    return np.array(rows)


def measure(port, part):
    import town
    from bridge import Vehicle
    out = {}
    road = {"steering": "STRAIGHT", "limit": "DOWNTOWN"}.get(part, part)
    place = getattr(town, road)
    with town.town_world(port, place.town) as world:
        frame, path = town.lane(world, place)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            out[f"path_{road}"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s])
            if part in ROADS:
                for name, v in DRIVES:
                    if name == part:
                        out[f"drive_{name}_{v:g}"] = drive(car, path, v)
            else:
                out["default_friction"] = car.physics.wheels[0].tire_friction
                for friction in (DEFAULT, DRY):
                    set_friction(car, friction)
                    for value in ANGLES if part == "steering" else LIMIT_SPEEDS:
                        out[f"{part}_{friction:g}_{value:g}"] = turn(car, value) if part == "steering" else drive(car, path, value)
        finally:
            car.actor.destroy()
    np.savez_compressed(RESULTS / f"data_{part}.npz", **out)


def load():
    data = {}
    for part in PARTS:
        with np.load(RESULTS / f"data_{part}.npz") as one:
            data.update({k: one[k] for k in one.files})
    return data


def gap(a, b):
    return np.hypot(*(a[:2] - b[:2]))


def on_roads(data):
    """One row per drive: speed, curvature, yaw rates, slip angles, and how far both models are off after HORIZON."""
    table, steps = [], round(HORIZON / CONTROL_DT)
    for road, v in DRIVES:
        rows, path = data[f"drive_{road}_{v:g}"], Path(*data[f"path_{road}"])
        starts, curvature = inside(rows, path, road, BEND[road], before=HORIZON * v)
        every, _ = inside(rows, path, road, BEND[road])
        late, slide = every[len(every) // 2:], sideways(rows)
        speed, rate, wheel = rows[late, 3].mean(), rows[late, 4].mean(), np.tan(rows[late, 5]).mean()
        off = np.mean([(gap(kinematic(midpoint, rows, k, steps), rows[k + steps]), gap(dynamic(rows, k, steps, slide), rows[k + steps])) for k in starts], axis=0)
        table.append((road, speed, curvature, speed * wheel / CAR.wheelbase, rate, CAR.slip(rate / speed, speed), -(slide[late] / rows[late, 3]).mean(), *off,
                      np.abs(CAR.slip(curvature, speed)) * speed * HORIZON))
    return table


def widest(path, x, y):
    """Largest lateral error in the first downtown bend; the drives stop at 3 m."""
    near = np.array([np.argmin(np.hypot(path.x - a, path.y - b)) for a, b in zip(x, y)])
    error = -np.sin(path.yaw[near]) * (x - path.x[near]) + np.cos(path.yaw[near]) * (y - path.y[near])
    return np.abs(error[(path.s[near] > 90.0) & (path.s[near] < 175.0)]).max()


def side_accel(rows):
    return rows[:, 3] * rows[:, 4]


def report():
    data = load()
    table = on_roads(data)
    lines = ["# 커브를 따라 달릴 때의 요 각속도와 미끄럼각", "",
             "| 도로 | v [m/s] | R [m] | 횡가속도 [m/s²] | 운동학 모델 [deg/s] | CARLA [deg/s] | 운동학의 과대평가 [%] | 미끄럼각 예측 $\\kappa v^2/(cg)$ [deg] | CARLA [deg] |", "| --- " + "| ---: " * 8 + "|"]
    for road, v, curvature, kin, rate, slip, seen, *_ in table:
        lines.append(f"| {ROADS[road]} | {v:.1f} | {1 / abs(curvature):.0f} | {abs(v * rate):.1f} | {np.rad2deg(abs(kin)):.2f} | {np.rad2deg(abs(rate)):.2f} "
                     f"| {100 * (kin / rate - 1):.1f} | {np.rad2deg(abs(slip)):.2f} | {np.rad2deg(seen * np.sign(rate)):.2f} |")
    lines += ["", f"# {HORIZON:g}초 앞 위치의 예측 오차 [m]", "", "| 도로 | v [m/s] | 예측: $\\kappa v^2/(cg) \\cdot vT$ | 운동학 모델 | 타이어 모델 |", "| --- " + "| ---: " * 4 + "|"]
    lines += [f"| {ROADS[road]} | {v:.1f} | {guess:.2f} | {kin:.2f} | {tyre:.3f} |" for road, v, *_, kin, tyre, guess in table]
    lines += ["", f"# 조향각과 횡가속도 ({STEP_SPEED:g} m/s, 고속도로) [m/s²]", "",
              "| 조향각 [deg] | 운동학 모델 | 예측: 마찰 0.9 | CARLA, 기본 마찰 3.5 | CARLA, 마찰 0.9 |", "| ---: " * 5 + "|"]
    steering = []
    for angle in ANGLES:
        runs = [data[f"steering_{f:g}_{angle:g}"] for f in (DEFAULT, DRY)]
        kin = runs[0][SETTLED:, 3].mean() ** 2 * np.tan(runs[0][SETTLED:, 5]).mean() / CAR.wheelbase
        steering.append((angle, kin, min(kin, DRY * GRAVITY), *(side_accel(run)[SETTLED:].mean() for run in runs)))
        lines.append("| " + " | ".join(f"{x:.2f}" if i else f"{x:g}" for i, x in enumerate(steering[-1])) + " |")
    lines += ["", "# 마찰 한계: 도심의 반지름 40 m 커브에서 횡오차 최대", "", f"CARLA의 기본 타이어 마찰은 {float(data['default_friction']):g}이다. 예측한 한계 속도: 마찰 {DRY:g}에서 {np.sqrt(DRY * GRAVITY * TIGHT):.1f} m/s, 마찰 {DEFAULT:g}에서 {np.sqrt(DEFAULT * GRAVITY * TIGHT):.1f} m/s", "",
              "| 정한 속도 [m/s] | 필요한 횡가속도 [m/s²] | 마찰 3.5, 모델 [m] | 마찰 3.5, CARLA [m] | 마찰 0.9, 모델 [m] | 마찰 0.9, CARLA [m] |", "| ---: " * 6 + "|"]
    path, limits = Path(*data["path_DOWNTOWN"]), []
    for v in LIMIT_SPEEDS:
        cells = []
        for friction in (DEFAULT, DRY):
            model = closed_loop(SlidingTwin(friction), Compensated(PurePursuit(CAR.wheelbase, max(5.0, 0.6 * v))), path, 0.0, v, lost=3.0)
            cells += [widest(path, model.x, model.y), widest(path, *data[f"limit_{friction:g}_{v:g}"][:, :2].T)]
        limits.append((v, *cells))
        lines.append(f"| {v:g} | {v**2 / TIGHT:.1f} | " + " | ".join("이탈" if c > OUT else f"{c:.2f}" for c in cells) + " |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(data, table, steering, limits)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def figures(data, table, steering, limits):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    fine = np.linspace(0.0, 31.0, 60)
    for road, color in (("DOWNTOWN", ORANGE), ("HIGHWAY", BLUE)):
        mine = [row for row in table if row[0] == road]
        v = [row[1] for row in mine]
        curvature = abs(mine[0][2])
        reach = fine[fine < max(v) + 1.0]
        axes[0].plot(reach, np.rad2deg(CAR.slip(curvature, reach)), "--", color=color)
        axes[0].plot(v, [np.rad2deg(abs(row[6])) for row in mine], "o", color=color, label=f"CARLA, {road.lower()}, R = {1 / curvature:.0f} m")
        axes[1].plot(v, [row[7] for row in mine], "o-", color=color, label=f"kinematic model, {road.lower()}")
        axes[1].plot(v, [row[8] for row in mine], "s--", color=color, markersize=4, label=f"tyre model, {road.lower()}")
    axes[0].plot([], [], "--", color=GRAY, label=r"predicted $\kappa v^2/(cg)$")
    axes[0].set(xlabel="speed [m/s]", ylabel="slip angle of the rear axle [deg]", title="The body points into the bend")
    axes[1].set(xlabel="speed [m/s]", ylabel=f"position error after {HORIZON:g} s [m]", title="Predicting the CARLA car")
    save(fig, "speed.png")

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    angle, kin, _, default, dry = np.array(steering).T
    axes[0].plot(angle, kin, "--", color=GRAY, label="kinematic")
    axes[0].plot(angle, default, "o-", color=BLUE, label="CARLA, friction 3.5 (default)")
    axes[0].plot(angle, dry, "o-", color=ORANGE, label="CARLA, friction 0.9")
    axes[0].axhline(DRY * GRAVITY, color=RED, linestyle="--", label=r"limit $0.9 g$")
    axes[0].set(xlabel="steering angle [deg]", ylabel="lateral acceleration [m/s$^2$]", title="Highway, v = 15 m/s")
    path = Path(*data["path_DOWNTOWN"])
    piece = (path.s > 80.0) & (path.s < 180.0)
    axes[1].plot(path.x[piece], path.y[piece], "--", color=GRAY, label="lane")
    for friction, v, color in ((DEFAULT, 22.0, BLUE), (DRY, 18.0, GREEN), (DRY, 22.0, RED)):
        rows = data[f"limit_{friction:g}_{v:g}"]
        axes[1].plot(*rows[(rows[:, 0] > 80.0) | (rows[:, 1] > 10.0)][:, :2].T, color=color, label=f"friction {friction:g}, {v:g} m/s")
    axes[1].set(xlabel="x [m]", ylabel="y [m]", title="Downtown bend, R = 40 m", aspect="equal", xlim=(80, 160), ylim=(-10, 70))
    save(fig, "grip.png")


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
