"""The five planners of chapter 03, each followed by the same CARLA car with the same controllers: a full parking lot and a street with parked cars. `--replot` needs no server."""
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
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), *(str(HERE.parent / topic) for topic in ("01_astar", "02_hybrid_astar", "05_path_optimization")), str(ROOT / "08_carla"),
                *(str(ROOT / topic) for topic in ("03_planning/01_astar", "03_planning/02_hybrid_astar", "03_planning/03_rrt_star", "03_planning/04_frenet_lattice",
                                                  "02_control/02_pure_pursuit", "02_control/04_lqr"))]

import lot
import slow_drive
from adlab.path import Path
from adlab.road import Road
from adlab.simulation import CONTROL_DT, Log
from astar import astar
from hybrid_astar import hybrid_astar
from lattice import LatticePlanner, drive as drive_lattice
from longitudinal import FRONT, HALF_WIDTH, REAR
from lqr import LQR
from others import Counted, draw_street, furnish
from pure_pursuit import PurePursuit
from rrt_star import rrt
from street import CENTRE_LINE, H, KERB, LENGTH, SPARE, SPEED, clearance, discs, plans
from twin import Compensated, Twin, TwinParams, closed_loop

RESULTS = HERE / "results"
GRAY, COLORS = "#6B7280", {"A*": "#DC2626", "RRT*": "#EA580C", "Hybrid A*": "#2563EB", "Lattice": "#EA580C", "QP": "#2563EB"}
CAR = TwinParams()
MARGIN, SAMPLES, SEEDS, LOT_SPEED = 2.0, 3000, range(6), 3.0  # As in topic 03-06, but the random planner gets several seeds.
LOT_PLANS = ["A*", *(f"RRT* {seed}" for seed in SEEDS), "Hybrid A*"]
CONTROLLERS = ("Pure Pursuit", "LQR")
TUNINGS = {"old": "원래 게인", "tuned": "이 차에 맞춘 게인"}
ORIGINAL = {("A*", "Pure Pursuit"): ("1.924", "-0.10"), ("A*", "LQR"): ("5.397", "-1.86"), ("RRT*", "Pure Pursuit"): ("0.432", "1.02"), ("RRT*", "LQR"): ("2.909", "1.54"),
            ("Hybrid A*", "Pure Pursuit"): ("0.278", "0.59"), ("Hybrid A*", "LQR"): ("2.031", "0.60"), ("Lattice", "Pure Pursuit"): ("0.057", "0.28"),
            ("Lattice", "LQR"): ("0.293", "0.16"), ("QP", "Pure Pursuit"): ("0.120", "0.54"), ("QP", "LQR"): ("0.539", "0.37")}
State = None
FIELDS = list(Log.__dataclass_fields__)


def controller(name, speed, tuning):
    """`old` are the gains of topic 03-06; `tuned` those of 08_carla/02_control/06_comparison, chosen for this car at 5 and 10 m/s."""
    slow = speed < 5.0
    if tuning == "old":
        return PurePursuit(CAR.wheelbase, 3.0 if slow else 6.0) if name == "Pure Pursuit" else LQR(CAR.as_vehicle_params(speed), speed, r=10.0)
    return Compensated(PurePursuit(CAR.wheelbase, 4.0 if slow else 5.0) if name == "Pure Pursuit"
                       else LQR(CAR.as_vehicle_params(speed), speed, q_lateral=10.0 if slow else 1.0, r=100.0 if slow else 10.0))


def timed(function):
    start = time.perf_counter()
    answer = function()
    return answer, 1e3 * (time.perf_counter() - start)


def lot_plan(world, name):
    """Way through the parking lot as (x, y) points, and the milliseconds it took."""
    if name == "A*":
        return timed(lambda: astar(world.inflated(MARGIN), lot.START, lot.GOAL, 0.5).path)
    if name == "Hybrid A*":
        return timed(lambda: hybrid_astar(world, lot.START, lot.GOAL, allow_reverse=False).poses[:, :2])
    return timed(lambda: rrt(Counted(world.inflated(MARGIN)), lot.START, lot.GOAL, SAMPLES, seed=int(name.split()[1])).path)


def follow(car, steering, points, world):
    """Drive the points at 3 m/s from standstill. Ends at the goal, when CARLA reports a collision, or when the car is lost. Rows: t, x, y, yaw, v, lateral error, room around the body."""
    path, rows = Path.from_xy(*points.T), []
    car.put(path.x[0], path.y[0], lot.START[2])
    for k in range(round(70.0 / CONTROL_DT)):
        state = car.state()
        error, room = path.errors(state)[0], float(world.body_clearance(state.x, state.y, state.yaw))
        rows.append((k * CONTROL_DT, state.x, state.y, state.yaw, state.v, error, room))
        if path.s[path.nearest_index(state)] > path.s[-1] - 3.0 or getattr(car, "touched", None) or abs(error) > 8.0:
            break
        car.roll(LOT_SPEED, steering(state, path)[1])
    return np.array(rows)


def street_plans(path, boxes, works):
    """Lattice and QP on the street of topic 08-03-05. Returns {name: ((x, y) points, milliseconds)}."""
    everything = np.array([disc for box in np.vstack([boxes, works.reshape(-1, 5)]) for disc in discs(box, path)])
    road = Road(path, 4.0, everything)

    def lattice():
        planner = LatticePlanner(road, np.linspace(KERB + SPARE, CENTRE_LINE - SPARE, 33), speeds=(6.0, 7.0, SPEED), target_speed=SPEED)
        log = drive_lattice(planner, LENGTH - 2.0)
        return np.column_stack(road.to_xy(log[:, 1], log[:, 2]))

    def qp():
        best = min((answer for answer in plans(path, boxes, works).values() if answer), key=lambda answer: answer[1])
        return np.column_stack(road.to_xy(np.arange(len(best[0])) * H, best[0]))

    return {"Lattice": timed(lattice), "QP": timed(qp)}


def pack(log):
    return np.array([getattr(log, f) for f in FIELDS])


def measure_lot(port, tuning):
    import town
    from bridge import Vehicle
    out = {}
    with town.town_world(port, lot.TOWN) as world, lot.parked(world) as boxes:
        place = lot.Lot(np.array([0.0, 0.0, *lot.SIZE]), boxes)
        out["boxes"] = boxes
        car = slow_drive.Real(Vehicle(world, frame=lot.frame(), at=lot.START[:2]))
        try:
            for name in LOT_PLANS:
                points, out[f"ms_{name}"] = lot_plan(place, name)
                out[f"plan_{name}"] = points
                for steering in CONTROLLERS:
                    out[f"drive_{name}_{steering}_{tuning}"] = follow(car, controller(steering, LOT_SPEED, tuning), points, place)
                    out[f"touched_{name}_{steering}_{tuning}"] = len(set(car.touched))
        finally:
            car.remove()
    np.savez_compressed(RESULTS / f"lot_{tuning}.npz", **out)


def measure_street(port):
    import town
    from bridge import Vehicle
    with town.town_world(port, town.DOWNTOWN.town) as world:
        frame, path = town.lane(world, town.DOWNTOWN)
        car, things = Vehicle(world, frame=frame, at=(-30.0, 0.0)), []
        try:
            things, parked, works = furnish(world, frame, path, "wide")
            out = {"path": np.array([getattr(path, f) for f in ("x", "y", "yaw", "curvature", "s")]), "parked": parked, "works": works}
            for name, (points, elapsed) in street_plans(path, parked, works).items():
                out[f"plan_{name}"], out[f"ms_{name}"] = points, elapsed
                for tuning in TUNINGS:
                    for steering in CONTROLLERS:
                        out[f"drive_{name}_{steering}_{tuning}"] = pack(closed_loop(car, controller(steering, SPEED, tuning), Path.from_xy(*points.T), 0.0, SPEED, end_margin=10.0))
        finally:
            for actor in (car.actor, *things):
                actor.destroy()
    np.savez_compressed(RESULTS / "street.npz", **out)


def bend(points):
    return np.abs(np.convolve(Path.from_xy(*points.T).curvature, np.ones(5) / 5.0, mode="valid")).max()


def report():
    data = {}
    for tuning in reversed(TUNINGS):  # Plans and their times come from the first part.
        with np.load(RESULTS / f"lot_{tuning}.npz") as file:
            data |= {key: file[key] for key in file}
    place = lot.Lot(np.array([0.0, 0.0, *lot.SIZE]), data["boxes"])
    lines = [f"# 주차장 (Town04, {LOT_SPEED:g} m/s)", "", "겹침은 차와 장애물의 상자(사이드미러 포함, 모서리는 직각)가 처음 겹친 시각, 충돌은 CARLA의 충돌 센서가 알린 시각이다. 충돌하면 그 자리에서 끝낸다.", "", "| 플래너 | 계획 시간 [ms] | 길이 [m] | 최대 곡률 [1/m] | 계획한 길의 최소 여유 [m] | 게인 | 제어기 | 원래 실험: 최대 횡오차 / 최소 여유 [m] | 모델 | CARLA |",
             "| --- " + "| ---: " * 4 + "| --- " * 5 + "|"]
    for name in LOT_PLANS:
        points = data[f"plan_{name}"]
        path = Path.from_xy(*points.T)
        for tuning, title in TUNINGS.items():
            for steering in CONTROLLERS:
                guess, real = follow(slow_drive.Model(), controller(steering, LOT_SPEED, tuning), points, place), data[f"drive_{name}_{steering}_{tuning}"]
                cells = []
                for rows in (guess, real):  # After the boxes overlap the model drives on through them, so only the moment counts.
                    over = np.flatnonzero(rows[:, 6] <= 0.0)
                    cells.append(f"{np.abs(rows[:, 5]).max():.2f} / {rows[:, 6].min():.2f}" if len(over) == 0 else f"겹침, {rows[over[0], 0]:.1f}초")
                cells[1] += f", **충돌, {real[-1, 0]:.1f}초**" if data[f"touched_{name}_{steering}_{tuning}"] else ""
                first = (f"{name.replace('*', chr(92) + '*')} | {float(data[f'ms_{name}']):.0f} | {path.s[-1]:.1f} | {bend(points):.2f} | {place.body_clearance(path.x, path.y, path.yaw).min():.2f}"
                         if (tuning, steering) == ("old", "Pure Pursuit") else " | | | | ")
                before = " / ".join(ORIGINAL[name.split(" ")[0] if name.startswith("RRT") else name, steering]) if tuning == "old" else "-"
                lines.append(f"| {first} | {title} | {steering} | {before} | {' | '.join(cells)} |")
    with np.load(RESULTS / "street.npz") as file:
        street = {key: file[key] for key in file}
    boxes = np.vstack([street["parked"], street["works"].reshape(-1, 5)])
    lines += ["", f"# 길가에 차가 선 도로 (Town10HD, {SPEED:g} m/s)", "", "| 플래너 | 계획 시간 [ms] | 최대 곡률 [1/m] | 계획한 길의 최소 여유 [m] | 게인 | 제어기 | 원래 실험: 최대 횡오차 / 최소 여유 [m] | 모델 | CARLA |", "| --- | ---: | ---: | ---: | --- | --- | --- | --- | --- |"]
    for name in ("Lattice", "QP"):
        points = street[f"plan_{name}"]
        path = Path.from_xy(*points.T)
        for tuning, title in TUNINGS.items():
            for steering in CONTROLLERS:
                cells = []
                for log in (closed_loop(Twin(), controller(steering, SPEED, tuning), path, 0.0, SPEED, end_margin=10.0), Log(*street[f"drive_{name}_{steering}_{tuning}"])):
                    cells.append(f"{np.abs(log.lateral_error).max():.3f} / {clearance(log.x, log.y, log.yaw, boxes).min():.2f}")
                head = f"{name} | {float(street[f'ms_{name}']):.0f} | {bend(points):.3f} | {clearance(path.x, path.y, path.yaw, boxes).min():.2f}" if (tuning, steering) == ("old", "Pure Pursuit") else " | | | "
                lines.append(f"| {head} | {title} | {steering} | {' / '.join(ORIGINAL[name, steering]) if tuning == 'old' else '-'} | {' | '.join(cells)} |")
    import margins
    with ProcessPoolExecutor(4) as pool:
        lines += margins.table(pool)
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(data, street)


def figures(data, street):
    from matplotlib.patches import Rectangle
    fig, axes = plt.subplots(1, 3, figsize=(13, 6.6))
    for ax, name in zip(axes, ("A*", "RRT* 0", "Hybrid A*")):
        for x0, y0, x1, y1 in data["boxes"]:
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="#9CA3AF"))
        ax.plot(*data[f"plan_{name}"].T, "--", color=GRAY, linewidth=1.2, label="planned")
        for steering, style in zip(CONTROLLERS, ("-", ":")):
            rows = data[f"drive_{name}_{steering}_old"]
            ax.plot(rows[:, 1], rows[:, 2], style, color=COLORS[name.split(" 0")[0]], linewidth=1.8, label=f"CARLA, {steering}")
            if data[f"touched_{name}_{steering}_old"]:
                ax.plot(*rows[-1, 1:3], "X", color="#111827", markersize=11, label=None if steering == "LQR" and data[f"touched_{name}_Pure Pursuit_old"] else "collision")
        ax.set(xlim=(0, lot.SIZE[0]), ylim=(0, lot.SIZE[1]), aspect="equal", xlabel="x [m]", title=name.split(" 0")[0])
        ax.legend(fontsize=8, loc="lower center", ncol=2)
    axes[0].set_ylabel("y [m]")
    fig.tight_layout()
    fig.savefig(RESULTS / "lot.png", dpi=130)
    plt.close(fig)
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2), gridspec_kw={"width_ratios": (1, 1.2)})
    path = Path(*street["path"])
    draw_street(axes[0], path, street["parked"], street["works"])
    axes[0].set(xlim=(0, 165), ylim=(-10, 95))
    for name in ("Lattice", "QP"):
        log = Log(*street[f"drive_{name}_Pure Pursuit_tuned"])
        axes[0].plot(log.x, log.y, color=COLORS[name], label=f"{name}, driven in CARLA")
        for tuning, style in (("old", ":"), ("tuned", "-")):
            log = Log(*street[f"drive_{name}_LQR_{tuning}"])
            axes[1].plot(SPEED * log.t, 100.0 * log.lateral_error, style, color=COLORS[name], label=f"{name}, LQR, {'gains of topic 03-06' if tuning == 'old' else 'tuned for this car'}")
    axes[1].set(xlabel="distance [m]", ylabel="lateral error [cm]")
    axes[1].grid(alpha=0.3)
    for ax in axes:
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "street.png", dpi=130)
    plt.close(fig)


PARTS = {"lot_old": lambda port: measure_lot(port, "old"), "lot_tuned": lambda port: measure_lot(port, "tuned"), "street": measure_street}

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", choices=PARTS, help="only these drives, without tables and figures")
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        for name, part in PARTS.items():
            if args.part in (None, name):
                part(args.port)
    if not args.part:
        report()
