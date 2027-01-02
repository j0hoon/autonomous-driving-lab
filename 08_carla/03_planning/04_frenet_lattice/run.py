"""The Frenet lattice planner of topic 03-04 on the highway of CARLA's Town04.

`--plan` plans and saves, `--port` drives the plans, `--replot` makes tables and figures from what is saved.
"""
import argparse
import pathlib
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d

HERE = pathlib.Path(__file__).parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent / "01_astar"), str(ROOT / "03_planning" / "04_frenet_lattice"), str(ROOT / "08_carla"), str(ROOT / "02_control" / "04_lqr")]

from adlab.path import Path
from adlab.simulation import CONTROL_DT
from lattice import drive, evaluate, quintic, to_cartesian
from lot import FRONT, HALF_WIDTH, OUTLINE, REAR
from lqr import LQR
from moving_road import MovingRoad, Other, TimedPlanner
from twin import Compensated, Twin, TwinParams

RESULTS = HERE / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
CAR, LANE = TwinParams(), 3.5
SPEEDS, TIMES = (10.0, 15.0), (2.0, 3.0, 4.0, 6.0)
ROADS = {"STRAIGHT": "직선", "HIGHWAY": "커브"}
BEGIN = {"STRAIGHT": 20.0, "HIGHWAY": 45.0}  # Where the lane change starts; the bend of HIGHWAY reaches from 10 m to 150 m.
GAINS = {10.0: (1.0, 10.0), 15.0: (0.1, 1.0)}  # LQR weights that 08-02-06 tuned for this car.
PREVIEW = 0.1  # Seconds of preview beyond the yaw lag, chosen on the model (`--tune`); 0.15 is better at 15 m/s but worse at 10 m/s.
COUNTS, DISTANCE, SCENES = (3, 5, 9, 17, 33, 65), 300.0, 20
LANES_ONLY = np.array([-LANE, 0.0, LANE])
ORIGINAL = {3: (1.0, 20.2, 0.33), 5: (1.4, 16.4, 0.30), 9: (2.1, 28.7, 0.29), 17: (3.5, 11.9, 0.29), 33: (6.3, 13.0, 0.29), 65: (12.4, 23.7, 0.28)}
STRADDLE = (LANE / 2.0 - HALF_WIDTH, LANE / 2.0 + HALF_WIDTH)  # |d| at which the body stands on a lane marking.
OTHERS = (Other("vehicle.dodge.charger_2020", 60.0, 0.0), Other("vehicle.nissan.patrol", 110.0, 0.0, 5.0), Other("vehicle.audi.tt", 215.0, -LANE))


class Previewed:
    """Takes the curvature feedforward from where the car will be when its answer arrives."""

    def __init__(self, steering, ahead):
        self.steering, self.ahead = steering, ahead

    def __call__(self, state, path):
        accel, steer = self.steering(state, path)
        i = path.nearest_index(state)
        later = np.interp(path.s[i] + self.ahead, path.s, path.curvature)
        return accel, steer + np.arctan(CAR.wheelbase * later) - np.arctan(CAR.wheelbase * path.curvature[i])


def controller(speed, preview=True):
    steering = Compensated(LQR(CAR.as_vehicle_params(speed), speed, q_lateral=GAINS[speed][0], r=GAINS[speed][1]))
    return Previewed(steering, speed * (CAR.yaw_lag(speed) + PREVIEW)) if preview else steering


def load_paths():
    with np.load(RESULTS / "roads.npz") as data:
        return {name: Path(*data[name].astype(float)) for name in ROADS}, [tuple(h) for h in data["halves"]]


def scene(seed=None):
    """The driven scene, or a random one like it."""
    halves = load_paths()[1]
    others = [Other(o.model, o.s, o.d, o.speed, half) for o, half in zip(OTHERS, halves)]
    if seed is not None:
        rng = np.random.default_rng(seed)
        shifts = (rng.uniform(-10, 20), rng.uniform(-10, 20), rng.uniform(-25, 25))
        others = [Other(o.model, o.s + ds, o.d + rng.uniform(-0.3, 0.3), o.speed + (rng.uniform(-1, 1) if o.speed else 0.0), o.half) for o, ds in zip(others, shifts)]
    return others


def road_with(others):
    return MovingRoad(load_paths()[0]["STRAIGHT"], 4.0, np.array([disc for o in others for disc in o.discs()]))


def offsets_of(count):
    return LANES_ONLY if count == 0 else np.linspace(-4.0, 4.0, count)


class Counting(TimedPlanner):
    """Counts how often no candidate is left; without the previous plan the first time would be the end."""
    empty = 0

    def plan(self, *states):
        found = super().plan(*states)
        self.empty += found is None
        return found


def solve(job):
    """count 0 stands for the three lane centres. Returns the driven rows, how often no candidate was left, and the median milliseconds of one plan."""
    count, seed = job
    planner = Counting(road_with(scene(seed)), offsets_of(count))
    rows = drive(planner, DISTANCE)
    begin = time.perf_counter()
    for _ in range(20):
        planner.plan((0.0, 10.0, 0.0), (0.0, 0.0, 0.0))
    return rows, planner.empty, 1e3 * (time.perf_counter() - begin) / 20.0


def score(rows, road):
    """jerk^2 integral, smallest clearance of the discs, share of the time on a lane marking."""
    t, s, d, s_jerk, d_jerk = rows.T
    x, y, yaw, _, _ = to_cartesian(road, t, s, d)
    return np.sum(s_jerk**2 + d_jerk**2) * (t[1] - t[0]), road.clearance_at(x, y, yaw, t).min(), np.mean((np.abs(d) > STRADDLE[0]) & (np.abs(d) < STRADDLE[1]))


def make_plans():
    saved, options = {}, (*COUNTS, 0)
    for count in options:  # One after the other, so that the times are comparable.
        rows, empty, milliseconds = solve((count, None))
        saved[f"{count}|rows"], saved[f"{count}|info"] = rows, np.array([empty, milliseconds])
    jobs = [(count, seed) for count in options for seed in range(SCENES)]
    with ProcessPoolExecutor(5) as pool:
        table_ = []
        for (count, seed), (rows, empty, _) in zip(jobs, pool.map(solve, jobs)):
            table_.append((count, seed, empty, *(score(rows, road_with(scene(seed))) if rows is not None else (np.nan,) * 3)))
    saved["scenes"] = np.array(table_)
    np.savez_compressed(RESULTS / "plans.npz", **saved)


def smooth_path(x, y):
    """Path through points with a curvature that is usable as feedforward. Path.from_xy joins the points by straight lines, whose corners show up in it."""
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    curve, fine = CubicSpline(s, np.column_stack([x, y])), np.arange(0.0, s[-1], 0.1)
    (px, py), (dx, dy) = curve(fine).T, curve(fine, 1).T
    yaw = np.unwrap(np.arctan2(dy, dx))
    return Path(px, py, yaw, gaussian_filter1d(np.gradient(yaw, fine), 5.0), fine)


def lane_change_path(road, speed, duration, begin):
    """The quintic of topic 03-04 after `begin` metres in the lane, as a path; and the time at which it starts."""
    t = np.arange(0.0, begin / speed + duration + 2.0, 0.05)
    d = evaluate(quintic((0.0, 0.0, 0.0), (np.array(LANE), 0.0, 0.0), duration), np.clip(t - begin / speed, 0.0, duration))
    return smooth_path(*road.to_xy(speed * t, d)), begin / speed


def follow_path(car, path, speed, preview=True):
    """Rows (t, x, y, yaw, v, yaw rate, lateral error) at constant speed."""
    steer, rows = controller(speed, preview), []
    car.start(0.0, speed)
    for k in range(1000):
        state = car.state()
        i = path.nearest_index(state)
        if path.s[i] > path.s[-1] - 8.0:
            break
        rows.append((k * CONTROL_DT, state.x, state.y, state.yaw, state.v, state.v * np.tan(state.steer) / CAR.wheelbase, path.errors(state)[0]))
        car.tick(2.0 * (speed - state.v), steer(state, path)[1])
    return np.array(rows)


def planned_path(rows, road):
    x, y = road.to_xy(rows[:, 1], rows[:, 2])
    return smooth_path(x, y)


def follow_plan(car, rows, road, others=None):
    """Follow a plan in time: the LQR steers, the speed loop keeps s(t). Rows (t, x, y, yaw, v, yaw rate, lateral error, s error, then x, y of the others)."""
    path, steer, out = planned_path(rows, road), controller(10.0), []
    speed = np.gradient(rows[:, 1], rows[:, 0])
    accel = np.gradient(speed, rows[:, 0])
    car.start(0.0, 10.0)
    if others:
        others.begin()
    for k, (t, s, *_) in enumerate(rows):
        state = car.state()
        seen = others.places() if others else []
        out.append((t, state.x, state.y, state.yaw, state.v, state.v * np.tan(state.steer) / CAR.wheelbase, path.errors(state)[0], state.x - s, *seen))
        if others:
            others.push()
        car.tick(float(np.clip(accel[k] + (s - state.x) + 2.0 * (speed[k] - state.v), -4.0, 2.5)), steer(state, path)[1])
    return np.array(out)


class Traffic:
    """The other cars of the scene. Moving ones get their speed anew in every step, so they keep it."""

    def __init__(self, world, frame, others):
        import carla
        self.carla, self.world, self.frame, self.others, self.actors = carla, world, frame, others, []
        for o in others:
            self.actors.append(world.spawn_actor(world.get_blueprint_library().find(o.model), frame.place(o.s, o.d, z=0.5)))

    def halves(self):
        return [(a.bounding_box.extent.x, a.bounding_box.extent.y) for a in self.actors]

    def begin(self):
        for o, actor in zip(self.others, self.actors):
            actor.set_transform(self.frame.place(o.s, o.d, z=actor.get_location().z - self.frame.z))

    def push(self):
        for o, actor in zip(self.others, self.actors):
            velocity = self.frame.place(o.speed, 0.0).location - self.frame.place(0.0, 0.0).location
            actor.set_target_velocity(self.carla.Vector3D(velocity.x, velocity.y, actor.get_velocity().z if o.speed else 0.0))

    def places(self):
        """Middle of every car in the frame of the road."""
        return [float(v) for a in self.actors for v in self.frame.find(a.get_location().x, a.get_location().y)]

    def remove(self):
        for actor in self.actors:
            actor.destroy()


def read_roads(port):
    """Lane centres, a check of the lanes beside them, and the sizes of the other cars."""
    import town
    saved = {}
    with town.town_world(port, town.STRAIGHT.town) as world:
        for name in ROADS:
            frame, path = town.lane(world, getattr(town, name))
            saved[name] = np.array([path.x, path.y, path.yaw, path.curvature, path.s])
            reach = path.s < (DISTANCE + 20.0 if name == "STRAIGHT" else 160.0)
            sides = []
            for x, y in zip(path.x[reach][::50], path.y[reach][::50]):
                here = world.get_map().get_waypoint(frame.place(x, y).location)
                sides.append([side is not None and side.lane_type.name == "Driving" and side.lane_id * here.lane_id > 0 for side in (here.get_left_lane(), here.get_right_lane())])
            saved[f"{name}_sides"] = np.array(sides).mean(axis=0)
        frame, _ = town.lane(world, town.STRAIGHT)
        traffic = Traffic(world, frame, OTHERS)
        saved["halves"] = np.array(traffic.halves())
        traffic.remove()
    np.savez_compressed(RESULTS / "roads.npz", **saved)


def measure(port, part):
    import town
    from bridge import Vehicle
    saved, paths = {}, load_paths()[0]
    with town.town_world(port, town.STRAIGHT.town) as world:
        for name in ROADS if part == "changes" else ("STRAIGHT",):
            frame, _ = town.lane(world, getattr(town, name))
            car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
            traffic = None
            try:
                if part == "changes":
                    road = MovingRoad(paths[name], 4.0, np.zeros((0, 4)))
                    for speed in SPEEDS:
                        for duration in TIMES:
                            for preview in (False, True):
                                path = lane_change_path(road, speed, duration, BEGIN[name])[0]
                                saved[f"{name}|{speed:g}|{duration:g}|{preview}"] = follow_path(car, path, speed, preview)
                else:
                    traffic = Traffic(world, frame, scene())
                    with np.load(RESULTS / "plans.npz") as plans:
                        for count in (*COUNTS, 0):
                            saved[f"{count}"] = follow_plan(car, plans[f"{count}|rows"], road_with(scene()), traffic)
            finally:
                car.actor.destroy()
                if traffic:
                    traffic.remove()
    np.savez_compressed(RESULTS / f"{part}.npz", **saved)


def body_gap(log, others):
    """Smallest distance between the outlines of the car and of the others, from where CARLA had them."""
    (x, y, yaw), (a, b) = log[:, 1:4].T[..., None], OUTLINE.T
    px, py = x + a * np.cos(yaw) - b * np.sin(yaw), y + a * np.sin(yaw) + b * np.cos(yaw)
    gaps = []
    for i, o in enumerate(others):
        dx = np.abs(px - log[:, [8 + 2 * i]]) - o.half[0]
        dy = np.abs(py - log[:, [9 + 2 * i]]) - o.half[1]
        gaps.append((np.hypot(np.maximum(dx, 0.0), np.maximum(dy, 0.0)) + np.minimum(np.maximum(dx, dy), 0.0)).min())
    return min(gaps)


def to_lane(log, path):
    """The drive with d in place of y, for us and the others: the lane is not perfectly straight."""
    log = log.copy()
    for column in (2, *range(9, log.shape[1], 2)):
        log[:, column] -= np.interp(log[:, column - 1], path.x, path.y)
    return log


def passing(log, i):
    """Row in which the middle of our car is beside the middle of car i."""
    return int(np.argmin(np.abs(log[:, 1] + 1.4 - log[:, 8 + 2 * i])))


def table(head, rows):
    return ["| " + " | ".join(head) + " |", "| --- " + "| ---: " * (len(head) - 1) + "|", *("| " + " | ".join(map(str, r)) + " |" for r in rows), ""]


def peak(log, speed, duration, begin):
    """Largest lateral acceleration during the lane change."""
    t = log[:, 0]
    return np.abs(log[:, 4] * log[:, 5])[(t > begin) & (t < begin + duration + 0.3)].max()


def report():
    paths, _ = load_paths()
    with np.load(RESULTS / "roads.npz") as data:
        sides = {name: data[f"{name}_sides"] for name in ROADS}
    with np.load(RESULTS / "changes.npz") as data:
        changes = dict(data)
    with np.load(RESULTS / "plans.npz") as data:
        plans = dict(data)
    with np.load(RESULTS / "scene.npz") as data:
        driven = dict(data)
    lines = ["# 도로", "", *(f"- {ROADS[name]}: 왼쪽 차로가 같은 방향인 구간 {100 * sides[name][0]:.0f}%, 오른쪽 {100 * sides[name][1]:.0f}%" for name in ROADS), ""]
    for speed in SPEEDS:
        rows = []
        for duration in TIMES:
            for name in ROADS:
                road = MovingRoad(paths[name], 4.0, np.zeros((0, 4)))
                path, begin = lane_change_path(road, speed, duration, BEGIN[name])
                bend = np.abs(paths[name].curvature[(paths[name].s > BEGIN[name]) & (paths[name].s < BEGIN[name] + 10.0)]).mean()
                cells = [f"{duration:g}", ROADS[name], f"{bend * speed**2 + 10.0 / np.sqrt(3.0) * LANE / duration**2:.2f}"]
                for preview in (False, True):
                    log, model = changes[f"{name}|{speed:g}|{duration:g}|{preview}"], follow_path(Twin(), path, speed, preview)
                    during = (log[:, 0] > begin) & (log[:, 0] < begin + duration + 0.3)
                    cells += [f"{peak(model, speed, duration, begin):.2f}", f"{peak(log, speed, duration, begin):.2f}", f"{100 * np.abs(log[during, 6]).max():.0f}"]
                rows.append(cells)
        lines += [f"# 차선 변경 시간과 횡가속도 ({speed:g} m/s, 폭 3.5 m, 최대 횡가속도 [m/s²])", "",
                  *table(("T [s]", "도로", "예측: 식 (6)", "그대로: 모델", "그대로: CARLA", "최대 횡오차 [cm]", "미리 꺾기: 모델", "미리 꺾기: CARLA", "최대 횡오차 [cm]"), sorted(rows, key=lambda r: r[1] != "직선"))]

    others, road, rows = scene(), road_with(scene()), []
    for count in (*COUNTS, 0):
        plan, (empty, milliseconds), log = plans[f"{count}|rows"], plans[f"{count}|info"], driven[f"{count}"]
        jerk, clear, on_line = score(plan, road)
        before = ORIGINAL.get(count, ("-",) * 3)
        flat = to_lane(log, paths["STRAIGHT"])
        beside = [abs(flat[passing(flat, i), 2]) for i in range(2)]
        rows.append((count or "3 (차로 중심)", len(offsets_of(count)) * 9, before[0], f"{milliseconds:.1f}", before[1], f"{jerk:.1f}", before[2], f"{clear:.2f}", f"{body_gap(log, others):.2f}",
                     f"{100 * np.abs(log[:, 6]).max():.0f}", f"{100 * np.abs(log[:, 7]).max():.0f}", f"{np.abs(log[:, 4] * log[:, 5]).max():.1f}", f"{100 * on_line:.0f}%", " / ".join(f"{b:.2f}" for b in beside)))
    lines += ["# 후보 수 (멈춘 차 2대, 5 m/s로 가는 차 1대, 0.2초마다 재계획)", "",
              *table(("횡방향 후보", "전체 후보", "원래: 계획 [ms]", "CARLA 장면: 계획 [ms]", "원래: jerk² 적분", "계획: jerk² 적분", "원래: 최소 여유 [m]", "계획: 최소 여유 [m]", "CARLA: 차체 사이 거리 [m]",
                      "CARLA: 최대 횡오차 [cm]", "CARLA: 최대 앞뒤 오차 [cm]", "CARLA: 최대 횡가속도 [m/s²]", "차선을 밟은 시간", "멈춘 차 / 느린 차 옆에서 d의 크기 [m]"), rows)]
    data, rows = plans["scenes"], []
    for count in (*COUNTS, 0):
        part = data[data[:, 0] == count]
        good = part[np.isfinite(part[:, 3])]
        span = lambda v, f: f"{np.median(v):{f}} ({np.percentile(v, 10):{f}}~{np.percentile(v, 90):{f}})"
        rows.append((count or "3 (차로 중심)", f"{(part[:, 2] > 0).sum()}", f"{SCENES - len(good)}", span(good[:, 3], ".1f"), f"{good[:, 4].min():.2f}", span(100 * good[:, 5], ".0f")))
    lines += [f"# 차들의 위치를 바꾼 {SCENES}가지 장면 (계획만)", "",
              *table(("횡방향 후보", "해가 없는 순간이 있던 장면", "직전 궤적을 써도 실패", "jerk² 적분: 중앙값 (10~90%)", "가장 작은 여유 [m]", "차선을 밟은 시간 [%]"), rows)]
    (RESULTS / "tables.md").write_text("\n".join(lines), encoding="utf-8")
    figures(paths, changes, plans, driven, others)


def figures(paths, changes, plans, driven, others):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4), sharey=True)
    for ax, name in zip(axes, ROADS):
        road = MovingRoad(paths[name], 4.0, np.zeros((0, 4)))
        for duration, color in zip((3.0, 4.0, 6.0), (ORANGE, BLUE, GREEN)):
            speed, begin = 15.0, BEGIN[name] / 15.0
            log = changes[f"{name}|15|{duration:g}|True"]
            log = log[log[:, 0] < begin + duration + 0.5]
            ax.plot(log[:, 0] - begin, log[:, 4] * log[:, 5], color=color, label=f"T = {duration:g} s, CARLA")
            t = np.linspace(0.0, duration, 200)
            d = evaluate(quintic((0.0, 0.0, 0.0), (np.array(LANE), 0.0, 0.0), duration), t)
            _, _, _, curvature, v = to_cartesian(road, t, BEGIN[name] + speed * t, d)
            ax.plot(t, v**2 * curvature, "--", color=color, linewidth=1)
        ax.axhline(4.0, color=RED, linewidth=1)
        ax.set(xlim=(-1, 7.5), xlabel="time after the start of the lane change [s]", title={"STRAIGHT": "straight, 15 m/s", "HIGHWAY": "bend, R = 90 m, 15 m/s"}[name])
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("lateral acceleration [m/s²]")
    axes[0].legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(RESULTS / "lane_change.png", dpi=110)
    plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(13, 5.6), sharex=True)
    for ax, count, title in zip(axes, (33, 0), ("33 offsets between -4 m and 4 m", "3 offsets, the centres of the lanes")):
        for line in (-5.25, 5.25):
            ax.axhline(line, color="#111827", linewidth=1)
        for line in (-1.75, 1.75):
            ax.axhline(line, color=GRAY, linestyle="--", linewidth=1)
        log = to_lane(driven[f"{count}"], paths["STRAIGHT"])
        ax.plot(plans[f"{count}|rows"][:, 1], plans[f"{count}|rows"][:, 2], color=ORANGE, label="planned (rear axle)")
        ax.plot(log[:, 1], log[:, 2], color=BLUE, label="driven in CARLA")
        for i, o in enumerate(others):
            beside = passing(log, i)
            ax.add_patch(plt.Rectangle((log[beside, 8 + 2 * i] - o.half[0], log[beside, 9 + 2 * i] - o.half[1]), 2 * o.half[0], 2 * o.half[1], color=RED, alpha=0.8 if o.speed == 0 else 0.45))
            ax.add_patch(plt.Rectangle((log[beside, 1] - REAR, log[beside, 2] - HALF_WIDTH), FRONT + REAR, 2 * HALF_WIDTH, fill=False, edgecolor=BLUE))
        ax.set(ylim=(-5.6, 5.6), ylabel="d [m]", title=title)
    axes[0].legend(loc="upper left", fontsize=9)
    axes[1].set(xlabel="s [m]", xlim=(0, DISTANCE))
    fig.tight_layout()
    fig.savefig(RESULTS / "avoidance.png", dpi=110)
    plt.close(fig)


def tune():
    """Peak lateral acceleration and error of the model on the straight for several previews."""
    road = MovingRoad(load_paths()[0]["STRAIGHT"], 4.0, np.zeros((0, 4)))
    global PREVIEW
    for PREVIEW in (-1.0, 0.0, 0.05, 0.1, 0.15):  # -1 stands for no preview at all.
        for speed in SPEEDS:
            logs = []
            for duration in TIMES:
                path, begin = lane_change_path(road, speed, duration, 20.0)
                log = follow_path(Twin(), path, speed, PREVIEW >= 0.0)
                logs.append(f"T={duration:g}: {peak(log, speed, duration, begin):.2f} m/s², {100 * np.abs(log[:, 6]).max():.1f} cm")
            print(f"preview {PREVIEW:5.2f} s, {speed:g} m/s  " + "  ".join(logs))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    parser.add_argument("--plan", action="store_true", help="plan again; needs no server")
    parser.add_argument("--tune", action="store_true", help="try several previews on the model")
    parser.add_argument("--part", choices=("roads", "changes", "scene", "all"), default="all", help="what to measure")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if args.tune:
        tune()
        sys.exit()
    if not args.replot and not args.plan and args.part in ("roads", "all"):
        read_roads(args.port)
    if args.plan or (args.part == "all" and not (RESULTS / "plans.npz").exists()):
        make_plans()
    if not args.replot and not args.plan:
        for part in ("changes", "scene"):
            if args.part in (part, "all"):
                measure(args.port, part)
    if args.replot or args.part == "all" and not args.plan:
        report()
