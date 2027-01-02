"""The path QP of topic 03-05 on a downtown street of CARLA. `--replot` needs only results/*.npz, no server."""
import argparse
import itertools
import pathlib
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parent))

from street import BESIDE, CENTRE_LINE, H, KERB, SCENES, SIDES, SPEED, WORKS, as_path, bounds, clearance, driver, parked_cars, plans

from adlab.animation import save_gif
from adlab.path import Path
from adlab.road import Road
from adlab.simulation import Log
from path_qp import Weights, corridor, solve
from twin import Twin, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
CHOICES = list(itertools.product((-1, 1), repeat=len(WORKS)))
DRIVEN = {"wide": CHOICES, "tight": [(-1, -1, -1), (-1, 1, -1)], "close": [(-1, -1, -1), (-1, 1, -1)]}
ROOMS = (20.0, 17.0, 15.5, 15.0, 14.5, 14.0, 13.5, 13.0)  # Metres between the second roadworks and the parked cars next to it.
WAVES, SWING, WAVE_SPEED, WAVE_ROAD = (20.0, 25.0, 40.0, 80.0), 0.5, 10.0, 360.0  # Wavelengths [m], amplitude [m].
ORIGINAL = {20.0: 0.3401, 25.0: 0.5568, 40.0: 0.8916, 80.0: 0.9924}  # Measured in 03_planning/05_path_optimization.
LENGTHS, REPEATS = (100.0, 200.0, 400.0, 800.0, 1600.0), 10
FIELDS = list(Log.__dataclass_fields__)


def label(sides):
    return "-".join(SIDES[side] for side in sides)


def pack(log):
    return np.array([getattr(log, f) for f in FIELDS])


def place(world, frame, path, s, d, kind):
    """Put something on the street and return its box (x, y, yaw, half length, half width) in the frame of the street."""
    import carla
    x, y, yaw = (np.interp(s, path.s, a) for a in (path.x, path.y, path.yaw))
    x, y = x - d * np.sin(yaw), y + d * np.cos(yaw)
    blueprint = world.get_blueprint_library().find(kind)
    if blueprint.has_attribute("color"):
        blueprint.set_attribute("color", blueprint.get_attribute("color").recommended_values[int(s) % len(blueprint.get_attribute("color").recommended_values)])
    actor = world.spawn_actor(blueprint, frame.place(x, y, yaw + (np.pi if "warning" in kind else 0.0), 0.3 if kind.startswith("vehicle") else 0.0))
    if kind.startswith("vehicle"):
        actor.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
    return actor


def box_of(actor, frame):
    pose, size = actor.get_transform(), actor.bounding_box
    middle = pose.transform(size.location)
    return (*frame.find(middle.x, middle.y), -np.deg2rad(pose.rotation.yaw) - frame.yaw, size.extent.x, size.extent.y)


def furnish(world, frame, path, scene):
    """Parked cars and roadworks. Returns the actors, the boxes of the parked cars (also those that belong to the map) and of the roadworks."""
    import carla
    from street import to_road
    cars = [place(world, frame, path, s, BESIDE, kind) for s, kind in parked_cars(SCENES[scene])]
    works = [[place(world, frame, path, s + ds, d, kind) for ds, kind in
              ((0.0, "static.prop.warningconstruction"), (-1.5, "static.prop.constructioncone"), (1.5, "static.prop.constructioncone"))] for s, d in WORKS]
    for _ in range(20):
        world.tick()
    parked = [box_of(actor, frame) for actor in cars]
    for thing in world.get_environment_objects(carla.CityObjectLabel.Car):
        size = thing.bounding_box
        x, y = frame.find(size.location.x, size.location.y)
        s, d, _ = to_road(path, x, y, 0.0)
        if 0.5 < s < 200.0 and abs(d) < 6.0:
            parked.append((x, y, -np.deg2rad(size.rotation.yaw) - frame.yaw, size.extent.x, size.extent.y))
    return [*cars, *(a for site in works for a in site)], np.array(parked), np.array([[box_of(a, frame) for a in site] for site in works])


def street(port, scene):
    import town
    from bridge import Vehicle
    with town.town_world(port, town.DOWNTOWN.town) as world:
        frame, path = town.lane(world, town.DOWNTOWN)
        car, things = Vehicle(world, frame=frame, at=(-30.0, 0.0)), []
        try:
            things, parked, works = furnish(world, frame, path, scene)
            out = {"path": np.array([getattr(path, f) for f in ("x", "y", "yaw", "curvature", "s")]), "parked": parked, "works": works}
            for sides, answer in plans(path, parked, works, DRIVEN[scene]).items():
                if answer is not None:
                    out["drive_" + "".join("RL"[side > 0] for side in sides)] = pack(closed_loop(car, driver(), as_path(path, answer[0]), 0.0, SPEED, end_margin=10.0))
        finally:
            for actor in (car.actor, *things):
                actor.destroy()
    np.savez_compressed(RESULTS / f"{scene}.npz", **out)


def wave_path(wavelength, weights=Weights(1.0, 200.0, 0.0)):
    """A target that swings beside a straight lane, smoothed by the QP without bounds."""
    s = np.arange(0.0, WAVE_ROAD, H)
    target, free = SWING * np.sin(2.0 * np.pi * s / wavelength), np.full(len(s), 1e3)
    d, _ = solve(target, -free, free, H, weights, pin_start=False, max_second=1e3)
    lane = Path(s, 0.0 * s, 0.0 * s, 0.0 * s, s)
    return s, d, as_path(lane, d)


def waves(port):
    """Follow smoothed swings on a free highway lane, and time the QP on the long lane that follows it."""
    import town
    from bridge import Vehicle
    with town.town_world(port, town.STRAIGHT.town) as world:
        frame = town.lane(world, town.STRAIGHT)[0]
        long = town.lane(world, town.Road("Town04_Opt", -413.0, 9.5, 1620.0))[1]
        car, out = Vehicle(world, frame=frame, at=(-30.0, 0.0)), {}
        try:
            for wavelength in WAVES:
                out[f"wave_{wavelength:g}"] = pack(closed_loop(car, driver(), wave_path(wavelength)[2], 0.0, WAVE_SPEED))
        finally:
            car.actor.destroy()
    np.savez_compressed(RESULTS / "waves.npz", times=timing(long), **out)


def timing(lane):
    """Milliseconds for a free road and for one with a stopped car every 50 m, over the length of the road."""
    rows = []
    for length in LENGTHS:
        s, both = np.arange(0.0, length, H), []
        rng = np.random.default_rng(0)
        stops = np.array([(x, rng.uniform(-3.0, -1.5), 1.3) for x in np.arange(40.0, length, 50.0)])
        for obstacles in (np.zeros((0, 3)), stops):
            lower, upper = corridor(Road(lane, 4.0, obstacles), s, [1] * len(obstacles))
            target, elapsed = np.sin(2.0 * np.pi * s / 80.0) if len(obstacles) == 0 else np.zeros(len(s)), []
            for _ in range(REPEATS):
                start = time.perf_counter()
                answer = solve(target, lower, upper, H, pin_start=False)
                elapsed.append(1e3 * (time.perf_counter() - start))
            both.append(np.median(elapsed) if answer is not None else np.nan)
        rows.append((len(s), *both))
    return np.array(rows)


def swing_of(log, wavelength):
    """Amplitude of the drive at the wavelength of the target, over whole waves after the first 80 m."""
    use = (log.x >= 80.0) & (log.x < 80.0 + 240.0 // wavelength * wavelength)
    omega, x = 2.0 * np.pi / wavelength, log.x[use]
    parts = np.linalg.lstsq(np.column_stack([np.ones(len(x)), np.sin(omega * x), np.cos(omega * x)]), log.y[use], rcond=None)[0]
    return np.hypot(*parts[1:]) / SWING


def report():
    lines = ["# 평활화 이득 (가중치 1, 200, 0. 목표의 진폭 0.5 m, 10 m/s)", "",
             "| 파장 [m] | 원래 실험: 계획의 이득 | 예측: 식 (5) | 계획의 이득 | 예측: 모델이 달린 진폭 / 목표 | CARLA가 달린 진폭 / 목표 |", "| ---: " * 6 + "|"]
    with np.load(RESULTS / "waves.npz") as data:
        times, swings = data["times"], []
        for wavelength in WAVES:
            s, d, path = wave_path(wavelength)
            omega, use = 2.0 * np.pi / wavelength, (s >= 80.0) & (s < 320.0)
            formula = 1.0 / (1.0 + 200.0 * (2.0 * np.sin(omega * H / 2.0) / H) ** 4)
            planned = np.sqrt(2.0) * d[use].std() / SWING
            guess = swing_of(closed_loop(Twin(), driver(), path, 0.0, WAVE_SPEED), wavelength)
            real = Log(*data[f"wave_{wavelength:g}"].astype(float))
            swings.append((s, d, real))
            lines.append(f"| {wavelength:g} | {ORIGINAL[wavelength]:.3f} | {formula:.3f} | {planned:.3f} | {guess:.3f} | {swing_of(real, wavelength):.3f} |")
    scenes = {}
    for scene, title in (("wide", "차와 공사장 사이 20 m"), ("tight", "차와 공사장 사이 15.5 m"), ("close", "차와 공사장 사이 14 m")):
        with np.load(RESULTS / f"{scene}.npz") as data:
            path, parked, works = Path(*data["path"]), data["parked"], data["works"]
            answers = plans(path, parked, works)
            drives = {sides: Log(*data[key]) for sides in CHOICES if (key := "drive_" + "".join("RL"[side > 0] for side in sides)) in data}
        boxes = np.vstack([parked, works.reshape(-1, 5)])
        scenes[scene] = path, parked, works, answers, drives
        lines += ["", f"# 좌우 선택 ({title}, {SPEED:g} m/s)", "",
                  "| 통과 방향 | 비용 | 최대 횡위치 [m] | 최대 곡률 [1/m] | 식 (1)의 곡률 오차 [1/m] | 최대 횡오차, 모델 [cm] | CARLA [cm] | 최소 여유, 모델 [m] | CARLA [m] |", "| --- " + "| ---: " * 8 + "|"]
        for sides, answer in sorted(answers.items(), key=lambda item: np.inf if item[1] is None else item[1][1]):
            if answer is None:
                lines.append(f"| {label(sides)} | 해 없음 | - | - | - | - | - | - | - |")
                continue
            d, cost = answer
            plan = as_path(path, d)
            guess = closed_loop(Twin(), driver(), plan, 0.0, SPEED, end_margin=10.0)
            s = np.arange(len(d)) * H
            second = np.gradient(np.gradient(d, H), H)
            x, y = np.interp(s, path.s, path.x) - d * np.sin(np.interp(s, path.s, path.yaw)), np.interp(s, path.s, path.y) + d * np.cos(np.interp(s, path.s, path.yaw))
            dx, dy = np.gradient(x, H), np.gradient(y, H)
            exact = (dx * np.gradient(dy, H) - dy * np.gradient(dx, H)) / np.hypot(dx, dy) ** 3
            gap = np.abs(exact - np.interp(s, path.s, path.curvature) - second)[6:-6].max()
            cells = [f"{100.0 * np.abs(guess.lateral_error).max():.1f}", "-", f"{clearance(guess.x, guess.y, guess.yaw, boxes).min():.2f}", "-"]
            if sides in drives:
                log = drives[sides]
                cells[1], cells[3] = f"{100.0 * np.abs(log.lateral_error).max():.1f}", f"{clearance(log.x, log.y, log.yaw, boxes).min():.2f}"
            lines.append(f"| {label(sides)} | {cost:.1f} | {np.abs(d).max():.2f} | {np.abs(exact[6:-6]).max():.3f} | {gap:.3f} | " + " | ".join(cells) + " |")
    path, parked, works = scenes["tight"][:3]
    lines += ["", "# 차와 공사장 사이를 좁히면 (CARLA에서 잰 상자로 계산한 비용)", "", "| 사이 [m] | 매번 덜 비켜가는 쪽 (우-우-우) | 우-좌-우 |", "| ---: " * 3 + "|"]
    for room in ROOMS:
        answers = plans(path, moved(path, parked, room), works, DRIVEN["close"])
        lines.append(f"| {room:g} | " + " | ".join("해 없음" if answer is None else f"{answer[1]:.1f}" for answer in answers.values()) + " |")
    lines += ["", "# 계산 시간 (고속도로 차로, 10번의 중앙값)", "", "| 도로 길이 [m] | 점의 수 | 막힌 곳이 없을 때 [ms] | 50 m마다 차가 서 있을 때 [ms] |", "| ---: " * 4 + "|"]
    lines += [f"| {length:g} | {int(n)} | {free:.1f} | {'해 없음' if np.isnan(busy) else f'{busy:.1f}'} |" for length, (n, free, busy) in zip(LENGTHS, times)]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figure(scenes)
    animation(scenes["wide"])


def moved(path, parked, room):
    """The boxes of the tight scene with the cars beside the second roadworks `room` metres away from it."""
    from street import to_road
    out = parked.copy()
    for i, side in ((1, -1), (2, -1), (3, 1), (4, 1)):
        s, d, turn = to_road(path, *parked[i, :3])
        s += side * (room - SCENES["tight"])
        x, y, yaw = (np.interp(s, path.s, a) for a in (path.x, path.y, path.yaw))
        out[i, :3] = x - d * np.sin(yaw), y + d * np.cos(yaw), yaw + turn
    return out


def draw_street(ax, path, parked, works):
    from matplotlib.patches import Polygon
    for offset, style in ((KERB, dict(color="#111827", linewidth=1.5)), (-1.75, dict(color="#D1D5DB")), (1.75, dict(color="#D1D5DB", linestyle="--")), (CENTRE_LINE, dict(color="#EAB308", linewidth=1.5))):
        ax.plot(path.x[:2000] - offset * np.sin(path.yaw[:2000]), path.y[:2000] + offset * np.cos(path.yaw[:2000]), **style)
    for boxes, color in ((parked, GRAY), (works.reshape(-1, 5), RED)):
        for x, y, yaw, length, width in boxes:
            turn = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
            ax.add_patch(Polygon([[x, y] + turn @ [a * length, b * width] for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))], color=color))
    ax.set(aspect="equal", xlabel="x [m]", ylabel="y [m]")


def figure(scenes):
    fig, axes = plt.subplots(2, 2, figsize=(13, 7.5), gridspec_kw={"width_ratios": (1.5, 1)})
    for row, (scene, title) in zip(axes, (("wide", "parked cars 20 m from the second roadworks"), ("close", "parked cars 14 m from it"))):
        path, parked, works, answers, drives = scenes[scene]
        s = np.arange(0.0, 190.0, H)
        good = sorted((sides for sides, answer in answers.items() if answer is not None), key=lambda sides: answers[sides][1])
        row[0].fill_between(s, *bounds(path, s, parked, works, good[0]), color="#DBEAFE", step="mid", label="corridor of the best choice")
        for i, sides in enumerate(good[1:]):
            least = sides == (-1, -1, -1)
            row[0].plot(s, answers[sides][0], color=ORANGE if least else "#9CA3AF", linewidth=1.8 if least else 0.8,
                        label=f"smallest detour each time, cost {answers[sides][1]:.0f}" if least else ("other choices" if i == 0 else None))
        row[0].plot(s, answers[good[0]][0], color=BLUE, linewidth=2.2, label=f"best, cost {answers[good[0]][1]:.0f}")
        row[0].set(xlabel="s [m]", ylabel="d [m]", ylim=(-4.5, 8.5), title=title)
        row[0].legend(fontsize=8, ncol=2, loc="upper left")
        row[0].grid(alpha=0.3)
        draw_street(row[1], path, parked, works)
        row[1].plot(drives[good[0]].x, drives[good[0]].y, color=BLUE, label="driven in CARLA, best")
        row[1].set(xlim=(20, 165), ylim=(-12, 95))
        row[1].legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    fig.savefig(RESULTS / "sides.png", dpi=130)
    plt.close(fig)


def animation(scene):
    """The best and the worst choice, driven by the CARLA car."""
    from matplotlib.patches import Polygon
    path, parked, works, answers, drives = scene
    good = sorted(drives, key=lambda sides: answers[sides][1])
    fig, axes = plt.subplots(1, 2, figsize=(9, 4.6))
    artists = []
    for ax, sides, color, name in zip(axes, (good[0], good[-1]), (BLUE, RED), ("best", "worst")):
        draw_street(ax, path, parked, works)
        ax.set_title(f"{name} choice, cost {answers[sides][1]:.0f}", fontsize=10)
        artists.append((ax, drives[sides], ax.plot([], [], color=color, linewidth=1.5)[0], ax.add_patch(Polygon(np.zeros((4, 2)), color=color, alpha=0.7))))

    def draw(k):
        for ax, log, trail, body in artists:
            i = min(k, len(log.t) - 1)
            turn = np.array([[np.cos(log.yaw[i]), -np.sin(log.yaw[i])], [np.sin(log.yaw[i]), np.cos(log.yaw[i])]])
            body.set_xy([[log.x[i], log.y[i]] + turn @ [a, b] for a, b in ((-0.98, -0.95), (3.81, -0.95), (3.81, 0.95), (-0.98, 0.95))])
            trail.set_data(log.x[:i + 1], log.y[:i + 1])
            ax.set(xlim=(log.x[i] - 20, log.x[i] + 25), ylim=(log.y[i] - 20, log.y[i] + 25))

    save_gif(fig, draw, range(0, max(len(a[1].t) for a in artists), 6), RESULTS / "animation.gif", fps=8, dpi=70)


PARTS = {"wide": lambda port: street(port, "wide"), "tight": lambda port: street(port, "tight"), "close": lambda port: street(port, "close"), "waves": waves}

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", choices=PARTS, help="only this part, without tables and figures")
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if args.part:
        PARTS[args.part](args.port)
        sys.exit()
    if not args.replot:
        for part in PARTS.values():
            part(args.port)
    report()
