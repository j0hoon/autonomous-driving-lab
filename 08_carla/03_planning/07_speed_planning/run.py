"""Carry out the speed plans of topic 03-07 with a CARLA car on a highway and at a crosswalk. `--replot` needs only results/data.json, no server."""
import argparse
import json
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(pathlib.Path(__file__).parent), str(ROOT / "08_carla"), str(ROOT / "03_planning" / "07_speed_planning")]

from adlab.animation import save_gif
from adlab.simulation import CONTROL_DT
import planning
import speed_planner
from longitudinal import DELAY, FRONT, HALF_WIDTH, REAR, ModelCar
from speed_planner import ACCELS, HORIZON, KNOT, PASS, TIMES, Blocked, roll_out

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
STEPS = [(10.0, -5.0), (20.0, -5.0), (10.0, -2.0), (10.0, 2.0), (20.0, -8.0)]  # (speed, requested acceleration)
STOP_SPEEDS, SECONDS = [6.0, 10.0, 14.0, 18.0], 7.5
MODES = {"open": "계획 그대로", "replan": "지금 속도에서 다시 계획", "feedback": "되먹임", "both": "되먹임 + 이어서 다시 계획"}
GAIN_S, GAIN_V = 1.0, 2.0
V, WANTED, REPLAN = 10.0, 12.0, 10  # The pedestrian scene; a new plan every 10 control steps.
CROSSING, WALK_SPEED, BODY = 35.0, 1.5, 0.35  # Distance ahead of our bumper, and the pedestrian.
ENTERS = [2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0]  # Seconds until the pedestrian reaches our width.
PLANNERS = {  # Planner, spare metres, and spare seconds before the pedestrian enters and after it has left.
    "old": ("03장의 계획기, 여유 없음", speed_planner.plan, 0.0, 0.0), "fixed": ("고친 계획기, 여유 없음", planning.plan, 0.0, 0.0),
    "spare": ("고친 계획기 + 여유", planning.plan, 1.0, 0.5),
}
CROSSWALK = 53.0  # Where pedestrians cross town.DOWNTOWN.
WALKER_LATE = 0.6  # Metres a CARLA pedestrian falls behind while starting to walk; we let it start that much closer.


class Plan:
    """A speed plan that started at time `t0` and place `s0`."""

    def __init__(self, accels, v, t0=0.0, s0=0.0):
        self.accels, self.t0, self.s0 = accels, t0, s0
        self.s, self.v = roll_out(accels, v)

    def at(self, t):
        """Planned distance, speed and acceleration. After its end the plan keeps its last speed."""
        h = t - self.t0
        i = min(int(h / KNOT + 1e-9), len(self.accels) - 1)
        rest, a = h - i * KNOT, self.accels[i]
        return self.s0 + self.s[i] + self.v[i] * rest + a * rest**2 / 2.0, self.v[i] + a * rest, a


def step_response(car, v, ask):
    car.start(v)
    speeds = [car.v]
    for _ in range(24):
        car.tick(ask)
        speeds.append(car.v)
    return np.diff(speeds) / CONTROL_DT


def stop(car, v, mode):
    """Stop before a place that stays blocked. Rows: time, our distance, speed, planned distance and speed.

    "replan" starts every new plan at the measured place and speed, "both" where the old plan should have brought us.
    """
    line = v**2 / 8.0 + 4.0
    car.start(v)
    current, rows = Plan(planning.plan([Blocked(2.0, HORIZON, line, line + 10.0)], v, v)[0], v), []
    for k in range(round(SECONDS / CONTROL_DT)):
        t = k * CONTROL_DT
        if mode in ("replan", "both") and k and k % REPLAN == 0:
            s, speed, accel = current.at(t) if mode == "both" else (car.s, car.v, current.at(t)[2])
            left, speed = line - s, float(np.clip(speed, 0.0, 17.9))
            found = planning.plan([Blocked(max(2.0 - t, 0.0), HORIZON, left, left + 10.0)], speed, v, accel_start=accel) if left > 0.0 else None
            accels = found[0] if found else np.full(len(TIMES) - 1, ACCELS[0])
            current = Plan(accels, speed, t, s)
        s, speed, accel = current.at(t)
        if speed < 0.05 and car.v < 0.5 or mode == "open" and speed < 0.05:
            accel = -2.0  # The plan stands still, so hold the brake.
        elif mode in ("feedback", "both"):
            accel += GAIN_S * (s - car.s) + GAIN_V * (speed - car.v)
        rows.append((t, car.s, car.v, s, speed))
        car.tick(accel)
    return np.array(rows), line


class Walker:
    """Pedestrian of the model: constant speed from the right, straight across."""

    def start(self, enters):
        self.y = -(HALF_WIDTH + BODY) - WALK_SPEED * enters
        self.begin = self.y

    def advance(self):
        self.y += WALK_SPEED * CONTROL_DT

    def finish(self):
        pass


def cross(car, walker, enters, planner, really=None):
    """Meet a pedestrian whose future we know exactly, unless it `really` enters at another time. Returns the rows and whether we went first."""
    car.start(V)
    walker.start(enters if really is None else really)
    leaves = enters + 2.0 * (HALF_WIDTH + BODY) / WALK_SPEED
    _, plan, metres, seconds = PLANNERS[planner]
    leaves += seconds
    enters = max(enters - seconds, 0.0)
    low, high = CROSSING - BODY - metres, CROSSING + BODY + FRONT + REAR + metres
    accel, rows, current = 0.0, [], None
    for k in range(round(9.0 / CONTROL_DT)):
        t = k * CONTROL_DT
        if k % REPLAN == 0:
            s, speed, accel = current.at(t) if current else (car.s, car.v, 0.0)
            there = [Blocked(max(enters - t, 0.0), leaves - t, low - s, high - s)] if t < leaves and car.s < high else []
            speed = float(np.clip(speed, 0.0, 17.9))
            found = plan(there, speed, WANTED, accel_start=accel)
            if found:
                current = Plan(found[0], speed, t, s)
                first = bool(there) and found[1][0] == PASS if k == 0 else first
        s, speed, accel = current.at(t)
        ask = accel + GAIN_S * (s - car.s) + GAIN_V * (speed - car.v)
        along = max(CROSSING - car.s, car.s - CROSSING - FRONT - REAR, 0.0)
        gap = np.hypot(along, max(abs(walker.y) - HALF_WIDTH, 0.0)) - BODY
        rows.append((t, car.s, car.v, walker.y, max(gap, 0.0)))
        if walker.y > HALF_WIDTH + BODY + 1.0 and car.s > CROSSING + FRONT + REAR + 3.0:
            break
        walker.advance()
        car.tick(ask)
    walker.finish()
    return rows, first


def real_walker(car, late=WALKER_LATE):
    """A CARLA pedestrian for cross(). It starts `late` metres closer, because it hesitates before it walks."""
    import carla

    class RealWalker(Walker):
        actor = None

        def start(self, enters, along=CROSSING):
            super().start(enters)
            own = car.car
            blueprint = own.world.get_blueprint_library().find("walker.pedestrian.0015")
            pose = own.frame.place(car.zero + FRONT + along, self.y + late, np.pi / 2.0, 1.2)
            self.actor = own.world.spawn_actor(blueprint, pose)
            self.actor.apply_control(carla.WalkerControl(pose.get_forward_vector(), WALK_SPEED))

        def advance(self):
            place = self.actor.get_location()
            self.y = car.car.frame.find(place.x, place.y)[1]  # Where it was one step ago, like our own s.

        def finish(self):
            self.actor.destroy()

    return RealWalker()


def measure(port):
    import town
    from bridge import Vehicle
    from longitudinal import RealCar

    with town.town_world(port, town.STRAIGHT.town) as world:
        own = Vehicle(world, frame=town.lane(world, town.STRAIGHT)[0], at=(-30.0, 0.0))
        data = alone(RealCar(own))
        own.actor.destroy()
    with town.town_world(port, town.DOWNTOWN.town) as world:
        own = Vehicle(world, frame=town.lane(world, town.DOWNTOWN)[0], at=(-30.0, 0.0))
        car = RealCar(own, CROSSWALK - CROSSING - FRONT)
        data |= together(car, real_walker(car))
        own.actor.destroy()
    (RESULTS / "data.json").write_text(json.dumps(data), encoding="utf-8")


def rounded(rows):
    return np.round(np.array(rows, dtype=float), 4).tolist()


def alone(car):
    return {"steps": [rounded(step_response(car, *one)) for one in STEPS],
            "stops": {f"{mode}_{v:g}": rounded(stop(car, v, mode)[0]) for mode in MODES for v in STOP_SPEEDS}}


def together(car, walker):
    return {"crossings": {f"{e:g}_{name}": [rounded(rows), bool(first)] for name in PLANNERS for e in ENTERS for rows, first in [cross(car, walker, e, name)]}}


def simulated(options):
    """Every drive of this file with the model of the car, or with a car without lag and loss."""
    return {**alone(ModelCar(**options)), **together(ModelCar(**options), Walker())}


def report(real, model, perfect):
    lines = ["# 요구한 가속도가 나오기까지", "", "| 속도 [m/s] | 요구 [m/s²] | 자리 잡은 값 [m/s²] | 요구에 대한 비율 | 지연 [s] |", "| ---: " * 5 + "|"]
    for (v, ask), got in zip(STEPS, real["steps"]):
        got = np.array(got)
        final = got[10:16].mean()
        lines.append(f"| {v:g} | {ask:g} | {final:.2f} | {final / ask:.3f} | {CONTROL_DT * np.sum(1.0 - got[:10] / final):.3f} |")

    lines += ["", f"# 정지선을 넘은 거리 [m] ({SECONDS:g}초까지, 음수는 못 미침)", "",
              "| v [m/s] | 식: 지연 × 속도 | " + " | ".join(f"{name}, {who}" for name in MODES.values() for who in ("모델", "CARLA")) + " |",
              "| ---: " * (2 + 2 * len(MODES)) + "|"]
    for v in STOP_SPEEDS:
        line, cells = v**2 / 8.0 + 4.0, []
        for mode in MODES:
            cells += [f"{np.array(d['stops'][f'{mode}_{v:g}'])[:, 1].max() - line:.2f}" for d in (model, real)]
        lines.append(f"| {v:g} | {DELAY * v:.2f} | " + " | ".join(cells) + " |")

    lines += ["", f"# 횡단보도의 보행자 ({V:g} m/s, 보행자까지 {CROSSING:g} m). 차체와 보행자의 가장 가까운 간격 [m]", "",
              "| 들어오는 시각 [s] | " + " | ".join(f"{name}: 선택 | {who}" for name, *_ in PLANNERS.values() for who in ("CARLA",)) + " |", "| ---: " + "| --- | ---: " * len(PLANNERS) + "|"]
    smallest = lambda d, e, name: min(r[4] for r in d["crossings"][f"{e:g}_{name}"][0])
    for e in ENTERS:
        cells = []
        for name in PLANNERS:
            gap = smallest(real, e, name)
            cells += ["먼저" if real["crossings"][f"{e:g}_{name}"][1] else "양보", f"{gap:.2f}" if gap > 0.0 else "**부딪힘**"]
        lines.append(f"| {e:g} | " + " | ".join(cells) + " |")
    lines += ["", "| 계획기 | 지연도 손실도 없는 차의 충돌 | 모델의 충돌 | CARLA의 충돌 | CARLA의 최소 간격 [m] |", "| --- " + "| ---: " * 4 + "|"]
    for name, (title, *_) in PLANNERS.items():
        counts = [f"{sum(smallest(d, e, name) <= 0.0 for e in ENTERS)} / {len(ENTERS)}" for d in (perfect, model, real)]
        lines.append(f"| {title} | " + " | ".join(counts) + f" | {min(smallest(real, e, name) for e in ENTERS):.2f} |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    t = CONTROL_DT * (np.arange(24) + 0.5)
    for i, color in ((1, BLUE), (3, GREEN)):
        axes[0].plot(t, real["steps"][i], "o", color=color, markersize=4, label=f"asked {STEPS[i][1]:g} at {STEPS[i][0]:g} m/s")
        axes[0].plot(t, model["steps"][i], color=color)
        axes[0].axhline(STEPS[i][1], color=ORANGE, linestyle="--", linewidth=1)
    axes[0].set(xlabel="time after the request [s]", ylabel="acceleration [m/s²]", title="CARLA (dots) and the model (lines)")
    for mode, color in (("open", RED), ("replan", GREEN), ("both", BLUE)):
        rows, guess = np.array(real["stops"][f"{mode}_10"]), np.array(model["stops"][f"{mode}_10"])
        planned = np.array(real["stops"]["open_10"])
        label = {"open": "plan, blindly", "replan": "new plan from the measured speed", "both": "feedback, new plan from the old one"}[mode]
        axes[1].plot(rows[:, 0], rows[:, 1] - planned[:, 3], color=color, label=label)
        axes[1].plot(guess[:, 0], guess[:, 1] - planned[:, 3], "--", color=color, linewidth=1)
        axes[2].plot(rows[:, 0], rows[:, 2], color=color, label=label)
    axes[1].axhline(DELAY * 10.0, color=GRAY, linestyle=":", label="delay x speed")
    axes[1].set(xlabel="time [s]", ylabel="ahead of the first plan [m]", title="Stopping from 10 m/s (dashed: predicted)")
    axes[2].set(xlabel="time [s]", ylabel="speed [m/s]", title="The same stops, speed")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "stopping.png", dpi=150)
    plt.close(fig)
    animation(real)


def animation(real):
    """The same pedestrian with the planner of chapter 03 and with the repaired one."""
    from matplotlib.patches import Rectangle
    e = min(ENTERS, key=lambda e: min(r[4] for r in real["crossings"][f"{e:g}_old"][0]))
    fig, axes = plt.subplots(2, 1, figsize=(8, 3.6))
    artists = []
    for ax, name, title, color in ((axes[0], "old", "planner of chapter 03", RED), (axes[1], "spare", "repaired planner with spare room", BLUE)):
        ax.axhspan(-1.75, 1.75, color="#E5E7EB")
        for y in np.arange(-1.5, 1.6, 0.75):
            ax.add_patch(Rectangle((CROSSING - 1.5, y - 0.2), 3.0, 0.4, color="white"))
        ax.set(xlim=(-6, 52), ylim=(-6, 6), aspect="equal", yticks=[])
        body = ax.add_patch(Rectangle((0, -HALF_WIDTH), FRONT + REAR, 2 * HALF_WIDTH, color=color, alpha=0.6))
        walker = ax.add_patch(plt.Circle((CROSSING, 0), BODY * 1.6, color=ORANGE, zorder=5))
        artists.append((ax, np.array(real["crossings"][f"{e:g}_{name}"][0]), body, walker, title))

    def draw(k):
        for ax, rows, body, walker, title in artists:
            hit = np.flatnonzero(rows[:, 4] <= 0.0)
            i = min(k, hit[0] if len(hit) else len(rows) - 1)
            body.set_x(rows[i, 1] - FRONT - REAR)
            walker.set_center((CROSSING, rows[i, 3]))
            ax.set_title(f"{title}: {rows[i, 2]:.1f} m/s" + (", HIT" if len(hit) and k >= hit[0] else ""), fontsize=10, loc="left")

    save_gif(fig, draw, range(0, max(len(a[1]) for a in artists), 2), RESULTS / "animation.gif")


if __name__ == "__main__":
    sys.modules["run"] = sys.modules["__main__"]  # choices.py imports from here, and the original topic has a run.py too.
    import choices
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", choices=("plans", "choices"), help="only these drives, without tables and figures")
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        if args.part != "choices":
            measure(args.port)
        if args.part != "plans":
            choices.measure(args.port)
    if not args.part:
        with ProcessPoolExecutor(4) as pool:
            simulations = pool.map(simulated, ({}, {"lag": 0.0, "loss": 0.0}))
            more = choices.report(pool)
            report(json.loads((RESULTS / "data.json").read_text(encoding="utf-8")), *simulations)
        with open(RESULTS / "tables.md", "a", encoding="utf-8") as file:
            file.write(more)
