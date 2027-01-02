"""Waiting or going first at the downtown crosswalk: the dilemma zone, a wrong forecast, and what smoothing is worth to the passengers."""
import json
import pathlib
import sys

import matplotlib.pyplot as plt
import numpy as np

import planning
import speed_planner
from adlab.simulation import CONTROL_DT
from longitudinal import FRONT, HALF_WIDTH, REAR, ModelCar
from speed_planner import ACCELS, KNOT, PASS, TIMES, YIELD, Blocked, best_of_all, corridor, search, smooth

sys.path.insert(0, str(pathlib.Path(__file__).parent))  # The original topic has a run.py too.

from run import BLUE, BODY, CROSSING, CROSSWALK, ENTERS, GAIN_S, GAIN_V, GRAY, GREEN, ORANGE, RED, RESULTS, V, WALK_SPEED, WANTED, Plan, Walker, cross, real_walker

START, END, WIDTH = 2.0, 5.0, 10.0  # The crossing of topic 03-07: blocked from 2 to 5 s, 10 m deep with our own length.
SPEEDS = (10.0, 12.0, 14.0, 16.0)
ROW = 1.9  # Metres between the first and the last pedestrian of a group that needs END - START to cross our width.
HARD = -7.0  # Emergency braking [m/s^2]; the plans never use more than 4.
MISREADS = [("fixed", 3.5, 3.5), ("fixed", 3.5, 3.0), ("spare", 4.0, 4.0), ("spare", 4.0, 3.5), ("spare", 3.5, 3.0)]  # Planner, what it believes, and what happens.
COMFORT = 3.0  # The pedestrian of the comfort test enters after 3 s.


def edge(v, side):
    """Distance at which waiting starts, or going first stops, to be possible for the planner."""
    low, high = 0.0, 80.0
    for _ in range(14):
        middle = (low + high) / 2.0
        possible = smooth(*corridor([Blocked(START, END, middle, middle + WIDTH)], (side,)), v, v) is not None
        low, high = (middle, high) if possible == (side == PASS) else (low, middle)
    return high if side == YIELD else low


def formula(v):
    """Equation (1): the nearest place to wait and the farthest to go first, with at most 18 m/s."""
    rise = min(START, (18.0 - v) / 2.0)
    return v**2 / 8.0, v * START + rise**2 + 2.0 * rise * (START - rise) - WIDTH


class Group:
    """Pedestrians that keep the crossing busy from START to END."""

    def __init__(self, make):
        self.make = make

    def start(self, distance):
        self.walkers = []
        for k, along in enumerate((0.0, -0.9, 0.9)):
            walker = self.make()
            walker.start(START + k * ROW / 2.0 / WALK_SPEED, distance + WIDTH / 2.0 - (FRONT + REAR) / 2.0 + along) if walker.__class__ is not Walker else walker.start(START + k * ROW / 2.0 / WALK_SPEED)
            walker.along = distance + WIDTH / 2.0 - (FRONT + REAR) / 2.0 + along
            self.walkers.append(walker)

    def advance(self):
        for walker in self.walkers:
            walker.advance()

    def finish(self):
        for walker in self.walkers:
            walker.finish()

    def gap(self, s):
        """Distance from our body to the nearest pedestrian; our bumper is at s."""
        return max(min(np.hypot(max(w.along - s, s - w.along - FRONT - REAR, 0.0), max(abs(w.y) - HALF_WIDTH, 0.0)) for w in self.walkers) - BODY, 0.0)


def approach(car, group, v, distance, way):
    """Carry out the plan that waits or goes first, or brake as hard as `way` says. Rows: time, distance, speed, nearest pedestrian."""
    if way in (YIELD, PASS):
        accels = smooth(*corridor([Blocked(START, END, distance, distance + WIDTH)], (way,)), v, v)[0]
    else:  # Until it stands.
        accels = np.full(len(TIMES) - 1, way)
    car.start(v)
    group.start(distance)
    plan, rows = Plan(accels, v), []
    for k in range(round(END / CONTROL_DT) + 1):
        t = k * CONTROL_DT
        s, speed, accel = plan.at(t)
        rows.append((t, car.s, car.v, group.gap(car.s)))
        if way in (YIELD, PASS):
            ask = -2.0 if speed < 0.05 and car.v < 0.5 else accel + GAIN_S * (s - car.s) + GAIN_V * (speed - car.v)
        else:
            ask = way
        if way == PASS and car.s > distance + WIDTH + 12.0:
            break
        group.advance()
        car.tick(ask)
    group.finish()
    return rows


def approaches():
    """(speed, distance, way) of every drive: a hand's breadth inside both limits, and in the middle of the dilemma zone."""
    out = []
    for v in SPEEDS:
        wait, go = edge(v, YIELD) + 0.1, edge(v, PASS) - 0.1
        out += [(v, wait, YIELD), (v, go, PASS)]
        if wait - go > 1.0:
            out += [(v, (wait + go) / 2.0, float(ACCELS[0])), (v, (wait + go) / 2.0, HARD)]
    return out


def comfort(car, walker, raw):
    """Wait for a pedestrian with the plan of the search alone or of the QP. Rows: time, distance, speed, pedestrian."""
    crossing = [planning.outward(Blocked(COMFORT - 0.5, COMFORT + 2.0 * (HALF_WIDTH + BODY) / WALK_SPEED + 0.5, CROSSING - BODY - 1.0, CROSSING + BODY + FRONT + REAR + 1.0))]
    found = search(crossing, V, WANTED)
    accels = found[0] if raw else smooth(*corridor(crossing, found[1]), V, WANTED)[0]
    car.start(V)
    walker.start(COMFORT)
    plan, rows = Plan(accels, V), []
    for k in range(round(TIMES[-1] / CONTROL_DT)):
        s, speed, accel = plan.at(k * CONTROL_DT)
        rows.append((k * CONTROL_DT, car.s, car.v, walker.y))
        walker.advance()
        car.tick(accel + GAIN_S * (s - car.s) + GAIN_V * (speed - car.v))
    walker.finish()
    return rows


def drive_all(car, make, place=lambda distance: None):
    out = {"approaches": [], "misreads": [], "comfort": []}
    for v, distance, way in approaches():
        place(distance)
        out["approaches"].append(np.round(approach(car, Group(make), v, distance, way), 4).tolist())
    place(None)
    for planner, believed, really in MISREADS:
        rows, first = cross(car, make(), believed, planner, really)
        out["misreads"].append([np.round(np.array(rows, float), 4).tolist(), bool(first)])
    for raw in (True, False):
        out["comfort"].append(np.round(comfort(car, make(), raw), 4).tolist())
    return out


def measure(port):
    import town
    from bridge import Vehicle
    from longitudinal import RealCar
    with town.town_world(port, town.DOWNTOWN.town) as world:
        own = Vehicle(world, frame=town.lane(world, town.DOWNTOWN)[0], at=(-30.0, 0.0))
        car = RealCar(own)

        def place(distance):
            """Start so that the pedestrians walk on the painted crosswalk, as far as the speed-up leaves room."""
            car.begin = CROSSWALK - CROSSING - FRONT if distance is None else CROSSWALK - distance - WIDTH / 2.0 + (FRONT + REAR) / 2.0 - FRONT

        try:
            data = drive_all(car, lambda: real_walker(car), place)
        finally:
            own.actor.destroy()
    (RESULTS / "choices.json").write_text(json.dumps(data), encoding="utf-8")


def ride(rows):
    """Largest acceleration and jerk, RMS of the jerk, all from speeds a quarter of a second apart, and the distance covered."""
    rows = np.array(rows)
    step = round(KNOT / CONTROL_DT)
    accel = np.diff(rows[::step, 2]) / KNOT
    jerk = np.diff(np.r_[0.0, accel]) / KNOT
    return np.abs(accel).max(), np.abs(jerk).max(), np.sqrt(np.mean(jerk**2)), rows[-1, 1]


def simulated(options):
    """Every drive of this file with the model of the car, or with a car without lag and loss."""
    return drive_all(ModelCar(**options), Walker)


def report(pool):
    real = json.loads((RESULTS / "choices.json").read_text(encoding="utf-8"))
    model, perfect = pool.map(simulated, ({}, {"lag": 0.0, "loss": 0.0}))
    lines = ["", f"# 딜레마 존 (횡단보도가 {START:g}~{END:g}초에 막힌다, 깊이 {WIDTH:g} m)", "", "| 속도 [m/s] | 식: 기다릴 수 있는 최소 거리 [m] | 계획기 | 식: 먼저 갈 수 있는 최대 거리 [m] | 계획기 | 딜레마 존 [m] |", "| ---: " * 6 + "|"]
    for v in SPEEDS:
        (wait, go), a, b = formula(v), edge(v, YIELD), edge(v, PASS)
        lines.append(f"| {v:g} | {wait:.1f} | {a:.1f} | {go:.1f} | {b:.1f} | {max(a - b, 0.0):.1f} |")
    lines += ["", "경계에서 10 cm 안쪽, 그리고 딜레마 존의 한가운데에서 달린 결과. 침범은 막힌 시간에 막힌 곳으로 들어간 거리다. 음수는 남은 거리다.", "",
              "| 속도 [m/s] | 거리 [m] | 행동 | 침범, 완벽한 차 [m] | 침범, 모델 [m] | 침범, CARLA [m] | CARLA에서 보행자까지 최소 간격 [m] |", "| ---: | ---: | --- | ---: | ---: | ---: | ---: |"]
    for i, (v, distance, way) in enumerate(approaches()):
        name = {YIELD: "기다리는 계획", PASS: "먼저 가는 계획"}.get(way) or f"{-way:g} m/s²로 계속 제동"
        into = []
        for data in (perfect, model, real):
            rows = np.array(data["approaches"][i])
            if way == PASS:
                into.append(distance + WIDTH - np.interp(START, rows[:, 0], rows[:, 1]))
            else:
                into.append(rows[rows[:, 0] <= END + 1e-6, 1].max() - distance)
        near = np.array(real["approaches"][i])[:, 3].min()
        lines.append(f"| {v:g} | {distance:.1f} | {name} | " + " | ".join(f"{x:.2f}" for x in into) + f" | {near:.2f} |")

    lines += ["", f"# 선택이 바뀌는 곳 ({V:g} m/s, 보행자까지 {CROSSING:g} m, 여유 없음)", "", "| 들어오는 시각 [s] | 양보의 비용 | 먼저 가는 비용 | 선택 |", "| ---: | ---: | ---: | --- |"]
    show = lambda answer: f"{answer[1]:.0f}" if answer else "불가능"
    for e in ENTERS:
        scene = [planning.outward(Blocked(e, e + 2.0 * (HALF_WIDTH + BODY) / WALK_SPEED, CROSSING - BODY, CROSSING + BODY + FRONT + REAR))]
        both = best_of_all(scene, V, WANTED)
        lines.append(f"| {e:g} | {show(both[YIELD,])} | {show(both[PASS,])} | {'먼저' if search(scene, V, WANTED)[1][0] == PASS else '양보'} |")
    lines += ["", "# 도착 시각을 잘못 예측하면", "", "| 계획기 | 믿은 시각 [s] | 실제 시각 [s] | 선택 | 최소 간격, 모델 [m] | 최소 간격, CARLA [m] |", "| --- | ---: | ---: | --- | ---: | ---: |"]
    for (planner, believed, really), (rows, first), (guess, _) in zip(MISREADS, real["misreads"], model["misreads"]):
        gaps = [min(r[4] for r in x) for x in (guess, rows)]
        lines.append(f"| {'고친 계획기' if planner == 'fixed' else '고친 계획기 + 여유'} | {believed:g} | {really:g} | {'먼저' if first else '양보'} | " + " | ".join(f"{g:.2f}" if g > 0.0 else "**부딪힘**" for g in gaps) + " |")
    lines += ["", f"# 다듬기 (보행자가 {COMFORT:g}초에 들어온다. 0.25초마다 잰 속도에서 계산)", "", "| 계획 | 누가 | 최대 가감속 [m/s²] | 최대 저크 [m/s³] | 저크 RMS [m/s³] | 8초 동안 간 거리 [m] |", "| --- | --- | ---: | ---: | ---: | ---: |"]
    for k, name in enumerate(("탐색 결과 그대로", "QP로 다듬은 결과")):
        for who, data in (("계획", perfect), ("모델", model), ("CARLA", real)):
            a, b, c, d = ride(data["comfort"][k])
            lines.append(f"| {name} | {who} | {a:.2f} | {b:.1f} | {c:.2f} | {d:.1f} |")
    figure(real)
    return "\n".join(lines) + "\n"


def figure(real):
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    v = np.linspace(8.0, 17.0, 100)
    wait, go = np.array([formula(x) for x in v]).T
    axes[0].fill_between(v, wait, 45.0, color=BLUE, alpha=0.12, label="can wait")
    axes[0].fill_between(v, 0.0, go, color=GREEN, alpha=0.15, label="can go first")
    axes[0].fill_between(v, go, wait, where=wait > go, color=RED, alpha=0.3, label="dilemma zone")
    seen = set()
    for (speed, distance, way), rows in zip(approaches(), real["approaches"]):
        rows = np.array(rows)
        bad = distance + WIDTH - np.interp(START, rows[:, 0], rows[:, 1]) > 0.1 if way == PASS else rows[:, 1].max() - distance > 0.1
        label = "CARLA: entered too early or too far" if bad else "CARLA: kept out"
        axes[0].plot(speed + (0.15 if way == HARD else 0.0), distance, "x" if bad else "o", color=RED if bad else BLUE, markersize=8, label=None if label in seen else label)
        seen.add(label)
    axes[0].set(xlabel="speed [m/s]", ylabel="distance to the crossing [m]", ylim=(0, 45), title="Crossing blocked from 2 s to 5 s")
    for k, (name, color) in enumerate((("search alone", ORANGE), ("after the QP", BLUE))):
        rows = np.array(real["comfort"][k])
        axes[1].plot(rows[:, 0], rows[:, 2], color=color, label=name)
        axes[2].plot(rows[2:-3:5, 0], np.diff(rows[::5, 2])[:len(rows[2:-3:5])] / KNOT, color=color, label=name)
    axes[1].set(xlabel="time [s]", ylabel="speed [m/s]", title="Waiting for a pedestrian, in CARLA")
    axes[2].set(xlabel="time [s]", ylabel="acceleration [m/s²]", title="What the passengers feel")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "choices.png", dpi=130)
    plt.close(fig)
