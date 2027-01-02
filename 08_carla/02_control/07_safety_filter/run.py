"""Safety filter of topic 02-07 on a CARLA car on a highway. `--replot` needs only results/data.json, no server."""
import argparse
import json
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "02_control" / "07_safety_filter")]

from adlab.animation import save_gif
from adlab.simulation import CONTROL_DT
from longitudinal import DELAY, FRONT, REAR, ModelCar
from safety_filter import Limits, rss_barrier, rss_distance, safe_command

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
ALPHA, STANDSTILL = 10.0, 1.0  # alpha * CONTROL_DT must stay below 1, or a sampled filter overshoots. Metres to leave when stopped.
SPEEDS, REPEATS = [5.0, 10.0, 15.0, 20.0], 3
FILTERS = {  # The delay the filter believes in, the braking it counts on, and the braking it may ask for.
    "blind": ("02장 그대로", "as in chapter 02", 0.0, 5.0, 5.0, RED),
    "delay": ("+ 측정한 지연", "+ measured delay", DELAY, 5.0, 5.0, ORANGE),
    "low": ("+ 감속을 4로 믿고 4까지만 요구", "+ counts on 4, asks up to 4", DELAY, 4.0, 4.0, GRAY),
    "reserve": ("+ 감속을 4로 믿고 8까지 요구", "+ counts on 4, asks up to 8", DELAY, 4.0, 8.0, BLUE),
}
LEAD_SPEED, LEAD_BRAKE, IMPATIENT, CALM = 20.0, 8.0, 23.0, 4.0  # Our driver would like 23 m/s; the car ahead brakes after 4 s.
SIDE = 3.5  # The two cars use neighbouring lanes, so that a gap below zero can be measured instead of crashing.


def filtered(name, gap, v, v_lead, wanted=0.0):
    """The command of one filter."""
    _, _, delay, counts_on, asks, _ = FILTERS[name]
    return safe_command(wanted, rss_barrier(delay, Limits(brake=counts_on))(gap - STANDSTILL, v, v_lead), ALPHA, Limits(brake=asks))


def wall(car, v, name):
    """Drive at a wall while only the filter brakes. Rows: time, gap, speed, command."""
    start = v**2 / 6.0 + 2.0 * v + 5.0
    car.start(v)
    rows = []
    for k in range(600):
        gap = start - car.s
        command = filtered(name, gap, car.v, 0.0)
        rows.append((k * CONTROL_DT, gap, car.v, command))
        if car.v < 0.02:
            break
        car.tick(command)
    return rows


def safe_distance(name):
    _, _, delay, counts_on, _, _ = FILTERS[name]
    return rss_distance(LEAD_SPEED, LEAD_SPEED, delay, Limits(brake=counts_on)) + STANDSTILL


def follow(pair, name):
    """Our driver pushes, the filter keeps the distance, then the car ahead brakes as hard as it can. Rows: time, gap, our speed, its speed, our command."""
    pair.start(LEAD_SPEED, safe_distance(name) + 3.0)
    rows = []
    for k in range(300):
        gap, v, v_lead = pair.read()
        command = filtered(name, gap, v, v_lead, float(np.clip(2.0 * (IMPATIENT - v), -2.0, 2.0)))
        rows.append((k * CONTROL_DT, gap, v, v_lead, command))
        if v < 0.02 and v_lead < 0.02:
            break
        pair.tick(command, 2.0 * (LEAD_SPEED - v_lead) if k * CONTROL_DT < CALM else -LEAD_BRAKE)
    return rows


class ModelPair:
    def start(self, v, gap):
        self.gap, self.us, self.lead = gap, ModelCar(), ModelCar()
        self.us.start(v)
        self.lead.start(v)

    def read(self):
        return self.gap + self.lead.s - self.us.s, self.us.v, self.lead.v

    def tick(self, ours, theirs):
        self.us.tick(ours)
        self.lead.tick(theirs)


def everything(car, pair, repeats=1):
    rounded = lambda rows: np.round(np.array(rows, dtype=float), 4).tolist()
    return {"walls": {f"{v:g}_{name}_{k}": rounded(wall(car, v, name)) for k in range(repeats) for name in FILTERS for v in SPEEDS},
            "follows": {name: rounded(follow(pair, name)) for name in FILTERS}}


def measure(port):
    import town
    from bridge import Vehicle
    from longitudinal import RealCar

    class RealPair:
        def __init__(self, us, lead):
            self.us, self.lead = us, lead

        def start(self, v, gap):
            ahead = gap + FRONT + REAR
            self.us.car.place(-35.0, 0.0)
            self.lead.car.place(-35.0 + ahead, SIDE)
            for _ in range(180):  # Together up to speed, holding the distance.
                extra = 0.5 * (self.lead.car.state().x - self.us.car.state().x - ahead)
                self.step(2.0 * (v - self.us.car.state().v) + extra, 2.0 * (v - self.lead.car.state().v))

        def step(self, ours, theirs):
            for one, ask, lane in ((self.us.car, ours, 0.0), (self.lead.car, theirs, SIDE)):
                s = one.state()
                if s.v < 0.1 and ask <= 0.0:
                    one.command(-1.0, 0.0)
                else:
                    one.ask(ask, np.clip(-0.02 * (s.y - lane) - 0.3 * s.yaw, -0.05, 0.05))
            self.us.car.advance(self.lead.car)

        def read(self):
            a, b = self.us.car.state(), self.lead.car.state()
            return b.x - a.x - FRONT - REAR, max(a.v, 0.0), max(b.v, 0.0)

        tick = step

    with town.town_world(port, town.STRAIGHT.town) as world:
        frame = town.lane(world, town.STRAIGHT)[0]
        us, lead = Vehicle(world, frame=frame, at=(-35.0, 0.0)), Vehicle(world, frame=frame, at=(-20.0, SIDE))
        data = everything(RealCar(us), RealPair(RealCar(us), RealCar(lead)), REPEATS)
        us.actor.destroy()
        lead.actor.destroy()
    (RESULTS / "data.json").write_text(json.dumps(data), encoding="utf-8")


def smallest(rows):
    return min(r[1] for r in rows)


def report(real, model):
    lines = [f"# 벽 앞에 섰을 때 남은 거리 [m] (목표 {STANDSTILL:g} m, 음수는 벽을 넘음, CARLA는 {REPEATS}번 중 최소와 최대)", "",
             "| v [m/s] | " + " | ".join(f"{name}, {who}" for name, *_ in FILTERS.values() for who in ("모델", "CARLA")) + " |", "| ---: " * (1 + 2 * len(FILTERS)) + "|"]
    for v in SPEEDS:
        cells = []
        for name in FILTERS:
            left = [smallest(real["walls"][f"{v:g}_{name}_{k}"]) for k in range(REPEATS)]
            cells += [f"{smallest(model['walls'][f'{v:g}_{name}_0']):.2f}", f"{min(left):.2f} ~ {max(left):.2f}"]
        lines.append(f"| {v:g} | " + " | ".join(cells) + " |")
    lines += ["", "# 필터가 요구한 가장 센 감속과 실제로 나온 가장 센 감속 [m/s²] (CARLA, 첫 번째 주행, 2 m/s 위에서)", "", "| v [m/s] | " + " | ".join(f"{name}: 요구 | 실제" for name, *_ in FILTERS.values()) + " |", "| ---: " * (1 + 2 * len(FILTERS)) + "|"]
    for v in SPEEDS:
        cells = []
        for name in FILTERS:
            rows = np.array(real["walls"][f"{v:g}_{name}_0"])
            cells += [f"{-rows[:, 3].min():.1f}", f"{-np.diff(rows[:, 2])[rows[1:, 2] > 2.0].min() / CONTROL_DT:.1f}"]
        lines.append(f"| {v:g} | " + " | ".join(cells) + " |")
    lines.append("")
    lines += [f"# 앞차의 급제동 ({LEAD_SPEED:g} m/s로 가는 앞차에 바짝 붙으려는 운전자, {CALM:g}초 뒤 급제동)", "",
              "| 필터 | 급제동 직전의 간격 [m] | 가장 좁은 간격, 모델 [m] | CARLA [m] | 앞차의 실제 최대 감속 [m/s²] |", "| --- " + "| ---: " * 4 + "|"]
    for name, (title, *_) in FILTERS.items():
        rows = np.array(real["follows"][name])
        strongest = -np.diff(rows[:, 3])[rows[1:, 3] > 2.0].min() / CONTROL_DT
        lines.append(f"| {title} | {rows[round(CALM / CONTROL_DT), 1]:.1f} | {smallest(model['follows'][name]):.2f} | {smallest(rows):.2f} | {strongest:.1f} |")
    truck = json.loads((RESULTS / "truck.json").read_text(encoding="utf-8"))
    lines += ["", "# 실제로 세워 둔 트럭 (20 m/s, film_truck.py)", "", "| 필터 | 벽 실험에서 간격 0을 지날 때의 속도 [m/s] | 트럭에 부딪힌 속도 [m/s] | 남은 거리 [m] |", "| --- " + "| ---: " * 3 + "|"]
    for name, kept in truck.items():
        rows = np.array(real["walls"][f"20_{name}_0"])
        passing = rows[:, 2][max(np.flatnonzero(rows[:, 1] > 0.0))]
        crosses = rows[:, 1].min() < 0.0
        lines.append(f"| {FILTERS[name][0]} | {f'{passing:.1f}' if crosses else '지나지 않음'} | " + (f"{kept['speed']:.1f} | - |" if kept["hit"] else f"부딪히지 않음 | {kept['gap']:.2f} |"))
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    for name, (_, label, *_, color) in FILTERS.items():
        for data, style in ((real, "-"), (model, "--")):
            rows = np.array(data["walls"][f"20_{name}_0"])
            axes[0].plot(rows[:, 1], rows[:, 2], style, color=color, linewidth=2 if style == "-" else 1, label=label if style == "-" else None)
        for k in range(REPEATS):
            axes[1].plot(SPEEDS, [smallest(real["walls"][f"{v:g}_{name}_{k}"]) for v in SPEEDS], "o", color=color, alpha=0.7, label=label if k == 0 else None)
        axes[1].plot(SPEEDS, [smallest(model["walls"][f"{v:g}_{name}_0"]) for v in SPEEDS], "--", color=color, linewidth=1)
    axes[0].axvline(0.0, color="#111827", label="wall")
    axes[0].set(xlabel="gap to the wall [m]", ylabel="speed [m/s]", xlim=(20, -5), ylim=(0, 16), title="The last metres from 20 m/s (dashed: predicted)")
    axes[1].axhline(0.0, color="#111827", label="wall")
    axes[1].set(xlabel="speed [m/s]", ylabel="gap left after stopping [m]", title="CARLA (dots) and the model (dashed)")
    for name, (_, label, *_, color) in FILTERS.items():
        rows, guess = np.array(real["follows"][name]), np.array(model["follows"][name])
        axes[2].plot(rows[:, 0], rows[:, 1], color=color, label=label)
        axes[2].plot(guess[:, 0], guess[:, 1], "--", color=color, linewidth=1)
    axes[2].axhline(0.0, color="#111827", label="crash")
    axes[2].set(xlabel="time [s]", ylabel="gap [m]", title=f"The car ahead brakes hard, {LEAD_SPEED:g} m/s")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "filter.png", dpi=150)
    plt.close(fig)
    animation(real)


def animation(real):
    from matplotlib.patches import Rectangle
    fig, axes = plt.subplots(2, 1, figsize=(8, 2.9))
    artists = []
    for ax, name in zip(axes, ("blind", "reserve")):
        rows, (_, label, *_, color) = np.array(real["walls"][f"20_{name}_0"]), FILTERS[name]
        ax.axhspan(-1.75, 1.75, color="#E5E7EB")
        ax.axvline(0.0, color="#111827", linewidth=4)
        ax.set(xlim=(-65, 8), ylim=(-2.2, 2.2), aspect="equal", yticks=[])
        artists.append((ax, rows, ax.add_patch(Rectangle((0, -0.95), FRONT + REAR, 1.9, color=color, alpha=0.6)), label))
    first = min(np.flatnonzero(a[1][:, 1] < 60.0)[0] for a in artists)
    last = max(len(a[1]) for a in artists)

    def draw(k):
        for ax, rows, body, label in artists:
            j = min(k, len(rows) - 1)
            body.set_x(-rows[j, 1] - FRONT - REAR)
            ax.set_title(f"{label}: {rows[j, 2]:.1f} m/s, gap {rows[j, 1]:.1f} m", fontsize=10, loc="left")

    save_gif(fig, draw, list(range(first, last, 2)) + [last] * 10, RESULTS / "animation.gif")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        measure(args.port)
    report(json.loads((RESULTS / "data.json").read_text(encoding="utf-8")), everything(ModelCar(), ModelPair()))
