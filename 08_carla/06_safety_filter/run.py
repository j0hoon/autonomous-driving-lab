"""Safety filter of topic 02-07 on a CARLA car. `--replot` needs only results/data.json, no server."""
import argparse
import json
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "02_control" / "07_safety_filter")]

from adlab.animation import save_gif
from adlab.simulation import CONTROL_DT
from longitudinal import DELAY, FRONT, REAR, ModelCar
from safety_filter import Limits, rss_barrier, rss_distance, safe_command

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
LIMITS, SHARP, GENTLE = Limits(), 50.0, 2.0
SPEEDS = [5.0, 10.0, 15.0, 20.0]
DELAYS = [0.0, DELAY, 0.2]  # Ignored, as measured, and with something to spare.
LEAD_SPEED, LEAD_BRAKE, ASSUMED = 15.0, 8.0, 0.2
OFFSETS = [-10.0, -5.0, 0.0, 5.0]  # Starting gap minus the RSS distance.
SIDE = 4.0  # The two cars use neighbouring lanes, so that a gap below zero can be measured instead of crashing.


def wall(car, v, delay, alpha):
    """Drive at a wall while only the filter brakes. Rows: time, gap, speed, command."""
    start = v**2 / 6.0 + 2.0 * v + 5.0
    car.start(v)
    rows = []
    for k in range(600):
        gap = start - car.s
        command = safe_command(0.0, rss_barrier(delay, LIMITS)(gap, car.v, 0.0), alpha, LIMITS)
        rows.append((k * CONTROL_DT, gap, car.v, command))
        if car.v < 0.02:
            break
        car.tick(command)
    return rows


def follow(pair, offset):
    """The car ahead brakes as hard as it can. Rows: time, gap, our speed, its speed, our command."""
    gap0 = rss_distance(LEAD_SPEED, LEAD_SPEED, ASSUMED, LIMITS) + offset
    pair.start(LEAD_SPEED, gap0)
    rows = []
    for k in range(200):
        gap, v, v_lead = pair.read()
        command = safe_command(0.0, rss_barrier(ASSUMED, LIMITS)(gap, v, v_lead), SHARP, LIMITS)
        rows.append((k * CONTROL_DT, gap, v, v_lead, command))
        if v < 0.02 and v_lead < 0.02:
            break
        pair.tick(command, -LEAD_BRAKE)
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


def everything(car, pair):
    rounded = lambda rows: np.round(np.array(rows, dtype=float), 4).tolist()
    return {"walls": {f"{v:g}_{i}_{a:g}": rounded(wall(car, v, d, a)) for a in (SHARP, GENTLE) for i, d in enumerate(DELAYS) for v in SPEEDS},
            "follows": {f"{o:g}": rounded(follow(pair, o)) for o in OFFSETS}}


def measure(port):
    from bridge import Vehicle, plane_world
    from longitudinal import RealCar

    class RealPair:
        def __init__(self, us, lead):
            self.us, self.lead = us, lead

        def start(self, v, gap):
            ahead = gap + FRONT + REAR
            self.us.car.place(-60.0, 0.0)
            self.lead.car.place(-60.0 + ahead, SIDE)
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

    with plane_world(port) as world:
        us, lead = Vehicle(world), Vehicle(world, origin=(100.0, 30.0))
        lead.origin = us.origin
        data = everything(RealCar(us), RealPair(RealCar(us), RealCar(lead)))
    (RESULTS / "data.json").write_text(json.dumps(data), encoding="utf-8")


def shortage(v):
    """Extra stopping distance because the brakes give less than LIMITS.brake at low speed, equation (2)."""
    pedals = ModelCar().pedals
    speeds = np.linspace(0.0, v, 400)
    strongest = np.minimum(-np.interp(speeds, pedals.speeds, pedals.accel[:, 0]), LIMITS.brake)
    return float(np.trapezoid(speeds * (1.0 / strongest - 1.0 / LIMITS.brake), speeds))


def smallest(rows):
    return min(r[1] for r in rows)


def report(real, model):
    lines = []
    for alpha in (SHARP, GENTLE):
        lines += [f"# 벽 앞에 섰을 때 남은 거리 [m] (alpha = {alpha:g}, 음수는 벽을 넘음)", "",
                  "| v [m/s] | " + ("식: 지연을 무시하면 | " if alpha == SHARP else "") + " | ".join(f"필터의 지연 {d:g}초, {who}" for d in DELAYS for who in ("예측", "CARLA")) + " |",
                  "| ---: " * (1 + (alpha == SHARP) + 2 * len(DELAYS)) + "|"]
        for v in SPEEDS:
            cells = [f"{smallest(d['walls'][f'{v:g}_{i}_{alpha:g}']):.2f}" for i in range(len(DELAYS)) for d in (model, real)]
            formula = [f"{-DELAY * v - shortage(v):.2f}"] if alpha == SHARP else []  # It assumes braking at the last moment.
            lines.append(f"| {v:g} | " + " | ".join(formula + cells) + " |")
        lines.append("")
    lines += [f"# 앞차의 급제동 ({LEAD_SPEED:g} m/s, 필터의 지연 {ASSUMED:g}초)", "",
              f"RSS 거리는 {rss_distance(LEAD_SPEED, LEAD_SPEED, ASSUMED, LIMITS):.1f} m다.", "",
              "| 처음 간격 - RSS 거리 [m] | 가장 좁은 간격, 예측 [m] | CARLA [m] | 앞차의 실제 최대 감속 [m/s²] |", "| ---: | ---: | ---: | ---: |"]
    for o in OFFSETS:
        rows = np.array(real["follows"][f"{o:g}"])
        strongest = -np.diff(rows[:, 3])[rows[1:, 3] > 1.0].min() / CONTROL_DT
        lines.append(f"| {o:g} | {smallest(model['follows'][f'{o:g}']):.2f} | {smallest(rows):.2f} | {strongest:.1f} |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    for i, (d, color) in enumerate(zip(DELAYS, (RED, ORANGE, BLUE))):
        for data, style in ((real, "-"), (model, "--")):
            rows = np.array(data["walls"][f"20_{i}_{SHARP:g}"])
            axes[0].plot(rows[:, 1], rows[:, 2], style, color=color, linewidth=2 if style == "-" else 1, label=f"filter assumes {d:g} s" if style == "-" else None)
        axes[1].plot(SPEEDS, [smallest(real["walls"][f"{v:g}_{i}_{SHARP:g}"]) for v in SPEEDS], "o", color=color, label=f"filter assumes {d:g} s")
        axes[1].plot(SPEEDS, [smallest(model["walls"][f"{v:g}_{i}_{SHARP:g}"]) for v in SPEEDS], "--", color=color, linewidth=1)
    axes[0].axvline(0.0, color="#111827", label="wall")
    axes[0].set(xlabel="gap to the wall [m]", ylabel="speed [m/s]", xlim=(12, -6), ylim=(0, 12), title="The last metres from 20 m/s (dashed: predicted)")
    axes[1].axhline(0.0, color="#111827", label="wall")
    axes[1].set(xlabel="speed [m/s]", ylabel="gap left after stopping [m]", title="Ignoring the delay drives through the wall")
    for o, color in zip(OFFSETS, (RED, ORANGE, BLUE, GREEN)):
        rows, guess = np.array(real["follows"][f"{o:g}"]), np.array(model["follows"][f"{o:g}"])
        axes[2].plot(rows[:, 0], rows[:, 1], color=color, label=f"RSS {o:+g} m")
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
    for ax, i, color in zip(axes, (0, 2), (RED, BLUE)):
        rows = np.array(real["walls"][f"20_{i}_{SHARP:g}"])
        ax.axhspan(-1.75, 1.75, color="#E5E7EB")
        ax.axvline(0.0, color="#111827", linewidth=4)
        ax.set(xlim=(-45, 8), ylim=(-2.2, 2.2), aspect="equal", yticks=[])
        artists.append((ax, rows, ax.add_patch(Rectangle((0, -0.95), FRONT + REAR, 1.9, color=color, alpha=0.6)), DELAYS[i]))
    first = min(np.flatnonzero(a[1][:, 1] < 45.0)[0] for a in artists)
    last = max(len(a[1]) for a in artists)

    def draw(k):
        for ax, rows, body, d in artists:
            j = min(k, len(rows) - 1)
            body.set_x(-rows[j, 1] - FRONT - REAR)
            ax.set_title(f"filter assumes a delay of {d:g} s: {rows[j, 2]:.1f} m/s, gap {rows[j, 1]:.1f} m", fontsize=10, loc="left")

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
