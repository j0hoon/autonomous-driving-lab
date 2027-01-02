"""Carry out the speed plans of topic 03-07 with a CARLA car. `--replot` needs only results/data.json, no server."""
import argparse
import json
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "03_planning" / "07_speed_planning")]

from adlab.animation import save_gif
from adlab.simulation import CONTROL_DT
from longitudinal import DELAY, FRONT, HALF_WIDTH, REAR, ModelCar
from speed_planner import ACCELS, HORIZON, KNOT, PASS, TIMES, Blocked, plan, roll_out

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
STEPS = [(10.0, -5.0), (20.0, -5.0), (10.0, -2.0), (10.0, 2.0), (20.0, -8.0)]  # (speed, requested acceleration)
STOP_SPEEDS, SECONDS = [6.0, 10.0, 14.0, 18.0], 7.5
MODES = {"open": "계획 그대로", "feedback": "되먹임", "replan": "0.5초마다 다시 계획"}
GAIN_S, GAIN_V = 1.0, 2.0
V, WANTED, REPLAN = 10.0, 12.0, 10  # The pedestrian scene; a new plan every 10 control steps.
CROSSING, WALK_SPEED, BODY = 35.0, 1.5, 0.35  # Distance ahead of our bumper, and the pedestrian.
ENTERS = [2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 5.0]  # Seconds until the pedestrian reaches our width.
MARGINS = [(0.0, 0.0), (1.0, 0.5)]  # Spare metres, and spare seconds after the pedestrian has left.
WALKER_LATE = 0.6  # Metres a CARLA pedestrian falls behind while starting to walk; we let it start that much closer.


class Plan:
    """A speed plan that started at time `t0` and place `s0`."""

    def __init__(self, accels, v, t0=0.0, s0=0.0):
        self.accels, self.t0, self.s0 = accels, t0, s0
        self.s, self.v = roll_out(accels, v)

    def at(self, t):
        """Planned distance, speed and acceleration."""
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
    """Stop before a place that stays blocked. Rows: time, our distance, speed, planned distance and speed."""
    line = v**2 / 8.0 + 4.0
    car.start(v)
    current, rows = Plan(plan([Blocked(2.0, HORIZON, line, line + 10.0)], v, v)[0], v), []
    for k in range(round(SECONDS / CONTROL_DT)):
        t = k * CONTROL_DT
        if mode == "replan" and k and k % REPLAN == 0:
            left = line - car.s
            found = plan([Blocked(max(2.0 - t, 0.0), HORIZON, left, left + 10.0)], min(car.v, 17.9), v, accel_start=current.at(t)[2]) if left > 0.0 else None
            accels = found[0] if found else np.full(len(TIMES) - 1, ACCELS[0])
            current = Plan(accels, car.v, t, car.s)
        s, speed, accel = current.at(t)
        if mode == "feedback":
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


def cross(car, walker, enters, margin, feedback):
    """Meet a pedestrian whose future we know exactly. Returns the smallest body gap, whether we went first, and the rows."""
    car.start(V)
    walker.start(enters)
    leaves = enters + 2.0 * (HALF_WIDTH + BODY) / WALK_SPEED
    metres, seconds = margin
    leaves += seconds
    low, high = CROSSING - BODY - metres, CROSSING + BODY + FRONT + REAR + metres
    accel, rows, current = 0.0, [], None
    for k in range(round(9.0 / CONTROL_DT)):
        t = k * CONTROL_DT
        if k == 0 or feedback and k % REPLAN == 0:
            there = [Blocked(max(enters - t, 0.0), leaves - t, low - car.s, high - car.s)] if t < leaves and car.s < high else []
            found = plan(there, min(car.v, 17.9), WANTED, accel_start=accel)
            if found:
                current = Plan(found[0], car.v, t, car.s)
                first = bool(there) and found[1][0] == PASS if k == 0 else first
        s, speed, accel = current.at(t)
        ask = accel + (GAIN_S * (s - car.s) + GAIN_V * (speed - car.v) if feedback else 0.0)
        along = max(CROSSING - car.s, car.s - CROSSING - FRONT - REAR, 0.0)
        gap = np.hypot(along, max(abs(walker.y) - HALF_WIDTH, 0.0)) - BODY
        rows.append((t, car.s, car.v, walker.y, max(gap, 0.0)))
        walker.advance()
        car.tick(ask)
    walker.finish()
    return rows, first


def measure(port):
    import carla
    from bridge import Vehicle, plane_world
    from longitudinal import RealCar

    class RealWalker(Walker):
        def __init__(self, car):
            self.car, self.actor = car, None

        def start(self, enters):
            super().start(enters)
            own = self.car.car
            self.x = own.origin[0] + self.car.zero + FRONT + CROSSING
            blueprint = own.world.get_blueprint_library().find("walker.pedestrian.0015")
            self.actor = own.world.spawn_actor(blueprint, carla.Transform(carla.Location(self.x, -self.y - WALKER_LATE, 1.0), carla.Rotation(yaw=-90.0)))
            self.actor.apply_control(carla.WalkerControl(carla.Vector3D(0.0, -1.0, 0.0), WALK_SPEED))

        def advance(self):
            self.y = -self.actor.get_location().y - self.car.car.origin[1]  # Where it was one step ago, like our own s.

        def finish(self):
            self.actor.destroy()

    with plane_world(port) as world:
        car = RealCar(Vehicle(world))
        data = everything(car, RealWalker(car))
    (RESULTS / "data.json").write_text(json.dumps(data), encoding="utf-8")


def everything(car, walker):
    rounded = lambda rows: np.round(np.array(rows, dtype=float), 4).tolist()
    return {"steps": [rounded(step_response(car, *one)) for one in STEPS],
            "stops": {f"{mode}_{v:g}": rounded(stop(car, v, mode)[0]) for mode in MODES for v in STOP_SPEEDS},
            "crossings": {f"{e:g}_{m[0]:g}_{int(f)}": [rounded(rows), bool(first)] for f in (False, True) for m in MARGINS for e in ENTERS
                          for rows, first in [cross(car, walker, e, m, f)]}}


def report(real, model):
    lines = ["# 요구한 가속도가 나오기까지", "", "| 속도 [m/s] | 요구 [m/s²] | 자리 잡은 값 [m/s²] | 지연 [s] |", "| ---: | ---: | ---: | ---: |"]
    delays = []
    for (v, ask), got in zip(STEPS, real["steps"]):
        got = np.array(got)
        final = got[10:16].mean()
        delays.append(CONTROL_DT * np.sum(1.0 - got[:10] / final))
        lines.append(f"| {v:g} | {ask:g} | {final:.2f} | {delays[-1]:.3f} |")
    lines += ["", f"평균 지연 {np.mean(delays):.3f}초. 모델에는 {DELAY:g}초를 쓴다."]

    lines += ["", "# 정지선을 넘은 거리 [m] (7.5초까지, 음수는 못 미침)", "",
              "| v [m/s] | 식: 지연 × 속도 | " + " | ".join(f"{name}, {who}" for name in MODES.values() for who in ("예측", "CARLA")) + " |",
              "| ---: " * (2 + 2 * len(MODES)) + "|"]
    for v in STOP_SPEEDS:
        line, cells = v**2 / 8.0 + 4.0, []
        for mode in MODES:
            cells += [f"{np.array(d['stops'][f'{mode}_{v:g}'])[:, 1].max() - line:.2f}" for d in (model, real)]
        lines.append(f"| {v:g} | {DELAY * v:.2f} | " + " | ".join(cells) + " |")

    lines += ["", "# 보행자 앞에서 (10 m/s, 보행자까지 35 m, 여유는 1 m와 0.5초)", "",
              "| 보행자가 들어오는 시각 [s] | 계획의 선택 | 눈 감고, 여유 없음 | 눈 감고, 여유 있음 | 되먹임, 여유 없음 | 되먹임, 여유 있음 |", "| ---: | --- " + "| ---: " * 4 + "|"]
    for e in ENTERS:
        cells, names = [], []
        for f in (0, 1):
            for m in MARGINS:
                rows, first = real["crossings"][f"{e:g}_{m[0]:g}_{f}"]
                gap = min(r[4] for r in rows)
                names.append("먼저" if first else "양보")
                cells.append(f"{gap:.2f}" if gap > 0.0 else "**부딪힘**")
        lines.append(f"| {e:g} | {' / '.join(dict.fromkeys(names))} | " + " | ".join(cells) + " |")
    lines += ["", "값은 CARLA에서 차체와 보행자의 가장 가까운 간격 [m]이다. 측정 모델이 예측한 충돌 횟수와 CARLA의 충돌 횟수:", "",
              "| 방법 | 예측 | CARLA |", "| --- | ---: | ---: |"]
    for f, name in ((0, "눈 감고"), (1, "되먹임")):
        for m in MARGINS:
            counts = [sum(min(r[4] for r in d["crossings"][f"{e:g}_{m[0]:g}_{f}"][0]) <= 0.0 for e in ENTERS) for d in (model, real)]
            lines.append(f"| {name}, 여유 {'있음' if m[0] else '없음'} | {counts[0]} / {len(ENTERS)} | {counts[1]} / {len(ENTERS)} |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    t = CONTROL_DT * (np.arange(24) + 0.5)
    for i, color in ((1, BLUE), (3, GREEN)):
        axes[0].plot(t, real["steps"][i], "o", color=color, markersize=4, label=f"asked {STEPS[i][1]:g} at {STEPS[i][0]:g} m/s")
        axes[0].plot(t, model["steps"][i], color=color)
        axes[0].axhline(STEPS[i][1], color=ORANGE, linestyle="--", linewidth=1)
    axes[0].set(xlabel="time after the request [s]", ylabel="acceleration [m/s²]", title="CARLA (dots) and the model (lines)")
    for mode, color in (("open", RED), ("replan", GREEN), ("feedback", BLUE)):
        rows, guess = np.array(real["stops"][f"{mode}_10"]), np.array(model["stops"][f"{mode}_10"])
        planned = np.array(real["stops"]["open_10"])
        label = {"open": "plan, blindly", "replan": "new plan every 0.5 s", "feedback": "plan with feedback"}[mode]
        axes[1].plot(rows[:, 0], rows[:, 1] - planned[:, 3], color=color, label=label)
        axes[1].plot(guess[:, 0], guess[:, 1] - planned[:, 3], "--", color=color, linewidth=1)
        axes[2].plot(rows[:, 0], rows[:, 2], color=color, label=label)
    axes[1].axhline(DELAY * 10.0, color=GRAY, linestyle=":", label="delay x speed")
    axes[1].set(xlabel="time [s]", ylabel="ahead of the first plan [m]", title="Stopping from 10 m/s (dashed: predicted)")
    axes[2].set(xlabel="time [s]", ylabel="speed [m/s]", title="Without feedback the car never quite stops")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "stopping.png", dpi=150)
    plt.close(fig)
    animation(real)


def animation(real):
    """The same pedestrian with and without feedback."""
    from matplotlib.patches import Rectangle
    e = max(ENTERS[:4], key=lambda e: min(r[4] for r in real["crossings"][f"{e:g}_1_1"][0]) - min(r[4] for r in real["crossings"][f"{e:g}_1_0"][0]))
    fig, axes = plt.subplots(2, 1, figsize=(8, 3.6))
    artists = []
    for ax, f, title, color in ((axes[0], 0, "plan, blindly", RED), (axes[1], 1, "plan with feedback", BLUE)):
        ax.axhspan(-1.75, 1.75, color="#E5E7EB")
        ax.axvline(CROSSING, color=GRAY, linestyle=":", linewidth=1)
        ax.set(xlim=(-6, 52), ylim=(-6, 6), aspect="equal", yticks=[])
        body = ax.add_patch(Rectangle((0, -HALF_WIDTH), FRONT + REAR, 2 * HALF_WIDTH, color=color, alpha=0.6))
        walker = ax.add_patch(plt.Circle((CROSSING, 0), BODY * 1.6, color=ORANGE, zorder=5))
        artists.append((ax, np.array(real["crossings"][f"{e:g}_1_{f}"][0]), body, walker, title))

    def draw(k):
        for ax, rows, body, walker, title in artists:
            hit = np.flatnonzero(rows[:, 4] <= 0.0)
            i = min(k, hit[0]) if len(hit) else k
            body.set_x(rows[i, 1] - FRONT - REAR)
            walker.set_center((CROSSING, rows[i, 3]))
            ax.set_title(f"{title}: {rows[i, 2]:.1f} m/s" + (", HIT" if len(hit) and k >= hit[0] else ""), fontsize=10, loc="left")

    save_gif(fig, draw, range(0, 150, 2), RESULTS / "animation.gif")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        measure(args.port)
    report(json.loads((RESULTS / "data.json").read_text(encoding="utf-8")), everything(ModelCar(), Walker()))
