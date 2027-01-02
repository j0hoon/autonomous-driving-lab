"""Track a CARLA car from laser points. `--replot` redraws everything from results/data.npz without a server."""
import argparse
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "06_prediction" / "01_imm"), str(pathlib.Path(__file__).parent)]

from adlab.animation import Car, save_gif
from adlab.simulation import CONTROL_DT
from detector import HALF_LENGTH, HALF_WIDTH, fit_box, mean_of_points, rotation
from imm import IMM

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
DT, SPEED, RATE, QUIET, SWITCH = 2 * CONTROL_DT, 10.0, 0.4, 0.3, 0.02  # As in topic 06-01; DT is the filter step.
CENTRE, LASER = 1.415, 1.386  # From the rear axle to the centre of the car and to our laser.
# Starting places of our car and the other one, our speed, and the other car's yaw rate in every control step.
WARM, RECORD = 110, 70  # Steps of straight run-up, and the step from which we record.
SCENES = {
    "turn": ((75.0, 8.0), -35.0, 0.0, [0.0] * 60 + [RATE] * 80 + [0.0] * 30),
    "lane": ((-35.0, 0.0), -13.0, SPEED, [0.0] * 60 + [0.2] * 26 + [-0.2] * 26 + [0.0] * 60),
}
SCENE_NAMES = {"turn": "세워 둔 차에서 회전하는 차를 본다", "lane": "20 m 뒤에서 따라가며 차선 변경을 본다"}
INPUTS = {"mean": ("점들의 평균", 0.1, RED), "box": ("상자 맞춤", 0.1, BLUE), "noisy": ("참값 + 잡음 0.4 m (06장 조건)", 0.4, GRAY)}


def measure(port):
    from bridge import Vehicle, plane_world
    from sensors import Sensor, attached
    data = {}
    layout = [("x", "f4"), ("y", "f4"), ("z", "f4"), ("cos", "f4"), ("object", "u4"), ("tag", "u4")]
    with plane_world(port) as world:
        ours, other = Vehicle(world), Vehicle(world, origin=(140.0, 0.0))
        other.origin = ours.origin
        laser = Sensor(ours, "lidar.ray_cast_semantic", x=LASER, z=1.9, channels=64, range=90, rotation_frequency=round(1 / CONTROL_DT),
                       points_per_second=1_300_000, upper_fov=3, lower_fov=-20)
        with attached(laser):
            for scene, (start, other_x, our_speed, rates) in SCENES.items():
                other.place(other_x, 0.0)
                ours.place(*start)
                poses, points, counts = [], [], []
                for k in range(WARM + len(rates)):
                    rate = rates[k - WARM] if k >= WARM else 0.0
                    other.ask(2.0 * (SPEED - other.state().v), np.arctan(other.wheelbase * rate / SPEED))
                    if our_speed:
                        ours.ask(2.0 * (our_speed - ours.state().v), 0.0)
                    else:
                        ours.command(-1.0, 0.0)
                    ours.advance(other)
                    hits = np.frombuffer(laser.read().raw_data, dtype=layout)
                    if k < RECORD or k % 2:
                        continue
                    hits = hits[hits["object"] == other.actor.id]
                    a, b = ours.state(), other.state()
                    poses.append((a.x, a.y, a.yaw, b.x, b.y, b.yaw, b.v))
                    points.append(np.column_stack([hits["x"], -hits["y"]]))
                    counts.append(len(hits))
                data |= {f"{scene}_poses": np.array(poses, np.float32), f"{scene}_points": np.vstack(points), f"{scene}_counts": np.array(counts)}
    np.savez_compressed(RESULTS / "data.npz", **data)


def load(data, scene):
    """Per step: where the laser is, the points on the map, and the true centre, heading and velocity of the other car."""
    frames = []
    for pose, local in zip(data[f"{scene}_poses"].astype(float), np.split(data[f"{scene}_points"], np.cumsum(data[f"{scene}_counts"])[:-1])):
        turn = rotation(pose[2])
        laser = pose[:2] + turn @ [LASER, 0.0]
        along = np.array([np.cos(pose[5]), np.sin(pose[5])])
        frames.append((laser, laser + local @ turn.T, pose[3:5] + CENTRE * along, pose[5], pose[6] * along, pose[:3]))
    return frames


def track(frames, kind, seed=0):
    """IMM of topic 06-01 on one kind of position. Returns positions fed in, states, weights and forecasts after 1 and 2 s."""
    rng, noise = np.random.default_rng(seed), INPUTS[kind][1]
    one, seen, states, weights, far = None, [], [], [], []
    for laser, points, centre, *_ in frames:
        heading = None
        if one is not None:
            vx, vy = one.estimate()[0][2:]
            heading = np.arctan2(vy, vx) if np.hypot(vx, vy) > 2.0 else None
        if kind == "noisy":
            z = centre + noise * rng.normal(size=2)
        elif kind == "mean" or heading is None:
            z = mean_of_points(points)
        else:
            z = fit_box(points, laser, heading)
        if one is None:
            one = IMM(np.r_[z, 0.0, 0.0], np.diag([1.0, 1.0, 64.0, 64.0]), [0.0, RATE, -RATE], QUIET, DT, noise, SWITCH)
            state = one.estimate()[0]
        else:
            state, _ = one.step(z)
        seen.append(z)
        states.append(state)
        weights.append(one.weights.copy())
        far.append([one.forecast(h) for h in (1.0, 2.0)])
    return np.array(seen), np.array(states), np.array(weights), np.array(far)


def rms(gap):
    return np.sqrt(np.mean(np.sum(gap**2, axis=-1)))


def report(data):
    frames = {scene: load(data, scene) for scene in SCENES}
    truth = {s: np.array([np.r_[f[2], f[4]] for f in frames[s]]) for s in SCENES}
    t = {s: DT * np.arange(len(frames[s])) for s in SCENES}
    begin = round((WARM + 60 - RECORD) / 2)  # Filter step at which the other car starts to steer.

    lines = ["# 라이다로 본 위치의 쏠림 (차의 길이 방향, 폭 방향) [m]", "", "| 장면 | 방법 | 쏠림의 평균 | 쏠림의 범위 (길이 방향) | 오차 RMS |", "| --- | --- | --- | --- | ---: |"]
    bias = {}
    for s in SCENES:
        for name, method in (("점들의 평균", lambda f: mean_of_points(f[1])), ("상자 맞춤 (참 방향)", lambda f: fit_box(f[1], f[0], f[3]))):
            gap = np.array([rotation(f[3]).T @ (method(f) - f[2]) for f in frames[s]])
            bias[s, name] = gap
            lines.append(f"| {SCENE_NAMES[s]} | {name} | ({gap[:, 0].mean():.2f}, {gap[:, 1].mean():.2f}) | {gap[:, 0].min():.2f} ~ {gap[:, 0].max():.2f} | {rms(gap):.2f} |")

    lines += ["", "# 추적 (처음 1.5초 제외)", "",
              "| 장면 | 필터에 넣은 위치 | 위치 오차 RMS [m] | 속도 오차 RMS [m/s] | 1초 뒤 예측 오차 [m] | 2초 뒤 예측 오차 [m] |", "| --- | --- " + "| ---: " * 4 + "|"]
    tracks = {}
    for s in SCENES:
        for kind, (name, _, _) in INPUTS.items():
            runs = [track(frames[s], kind, seed) for seed in range(20 if kind == "noisy" else 1)]
            tracks[s, kind] = runs
            e = np.array([r[1] - truth[s] for r in runs])[:, 15:]
            ahead = [np.mean([np.linalg.norm(r[3][15:-10 * h, h - 1] - truth[s][15 + 10 * h:, :2], axis=1) for r in runs]) for h in (1, 2)]
            lines.append(f"| {SCENE_NAMES[s]} | {name} | {rms(e[..., :2]):.2f} | {rms(e[..., 2:]):.2f} | {ahead[0]:.2f} | {ahead[1]:.2f} |")

    lines += ["", "# 회전을 알아채는 시간", "", "| 필터에 넣은 위치 | 잡음 설정 [m] | 예측 [s] | 측정 [s] |", "| --- | ---: | ---: | ---: |"]
    for kind, (name, noise, _) in INPUTS.items():
        predicted = (40.0 * DT * 1.15 * noise**2 * np.log(2.0 / SWITCH) / (SPEED * RATE) ** 2) ** 0.2
        measured = np.mean([np.argmax(r[2][begin + 1:].argmax(axis=1) == 1) + 1 for r in tracks["turn", kind]]) * DT
        lines.append(f"| {name} | {noise:g} | {predicted:.2f} | {measured:.2f} |")
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for ax, s, title in zip(axes, SCENES, ("Parked beside a turning car", "Following at 20 m, lane change")):
        for (name, color, label) in (("점들의 평균", RED, "mean of the points"), ("상자 맞춤 (참 방향)", BLUE, "fitted box")):
            ax.plot(t[s], bias[s, name][:, 0], color=color, label=f"{label}, along the car")
            ax.plot(t[s], bias[s, name][:, 1], "--", color=color, linewidth=1, label=f"{label}, across")
        for edge in (-HALF_LENGTH, HALF_LENGTH):
            ax.axhline(edge, color=GRAY, linestyle=":", label="end of the car" if edge > 0 else None)
        ax.set(xlabel="time [s]", ylabel="offset from the true centre [m]", title=title)
    save(fig, "bias.png")

    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for kind, (_, _, color) in INPUTS.items():
        label = {"mean": "mean of the points", "box": "fitted box", "noisy": "truth + 0.4 m noise"}[kind]
        r = tracks["turn", kind][0]
        axes[0].plot(t["turn"], np.linalg.norm(r[1][:, :2] - truth["turn"][:, :2], axis=1), color=color, label=label)
        axes[1].plot(t["turn"], r[2][:, 1], color=color, label=label)
    axes[0].set(xlabel="time [s]", ylabel="position error [m]", ylim=(0, 2.6), title="Tracking a turning car")
    axes[1].set(xlabel="time [s]", ylabel="probability of a left turn", title="Noticing the turn")
    for ax in axes:
        ax.axvspan(begin * DT, begin * DT + 4.0, color=ORANGE, alpha=0.1, label="really turning")
    save(fig, "tracking.png")
    animation(frames["turn"], tracks["turn", "mean"][0], tracks["turn", "box"][0])


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def animation(frames, mean, box):
    """Laser points, both tracks, and the real car."""
    fig, ax = plt.subplots(figsize=(6.4, 5))
    road = np.array([f[2] for f in frames])
    ax.plot(*road.T, "--", color=GRAY, linewidth=1)
    me, real = Car(ax, GREEN), Car(ax, GRAY)
    dots = ax.plot([], [], ".", color=ORANGE, markersize=3, label="laser points")[0]
    marks = [ax.plot([], [], "o", color=c, label=label, zorder=8)[0] for c, label in ((RED, "track, mean of the points"), (BLUE, "track, fitted box"))]
    me.set(*frames[0][5])
    ax.set(xlim=(25, 85), ylim=(-6, 42), aspect="equal", xlabel="x [m]", ylabel="y [m]")
    ax.legend(loc="upper left", fontsize=8)

    def draw(k):
        _, points, centre, heading, _, _ = frames[k]
        real.set(*(centre - CENTRE * np.array([np.cos(heading), np.sin(heading)])), heading)
        dots.set_data(*points.T)
        for mark, one in zip(marks, (mean, box)):
            mark.set_data([one[1][k, 0]], [one[1][k, 1]])
        ax.set_title(f"error: mean {np.linalg.norm(mean[1][k, :2] - centre):.2f} m, box {np.linalg.norm(box[1][k, :2] - centre):.2f} m", fontsize=10)

    save_gif(fig, draw, range(32, 100), RESULTS / "animation.gif", fps=8)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        measure(args.port)
    report(np.load(RESULTS / "data.npz"))
