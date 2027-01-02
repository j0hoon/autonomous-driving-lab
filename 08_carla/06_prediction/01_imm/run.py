"""Track a CARLA car from laser points at a junction and on a highway. `--replot` redraws everything from results/data.npz without a server."""
import argparse
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(pathlib.Path(__file__).parent), str(ROOT / "08_carla"), str(ROOT / "06_prediction" / "01_imm"), str(ROOT / "02_control" / "02_pure_pursuit")]

from adlab.animation import Car, save_gif
from adlab.simulation import CONTROL_DT
from detector import HALF_LENGTH, HALF_WIDTH, fit_box, heading_of, mean_of_points, rotation
from imm import IMM, turning
from pure_pursuit import PurePursuit
from twin import Compensated

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
DT, RATE, SWITCH = 2 * CONTROL_DT, 0.4, 0.02  # Filter step, turn rate of the IMM's turning models, and chance per step to change.
QUIET = 2.0  # Acceleration no model knows [m/s^2]: 10 m/s times the 0.2 rad/s between a real turn and the nearest model.
CENTRE, LASER = 1.415, 1.386  # From the rear axle to the centre of the car and to our laser.
SPEEDS = {"turn": 7.0, "lane": 10.0}  # Of the other car.
WAIT = 176.0  # Where we stand on the downtown road, before the stop line of the junction.
WARM, CHANGE = 110, [0.0] * 60 + [0.2] * 26 + [-0.2] * 26 + [0.0] * 60  # Steps to get up to speed, then the yaw rate of the lane change.
SCENE_NAMES = {"turn": "교차로에서 기다리며 좌회전하는 차를 본다", "lane": "20 m 뒤에서 따라가며 차선 변경을 본다"}
INPUTS = {  # What the filter gets, its noise setting, and colour.
    "mean": ("점들의 평균", 0.1, RED), "self": ("상자 맞춤, 추적한 속도의 방향", 0.1, ORANGE), "box": ("상자 맞춤, 점의 모양에서 구한 방향", 0.1, BLUE),
    "noisy": ("참값 + 잡음 0.4 m (06장 조건)", 0.4, GRAY),
}
LABELS = {"mean": "mean of the points", "self": "box, heading from the track", "box": "box, heading from its shape", "noisy": "truth + 0.4 m noise"}


def record(data, scene, ours, other, drive, steps, first):
    """Write down poses and laser points from step `first` on. `drive(k)` gives the commands of both cars, which are removed afterwards."""
    from sensors import Sensor, attached
    layout = [("x", "f4"), ("y", "f4"), ("z", "f4"), ("cos", "f4"), ("object", "u4"), ("tag", "u4")]
    poses, points, counts = [], [], []
    try:
        laser = Sensor(ours, "lidar.ray_cast_semantic", x=LASER, z=1.9, channels=64, range=90, rotation_frequency=round(1 / CONTROL_DT),
                       points_per_second=1_300_000, upper_fov=3, lower_fov=-20)
        with attached(laser):
            for k in range(steps):
                drive(k)
                ours.advance(other)
                hits = np.frombuffer(laser.read().raw_data, dtype=layout)
                if k < first or k % 2:
                    continue
                hits = hits[hits["object"] == other.actor.id]
                if len(hits) < 10:  # Still behind a building.
                    if poses:
                        break
                    continue
                a, b = ours.state(), other.state()
                poses.append((a.x, a.y, a.yaw, b.x, b.y, b.yaw, b.v))
                points.append(np.column_stack([hits["x"], -hits["y"]]))
                counts.append(len(hits))
    finally:
        ours.actor.destroy()
        other.actor.destroy()
    data.update({f"{scene}_poses": np.array(poses, np.float32), f"{scene}_points": np.vstack(points), f"{scene}_counts": np.array(counts)})


def junction(data, world, scene, speed, steps):
    """We wait at the stop line while a car comes out of the street on our left and turns left."""
    import town
    from bridge import Vehicle
    frame, path = town.lane(world, town.DOWNTOWN)
    route = town.in_frame(frame, *town.lane(world, town.SIDE_STREET))
    data["road"] = np.array([path.x, path.y], np.float32)
    i = np.searchsorted(path.s, WAIT)
    here, there = (town.Frame(*frame.find_back(p.x[k], p.y[k]), frame.yaw + p.yaw[k], frame.z) for p, k in ((path, i), (route, 50)))
    ours, other = Vehicle(world, frame=here), Vehicle(world, frame=there)
    ours.frame = other.frame = frame
    steer = Compensated(PurePursuit(other.wheelbase, 4.0))

    def drive(k):
        state = other.state()
        other.ask(2.0 * (speed - state.v), steer(state, route)[1] if state.v > 1.0 else 0.0)
        ours.command(-1.0, 0.0)

    record(data, scene, ours, other, drive, steps, 60)


def measure(port):
    import town
    from bridge import Vehicle
    data = {}
    with town.town_world(port, town.DOWNTOWN.town) as world:
        junction(data, world, "turn", SPEEDS["turn"], 340)

    with town.town_world(port, town.STRAIGHT.town) as world:
        frame = town.lane(world, town.STRAIGHT)[0]
        ours, other = Vehicle(world, frame=frame, at=(-35.0, 0.0)), Vehicle(world, frame=frame, at=(-13.0, 0.0))

        def drive(k):
            rate = CHANGE[k - WARM] if k >= WARM else 0.0
            other.ask(2.0 * (SPEEDS["lane"] - other.state().v), np.arctan(other.wheelbase * rate / SPEEDS["lane"]))
            ours.ask(2.0 * (SPEEDS["lane"] - ours.state().v), 0.0)

        record(data, "lane", ours, other, drive, WARM + len(CHANGE), 70)
    np.savez_compressed(RESULTS / "data.npz", **data)


def load(data, scene):
    """Per step: where the laser is, the points on the map, and the true centre, heading and velocity of the other car."""
    frames, poses = [], data[f"{scene}_poses"].astype(float)
    rates = np.gradient(np.unwrap(poses[:, 5]), DT)
    for pose, rate, local in zip(poses, rates, np.split(data[f"{scene}_points"], np.cumsum(data[f"{scene}_counts"])[:-1])):
        turn = rotation(pose[2])
        laser = pose[:2] + turn @ [LASER, 0.0]
        along = np.array([np.cos(pose[5]), np.sin(pose[5])])
        frames.append((laser, laser + local @ turn.T, pose[3:5] + CENTRE * along, pose[5], pose[6] * along + CENTRE * rate * np.array([-along[1], along[0]]), pose[:3]))
    return frames


def track(frames, kind, seed=0, quiet=QUIET):
    """IMM of topic 06-01 on one kind of position. Returns positions fed in, states, weights, forecasts after 1 and 2 s, heading errors, NEES."""
    rng, noise = np.random.default_rng(seed), INPUTS[kind][1]
    one, heading, out = None, None, []
    for laser, points, centre, real, velocity, _ in frames:
        if one is not None and np.hypot(*one.estimate()[0][2:]) > 2.0:
            vx, vy = one.estimate()[0][2:]
            course = np.arctan2(vy, vx)
            if kind == "self":
                heading = course
            elif kind == "box":
                shape = heading_of(points, course if heading is None else heading)
                heading = shape if heading is None else (heading + shape) / 2.0
        if kind == "noisy":
            z = centre + noise * rng.normal(size=2)
        else:
            z = mean_of_points(points) if heading is None else fit_box(points, laser, heading)
        if one is None:
            one = IMM(np.r_[z, 0.0, 0.0], np.diag([1.0, 1.0, 64.0, 64.0]), [0.0, RATE, -RATE], quiet, DT, noise, SWITCH)
        else:
            one.step(z)
        state, P = one.estimate()
        gap = state - np.r_[centre, velocity]
        out.append((z, state, one.weights.copy(), [one.forecast(h) for h in (1.0, 2.0)],
                    np.nan if heading is None else np.angle(np.exp(1j * (heading - real))), gap @ np.linalg.solve(P, gap)))
    return [np.array(column) for column in zip(*out)]


def rms(gap):
    return np.sqrt(np.mean(np.sum(gap**2, axis=-1)))


def report(data):
    frames = {scene: load(data, scene) for scene in SPEEDS}
    truth = {s: np.array([np.r_[f[2], f[4]] for f in frames[s]]) for s in SPEEDS}
    t = {s: DT * np.arange(len(frames[s])) for s in SPEEDS}

    lines = ["# 라이다로 본 위치의 쏠림 (차의 길이 방향, 폭 방향) [m]", "", "| 장면 | 방법 | 쏠림의 평균 | 쏠림의 범위 (길이 방향) | 오차 RMS |", "| --- | --- | --- | --- | ---: |"]
    bias = {}
    for s in SPEEDS:
        for name, method in (("점들의 평균", lambda f: mean_of_points(f[1])), ("상자 맞춤 (참 방향)", lambda f: fit_box(f[1], f[0], f[3]))):
            gap = np.array([rotation(f[3]).T @ (method(f) - f[2]) for f in frames[s]])
            bias[s, name] = gap
            lines.append(f"| {SCENE_NAMES[s]} | {name} | ({gap[:, 0].mean():.2f}, {gap[:, 1].mean():.2f}) | {gap[:, 0].min():.2f} ~ {gap[:, 0].max():.2f} | {rms(gap):.2f} |")

    lines += ["", "# 추적 (처음 1.5초 제외)", "",
              "| 장면 | 필터에 넣은 위치 | 위치 오차 RMS [m] | 속도 오차 RMS [m/s] | 방향 오차 RMS [deg] | NEES (4가 정상) | 1초 뒤 예측 오차 [m] | 2초 뒤 | 2초 뒤, 직진한다고 보면 |", "| --- | --- " + "| ---: " * 7 + "|"]
    tracks = {}
    for s in SPEEDS:
        for kind, (name, _, _) in INPUTS.items():
            runs = [track(frames[s], kind, seed) for seed in range(20 if kind == "noisy" else 1)]
            tracks[s, kind] = runs
            e = np.array([r[1] - truth[s] for r in runs])[:, 15:]
            ahead = [np.mean([np.linalg.norm(r[3][15:-10 * h, h - 1] - truth[s][15 + 10 * h:, :2], axis=1) for r in runs]) for h in (1, 2)]
            straight = np.mean([np.linalg.norm((r[1][15:-20] @ turning(0.0, 2.0).T - truth[s][35:])[:, :2], axis=1) for r in runs])
            angle = np.rad2deg(np.sqrt(np.mean([r[4][15:] ** 2 for r in runs])))
            lines.append(f"| {SCENE_NAMES[s]} | {name} | {rms(e[..., :2]):.2f} | {rms(e[..., 2:]):.2f} | {'-' if np.isnan(angle) else f'{angle:.1f}'} | {np.mean([r[5][15:] for r in runs]):.1f} | "
                         f"{ahead[0]:.2f} | {ahead[1]:.2f} | {straight:.2f} |")
    old = track(frames["lane"], "self", quiet=0.3)
    far = np.linalg.norm(old[3][15:-20, 1] - truth["lane"][35:, :2], axis=1).mean()
    lines += ["", f"처음 설정(모르는 가속도 0.3 m/s², 추적한 속도의 방향)으로 차선 변경을 추적하면 속도 오차 {rms((old[1] - truth['lane'])[15:, 2:]):.2f} m/s, NEES {old[5][15:].mean():.1f}, 2초 뒤 {far:.2f} m다."]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for ax, s, title in zip(axes, SPEEDS, ("Waiting at a junction", "Following at 20 m, lane change")):
        for (name, color, label) in (("점들의 평균", RED, "mean of the points"), ("상자 맞춤 (참 방향)", BLUE, "fitted box")):
            ax.plot(t[s], bias[s, name][:, 0], color=color, label=f"{label}, along the car")
            ax.plot(t[s], bias[s, name][:, 1], "--", color=color, linewidth=1, label=f"{label}, across")
        for edge in (-HALF_LENGTH, HALF_LENGTH):
            ax.axhline(edge, color=GRAY, linestyle=":", label="end of the car" if edge > 0 else None)
        ax.set(xlabel="time [s]", ylabel="offset from the true centre [m]", title=title)
    save(fig, "bias.png")

    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for ax, s, title in zip(axes, SPEEDS, ("A car turning left at a junction", "Lane change seen from behind")):
        for kind, (_, _, color) in INPUTS.items():
            e = tracks[s, kind][0][1] - truth[s]
            ax.plot(t[s], np.linalg.norm(e[:, 2:], axis=1), color=color, label=LABELS[kind])
        ax.set(xlabel="time [s]", ylabel="velocity error [m/s]", ylim=(0, 3), title=title)
    save(fig, "tracking.png")
    animation(frames["turn"], tracks["turn", "mean"][0], tracks["turn", "box"][0], data["road"])


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def animation(frames, mean, box, street):
    """Laser points, both tracks, and the real car."""
    fig, ax = plt.subplots(figsize=(6.4, 5))
    road = np.array([f[2] for f in frames])
    ax.plot(*road.T, "--", color=GRAY, linewidth=1)
    ax.plot(*street, color="#E5E7EB", linewidth=22, zorder=0)
    me, real = Car(ax, GREEN), Car(ax, GRAY)
    dots = ax.plot([], [], ".", color=ORANGE, markersize=3, label="laser points")[0]
    marks = [ax.plot([], [], "o", color=c, label=label, zorder=8)[0] for c, label in ((RED, "track, mean of the points"), (BLUE, "track, fitted box"))]
    me.set(*frames[0][5])
    low, high = np.vstack([road, [frames[0][5][:2]]]).min(axis=0), np.vstack([road, [frames[0][5][:2]]]).max(axis=0)
    ax.set(xlim=(low[0] - 5, high[0] + 6), ylim=(low[1] - 4, high[1] + 4), aspect="equal", xlabel="x [m]", ylabel="y [m]")
    ax.legend(loc="upper left", fontsize=8)

    def draw(k):
        _, points, centre, heading, _, _ = frames[k]
        real.set(*(centre - CENTRE * np.array([np.cos(heading), np.sin(heading)])), heading)
        dots.set_data(*points.T)
        for mark, one in zip(marks, (mean, box)):
            mark.set_data([one[1][k, 0]], [one[1][k, 1]])
        ax.set_title(f"error: mean {np.linalg.norm(mean[1][k, :2] - centre):.2f} m, box {np.linalg.norm(box[1][k, :2] - centre):.2f} m", fontsize=10)

    save_gif(fig, draw, range(0, len(frames)), RESULTS / "animation.gif", fps=8)


if __name__ == "__main__":
    sys.modules["run"] = sys.modules["__main__"]  # turns.py imports from here, and the original topic has a run.py too.
    import turns
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", choices=("tracking", "city", "roundabout"), help="only these drives, without tables and figures")
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        if args.part in (None, "tracking"):
            measure(args.port)
        for part in ("city", "roundabout"):
            if args.part in (None, part):
                turns.measure(args.port, part)
    if not args.part:
        report(np.load(RESULTS / "data.npz"))
        with open(RESULTS / "tables.md", "a", encoding="utf-8") as file:
            file.write(turns.report())
