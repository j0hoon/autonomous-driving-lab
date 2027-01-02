"""How soon the IMM notices a turn, and how far ahead its forecast holds: more left turns at the junction, and following a car into a roundabout."""
import matplotlib.pyplot as plt
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.ndimage import gaussian_filter1d

from adlab.path import Path
from detector import fit_box, heading_of
from imm import H, IMM, process_noise, turning
from run import BLUE, DT, GRAY, ORANGE, QUIET, RATE, RED, RESULTS, SWITCH, Compensated, PurePursuit, junction, load, record

JUNCTION_SPEEDS = (5.0, 9.0)  # The 7 m/s turn is in data.npz.
ENTRIES = {"south": (9.0, 70.0), "north": (-9.0, -60.0)}  # Roads into the roundabout of Town03, in CARLA's coordinates.
ROUND_SPEEDS, BEHIND = (7.0, 8.5), 16.0  # Speed of both cars [m/s], and how far behind we follow [m].
CALM, NERVOUS, COARSE = 0.3, 4.0, 0.4  # Noise settings of topic 06-01: accelerations [m/s^2] and position [m].
SEEDS = range(40)
SCENES = {"turn5": "교차로 좌회전, 5 m/s", "turn": "교차로 좌회전, 7 m/s", "turn9": "교차로 좌회전, 9 m/s",
          "south7": "원형 교차로, 남쪽에서 7 m/s", "south8.5": "원형 교차로, 남쪽에서 8.5 m/s", "north7": "원형 교차로, 북쪽에서 7 m/s", "north8.5": "원형 교차로, 북쪽에서 8.5 m/s"}


def round_path(world, x, y, length=230.0, step=0.5):
    """Into the roundabout and around it: at every fork the way farthest to the left."""
    import carla
    from bridge import Frame
    turn = lambda p, yaw: (p.transform.rotation.yaw - yaw + 180.0) % 360.0 - 180.0
    points = [world.get_map().get_waypoint(carla.Location(x, y, 0.0))]
    while len(points) * step < length:
        ways, yaw = points[-1].next(step), points[-1].transform.rotation.yaw
        points.append(ways[0] if len(ways) == 1 else min(ways, key=lambda p: turn(p.next_until_lane_end(step)[-1], yaw)))
    start = points[0].transform
    frame = Frame(start.location.x, -start.location.y, -np.deg2rad(start.rotation.yaw), start.location.z)
    path = Path.from_xy(*np.array([frame.find(p.transform.location.x, p.transform.location.y) for p in points]).T)
    yaw = gaussian_filter1d(path.yaw, 10.0)
    return frame, Path(path.x, path.y, yaw, gaussian_filter1d(np.gradient(yaw, path.s), 10.0), path.s)


def measure(port, part):
    import town
    from bridge import Vehicle
    data = {}
    if part == "city":
        with town.town_world(port, town.DOWNTOWN.town) as world:
            for speed in JUNCTION_SPEEDS:
                junction(data, world, f"turn{speed:g}", speed, round(2400 / speed))
    else:
        with town.town_world(port, "Town03_Opt") as world:
            for name, place in ENTRIES.items():
                frame, path = round_path(world, *place)
                for speed in ROUND_SPEEDS:
                    ours, other = Vehicle(world, frame=frame, at=(3.0, 0.0)), Vehicle(world, frame=frame, at=(3.0 + BEHIND, 0.0))
                    steer = Compensated(PurePursuit(other.wheelbase, 4.0))

                    def drive(k):
                        for car in (ours, other):
                            state = car.state()
                            car.ask(min(2.0 * (speed - state.v), 3.0), steer(state, path)[1] if state.v > 1.0 else 0.0)

                    record(data, f"{name}{speed:g}", ours, other, drive, round(150.0 / speed / 0.05), 60)
                    data[f"{name}_path"] = np.array([path.x, path.y], np.float32)
    np.savez_compressed(RESULTS / f"{part}.npz", **data)


def watch(frames, rates, accel, noise, seed=None):
    """One filter over a scene, fed with fitted boxes, or with the truth and noise when there is a seed. Returns weights, estimates and forecasts for 1, 2 and 3 s."""
    rng, one, heading, out = np.random.default_rng(seed), None, None, []
    for laser, points, centre, _, _, _ in frames:
        if seed is not None:
            z = centre + noise * rng.normal(size=2)
        else:
            if one is not None and np.hypot(*one.estimate()[0][2:]) > 2.0:
                vx, vy = one.estimate()[0][2:]
                shape = heading_of(points, np.arctan2(vy, vx) if heading is None else heading)
                heading = shape if heading is None else (heading + shape) / 2.0
            z = points.mean(axis=0) if heading is None else fit_box(points, laser, heading)
        if one is None:
            one = IMM(np.r_[z, 0.0, 0.0], np.diag([1.0, 1.0, 64.0, 64.0]), rates, accel, DT, noise, SWITCH if len(rates) > 1 else 0.0)
        else:
            one.step(z)
        out.append((one.weights.copy(), one.estimate()[0], np.array([one.forecast(h) for h in (1.0, 2.0, 3.0)])))
    return [np.array(x) for x in zip(*out)]


def turning_rate(frames):
    yaw = np.unwrap([f[3] for f in frames])
    return gaussian_filter1d(np.gradient(yaw, DT), 1.5)


def onset(rate):
    """First moment of the long left turn at which the car turns with half of its final rate; from there on the turning model is the better one."""
    top = np.median(rate[rate > 0.6 * rate.max()])
    fast = rate > top / 2.0
    starts = np.flatnonzero(fast[1:] & ~fast[:-1]) + 1
    best = max(starts, key=lambda i: np.argmin(np.r_[fast[i:], False]))  # The longest stretch.
    return best, top


def innovation(accel, noise):
    """Variance per axis of the surprise of a straight-line filter that has settled."""
    F, Q = turning(0.0, DT), process_noise(accel, DT)
    P = solve_discrete_are(F.T, H.T, Q, noise**2 * np.eye(2))
    return P[0, 0] + noise**2


def predicted(accel, noise, sideways):
    """Equation (6) of topic 06-01."""
    return (40.0 * DT * innovation(accel, noise) * np.log(2.0 / SWITCH) / sideways**2) ** 0.2


def noticed(weights, start):
    """Seconds from the onset until the left model is the most likely one and stays so for 0.3 s. Negative if it was already."""
    left = weights.argmax(axis=1) == 1
    for k in range(max(start - 15, 0), len(left) - 3):
        if left[k:k + 3].all():
            return (k - start) * DT
    return np.nan


def misses(far, truth, part):
    """Mean error of the forecasts for 1, 2 and 3 s made in the given steps, as far as the record reaches."""
    return [np.mean([np.linalg.norm(far[k, h - 1] - truth[k + round(h / DT)]) for k in part if k + round(h / DT) < len(truth)]) for h in (1, 2, 3)]


def report():
    data = {}
    for file in ("data", "city", "roundabout"):
        with np.load(RESULTS / f"{file}.npz") as part:
            data.update({key: part[key] for key in part})
    frames = {scene: load(data, scene) for scene in (*SCENES, "lane")}
    left = [0.0, RATE, -RATE]
    lines = ["", "# 회전을 알아채는 시간 (회전 속도가 절반에 이른 순간부터, 초)", "",
             "| 장면 | 회전 속도 [rad/s] | 횡가속도 [m/s²] | 06장의 센서: 식 (6) | 06장의 센서, 평균 ± 표준편차 | 라이다 상자: 식 (6) | 라이다 상자 | 회전 속도가 0.2를 넘을 때 | 알아챘을 때까지 돈 각도 [deg] |", "| --- " + "| ---: " * 8 + "|"]
    shown = {}
    for scene, name in SCENES.items():
        rate = turning_rate(frames[scene])
        start, top = onset(rate)
        speed = np.hypot(*frames[scene][start][4])
        weights, _, far = watch(frames[scene], left, QUIET, 0.1)
        coarse = [noticed(watch(frames[scene], left, CALM, COARSE, seed)[0], start) for seed in SEEDS]
        late = noticed(weights, start)
        yaw = np.unwrap([f[3] for f in frames[scene]])
        first = start - np.argmax(rate[start::-1] < 0.05)
        seen = np.clip(start + round(late / DT), 0, len(yaw) - 1)
        shown[scene] = rate, weights, start
        lines.append(f"| {name} | {top:.2f} | {speed * top:.1f} | {predicted(CALM, COARSE, speed * top):.2f} | {np.nanmean(coarse):.2f} ± {np.nanstd(coarse):.2f} | "
                     f"{predicted(QUIET, 0.1, speed * top):.2f} | {late:.2f} | {(np.argmax(rate[start:] > RATE / 2.0)) * DT:.1f} | {np.rad2deg(yaw[seen] - yaw[first]):.0f} |")

    lines += ["", "# 몇 초 뒤를 맞힐 수 있는가 (예측의 평균 오차 [m])", "", "| 장면 | 필터 | 원래 실험: 1초 / 2초 / 3초 | 06장의 센서 | 라이다 상자 |", "| --- | --- | --- | --- | --- |"]
    filters = (("직진 모델, 작은 잡음", [0.0], CALM), ("직진 모델, 큰 잡음", [0.0], NERVOUS), ("IMM", left, None))
    original = {"round": ("11.79 / 22.75 / 36.32", "3.94 / 11.29 / 22.02", "0.52 / 1.31 / 2.47"), "lane": ("2.28 / 2.38 / 2.13", "1.16 / 1.79 / 2.74", "2.11 / 5.73 / 11.12")}
    show = lambda rows: " / ".join(f"{x:.2f}" for x in np.mean(rows, axis=0))
    for kind, name, scenes in (("round", "계속 도는 차 (원형 교차로 네 번)", [s for s in SCENES if s[0] in "sn"]), ("lane", "차선을 바꾸는 차", ["lane"])):
        for (label, rates, accel), old in zip(filters, original[kind]):
            coarse, fine = [], []
            for scene in scenes:
                truth = np.array([f[2] for f in frames[scene]])
                if kind == "lane":
                    start = np.argmax(turning_rate(frames[scene]) > 0.1)
                    part = np.arange(start + 6, start + 14)  # In the first swing of the change, as in topic 06-01.
                else:
                    start = onset(turning_rate(frames[scene]))[0]
                    part = np.arange(start + 15, start + 45)  # 1.5 to 4.5 s into the turn.
                coarse += [misses(watch(frames[scene], rates, CALM if accel is None else accel, COARSE, seed)[2], truth, part) for seed in list(SEEDS)[:20]]
                fine.append(misses(watch(frames[scene], rates, QUIET if accel is None else accel, 0.1)[2], truth, part))
            lines.append(f"| {name} | {label} | {old} | {show(coarse)} | {show(fine)} |")
    figure(shown)
    return "\n".join(lines) + "\n"


def figure(shown):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for ax, scene, title in zip(axes, ("turn", "south8.5"), ("A car turns left at the junction, 7 m/s", "Following a car into the roundabout, 8.5 m/s")):
        rate, weights, start = shown[scene]
        t = DT * (np.arange(len(rate)) - start)
        for j, (label, color) in enumerate((("straight", GRAY), ("left turn", BLUE), ("right turn", ORANGE))):
            ax.plot(t, weights[:, j], color=color, label=f"probability: {label}")
        ax.plot(t, rate, "--", color=RED, label="true turn rate [rad/s]")
        ax.axvline(0.0, color="#111827", linewidth=0.8)
        ax.set(xlabel="time after the turn has begun [s]", xlim=(-5, 8), ylim=(-0.5, 1.05), title=title)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / "turns.png", dpi=130)
    plt.close(fig)
