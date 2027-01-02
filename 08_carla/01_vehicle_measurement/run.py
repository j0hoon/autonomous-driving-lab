"""Measure the CARLA car. `--replot` redraws everything from results/data.npz without a server."""
import argparse
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parents[1]))

from adlab.animation import Car, save_gif
from adlab.simulation import CONTROL_DT
from twin import GRAVITY, PEDAL_MAP, Twin, TwinParams

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
PARAMS = TwinParams()
SPEEDS = [5.0, 10.0, 15.0, 20.0, 25.0]
LATERAL_ACCEL = 3.0
GRIP_ANGLES = [2.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0]
WEAVE = [25.0] * 8 + [0.0] * 6 + [-20.0] * 8 + [20.0] * 8
PEDALS = [-1.0, -0.7, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
PEDAL_SPEEDS = np.arange(0.0, 21.0, 2.0)


def hold(car, v):
    return float(np.clip(0.5 + 0.5 * (v - car.state().v), -1.0, 1.0))


def turn(car, v, steer, seconds=2.5):
    """Settle at speed v, then step the steering. Columns: x, y, yaw, v, yaw rate, wheel angle, body-point vy."""
    car.place(-90.0)
    for _ in range(220):
        car.press(hold(car, v), 0.0)
    rows = []
    for _ in range(round(seconds / CONTROL_DT) + 1):
        s, u = car.state(), car.actor.get_velocity()
        rows.append((s.x, s.y, s.yaw, s.v, car.yaw_rate(), car.wheel_angle(),
                     -np.sin(s.yaw) * u.x - np.cos(s.yaw) * u.y))
        car.press(hold(car, v), steer)
    return np.array(rows)


def weave(car):
    """Wheel angle while the steering command jumps at 10 m/s."""
    car.place(-90.0)
    for _ in range(100):
        car.press(hold(car, 10.0), 0.0)
    angles = [car.wheel_angle()]
    for command in WEAVE:
        car.press(hold(car, 10.0), np.deg2rad(command))
        angles.append(car.wheel_angle())
    return angles


def pedal_runs(car, pedal):
    """Speed histories with a fixed pedal, from standstill and from 21 m/s."""
    runs = []
    for first in (0.0, 21.0):
        car.place(-90.0)
        while car.state().v < first:
            car.press(1.0, 0.0)
        speeds = []
        for _ in range(140):
            car.press(pedal, 0.0)
            speeds.append(car.state().v)
        runs.append(speeds)
    return np.array(runs)


def measure(port):
    from bridge import Vehicle, plane_world
    with plane_world(port) as world:
        car = Vehicle(world)
        data = {"geometry": [car.wheelbase, car.track, car.rear_offset, car.physics.mass],
                "pedals": [pedal_runs(car, p) for p in PEDALS],
                "turns": [turn(car, v, np.arctan(LATERAL_ACCEL * car.wheelbase / v**2)) for v in SPEEDS],
                "grip": [turn(car, 10.0, np.deg2rad(a)) for a in GRIP_ANGLES],
                "weave": weave(car)}
    np.savez_compressed(RESULTS / "data.npz", **{k: np.array(v, dtype=np.float32) for k, v in data.items()})


def steady(run):
    """Settled speed, yaw rate, wheel angle, rear slip and distance from rear axle to the velocity point."""
    tail = run[-12:]
    step, yaw = np.diff(tail[:, :2], axis=0) / CONTROL_DT, (tail[1:, 2] + tail[:-1, 2]) / 2.0
    rear_vy = np.mean(-np.sin(yaw) * step[:, 0] + np.cos(yaw) * step[:, 1])
    v, rate, wheel, body_vy = tail[:, 3:].mean(axis=0)
    return v, rate, wheel, rear_vy / v, (body_vy - rear_vy) / rate


def yaw_lag(run):
    """Time constant of the yaw rate, from the slope of the remaining error."""
    final = np.tan(run[-1, 5])
    left = 1.0 - PARAMS.wheelbase * run[1:9, 4] / run[1:9, 3] / final
    t, good = CONTROL_DT * np.arange(1, 9), left > 0.02
    return -1.0 / np.polyfit(t[good], np.log(left[good]), 1)[0]


def write_pedal_map(pedals):
    """Acceleration at each speed; the first 0.6 s are dropped because the pedal itself has a delay."""
    table = np.full((len(PEDAL_SPEEDS), len(PEDALS)), np.nan)
    for column, runs in enumerate(pedals):
        v, a = [], []
        for speeds in runs:
            keep = slice(12, None)
            v.append(((speeds[1:] + speeds[:-1]) / 2.0)[keep])
            a.append((np.diff(speeds) / CONTROL_DT)[keep])
        v, a = np.concatenate(v), np.concatenate(a)
        for row, speed in enumerate(PEDAL_SPEEDS):
            near = (np.abs(v - speed) < 1.0) & (v > 0.2)
            if near.sum() >= 2:
                table[row, column] = a[near].mean()
        known = ~np.isnan(table[:, column])
        table[:, column] = np.interp(PEDAL_SPEEDS, PEDAL_SPEEDS[known], table[known, column])
    table = np.maximum.accumulate(table, axis=1)
    grid = np.block([[np.zeros((1, 1)), np.array([PEDALS])], [PEDAL_SPEEDS[:, None], table]])
    np.savetxt(PEDAL_MAP, grid, delimiter=",", fmt="%.3f")
    return table


def twin_turn(v, steer, seconds=2.5):
    car, rows = Twin(), []
    car.start(0.0, v)
    for _ in range(round(seconds / CONTROL_DT) + 1):
        rows.append((car.x, car.y, car.yaw, car.v, car.yaw_rate, car.wheel))
        car.tick(0.0, steer)
    return np.array(rows)


def save(fig, name):
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


def report(data):
    lines = ["# 차량 치수", "", "| 축거 [m] | 좌우 바퀴 간격 [m] | 기준점에서 뒷바퀴 축 [m] | 질량 [kg] |",
             "| ---: | ---: | ---: | ---: |", "| " + " | ".join(f"{g:.3f}" for g in data["geometry"]) + " |"]

    lines += ["", "# 선회 (횡가속도 약 3 m/s²)", "",
              "| v [m/s] | 요 각속도 / 운동학 모델 | 뒷바퀴 미끄럼각 예측 [deg] | 측정 [deg] "
              "| 요 지연 v/(c g) [s] | 측정 [s] | 비 | 뒷바퀴 축에서 무게중심 [m] |",
              "| ---: " * 8 + "|"]
    lags = []
    for run in data["turns"]:
        v, rate, wheel, slip, arm = steady(run)
        lag, theory = yaw_lag(run), v / (PARAMS.grip_slope * GRAVITY)
        lags.append((v, lag))
        lines.append(f"| {v:.1f} | {PARAMS.wheelbase * rate / v / np.tan(wheel):.4f} "
                     f"| {np.rad2deg(-PARAMS.slip(rate / v, v)):.2f} | {np.rad2deg(slip):.2f} "
                     f"| {theory:.3f} | {lag:.3f} | {lag / theory:.2f} | {arm:.2f} |")

    lines += ["", "# 조향을 키울 때 (명령 직전 10 m/s)", "",
              "| 조향 명령 [deg] | 실제 바퀴각 [deg] | 조향 속도 최대 [deg/s] | 속도 [m/s] | 횡가속도 [m/s²] | 요 각속도 / 운동학 모델 |",
              "| ---: " * 6 + "|"]
    for angle, run in zip(GRIP_ANGLES, data["grip"]):
        v, rate, wheel, _, _ = steady(run)
        lines.append(f"| {angle:g} | {np.rad2deg(wheel):.2f} "
                     f"| {np.rad2deg(np.abs(np.diff(run[:, 5])).max()) / CONTROL_DT:.0f} | {v:.2f} | {v * rate:.1f} "
                     f"| {PARAMS.wheelbase * rate / v / np.tan(wheel):.3f} |")

    moves, before = np.rad2deg(np.diff(data["weave"])) / CONTROL_DT, data["weave"][:-1]
    returning = moves * before < 0.0
    lines += ["", "# 바퀴가 도는 가장 빠른 속도 [deg/s]", "", "| 가운데에서 멀어질 때 | 가운데로 돌아올 때 |", "| ---: | ---: |",
              f"| {np.abs(moves[~returning]).max():.0f} | {np.abs(moves[returning]).max():.0f} |"]

    table = write_pedal_map(data["pedals"])
    lines += ["", "# 페달과 가속도 [m/s²]", "", "| v [m/s] | " + " | ".join(f"{p:g}" for p in PEDALS) + " |",
              "| ---: " * (len(PEDALS) + 1) + "|"]
    lines += [f"| {v:g} | " + " | ".join(f"{a:.1f}" for a in row) + " |" for v, row in zip(PEDAL_SPEEDS, table)]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    t = CONTROL_DT * np.arange(data["turns"].shape[1])
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for v, color in ((5.0, GREEN), (15.0, BLUE), (25.0, RED)):
        run = data["turns"][SPEEDS.index(v)]
        twin = twin_turn(run[0, 3], run[-1, 5])
        for source, style in ((run, "o"), (twin, "-")):
            gain = PARAMS.wheelbase * source[:, 4] / source[:, 3] / np.tan(run[-1, 5])
            axes[0].plot(t, gain, style, color=color, markersize=4,
                         label=f"v = {v:g} m/s" if style == "o" else None)
    axes[0].plot([], [], "-", color=GRAY, label="lines: our model")
    axes[0].set(xlim=(0, 0.8), xlabel="time after the steering step [s]", ylabel="yaw rate / kinematic yaw rate",
                title="CARLA (dots) and the measured model")
    v, lag = np.array(lags).T
    axes[1].plot(v, lag, "o", color=BLUE, label="CARLA")
    axes[1].plot([0, 26], [PARAMS.yaw_lag(0), PARAMS.yaw_lag(26)], color=BLUE, label="0.78 v / (c g)")
    axes[1].axhline(0.2, color=GRAY, linestyle="--", label="assumed in chapters 02-07")
    axes[1].set(xlabel="speed [m/s]", ylabel="time constant [s]", title="Delay of the turn", ylim=(0, 0.25))
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend()
    save(fig, "turn.png")

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    accel = [steady(run)[0] * steady(run)[1] for run in data["grip"]]
    wheel, speed = np.array([(np.tan(steady(run)[2]), steady(run)[0]) for run in data["grip"]]).T
    axes[0].plot(GRIP_ANGLES, speed**2 * wheel / PARAMS.wheelbase, "--", color=GRAY, label="kinematic model")
    axes[0].plot(GRIP_ANGLES, accel, "o-", color=BLUE, label="CARLA")
    axes[0].axhline(0.9 * GRAVITY, color=RED, linestyle="--", label="dry road, friction 0.9")
    axes[0].set(xlabel="steering command [deg]", ylabel="lateral acceleration [m/s²]",
                title="CARLA grips far more than a real tyre")
    for pedal, color in ((-1.0, RED), (-0.4, ORANGE), (0.0, GRAY), (0.4, GREEN), (1.0, BLUE)):
        axes[1].plot(PEDAL_SPEEDS, table[:, PEDALS.index(pedal)], "o-", color=color, markersize=4,
                     label=f"pedal {pedal:g}")
    axes[1].set(xlabel="speed [m/s]", ylabel="acceleration [m/s²]", title="Pedal (throttle +, brake -)")
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    save(fig, "limits.png")
    animation(data)


def animation(data):
    """The same steering command at 25 m/s: kinematic model, measured model, CARLA."""
    run = data["turns"][-1]
    v, steer = run[0, 3], run[-1, 5]
    t = CONTROL_DT * np.arange(len(run))
    rate = v * np.tan(steer) / PARAMS.wheelbase
    ideal = np.column_stack([v * np.sin(rate * t) / rate, v * (1.0 - np.cos(rate * t)) / rate, rate * t])
    real = run - np.array([run[0, 0], run[0, 1], 0, 0, 0, 0, 0])
    fig, ax = plt.subplots(figsize=(8, 3.2))
    cases = [(ideal, GRAY, "kinematic model"), (twin_turn(v, steer), ORANGE, "measured model"), (real, BLUE, "CARLA")]
    artists = [(ax.plot([], [], color=c, linewidth=2, label=name)[0], Car(ax, c), d) for d, c, name in cases]
    ax.set(xlabel="x [m]", ylabel="y [m]", aspect="equal")
    ax.legend(loc="upper left")

    def draw(k):
        for trail, car, d in artists:
            trail.set_data(d[:k + 1, 0], d[:k + 1, 1])
            car.set(*d[k, :3], steer)
        x, y = real[k, :2]
        ax.set(xlim=(x - 14, x + 14), ylim=(y - 4, y + 5), title=f"{v:.0f} m/s, t = {t[k]:.2f} s")

    save_gif(fig, draw, list(range(0, len(t), 1)) + [len(t) - 1] * 10, RESULTS / "animation.gif")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        measure(args.port)
    report(np.load(RESULTS / "data.npz"))
