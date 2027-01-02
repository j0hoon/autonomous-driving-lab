"""MPC on the CARLA car: how far to look ahead, and what knowing the limits is worth in a sudden lane change. `--replot` needs no server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[3]
sys.path[:0] = [str(ROOT / "08_carla"), str(ROOT / "08_carla" / "02_control" / "04_lqr")]
sys.path[:0] = [str(ROOT / "02_control" / topic) for topic in ("04_lqr", "05_mpc")]

from adlab.path import Path, lane_change, straight
from adlab.simulation import CONTROL_DT, Log
from adlab.stability import spectral_radius
from lqr import LQR
from mpc import MPC
from ramp import RampTwin
from twin import Compensated, TwinParams, closed_loop
from wheel_mpc import WheelMPC

RESULTS = pathlib.Path(__file__).parent / "results"
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"
SPEED = 10.0
CAR = TwinParams().as_vehicle_params(SPEED)
HORIZONS = (3, 5, 10, 15, 20, 30, 50)
WEIGHTS = {"q_lateral": 10.0, "r": 1.0}  # As in the constraint experiment of topic 02-05.
CONTROLLERS = {
    "LQR": ("LQR", "LQR", lambda: LQR(CAR, SPEED, **WEIGHTS), GREEN),
    "angle": ("MPC, 조향각만", "MPC, angle limit only", lambda: MPC(replace(CAR, max_steer_rate=np.inf), SPEED, **WEIGHTS), ORANGE),
    "rate": ("MPC, 조향각과 원래 속도 제약", "MPC, + rate limit of chapter 02", lambda: MPC(CAR, SPEED, **WEIGHTS), BLUE),
    "wheel": ("MPC, 조향각과 바퀴에 맞춘 제약", "MPC, + limit of these wheels", lambda: WheelMPC(CAR, SPEED, **WEIGHTS), "#9333EA"),
}
JUMPS, DISTANCES = (0.5, 1.0, 2.0, 3.5), (40.0, 20.0, 15.0, 12.0)
CASES = [(kind, size) for kind, sizes in (("jump", JUMPS), ("plan", DISTANCES)) for size in sizes]
PARTS = ("horizon", "lanes")


def follower(n):
    """Controller of the horizon experiment; LQR for n = 0."""
    return Compensated(MPC(CAR, SPEED, horizon=n) if n else LQR(CAR, SPEED))


def change(car, name, kind, size):
    """A lane change of the target all at once from `size` metres away, or along a smooth path of `size` metres."""
    path, y0 = (straight(100.0), size) if kind == "jump" else (lane_change(length=140.0, start=20.0, distance=size), 0.0)
    return closed_loop(car, CONTROLLERS[name][2](), path, y0, SPEED, lost=6.0)


def pack(log):
    return np.array([getattr(log, f) for f in Log.__dataclass_fields__])


def measure(port, part):
    import town
    from bridge import Vehicle
    place, arrays = town.DOWNTOWN if part == "horizon" else town.STRAIGHT, {}
    with town.town_world(port, place.town) as world:
        frame, path = town.lane(world, place)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            if part == "horizon":
                arrays["path"] = np.array([path.x, path.y, path.yaw, path.curvature, path.s])
                for n in (*HORIZONS, 0):
                    arrays[f"horizon_{n}"] = pack(closed_loop(car, follower(n), path, 0.0, SPEED, lost=5.0))
            else:
                for name in CONTROLLERS:
                    for kind, size in CASES:
                        arrays[f"{name}_{kind}_{size:g}"] = pack(change(car, name, kind, size))
        finally:
            car.actor.destroy()
    np.savez_compressed(RESULTS / f"{part}.npz", **{k: a.astype(np.float32) for k, a in arrays.items()})


def load():
    data = {}
    for part in PARTS:
        with np.load(RESULTS / f"{part}.npz") as file:
            data.update({k: file[k].astype(float) for k in file.files})
    path = Path(*data.pop("path"))
    return path, {k: Log(*a) for k, a in data.items()}


def first_move_gain(mpc):
    """Feedback gain of the first command when no constraint is active."""
    hessian = mpc.weighted_input @ mpc.from_input + mpc.r * np.eye(mpc.horizon)
    return np.linalg.solve(hessian, mpc.weighted_input @ mpc.free)[0]


def rms(log):
    return np.sqrt(np.mean(log.lateral_error**2))


def failed(log):
    return len(log.t) < 150 or np.abs(log.lateral_error[-40:]).max() > 0.1


def guess(job):
    key, path = job
    if key.startswith("horizon"):
        return closed_loop(RampTwin(), follower(int(key.split("_")[1])), path, 0.0, SPEED, lost=5.0)
    name, kind, size = key.split("_")
    return change(RampTwin(), name, kind, float(size))


def report(pool):
    path, real = load()
    model = dict(zip(real, pool.map(guess, [(key, path) for key in real])))
    lqr = LQR(CAR, SPEED).gain
    lines = [f"# 예측 길이 (도심, {SPEED:g} m/s, q = r = 1, 미끄럼각 보정)", "",
             "| N | 예측 시간 [s] | LQR 게인과의 차이 [%] | 최대 고윳값 크기 | 횡오차 RMS, 모델 [cm] | CARLA [cm] | 최대, CARLA [cm] | 계산 시간 중앙값 [ms] | 99% [ms] | 최대 [ms] |", "| ---: " * 10 + "|"]
    gaps = []
    for n in (*HORIZONS, 0):
        gain = first_move_gain(MPC(CAR, SPEED, horizon=n)) if n else lqr
        gaps.append(100.0 * np.linalg.norm(gain - lqr) / np.linalg.norm(lqr))
        cells = []
        for log in (model[f"horizon_{n}"], real[f"horizon_{n}"]):
            cells.append("이탈" if np.abs(log.lateral_error).max() > 2.0 else f"{100 * rms(log):.2f}")
        log = real[f"horizon_{n}"]
        ms = 1e3 * log.compute_time
        lines.append(f"| {n or 'LQR'} | {f'{n * CONTROL_DT:g}' if n else '-'} | {gaps[-1]:.2f} | {spectral_radius(gain, SPEED, CAR):.3f} | {cells[0]} | {cells[1]} "
                     f"| {100 * np.abs(log.lateral_error).max():.1f} | {np.median(ms):.2f} | {np.quantile(ms, 0.99):.2f} | {ms.max():.2f} |")
    titles = {"jump": ("목표 차로를 한 번에 바꿈: 횡오차 RMS [m] (괄호는 반대쪽으로 넘어간 거리)", "떨어진 거리 [m]"),
              "plan": ("매끄러운 경로로 3.5 m 옆 차로에: 횡오차 RMS [m] (괄호는 최대)", "차선 변경 길이 [m]")}
    for kind, (title, head) in titles.items():
        lines += ["", f"# {title}", "", f"| {head} | " + " | ".join(f"{one[0]}, {who}" for one in CONTROLLERS.values() for who in ("모델", "CARLA")) + " |", "| ---: " * (1 + 2 * len(CONTROLLERS)) + "|"]
        for size in JUMPS if kind == "jump" else DISTANCES:
            cells = []
            for name in CONTROLLERS:
                for log in (model[f"{name}_{kind}_{size:g}"], real[f"{name}_{kind}_{size:g}"]):
                    extra = max(0.0, -log.lateral_error.min()) if kind == "jump" else np.abs(log.lateral_error).max()
                    cells.append("실패" if failed(log) else f"{rms(log):.3f} ({extra:.2f})")
            lines.append(f"| {size:g} | " + " | ".join(cells) + " |")
    times = 1e3 * np.concatenate([real[f"{name}_{k}_{s:g}"].compute_time for name in ("rate", "wheel") for k, s in CASES])
    lines += ["", f"제약이 걸리는 차선 변경에서 MPC(N = 30)의 계산 시간: 중앙값 {np.median(times):.2f} ms, 99% {np.quantile(times, 0.99):.2f} ms, 최대 {times.max():.2f} ms ({len(times)}번)"]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(path, real, model, gaps)


def figures(path, real, model, gaps):
    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for n, color in ((3, RED), (5, ORANGE), (10, GREEN), (30, BLUE), (0, GRAY)):
        for logs, style in ((real, "-"), (model, ":")):
            log = logs[f"horizon_{n}"]
            axes[0].plot(SPEED * log.t, 100 * log.lateral_error, style, color=color, label=(f"N = {n}" if n else "LQR") if style == "-" else None)
    axes[0].fill_between(path.s, -60, 60, where=np.abs(path.curvature) > 0.003, color="#E5E7EB")
    axes[0].set(title="First downtown bend at 10 m/s (dotted: model)", xlabel="distance [m]", ylabel="lateral error [cm]", xlim=(70, 200), ylim=(-25, 25))
    for n in HORIZONS:
        axes[1].boxplot(1e3 * real[f"horizon_{n}"].compute_time, positions=[n], widths=2, whis=(1, 99), showfliers=False, manage_ticks=False, medianprops={"color": BLUE})
    axes[1].plot(HORIZONS, [1e3 * real[f"horizon_{n}"].compute_time.max() for n in HORIZONS], "v", color=RED, label="slowest step")
    axes[1].axhline(1e3 * CONTROL_DT, color=ORANGE, linestyle="--", label="control period")
    axes[1].set(title="Computing time while driving", xlabel="horizon N [steps]", ylabel="time per step [ms]", yscale="log", xlim=(0, 53))
    save(fig, "horizon.png")

    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for name, (_, label, _, color) in CONTROLLERS.items():
        log = real[f"{name}_jump_3.5"]
        axes[0].plot(log.t, log.lateral_error, color=color, label=label)
        axes[1].plot(log.t, np.rad2deg(log.steer), color=color, label=label)
    axes[0].axhline(0.0, color=GRAY, linestyle="--", linewidth=1)
    axes[0].set(title="Target jumps to the next lane, CARLA, 10 m/s", xlabel="time [s]", ylabel="distance to the new lane [m]", xlim=(0, 5), ylim=(-6, 4))
    axes[1].set(title="Angle of the front wheels", xlabel="time [s]", ylabel="angle [deg]", xlim=(0, 5))
    save(fig, "constraints.png")


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--part", nargs="+", choices=PARTS, help="drive only these parts and do not draw")
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        for part in args.part or PARTS:
            measure(args.port, part)
    if not args.part:
        with ProcessPoolExecutor(5) as pool:
            report(pool)
