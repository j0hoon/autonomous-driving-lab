"""Chapter 02 controllers on the CARLA car. `--replot` redraws everything from results/data.npz without a server."""
import argparse
import pathlib
import sys
from concurrent.futures import ProcessPoolExecutor

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = pathlib.Path(__file__).parents[2]
sys.path.insert(0, str(ROOT / "08_carla"))
for topic in ("01_pid", "02_pure_pursuit", "03_stanley", "04_lqr", "05_mpc"):
    sys.path.insert(0, str(ROOT / "02_control" / topic))

from adlab.animation import driving_gif
from adlab.path import arc, lane_change, s_curve
from adlab.simulation import Log, metrics, simulate
from adlab.vehicle import State, VehicleParams
from lqr import LQR
from mpc import MPC
from pid import LateralPID
from pure_pursuit import PurePursuit
from stanley import Stanley
from twin import Twin, TwinParams, closed_loop

RESULTS = pathlib.Path(__file__).parent / "results"
SPEED, RADIUS = 10.0, 50.0
ASSUMED, MEASURED = VehicleParams(), TwinParams().as_vehicle_params(SPEED)
COLORS = {"PID": "#9333EA", "Pure Pursuit": "#2563EB", "Stanley": "#EA580C", "LQR": "#059669", "MPC": "#DC2626"}
MAKE = {
    "PID": lambda car, kp, kd: LateralPID(kp, 0.0, kd),
    "Pure Pursuit": lambda car, ld: PurePursuit(car.wheelbase, ld),
    "Stanley": lambda car, k: Stanley(car.wheelbase, k),
    "LQR": lambda car, q, r: LQR(car, SPEED, q_lateral=q, r=r),
    "MPC": lambda car, q, r: MPC(car, SPEED, q_lateral=q, r=r),
}
# Chosen in 02_control/06_comparison and left alone here.
GAINS = {
    "nominal": {"PID": (0.8, 0.48), "Pure Pursuit": (4.0,), "Stanley": (0.1,), "LQR": (100.0, 0.01), "MPC": (100.0, 1.0)},
    "robust": {"PID": (0.4, 0.24), "Pure Pursuit": (6.0,), "Stanley": (2.0,), "LQR": (100.0, 1000.0), "MPC": (1.0, 10.0)},
}
SCENARIOS = {
    "lane_change": (lane_change(), 0.0),
    "s_curve": (s_curve(), 0.0),
    "s_curve, 1 m offset": (s_curve(), 1.0),
    "s_curve, 3 m offset": (s_curve(), 3.0),
    "arc": (arc(RADIUS, 40.0, 90.0), 0.0),
}
CASES = [(tuning, design, scenario, name) for tuning in GAINS for design in ("assumed", "measured")
         for scenario in SCENARIOS for name in MAKE if design == "measured" or scenario in ("s_curve", "s_curve, 3 m offset")]

# The same drive again and again: how much does the outcome depend on millimetres at the start?
REPEATED = ("LQR", "MPC")
REPEATS = 8


def controller(tuning, design, name):
    return MAKE[name](MEASURED if design == "measured" else ASSUMED, *GAINS[tuning][name])


def drive(car, case, extra=0.0):
    tuning, design, scenario, name = case
    path, y0 = SCENARIOS[scenario]
    return closed_loop(car, controller(tuning, design, name), path, y0 + extra, SPEED, max_time=30.0)


def drive_twin(case):
    return drive(Twin(), case)


def start_limit(name):
    """Largest starting offset [m], up to 3 m, from which the model still settles on the arc; found by halving."""
    low, high = 0.0, 3.0
    for _ in range(10):
        middle = (low + high) / 2.0
        if outcome(drive(Twin(), ("nominal", "measured", "arc", name), middle)):
            high = middle
        else:
            low = middle
    return low


def store(logs):
    arrays = {f"{i}": np.array([getattr(log, f) for f in Log.__dataclass_fields__], dtype=np.float32)
              for i, log in enumerate(logs)}
    np.savez_compressed(RESULTS / "data.npz", **arrays)


def outcome(log):
    """Lost: a metre worse than at the start. Not settled: still half a metre off in the last second."""
    size = np.abs(log.lateral_error)
    if size.max() > size[0] + 1.0:
        return "이탈"
    return "미복귀" if size[-20:].max() > 0.5 else ""


def load():
    with np.load(RESULTS / "data.npz") as data:
        return [Log(*data[f"{i}"].astype(float)) for i in range(len(CASES) + len(REPEATED) * REPEATS)]


def predicted_offset(tuning, name):
    """Steady offset on the arc from the heading error that the tyres need, equations (3) and (4)."""
    gains, feedforward = GAINS[tuning][name], np.arctan(MEASURED.wheelbase / RADIUS)
    heading = TwinParams().slip(1.0 / RADIUS, SPEED)
    if name == "PID":
        return -(feedforward + gains[1] * SPEED * heading) / gains[0]
    if name == "Pure Pursuit":
        return -gains[0] * heading
    if name == "Stanley":
        return -(SPEED / gains[0] + MEASURED.wheelbase) * heading + MEASURED.wheelbase**2 / (2.0 * RADIUS)
    if name == "LQR":
        gain = controller(tuning, "measured", name).gain
        return -gain[1] / gain[0] * heading
    return None


def value(log):
    rms = metrics(log)["lateral_rms_m"]
    return f"**{outcome(log)}** ({rms:.2f})" if outcome(log) else f"{rms:.4f}"


def chapter02(case):
    tuning, _, scenario, name = case
    path, y0 = SCENARIOS[scenario]
    return simulate(controller(tuning, "assumed", name), path, State(y=y0, v=SPEED), ASSUMED)


def report(twin, real, before, limits):
    repeats = [real[len(CASES) + i * REPEATS:][:REPEATS] for i in range(len(REPEATED))]
    twin, real, before = (dict(zip(CASES, logs)) for logs in (twin, real, before))
    lines = []
    for tuning in GAINS:
        lines += [f"# {tuning} 게인", ""]
        for scenario in SCENARIOS:
            lines += [f"## {scenario}", "",
                      "| 제어기 | 02장 모델 [m] | CARLA, 가정값 설계 [m] | 예측, 측정값 설계 [m] | CARLA, 측정값 설계 [m] "
                      "| CARLA 횡오차 최대 [m] | CARLA 조향 속도 RMS [deg/s] |", "| --- " + "| ---: " * 6 + "|"]
            for name in MAKE:
                log = real[tuning, "measured", scenario, name]
                m, assumed = metrics(log), real.get((tuning, "assumed", scenario, name))
                lines.append(f"| {name} | {value(before[tuning, 'measured', scenario, name])} | {value(assumed) if assumed else '-'} "
                             f"| {value(twin[tuning, 'measured', scenario, name])} | {value(log)} "
                             f"| {m['lateral_max_m']:.3f} | {m['steer_rate_rms_deg_s']:.1f} |")
            lines.append("")
        lines += [f"## 반지름 {RADIUS:g} m 원에서 마지막 1초의 횡오차 [cm]", "",
                  "| 제어기 | 식으로 예측 | 측정 모델 | CARLA |", "| --- | ---: | ---: | ---: |"]
        for name in MAKE:
            formula = predicted_offset(tuning, name)
            ends = [100.0 * logs[tuning, "measured", "arc", name].lateral_error[-20:].mean() for logs in (twin, real)]
            lines.append(f"| {name} | {'-' if formula is None else f'{100.0 * formula:.1f}'} | {ends[0]:.1f} | {ends[1]:.1f} |")
        lines.append("")
    lines += ["# 같은 주행을 반복하면 (nominal 게인, 원)", "",
              "| 제어기 | 측정 모델이 견디는 시작 오차 [cm] | CARLA의 시작 오차 [cm] | CARLA에서 이탈한 횟수 |",
              "| --- | ---: | ---: | ---: |"]
    for name, limit, logs in zip(REPEATED, limits, repeats):
        starts = [100.0 * log.lateral_error[0] for log in logs]
        lines.append(f"| {name} | {'300 이상' if limit > 2.99 else f'{100.0 * limit:.1f}'} "
                     f"| {min(starts):.1f} ~ {max(starts):.1f} | {sum(outcome(log) != '' for log in logs)} / {REPEATS} |")
    lines.append("")
    both = [(metrics(twin[c])["lateral_rms_m"], metrics(real[c])["lateral_rms_m"]) for c in CASES
            if not outcome(twin[c]) and not outcome(real[c])]
    gaps = np.array([abs(a / b - 1.0) for a, b in both])
    agree = sum(outcome(twin[c]) == outcome(real[c]) for c in CASES)
    heading = np.rad2deg(np.mean([real[t, "measured", "arc", n].heading_error[-20:].mean()
                                  for t in GAINS for n in MAKE if not outcome(real[t, "measured", "arc", n])]))
    lines += ["# 예측이 얼마나 맞았나", "",
              f"- 복귀, 미복귀, 이탈을 맞힌 경우: {agree} / {len(CASES)}",
              f"- 둘 다 복귀한 {len(gaps)}번에서 횡오차 RMS의 차이: 중앙값 {100 * np.median(gaps):.1f}%, 최대 {100 * gaps.max():.1f}%",
              f"- 원에서의 방향각 오차: 예측 {np.rad2deg(TwinParams().slip(1 / RADIUS, SPEED)):.2f} deg, CARLA {heading:.2f} deg"]
    (RESULTS / "tables.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    figures(twin, real)


def figures(twin, real):
    for tuning in GAINS:
        fig, axes = plt.subplots(2, 2, figsize=(12, 7.5))
        for ax, scenario in zip(axes.flat, ("s_curve", "arc", "s_curve, 1 m offset", "s_curve, 3 m offset")):
            for name in MAKE:
                case = tuning, "measured", scenario, name
                ax.plot(real[case].t, real[case].lateral_error, color=COLORS[name], label=name)
                ax.plot(twin[case].t, twin[case].lateral_error, "--", color=COLORS[name], linewidth=1, alpha=0.8)
            ax.plot([], [], "--", color="#6B7280", linewidth=1, label="predicted")
            ax.set(title=f"{scenario}, v = {SPEED:g} m/s", xlabel="time [s]", ylabel="lateral error e [m]")
            ax.grid(alpha=0.3)
            ax.legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(RESULTS / f"{tuning}.png", dpi=150)
        plt.close(fig)
    scenario = "s_curve, 3 m offset"
    cases = [(name, COLORS[name], real["nominal", "measured", scenario, name]) for name in MAKE]
    driving_gif(RESULTS / "animation.gif", SCENARIOS[scenario][0], cases, 7.0, (-3, 9))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--replot", action="store_true")
    args = parser.parse_args()
    RESULTS.mkdir(exist_ok=True)
    if not args.replot:
        from bridge import Vehicle, plane_world
        with plane_world(args.port) as world:
            car = Vehicle(world)
            again = [("nominal", "measured", "arc", name) for name in REPEATED for _ in range(REPEATS)]
            store([drive(car, case) for case in CASES + again])
    with ProcessPoolExecutor(6) as pool:
        report(list(pool.map(drive_twin, CASES)), load(), list(pool.map(chapter02, CASES)),
               list(pool.map(start_limit, REPEATED)))
