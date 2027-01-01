import itertools
import pathlib
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

CHAPTER = pathlib.Path(__file__).parents[1]
for topic in ("01_pid", "02_pure_pursuit", "03_stanley", "04_lqr", "05_mpc"):
    sys.path.insert(0, str(CHAPTER / topic))

from adlab.animation import driving_gif
from adlab.path import lane_change, s_curve
from adlab.simulation import metrics, simulate
from adlab.vehicle import State, VehicleParams
from lqr import LQR
from mpc import MPC
from pid import LateralPID
from pure_pursuit import PurePursuit
from stanley import Stanley

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = VehicleParams()
SPEED = 10.0
STEER_RATE_WEIGHT = 0.005
COLORS = {"PID": "#9333EA", "Pure Pursuit": "#2563EB", "Stanley": "#EA580C", "LQR": "#059669", "MPC": "#DC2626"}

CANDIDATES = {
    "PID": (lambda kp, ki, kd: LateralPID(kp, ki, kd),
            {"kp": [0.05, 0.1, 0.2, 0.4, 0.8], "ki": [0.0, 0.02, 0.05, 0.1], "kd": [0.04, 0.08, 0.12, 0.16, 0.24, 0.36, 0.48]}),
    "Pure Pursuit": (lambda ld: PurePursuit(PARAMS.wheelbase, ld), {"ld": [3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 10.0]}),
    "Stanley": (lambda k: Stanley(PARAMS.wheelbase, k), {"k": [0.1, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0]}),
    "LQR": (lambda q, r: LQR(PARAMS, SPEED, q_lateral=q, r=r),
            {"q": [0.01, 0.1, 1.0, 10.0, 100.0], "r": [0.01, 0.1, 1.0, 10.0, 100.0, 1000.0]}),
    "MPC": (lambda q, r: MPC(PARAMS, SPEED, q_lateral=q, r=r),
            {"q": [0.01, 0.1, 1.0, 10.0, 100.0], "r": [0.01, 0.1, 1.0, 10.0, 100.0, 1000.0]}),
}
TUNING_OFFSETS = {"nominal": [0.0], "robust": [0.0, 1.0]}
SCENARIOS = {
    "lane_change": (lane_change(), 0.0),
    "s_curve": (s_curve(), 0.0),
    "s_curve, 1 m offset": (s_curve(), 1.0),
    "s_curve, 3 m offset": (s_curve(), 3.0),
}


def run(controller, path, y0=0.0):
    return simulate(controller, path, State(y=y0, v=SPEED), PARAMS)


def score(log):
    m = metrics(log)
    return m["lateral_rms_m"] + STEER_RATE_WEIGHT * m["steer_rate_rms_deg_s"]


def tune(make, grid, offsets):
    """Pick the gains with the lowest total score on the lane change, over the given initial offsets."""
    options = [dict(zip(grid, values)) for values in itertools.product(*grid.values())]
    return min(options, key=lambda gains: sum(score(run(make(**gains), lane_change(), y0)) for y0 in offsets))


def animation(tuned):
    """Gains tuned without any initial error, then started 3 m away from the path."""
    path, y0 = SCENARIOS["s_curve, 3 m offset"]
    cases = [(name, COLORS[name], run(CANDIDATES[name][0](**gains), path, y0)) for name, gains in tuned.items()]
    driving_gif(RESULTS / "animation.gif", path, cases, 9.0, (-3, 9))


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    lines = []
    for tuning, offsets in TUNING_OFFSETS.items():
        tuned = {name: tune(make, grid, offsets) for name, (make, grid) in CANDIDATES.items()}
        lines += [f"# {tuning} 튜닝 (차선 변경, 초기 횡오차 {', '.join(f'{y0:g}' for y0 in offsets)} m)", "",
                  "| 제어기 | 파라미터 |", "| --- | --- |"]
        lines += [f"| {name} | {', '.join(f'{k} = {v:g}' for k, v in gains.items())} |"
                  for name, gains in tuned.items()]
        fig, axes = plt.subplots(2, 2, figsize=(12, 7.5))
        for ax, (scenario, (path, y0)) in zip(axes.flat, SCENARIOS.items()):
            lines += ["", f"## {scenario}", "",
                      "| 제어기 | 횡오차 RMS [m] | 횡오차 최대 [m] | 방향각 RMS [deg] | 조향 속도 RMS [deg/s] | 계산 시간 평균 [ms] |",
                      "| --- | ---: | ---: | ---: | ---: | ---: |"]
            for name, gains in tuned.items():
                log = run(CANDIDATES[name][0](**gains), path, y0)
                m = metrics(log)
                lines.append(f"| {name} | {m['lateral_rms_m']:.4f} | {m['lateral_max_m']:.3f} "
                             f"| {m['heading_rms_deg']:.2f} | {m['steer_rate_rms_deg_s']:.2f} "
                             f"| {m['compute_mean_ms']:.2f} |")
                ax.plot(log.t, log.lateral_error, color=COLORS[name], label=name)
            ax.set(title=f"{scenario}, v = {SPEED:g} m/s", xlabel="time [s]", ylabel="lateral error e [m]")
            ax.grid(alpha=0.3)
            ax.legend()
        fig.tight_layout()
        fig.savefig(RESULTS / f"{tuning}.png", dpi=150)
        plt.close(fig)
        if tuning == "nominal":
            animation(tuned)
        lines.append("")
    (RESULTS / "tables.md").write_text("\n".join(lines), encoding="utf-8")
