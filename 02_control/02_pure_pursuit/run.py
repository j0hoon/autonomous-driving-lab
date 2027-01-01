import pathlib

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np
from scipy.optimize import fsolve

from adlab.path import lane_change, s_curve, straight
from adlab.simulation import CONTROL_DT, metrics, simulate
from adlab.vehicle import State, VehicleParams
from pure_pursuit import PurePursuit

RESULTS = pathlib.Path(__file__).parent / "results"
PARAMS = VehicleParams()
GRAY, BLUE, ORANGE, RED, GREEN = "#6B7280", "#2563EB", "#EA580C", "#DC2626", "#059669"


def run(path, speed, lookahead, y0=0.0):
    controller = PurePursuit(PARAMS.wheelbase, lookahead)
    return simulate(controller, path, State(y=y0, v=speed), PARAMS)


def is_stable(speed, lookahead):
    log = run(straight(40.0 + 15.0 * speed), speed, lookahead, y0=0.05)
    n = len(log.t) // 4
    return np.max(np.abs(log.lateral_error[-n:])) < 0.5 * np.max(np.abs(log.lateral_error[:n]))


def critical_lookahead(speed):
    low, high = 0.2, 10.0
    while high - low > 0.02:
        mid = (low + high) / 2.0
        low, high = (low, mid) if is_stable(speed, mid) else (mid, high)
    return high


def critical_time_with_delay(lag, delay):
    """Solve the loop gain = 1, phase = -180 deg conditions for lookahead / speed."""
    def marginal(unknowns):
        w, t = unknowns
        gain = 2.0 * np.hypot(w / t, 1.0 / t**2) / (w**2 * np.hypot(1.0, w * lag))
        return gain - 1.0, np.arctan(w * t) - np.arctan(w * lag) - w * delay

    return fsolve(marginal, (1.0 / lag, 1.3 * lag))[1]


def stability_experiment():
    speeds = np.array([5.0, 7.5, 10.0, 12.5, 15.0, 20.0])
    measured = np.array([critical_lookahead(v) for v in speeds])
    lag_only = PARAMS.steer_lag * speeds
    with_delay = critical_time_with_delay(PARAMS.steer_lag, CONTROL_DT / 2.0) * speeds

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for lookahead, color in [(1.5, RED), (4.0, GREEN), (10.0, BLUE)]:
        log = run(straight(), 10.0, lookahead, y0=0.5)
        axes[0].plot(log.t, log.lateral_error, color=color, label=f"$l_d$ = {lookahead:g} m")
    axes[0].set(xlabel="time [s]", ylabel="lateral error e [m]", title="Straight road, v = 10 m/s", xlim=(0, 10))
    axes[0].legend()
    axes[1].plot(speeds, lag_only, "--", color=GRAY, label=r"predicted: lag only ($\tau v$)")
    axes[1].plot(speeds, with_delay, "--", color=GREEN, label="predicted: lag + control period")
    axes[1].plot(speeds, measured, "o", color=BLUE, label="measured")
    axes[1].set(xlabel="speed v [m/s]", ylabel="critical lookahead [m]", title="Stability boundary")
    axes[1].legend()
    save(fig, "stability.png")

    rows = [f"| {v:g} | {a:.2f} | {b:.2f} | {m:.2f} |" for v, a, b, m in zip(speeds, lag_only, with_delay, measured)]
    header = "| v [m/s] | 예측: 조향 지연만, $\\tau v$ [m] | 예측: 제어 주기 포함 [m] | 측정 [m] |"
    return [header, "| ---: | ---: | ---: | ---: |", *rows]


def tracking_experiment():
    lookaheads = [3.0, 5.0, 8.0, 12.0, 20.0]
    rows = []
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, (name, path) in zip(axes, {"lane_change": lane_change(), "s_curve": s_curve()}.items()):
        ax.plot(path.x, path.y, "--", color=GRAY, label="reference")
        for lookahead in lookaheads:
            log = run(path, 10.0, lookahead)
            m = metrics(log)
            rows.append(
                f"| {name} | {lookahead:g} | {m['lateral_rms_m']:.3f} | {m['lateral_max_m']:.3f} "
                f"| {m['heading_rms_deg']:.2f} | {m['steer_rate_rms_deg_s']:.2f} |"
            )
            color = {5.0: BLUE, 20.0: RED}.get(lookahead)
            if color:
                ax.plot(log.x, log.y, color=color, label=f"$l_d$ = {lookahead:g} m")
        ax.set(xlabel="x [m]", ylabel="y [m]", title=f"{name}, v = 10 m/s")
        ax.legend()
    save(fig, "tracking.png")
    header = "| 시나리오 | $l_d$ [m] | 횡오차 RMS [m] | 횡오차 최대 [m] | 방향각 RMS [deg] | 조향 속도 RMS [deg/s] |"
    return [header, "| --- | ---: | ---: | ---: | ---: | ---: |", *rows]


def animation():
    """Three lookahead distances on the same S-curve, in real time, with the goal point and the arc to it."""
    path, cases = s_curve(), [(2.2, RED, "too close: swings until it leaves the road"), (5.0, BLUE, "good"), (20.0, RED, "too far: cuts the corner")]
    logs = [run(path, 10.0, lookahead) for lookahead, _, _ in cases]
    fig, axes = plt.subplots(3, 1, figsize=(8, 6.6), sharex=True)
    artists = []
    for ax, (lookahead, color, note) in zip(axes, cases):
        ax.plot(path.x, path.y, "--", color=GRAY, linewidth=1.5)
        ax.set(xlim=(-15, 30), ylim=(-2.5, 8.5), aspect="equal", yticks=[0, 6])
        ax.set_title(f"$l_d$ = {lookahead:g} m, {note}", loc="left", fontsize=11, color="#111827")
        trail, = ax.plot([], [], color=color, linewidth=2.5)
        body, = ax.plot([], [], color="#111827", linewidth=6, solid_capstyle="round")
        arc, = ax.plot([], [], color=ORANGE, linewidth=2)
        goal, = ax.plot([], [], "o", color=ORANGE, markersize=8)
        artists.append((trail, body, arc, goal))
    axes[-1].set_xlabel("x [m]")
    fig.tight_layout()

    def draw(k):
        for (lookahead, _, _), log, (trail, body, arc, goal) in zip(cases, logs, artists):
            k = min(k, len(log.t) - 1)
            x, y, yaw = log.x[k], log.y[k], log.yaw[k]
            gx, gy = PurePursuit(PARAMS.wheelbase, lookahead).goal_point(State(x=x, y=y, yaw=yaw), path)
            angle = np.linspace(0.0, np.arctan2(gy - y, gx - x) - yaw, 200)
            reach = np.hypot(gx - x, gy - y) * np.linspace(0.0, 1.0, 200) if abs(angle[-1]) < 1e-6 \
                else np.hypot(gx - x, gy - y) * np.sin(angle) / np.sin(angle[-1])
            trail.set_data(log.x[:k + 1], log.y[:k + 1])
            body.set_data([x, x + PARAMS.wheelbase * np.cos(yaw)], [y, y + PARAMS.wheelbase * np.sin(yaw)])
            arc.set_data(x + reach * np.cos(yaw + angle), y + reach * np.sin(yaw + angle))
            goal.set_data([gx], [gy])
        axes[0].set_xlim(logs[1].x[min(k, len(logs[1].t) - 1)] - 15.0, logs[1].x[min(k, len(logs[1].t) - 1)] + 30.0)

    frames = range(0, round(10.0 / CONTROL_DT), 2)
    FuncAnimation(fig, draw, frames=frames).save(RESULTS / "pure_pursuit.gif", writer=PillowWriter(fps=10), dpi=90)
    plt.close(fig)


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(RESULTS / name, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    RESULTS.mkdir(exist_ok=True)
    tables = ["## 안정 경계", "", *stability_experiment(), "", "## 추종 성능", "", *tracking_experiment(), ""]
    (RESULTS / "tables.md").write_text("\n".join(tables), encoding="utf-8")
    animation()
    print("\n".join(tables).encode("ascii", "replace").decode())
