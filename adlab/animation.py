"""Shared pieces of the README animations."""
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
from scipy.linalg import solve_discrete_are

from adlab.lateral_model import discrete_error_model
from adlab.simulation import CONTROL_DT
from adlab.tracking_env import OBS_SCALE, Q_HEADING, Q_LATERAL, R_STEER, TrackingEnv, evaluate
from adlab.vehicle import VehicleParams

GRAY, BLUE, ORANGE, INK = "#6B7280", "#2563EB", "#EA580C", "#111827"
BODY = np.array([[-0.9, -0.9], [3.6, -0.9], [3.6, 0.9], [-0.9, 0.9]])
WHEEL = np.array([[-0.45, 0.45], [0.0, 0.0]])


def rotation(angle):
    return np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])


class Car:
    """Car outline with its rear axle at (x, y) and steered front wheels."""

    def __init__(self, ax, color):
        self.body = ax.add_patch(Polygon(BODY, facecolor=color, edgecolor=color, alpha=0.45, zorder=5))
        self.wheels = [ax.plot([], [], color=INK, linewidth=2.5, zorder=6)[0] for _ in range(2)]

    def set(self, x, y, yaw, steer=0.0):
        turn, place = rotation(yaw), np.array([[x], [y]])
        self.body.set_xy((turn @ BODY.T + place).T)
        for wheel, side in zip(self.wheels, (-0.75, 0.75)):
            wheel.set_data(*(turn @ (rotation(steer) @ WHEEL + np.array([[2.7], [side]])) + place))


def save_gif(fig, draw, frames, file, fps=10, dpi=80):
    draw(frames[0])  # Titles set while drawing need room too.
    fig.tight_layout()
    FuncAnimation(fig, draw, frames=frames).save(file, writer=PillowWriter(fps=fps), dpi=dpi)
    plt.close(fig)


def driving_gif(file, path, cases, seconds, y_range):
    """One row per (title, color, log); every row follows its own car, in real time."""
    low, high = y_range
    fig, axes = plt.subplots(len(cases), 1, figsize=(8, 0.5 + len(cases) * (0.42 + 7.3 * (high - low) / 50.0)))
    artists = []
    for ax, (title, color, _) in zip(axes, cases):
        ax.plot(path.x, path.y, "--", color=GRAY, linewidth=1.5)
        ax.set(ylim=y_range, xlim=(-15, 35), aspect="equal")
        ax.set_title(title, loc="left", fontsize=10, color=INK)
        ax.tick_params(labelsize=8)
        gone = ax.text(0.98, 0.85, "", transform=ax.transAxes, ha="right", va="top", color="#DC2626", fontsize=10)
        artists.append((ax.plot([], [], color=color, linewidth=2)[0], Car(ax, color), gone))
    axes[-1].set_xlabel("x [m]")

    def draw(k):
        for ax, (_, _, log), (trail, car, gone) in zip(axes, cases, artists):
            i = min(k, len(log.t) - 1)
            trail.set_data(log.x[:i + 1], log.y[:i + 1])
            car.set(log.x[i], log.y[i], log.yaw[i], log.steer[i])
            ax.set_xlim(log.x[i] - 15.0, log.x[i] + 35.0)
            gone.set_text("" if low < log.y[i] < high else "far off the path")

    save_gif(fig, draw, range(0, round(seconds / CONTROL_DT), 2), file)


def probe(policy):
    """Mean cost, steering command over the lateral error [deg], and lateral error along one drive from 1.2 m."""
    params, env = VehicleParams(), TrackingEnv(1, 0)
    offsets = np.column_stack([np.linspace(-3.0, 3.0, 121), np.zeros((121, 2))])
    command = lambda x: np.clip(policy(x / OBS_SCALE), -1.0, 1.0) * params.max_steer
    x, drive = np.array([[1.2, 0.0, 0.0]]), []
    for _ in range(env.horizon):
        drive.append(x[0, 0])
        x = env.dynamics(x, command(x))
    return evaluate(policy), np.rad2deg(command(offsets)), np.array(drive)


def learning_gif(file, name, snapshots):
    """Snapshots are (environment steps, probe(policy)) pairs; LQR is drawn for reference."""
    a, b, _ = discrete_error_model(10.0, VehicleParams(), CONTROL_DT)
    q, r = np.diag([Q_LATERAL, Q_HEADING, 0.0]), np.array([[R_STEER]])
    p = solve_discrete_are(a, b, q, r)
    gain = np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)[0]
    best, line, drive = probe(lambda obs: -(obs * OBS_SCALE) @ gain / VehicleParams().max_steer)
    offsets, t = np.linspace(-3.0, 3.0, 121), CONTROL_DT * np.arange(len(drive))
    fig, axes = plt.subplots(1, 2, figsize=(9, 3.6))
    axes[0].plot(offsets, line, "--", color=GRAY, label="LQR")
    axes[1].plot(t, drive, "--", color=GRAY, label="LQR")
    artists = [axes[0].plot([], [], color=BLUE, label=name)[0], axes[1].plot([], [], color=BLUE, label=name)[0]]
    axes[0].set(xlabel="lateral error [m]", ylabel="steering command [deg]", ylim=(-38, 38))
    axes[1].set(xlabel="time [s]", ylabel="lateral error [m]", title="driving from 1.2 m", ylim=(-2, 3))
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right")
    fig.tight_layout()

    def draw(i):
        steps, (cost, steer, lateral) = snapshots[min(i, len(snapshots) - 1)]
        artists[0].set_data(offsets, steer)
        artists[1].set_data(t, lateral)
        axes[0].set_title(f"{steps:,} steps, cost {cost:.1f} (LQR {best:.1f})")

    save_gif(fig, draw, range(len(snapshots) + 4), file, fps=2)
