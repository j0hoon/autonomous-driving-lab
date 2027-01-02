"""Record the CARLA camera on the downtown drive while EKF and UKF start from the same wrong place."""
import argparse

import numpy as np

import run
import scans
import town
from panel import Cameraman, save_film

START, SEED, SECONDS = 10.0, 1, 24.0

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    camera, poles = Cameraman(0.4), np.load(run.RESULTS / "poles.npz")
    scans.load(args.port, run.TOWN)
    with town.town_world(args.port, run.TOWN, rendering=True) as world:
        rows, seen = scans.record(world, town.Road(run.TOWN, 22.0, -68.0, 5.0 * SECONDS + 75.0), 2, film=camera)
    side = poles["rows_side"]
    std = np.sqrt(np.mean(run.sensor_error(side, run.named(side, poles["seen_side"], poles["map"]), poles["map"])[:, :2] ** 2, axis=0))
    turn = run.in_turn(run.named(rows, seen, poles["map"]))
    run.STEPS = min(run.STEPS, len(rows) - 1)
    tracks = {name: run.drive((rows, turn, poles["map"], name, START, std, np.zeros(2), SEED, False))[0] for name in run.FILTERS}

    def draw(ax, k):
        n = min(k // scans.EVERY, run.STEPS)
        x, y, yaw = rows[n, :3]
        ax.plot(*poles["map"].T, "^", color="#111827", markersize=4)
        if turn[n]:
            ax.plot(*np.array([(x, y), poles["map"][turn[n][0]]]).T, "--", color=run.ORANGE, linewidth=1)
        ax.plot(x, y, "s", color=run.GRAY, markersize=7, label="car")
        for name, (_, color) in run.FILTERS.items():
            error = tracks[name][max(n - 1, 0)]
            ax.plot(x + error[0], y + error[1], "o", color=color, markersize=5, label=f"{name}: NEES {error[3]:.0f}")
        ax.set(xlim=(x - 30, x + 30), ylim=(y - 20, y + 20))
        ax.set_title(f"{0.1 * n:.1f} s, one pole per scan", fontsize=9)
        ax.legend(fontsize=6, loc="upper left")

    save_film(run.RESULTS / "carla.gif", [(k, p) for k, p in camera.frames() if 0 < k * 0.05 <= SECONDS], draw)
