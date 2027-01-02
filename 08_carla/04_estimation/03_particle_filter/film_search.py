"""Record the CARLA camera in Town01 while the particles search the whole town."""
import argparse

import numpy as np

import run
import scans
import town
from panel import Cameraman, save_film

STREET, BEGIN, COUNT, SECONDS = "middle_east", 40, 50_000, 14.0  # The drive and the start of results/search.png.

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    camera = Cameraman(0.5)
    scans.load(args.port, run.TOWN)
    with town.town_world(args.port, run.TOWN, rendering=True) as world:
        x, y, _, _ = run.STREETS[STREET]
        rows, seen = scans.record(world, town.Road(run.TOWN, x, y, 5.0 * (SECONDS + 0.1 * BEGIN) + 16.0), list(run.STREETS).index(STREET), film=camera)
    data, _ = run.prepare(dict(np.load(run.RESULTS / "data.npz")))
    rng, clouds = np.random.default_rng(0), []
    start = run.on_lanes(data["lanes"], COUNT, rng)
    run.run_scans(rows[BEGIN::run.STRIDE], seen[BEGIN::run.STRIDE], start, run.Field(data["map"]), float(data["rate"]), rng, clouds, power=run.POWER)

    def draw(ax, k):
        scan = k // scans.EVERY
        n = min((scan - BEGIN) // run.STRIDE, len(clouds)) - 1
        ax.plot(*data["lanes"][:, :2].T, ".", color="#D1D5DB", markersize=1)
        cloud, weights = clouds[n] if n >= 0 else (start, None)
        ax.plot(*cloud[np.random.default_rng(1).choice(len(cloud), 1500, p=weights), :2].T, ".", color=run.BLUE, markersize=5, alpha=0.3, label="particles")
        ax.plot(*rows[min(scan, len(rows) - 1), :2], "o", markerfacecolor="none", markeredgecolor=run.ORANGE, markersize=12, markeredgewidth=2, label="the car")
        ax.legend(fontsize=6, loc=(0.42, 0.08))
        ax.set(aspect="equal", xlim=(-15, 415), ylim=(-345, 15))
        ax.set_title(f"{max(0.5 * (n + 1), 0):.1f} s: where could we be?", fontsize=9)

    save_film(run.RESULTS / "carla.gif", [(k, p) for k, p in camera.frames() if 2 * BEGIN <= k <= 2 * BEGIN + SECONDS / 0.05], draw, milliseconds=300)
