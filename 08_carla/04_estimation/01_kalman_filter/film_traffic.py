"""Record the CARLA camera behind one of the cars, and what two filters make of its GNSS readings."""
import argparse
import pathlib
import sys

import numpy as np

import run
import traffic

sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "02_ekf_ukf"))
from panel import Cameraman, save_film

SEED, CHOSEN, SECONDS = 1, 3, (8.0, 36.0)

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    camera = Cameraman(0.5, CHOSEN)
    drives = traffic.record(args.port, run.GPS_STD, SEED, seconds=SECONDS[1], film=camera)
    drive = list(drives.values())[CHOSEN]
    std, tau, _ = run.acceleration([d for key, d in run.load(run.RESULTS / "data.npz").items() if key.startswith(f"{run.TUNING}_")])
    cases = (("2 states, measured accel. std", run.RED, run.run_filter(drive, *run.constant_velocity(run.DT, std), 0.0)),
             ("3 states", run.GREEN, run.run_filter(drive, *run.correlated(std, tau), std)))
    t = run.DT * np.arange(1, len(drive))

    def draw(ax, k):
        n = min(k // 2, len(t) - 1)
        ax.plot(t[:n], (drive[1:, 2] - drive[1:, 0])[:n], ".", color="#9CA3AF", markersize=2, label="GNSS")
        for name, color, r in cases:
            ax.plot(t[:n], r[:n, 0], color=color, linewidth=1.5, label=name)
            ax.fill_between(t[:n], -2 * r[:n, 2], 2 * r[:n, 2], color=color, alpha=0.12)
        ax.set(xlim=(t[n] - 12, t[n] + 0.5), ylim=(-5, 5))
        ax.set_title(f"position error [m], {drive[n + 1, 1]:.0f} m/s", fontsize=9)
        ax.legend(fontsize=6, loc="upper left")

    save_film(run.RESULTS / "carla.gif", [(k, p) for k, p in camera.frames() if k * 0.05 > SECONDS[0]], draw)
