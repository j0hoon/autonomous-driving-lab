"""Record the CARLA camera over the hill and under the railway, and where the filter believes the car is."""
import argparse
import pathlib
import sys

import numpy as np

import run  # Before drive, which puts a folder with another run.py on the path.
import drive

sys.path.insert(0, str(pathlib.Path(__file__).parents[1] / "02_ekf_ukf"))
from panel import Cameraman, save_film

SEED = 1

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    camera = Cameraman(1.0)
    raw = drive.record(args.port, "city", film=camera)
    first = len(raw) - len(run.moving(raw)) + 1
    truth = run.truth_of(run.moving(raw))
    begin, end = run.under_rail(truth[0])
    rows = run.estimate((truth, SEED, (begin, end), 1.0))
    real = truth[0][run.GPS_EVERY::run.GPS_EVERY][:len(rows)]
    guess, own, angle = real - rows[:, :3], rows[:, 15:17], np.linspace(0.0, 2.0 * np.pi, 40)

    def draw(ax, k):
        second = min(max((k - first) // run.GPS_EVERY, 0), len(rows) - 1)
        x, y, z = real[second]
        ax.plot(*real[:, :2].T, color="#D1D5DB", linewidth=4)
        ax.plot(x, y, "s", color=run.GRAY, markersize=6, label="car")
        ax.plot(*guess[:second + 1, :2].T, color=run.BLUE, linewidth=1.5, label="ESKF")
        ax.plot(guess[second, 0] + 2 * own[second, 0] * np.cos(angle), guess[second, 1] + 2 * own[second, 1] * np.sin(angle), color=run.BLUE, linewidth=1)
        lost = begin < second + 1 <= end
        ax.set(aspect="equal", xlim=(x - 75, x + 75), ylim=(y - 50, y + 50))
        ax.set_title(f"{f'no GNSS for {second + 1 - begin} s' if lost else 'GNSS once per second'}, height {z:.0f} m", fontsize=9, color=run.RED if lost else "#111827")
        ax.legend(fontsize=6, loc="upper left")

    save_film(run.RESULTS / "carla.gif", [(k, p) for k, p in camera.frames() if k >= first], draw)
