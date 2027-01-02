"""Record the CARLA camera: Stanley with a gain that is too high and with a good one on the highway."""
import argparse

import run
from companions import film

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    drives = [(f"k = {k:g}", run.stanley(k), 0.5, 10.0) for k in (45.0, 2.0)]
    film(parser.parse_args().port, run.RESULTS / "carla.gif", drives, seconds=8.0)
