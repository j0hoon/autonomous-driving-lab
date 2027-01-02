"""Record the CARLA camera: Pure Pursuit looking too close and far enough on the highway."""
import argparse

import run
from companions import film

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    drives = [(f"lookahead {ld:g} m", run.pursuit(ld), 0.5, 10.0) for ld in (1.7, 5.0)]
    film(parser.parse_args().port, run.RESULTS / "carla.gif", drives, seconds=8.0)
