"""Record the CARLA camera: PID without and with the derivative term on the highway."""
import argparse

import run
from companions import film

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    drives = [(f"kd = {kd:g}", run.pid(0.2, kd), 0.2, 10.0) for kd in (0.0, run.SAFE)]
    film(parser.parse_args().port, run.RESULTS / "carla.gif", drives, seconds=10.0)
