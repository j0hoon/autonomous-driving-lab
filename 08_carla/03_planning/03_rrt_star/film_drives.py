"""Record the CARLA camera above the lot while the car follows a path of RRT and one of RRT*."""
import argparse

import carla
import numpy as np

import run  # First: it adds the folders of the next ones to the path.
import lot
import lot_film
import slow_drive
import town
from bridge import Vehicle

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films = []
    with np.load(run.RESULTS / "trees.npz") as trees, town.town_world(args.port, lot.TOWN, rendering=True) as world, lot.parked(world):
        world.set_weather(carla.WeatherParameters.ClearNoon)
        car = slow_drive.Real(Vehicle(world, frame=lot.frame(), at=(21.0, 4.0)))
        camera = lot_film.Hanging(world, 21.0, -6.0, 34.0, 21.0, 24.0)
        try:
            for name in ("RRT", run.FIXED):
                car.watch = None
                path = trees[f"{name}|{run.FILMED}|path"]
                films.append(lot_film.watched(car, camera, every=8, paint=lambda path=path: lot_film.line(world, path, (230, 90, 20), width=0.45)))
                car.watch, look = None, car.watch
                wait = car.put
                car.put = lambda *pose: (wait(*pose), setattr(car, "watch", look))
                run.drive(car, path)
                car.put = wait
        finally:
            lot_film.remove(world, camera)
            car.remove()
    print([len(f) for f in films])
    longest = min(max(len(f) for f in films), 80)
    lot_film.save_small(run.RESULTS / "carla.gif", [(f + f[-1:] * longest)[:longest] for f in films], ("RRT", "RRT*"))
