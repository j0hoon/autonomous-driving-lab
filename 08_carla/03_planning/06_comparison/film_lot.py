"""Record the chase camera while the CARLA car follows the paths of A* and of Hybrid A* through the full parking lot."""
import argparse

import carla
import numpy as np

import run
import lot
import slow_drive
import town
from bridge import Vehicle
from film import chase_camera, picture, save_film
from sensors import attached

SHOWN, STRIDE, AFTER = ("A*", "Hybrid A*"), 10, 6  # Planners; control steps between two pictures; pictures the camera stays after the end.

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films, names = [], []
    with town.town_world(args.port, lot.TOWN, rendering=True) as world, lot.parked(world) as boxes:
        world.set_weather(carla.WeatherParameters.ClearNoon)
        place = lot.Lot(np.array([0.0, 0.0, *lot.SIZE]), boxes)
        vehicle = Vehicle(world, frame=lot.frame(), at=lot.START[:2])
        car, camera = slow_drive.Real(vehicle), chase_camera(vehicle)
        try:
            with attached(camera):
                for name in SHOWN:
                    frames, count = [], [0]

                    def watch():
                        count[0] += 1
                        if count[0] % STRIDE == 0:
                            frames.append(picture(camera))

                    points = run.lot_plan(place, name)[0]
                    car.watch = None
                    car.put(*points[0], lot.START[2])
                    car.watch = watch
                    rows = run.follow(car, run.controller("Pure Pursuit", run.LOT_SPEED, "old"), points, place)
                    for _ in range(AFTER * STRIDE):
                        car.roll(0.0, car.last)
                    car.watch = None
                    films.append(frames)
                    names.append(name + (": collision" if car.touched else ""))
        finally:
            car.remove()
    longest = max(map(len, films))
    save_film(run.RESULTS / "carla.gif", [f + [f[-1]] * (longest - len(f)) for f in films], names, colors=26, milliseconds=250)
