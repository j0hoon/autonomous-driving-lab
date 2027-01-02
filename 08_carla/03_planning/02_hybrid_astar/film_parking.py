"""Record the CARLA camera while the car backs into the free slot, from above and from behind."""
import argparse

import carla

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
    start, legs, options = run.drives(run.load_plans())[f"park {run.FILMED} {run.SAFETY}"]

    def paint():
        for direction, points in legs:
            lot_film.line(world, points[::4], (20, 80, 220) if direction > 0 else (230, 90, 20), width=0.2)

    with town.town_world(args.port, lot.TOWN, rendering=True) as world, lot.parked(world):
        world.set_weather(carla.WeatherParameters.ClearNoon)
        car = slow_drive.Real(Vehicle(world, frame=lot.frame(), at=start[:2]))
        above = lot_film.Hanging(world, 14.0, 50.0, 13.0, 23.0, 49.5)
        behind = lot_film.chase_camera(car.car)
        try:
            films = []
            for camera in (above, behind):
                car.watch = None
                car.put(*start)
                films.append(lot_film.watched(car, camera, every=7, paint=paint))
                slow_drive.drive(car, legs, **options)
        finally:
            lot_film.remove(world, above, behind)
            car.remove()
    print([len(f) for f in films])
    skip = max(len(films[0]) - 85, 0)
    lot_film.save_small(run.RESULTS / "carla.gif", [f[skip:] + f[-1:] * 4 for f in films], ("from above", "from behind"))
