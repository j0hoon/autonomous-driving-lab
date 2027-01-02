"""Record the chase camera while the CARLA car follows the best and the worst choice of sides."""
import argparse

import carla

import run
import town
from bridge import Vehicle
from film import EVERY, Filmed, chase_camera, save_film
from sensors import attached
from street import SPEED, as_path, driver, plans
from twin import closed_loop

FIRST, LAST = 25.0, 150.0  # Piece of the street that is shown [m].

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films, things = [], []
    with town.town_world(args.port, town.DOWNTOWN.town, rendering=True) as world:
        world.set_weather(carla.WeatherParameters.ClearNoon)
        frame, path = town.lane(world, town.DOWNTOWN)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            things, parked, works = run.furnish(world, frame, path, "wide")
            answers = plans(path, parked, works)
            ranked = sorted((a for a in answers.values() if a), key=lambda a: a[1])
            camera = chase_camera(car)
            with attached(camera):
                for d, _ in (ranked[0], ranked[-1]):
                    plan, filmed = as_path(path, d), Filmed(car, camera)
                    car.place(-35.0, 0.0)
                    closed_loop(filmed, driver(), plan, 0.0, SPEED, max_time=LAST / SPEED)
                    films.append(filmed.frames[round(FIRST / SPEED / 0.05 / EVERY)::2])
        finally:
            for actor in (car.actor, *things):
                actor.destroy()
    save_film(run.RESULTS / "carla.gif", films, ("best choice", "worst choice"), colors=36, milliseconds=250)
