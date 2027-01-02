"""Record the camera while a pedestrian steps out after 3.5 s: once without spare room in the plan, once with it."""
import argparse
import sys

import carla

import run
import town
from bridge import Vehicle
from film import chase_camera, picture, save_film
from longitudinal import RealCar
from sensors import attached

sys.modules["run"] = run
ENTERS, EVERY, STEPS = 3.5, 4, 150


class FilmedCar(RealCar):
    """Keeps a picture of every fourth step once the plan has begun."""

    def start(self, v):
        self.frames, self.count = None, 0
        super().start(v)
        self.frames = []

    def tick(self, ask):
        super().tick(ask)
        self.count += 1
        if self.frames is not None and self.count % EVERY == 0 and self.count < STEPS:
            self.frames.append(picture(self.camera))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films = []
    with town.town_world(args.port, town.DOWNTOWN.town, rendering=True) as world:
        world.set_weather(carla.WeatherParameters.ClearNoon)
        own = Vehicle(world, frame=town.lane(world, town.DOWNTOWN)[0], at=(-30.0, 0.0))
        try:
            car = FilmedCar(own, run.CROSSWALK - run.CROSSING - run.FRONT)
            car.camera = chase_camera(own)
            with attached(car.camera):
                for planner in ("fixed", "spare"):
                    run.cross(car, run.real_walker(car), ENTERS, planner)
                    films.append(car.frames)
        finally:
            own.actor.destroy()
    save_film(run.RESULTS / "carla.gif", films, ("no spare room: goes first", "spare room: waits"), milliseconds=200)
