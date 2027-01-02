"""Record the CARLA camera while the car passes stopped and slow cars, with 33 offsets and with the three lane centres."""
import argparse

import carla
import numpy as np

import run
import town
from bridge import Vehicle
from film import chase_camera, picture, save_film
from sensors import attached

EVERY = 14


class Watched:
    """A Vehicle that keeps a picture of every few steps."""

    def __init__(self, car, camera):
        self.car, self.camera, self.frames, self.count = car, camera, [], 0
        self.start, self.state = car.start, car.state

    def tick(self, accel, steer):
        self.car.tick(accel, steer)
        self.count += 1
        if self.count % EVERY == 0:
            self.frames.append(picture(self.camera))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films = []
    with town.town_world(args.port, town.STRAIGHT.town, rendering=True) as world, np.load(run.RESULTS / "plans.npz") as plans:
        world.set_weather(carla.WeatherParameters.ClearNoon)
        frame, _ = town.lane(world, town.STRAIGHT)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        traffic = run.Traffic(world, frame, run.scene())
        camera = chase_camera(car)
        try:
            with attached(camera):
                for count in (33, 0):
                    filmed = Watched(car, camera)
                    run.follow_plan(filmed, plans[f"{count}|rows"], run.road_with(run.scene()), traffic)
                    films.append(filmed.frames)
        finally:
            traffic.remove()
            car.actor.destroy()
    print([len(f) for f in films])
    save_film(run.RESULTS / "carla.gif", [f[3:43] for f in films], ("33 offsets", "lane centres only"), colors=32)
