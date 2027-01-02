"""Record the CARLA camera while an over-tuned and a tuned LQR drive into the first downtown bend."""
import argparse

import carla

import run
import town
from bridge import Vehicle
from film import EVERY, Filmed, chase_camera, draw_path, save_film
from sensors import attached
from twin import Compensated, closed_loop

FIRST, LAST = 80.0, 150.0  # Piece of the road that is shown [m].

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films = []
    with town.town_world(args.port, town.DOWNTOWN.town, rendering=True) as world:
        frame, path = town.lane(world, town.DOWNTOWN)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        draw_path(world, path, frame)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            camera = chase_camera(car)
            with attached(camera):
                for drive in (run.design(*run.NERVOUS), Compensated(run.design(*run.TUNED))):
                    filmed = Filmed(car, camera)
                    car.place(-35.0, 0.0)
                    closed_loop(filmed, drive, path, 0.0, run.SPEED, max_time=LAST / run.SPEED)
                    films.append(filmed.frames[round(FIRST / run.SPEED / 0.05 / EVERY):])
        finally:
            car.actor.destroy()
    save_film(run.RESULTS / "carla.gif", films, ("LQR, too aggressive", "LQR, tuned"))
