"""Record the CARLA camera: the same downtown bend at the same speed with CARLA's tyres and with those of a dry road."""
import argparse

import carla

import run
import town
from bridge import Vehicle
from film import EVERY, Filmed, chase_camera, save_film
from pure_pursuit import PurePursuit
from replay import CAR
from sensors import attached
from twin import Compensated, closed_loop

SPEED, FIRST, LAST = 22.0, 70.0, 190.0  # Piece of the road that is shown [m].

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args, films = parser.parse_args(), []
    with town.town_world(args.port, town.DOWNTOWN.town, rendering=True) as world:
        frame, path = town.lane(world, town.DOWNTOWN)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
        try:
            camera = chase_camera(car)
            with attached(camera):
                for friction in (run.DRY, run.DEFAULT):
                    run.set_friction(car, friction)
                    filmed, where = Filmed(car, camera), []
                    controller = Compensated(PurePursuit(CAR.wheelbase, 0.6 * SPEED))
                    closed_loop(filmed, lambda s, p: (where.append(p.s[p.nearest_index(s)]), controller(s, p))[1], path, 0.0, SPEED, lost=8.0, max_time=15.0)
                    films.append([one for one, s in zip(filmed.frames, where[EVERY - 1::EVERY]) if FIRST < s < LAST])
        finally:
            car.actor.destroy()
    save_film(run.RESULTS / "carla.gif", films, [f"{SPEED:g} m/s, friction {f:g}" for f in (run.DRY, run.DEFAULT)], colors=64)
