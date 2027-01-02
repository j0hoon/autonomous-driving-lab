"""Record a camera above the car while the PID of chapter 02 and the compensated one drive the same downtown bend."""
import argparse

import carla

import run
import town
from bridge import Vehicle
from film import EVERY, SIZE, Filmed, draw_path, save_film
from sensors import Sensor, attached
from twin import closed_loop

SPEED = 10.0
FIRST, LAST = 80.0, 135.0  # Piece of the road that is shown [m].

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
            above = Sensor(car, "camera.rgb", x=2.5, z=9.0, pitch=-90.0, image_size_x=SIZE[0], image_size_y=SIZE[1], fov=70, exposure_compensation=-1.0, bloom_intensity=0.0)
            with attached(above):
                for kind in ("old", "tuned"):
                    filmed = Filmed(car, above)
                    car.place(-35.0, 0.0)
                    closed_loop(filmed, run.controller(SPEED, kind, "PID"), path, 0.0, SPEED, max_time=LAST / SPEED)
                    films.append(filmed.frames[round(FIRST / SPEED / 0.05 / EVERY):])
        finally:
            car.actor.destroy()
    save_film(run.RESULTS / "carla.gif", films, ("PID of chapter 02", "PID, told about the bend"))
