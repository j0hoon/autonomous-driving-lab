"""Record the CARLA camera behind our car during one drive of the full stack through Town10HD."""
import argparse
import pathlib

import carla

from run import RESULTS
from carla_body import CarlaBody, carla_body
from film import picture, save_film
from loop import drive
from sensors import Sensor, attached

SIZE, EVERY, SEED = (288, 162), 12, 5003  # One picture in 0.6 s, shown three times as fast. In this drive we yield to both.


class Filmed:
    """A body that keeps a picture of every `EVERY`-th step."""

    def __init__(self, body: CarlaBody, camera):
        self.body, self.camera, self.frames, self.count = body, camera, [], 0

    def __getattr__(self, name):
        return getattr(self.body, name)

    def move(self, accel, steer):
        self.body.move(accel, steer)
        self.count += 1
        if self.count % EVERY == 0:
            self.frames.append(picture(self.camera))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--seed", type=int, default=SEED)
    parser.add_argument("--seconds", type=float, nargs=2, default=(1.0, 36.0))
    parser.add_argument("--size", type=int, nargs=2, default=SIZE)
    parser.add_argument("--colors", type=int, default=48)
    parser.add_argument("--out", type=pathlib.Path, default=RESULTS / "carla.gif")
    args = parser.parse_args()
    with carla_body(args.port, rendering=True) as body:
        body.world.set_weather(carla.WeatherParameters.ClearNoon)
        camera = Sensor(body.car, "camera.rgb", x=-7.0, z=4.0, pitch=-13.0, image_size_x=args.size[0], image_size_y=args.size[1], fov=80,
                        exposure_compensation=-1.0, bloom_intensity=0.0)
        with attached(camera):
            filmed = Filmed(body, camera)
            drive(filmed, args.seed, steps=round(args.seconds[1] / 0.05))
    save_film(args.out, [filmed.frames[round(args.seconds[0] / 0.05 / EVERY):]], [""], colors=args.colors, milliseconds=200)
