"""Record the CARLA camera behind our car during one drive of the full stack through Town10HD."""
import argparse

import carla
import numpy as np
from PIL import Image

from run import FIRST_SEED, RESULTS
from carla_body import CarlaBody, carla_body
from loop import drive
from sensors import Sensor, attached

SIZE, EVERY = (384, 216), 8  # One picture in 0.4 s, shown twice as fast.


class Filmed:
    """A body that keeps a picture of every eighth step."""

    def __init__(self, body: CarlaBody, camera):
        self.body, self.camera, self.frames, self.count = body, camera, [], 0

    def __getattr__(self, name):
        return getattr(self.body, name)

    def move(self, accel, steer):
        self.body.move(accel, steer)
        self.count += 1
        if self.count % EVERY == 0:
            picture = np.frombuffer(self.camera.read().raw_data, np.uint8).reshape(SIZE[1], SIZE[0], 4)[:, :, 2::-1]
            self.frames.append(Image.fromarray(picture).quantize(40, dither=Image.Dither.NONE))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--seed", type=int, default=FIRST_SEED)
    parser.add_argument("--seconds", type=float, nargs=2, default=(1.0, 33.0))
    args = parser.parse_args()
    with carla_body(args.port, rendering=True) as body:
        body.world.set_weather(carla.WeatherParameters.ClearNoon)
        camera = Sensor(body.car, "camera.rgb", x=-7.0, z=4.0, pitch=-13.0, image_size_x=SIZE[0], image_size_y=SIZE[1], fov=80,
                        exposure_compensation=-1.0, bloom_intensity=0.0)
        with attached(camera):
            filmed = Filmed(body, camera)
            drive(filmed, args.seed, steps=round(args.seconds[1] / 0.05))
    frames = filmed.frames[round(args.seconds[0] / 0.05 / EVERY):]
    frames[0].save(RESULTS / "carla.gif", save_all=True, append_images=frames[1:], duration=200, loop=0)
