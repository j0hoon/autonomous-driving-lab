"""Record the chase camera of a CARLA car and put drives side by side in a small GIF."""
import carla
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

from sensors import Sensor

SIZE, EVERY = (304, 170), 5  # Pixels of one picture, and control steps between two pictures.


class Filmed:
    """A car that keeps a camera picture of every `EVERY`-th step."""

    def __init__(self, car, camera):
        self.car, self.camera, self.frames, self.count = car, camera, [], 0
        self.start, self.state, self.wheel_angle = car.start, car.state, car.wheel_angle

    def tick(self, accel, steer):
        self.car.tick(accel, steer)
        self.count += 1
        if self.count % EVERY == 0:
            self.frames.append(picture(self.camera))


def picture(camera):
    """The camera's view of the current step as an RGB array."""
    data = camera.read()
    return np.frombuffer(data.raw_data, np.uint8).reshape(data.height, data.width, 4)[:, :, 2::-1].copy()  # CARLA frees the buffer.


def draw_path(world, path, frame):
    """Blue line on the road, for the camera only."""
    points = [frame.place(x, y, z=0.05).location for x, y in zip(path.x[::10], path.y[::10])]
    for a, b in zip(points, points[1:]):
        world.debug.draw_line(a, b, 0.05, carla.Color(20, 80, 220), 0.0)


def chase_camera(car, size=SIZE):
    return Sensor(car, "camera.rgb", x=-7.0, z=4.0, pitch=-15.0, image_size_x=size[0], image_size_y=size[1], fov=75,
                  exposure_compensation=-1.0, bloom_intensity=0.0)


def save_film(file, films, names, colors=48, milliseconds=250):
    """One GIF with the films next to each other, as long as the shortest. `films` are lists of pictures of equal height."""
    sheets = []
    for pictures in zip(*films):
        sheet, left = Image.fromarray(np.hstack(pictures)).filter(ImageFilter.MedianFilter(3)), 8  # Specks on the road cost most of the file.
        for one, name in zip(pictures, names):
            ImageDraw.Draw(sheet).text((left, 6), name, fill="white", font_size=16, stroke_width=2, stroke_fill="black")
            left += one.shape[1]
        sheets.append(sheet.quantize(colors, dither=Image.Dither.NONE))
    sheets[0].save(file, save_all=True, append_images=sheets[1:], duration=milliseconds, loop=0)
