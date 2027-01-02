"""GIFs of chapter 08-04: the CARLA camera on the left, what the filter knows on the right."""
import carla
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

SIZE = (400, 225)


class Cameraman:
    """Given to a recorder as `film`: follows one car and keeps a picture every `interval` seconds."""

    def __init__(self, interval=0.5, chosen=0, back=-7.5, height=4.2, pitch=-14.0):
        self.interval, self.chosen, self.place = interval, chosen, carla.Transform(carla.Location(back, 0.0, height), carla.Rotation(pitch=pitch))
        self.pictures, self.steps, self.camera = {}, {}, None

    def __call__(self, world, cars, k):
        if self.camera is None:
            world.set_weather(carla.WeatherParameters.ClearNoon)
            blueprint = world.get_blueprint_library().find("sensor.camera.rgb")
            for key, value in dict(image_size_x=SIZE[0], image_size_y=SIZE[1], fov=85, exposure_compensation=-1.0, bloom_intensity=0.0, sensor_tick=self.interval).items():
                blueprint.set_attribute(key, str(value))
            self.camera = world.spawn_actor(blueprint, self.place, cars[self.chosen].actor)
            self.camera.listen(self.keep)
        self.steps[world.get_snapshot().frame] = k

    def keep(self, data):
        self.pictures[data.frame] = np.frombuffer(data.raw_data, np.uint8).reshape(data.height, data.width, 4)[:, :, 2::-1].copy()

    def close(self):
        if self.camera:
            self.camera.stop()
            self.camera.destroy()

    def frames(self):
        """Pairs of control step and picture."""
        return [(self.steps[f], self.pictures[f]) for f in sorted(self.pictures) if f in self.steps]


def save_film(file, frames, draw, width=330, milliseconds=200):
    """`draw(ax, k)` paints the right-hand panel for step k."""
    sheets = []
    for k, picture in frames:
        fig, ax = plt.subplots(figsize=(width / 80.0, SIZE[1] / 80.0), dpi=80)
        draw(ax, k)
        ax.tick_params(labelsize=7)
        fig.tight_layout(pad=0.4)
        fig.canvas.draw()
        side = np.asarray(fig.canvas.buffer_rgba())[:SIZE[1], :, :3]
        plt.close(fig)
        sheets.append(Image.fromarray(np.hstack([picture, side])))
    shrink(file, sheets, milliseconds)


# The lines of the panel keep their colours; only the camera picture is reduced freely.
INKS = [base for c in ("#2563EB", "#EA580C", "#DC2626", "#059669", "#111827", "#6B7280")
        for base in (np.array([int(c[i:i + 2], 16) for i in (1, 3, 5)]),)]
FIXED = [tuple(int(v) for v in 255 - share * (255 - ink)) for ink in INKS for share in (1.0, 0.5, 0.15)] + [(255, 255, 255)]


def reduce(sheet, colors):
    picture = sheet.crop((0, 0) + SIZE).quantize(colors, dither=Image.Dither.NONE).convert("RGB")
    used = [c for _, c in picture.getcolors()]
    palette = Image.new("P", (1, 1))
    flat = [v for c in used + FIXED for v in c]
    palette.putpalette(flat + flat[:3] * (256 - len(flat) // 3))
    both = sheet.copy()
    both.paste(picture, (0, 0))
    return both.quantize(palette=palette, dither=Image.Dither.NONE)


def shrink(file, sheets, milliseconds, limit=1.45e6):
    """Save with fewer colours, then with fewer pictures, until the file is small enough."""
    for skip, colors in ((1, 40), (1, 24), (1, 16), (2, 24), (2, 16), (3, 16)):
        some = [reduce(s, colors) for s in sheets[::skip]]
        some[0].save(file, save_all=True, append_images=some[1:], duration=milliseconds * skip, loop=0, optimize=True)
        if file.stat().st_size < limit:
            break
    print(file.name, len(some), "frames", colors, "colours", round(file.stat().st_size / 1e6, 2), "MB")
