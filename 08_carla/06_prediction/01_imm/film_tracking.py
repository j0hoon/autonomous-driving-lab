"""Film the left turn from our car and draw into the picture what the tracker believes: the box, and where the car will be during the next 2 s."""
import argparse
import sys

import carla
import numpy as np
from PIL import Image, ImageDraw

import run
import town
from detector import HALF_LENGTH, HALF_WIDTH, fit_box, heading_of, rotation
from film import picture
from imm import IMM
from sensors import Sensor

SIZE, FOV, HEIGHT, EVERY = (640, 360), 64.0, 1.5, 3
BAND = (95, 300)  # Rows of the picture that are kept: the road, not the sky.
LOOK = -21.0  # The camera looks to the left, where the car comes from [deg].


def to_pixels(points, heights, camera):
    """Places in the picture of points on the map (CARLA's coordinates); None behind the camera."""
    inverse = np.array(camera.get_inverse_matrix())
    along, right, up = (inverse @ np.column_stack([points, heights, np.ones(len(points))]).T)[:3]
    if along.min() < 1.0:
        return None
    focal = SIZE[0] / 2.0 / np.tan(np.deg2rad(FOV / 2.0))
    return np.column_stack([SIZE[0] / 2.0 + focal * right / along, SIZE[1] / 2.0 - focal * up / along])


def save_still(file, pictures, name, colors=64, milliseconds=300):
    """A film of a camera that does not move: what does not change gets the same colour in all pictures, which keeps the file small."""
    still, images = np.median(pictures, axis=0), []
    for one in pictures:
        image = Image.fromarray(np.where((np.abs(one - still).max(axis=2) > 24)[..., None], one, still).astype(np.uint8))
        ImageDraw.Draw(image).text((8, 6), name, fill="white", font_size=16, stroke_width=2, stroke_fill="black")
        images.append(image)
    colours = images[len(images) // 2].quantize(colors - 2).getpalette()[:3 * (colors - 2)] + [37, 99, 235, 234, 88, 12]  # The blue and orange lines are too thin to get a colour otherwise.
    palette = Image.new("P", (1, 1))
    palette.putpalette(colours)
    images = [image.quantize(palette=palette, dither=Image.Dither.NONE) for image in images]
    images[0].save(file, save_all=True, append_images=images[1:], duration=milliseconds, loop=0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    shots, data = [], {}

    def watched(data, scene, ours, other, drive, steps, first):
        """run.record with a camera on our roof."""
        camera = Sensor(ours, "camera.rgb", x=1.6, z=HEIGHT + 0.6, image_size_x=SIZE[0], image_size_y=SIZE[1], fov=FOV, exposure_compensation=-1.0, bloom_intensity=0.0)
        camera.actor.set_transform(carla.Transform(carla.Location(1.6 - ours.rear_offset, 0.0, HEIGHT + 0.6), carla.Rotation(yaw=LOOK)))

        def both(k):
            if k > first and k % 2:  # The world still shows step k - 1, which run.record has written down.
                shots.append((k - 1, picture(camera), camera.actor.get_transform(), ours.frame))
            drive(k)
        try:
            original(data, scene, ours, other, both, steps, first)
        finally:
            camera.actor.stop()
            camera.actor.destroy()

    original, run.record = run.record, watched
    with town.town_world(args.port, town.DOWNTOWN.town, rendering=True) as world:
        world.set_weather(carla.WeatherParameters.ClearNoon)
        run.junction(data, world, "turn", run.SPEEDS["turn"], 300)
    frames = run.load(data, "turn")
    one, heading, films = None, None, []
    shots = shots[-len(frames):]
    for k, ((laser, points, *_), (_, shot, camera, frame)) in enumerate(zip(frames, shots)):
        if one is not None and np.hypot(*one.estimate()[0][2:]) > 2.0:
            vx, vy = one.estimate()[0][2:]
            shape = heading_of(points, np.arctan2(vy, vx) if heading is None else heading)
            heading = shape if heading is None else (heading + shape) / 2.0
        z = points.mean(axis=0) if heading is None else fit_box(points, laser, heading)
        if one is None:
            one = IMM(np.r_[z, 0.0, 0.0], np.diag([1.0, 1.0, 64.0, 64.0]), [0.0, run.RATE, -run.RATE], run.QUIET, run.DT, 0.1, run.SWITCH)
        else:
            one.step(z)
        image = Image.fromarray(shot)
        pen = ImageDraw.Draw(image)
        on_map = lambda xy: np.array([(p.x, p.y) for p in (frame.place(*q).location for q in np.atleast_2d(xy))])
        if heading is not None:
            corners = one.estimate()[0][:2] + np.array([(HALF_LENGTH, HALF_WIDTH), (HALF_LENGTH, -HALF_WIDTH), (-HALF_LENGTH, -HALF_WIDTH), (-HALF_LENGTH, HALF_WIDTH)]) @ rotation(heading).T
            low, high = (to_pixels(on_map(corners), np.full(4, h), camera) for h in (0.1, 1.45))
            if low is not None and high is not None:
                for ring in (low, high):
                    pen.line([tuple(p) for p in (*ring, ring[0])], fill=(37, 99, 235), width=2)
                for a, b in zip(low, high):
                    pen.line([tuple(a), tuple(b)], fill=(37, 99, 235), width=2)
            ahead = to_pixels(on_map([one.forecast(h) for h in np.linspace(0.0, 2.0, 9)]), np.full(9, 0.1), camera)
            if ahead is not None:
                pen.line([tuple(p) for p in ahead], fill=(234, 88, 12), width=3)
        names = ("straight", "left", "right")
        pen.text((8, BAND[1] - 24), "  ".join(f"{name} {100 * weight:.0f}%" for name, weight in zip(names, one.weights)), fill="white", font_size=15, stroke_width=2, stroke_fill="black")
        if k % EVERY == 0:
            films.append(np.array(image)[BAND[0]:BAND[1]])
    save_still(run.RESULTS / "carla.gif", films, "blue: tracked box, orange: next 2 s")
    print(len(films), "pictures", len(frames), len(shots), file=sys.stderr)
