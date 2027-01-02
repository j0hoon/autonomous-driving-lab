"""Film a steering test on the highway with other cars in the neighbouring lanes. Shared by the steering topics."""
import carla

import town
from bridge import Vehicle
from film import Filmed, chase_camera, draw_path, save_film
from sensors import attached
from twin import closed_loop

OTHERS = (("vehicle.audi.tt", 3.5, 16.0), ("vehicle.nissan.patrol", -3.5, 24.0), ("vehicle.mercedes.coupe", 3.5, 42.0))  # Model, lane [m], lead [m].


class Accompanied(Filmed):
    """Filmed car whose neighbours keep their distance ahead of it from the moment the test starts."""

    def __init__(self, car, camera, others):
        super().__init__(car, camera)
        self.others = others
        self.start = self.begin

    def begin(self, y, v):
        self.car.start(y, v)
        for actor, (_, lane, lead) in zip(self.others, OTHERS):
            actor.set_transform(self.car.frame.place(lead, lane, z=0.3))
            actor.enable_constant_velocity(carla.Vector3D(v, 0.0, 0.0))


def film(port, file, drives, seconds, lost=2.5, size=(304, 170)):
    """`drives` are (name, controller, starting error, speed), shown next to each other until the first one ends."""
    films = []
    with town.town_world(port, town.STRAIGHT.town, rendering=True) as world:
        world.set_weather(carla.WeatherParameters.ClearNoon)
        frame, path = town.lane(world, town.STRAIGHT)
        draw_path(world, path, frame)
        actors, library = [], world.get_blueprint_library()
        try:
            car = Vehicle(world, frame=frame, at=(-30.0, 0.0))
            actors.append(car.actor)
            for name, lane, lead in OTHERS:
                actors.append(world.spawn_actor(library.find(name), frame.place(lead + 20.0, lane, z=0.5)))
            camera = chase_camera(car, size)
            with attached(camera):
                for _, controller, y0, v in drives:
                    filmed = Accompanied(car, camera, actors[1:])
                    closed_loop(filmed, controller, path, y0, v, max_time=seconds, lost=lost)
                    films.append(filmed.frames)
        finally:
            for actor in actors:
                actor.destroy()
    save_film(file, films, [name for name, *_ in drives], colors=64)
