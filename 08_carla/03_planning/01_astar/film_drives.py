"""Record the CARLA camera: an A* grid path through the parking lot, and an A* route on the lanes of Town05."""
import argparse

import carla

import lane_graph
import lot
import lot_film
import run
import slow_drive
import town
from bridge import Frame, Vehicle


def film_lot(port):
    with town.town_world(port, lot.TOWN, rendering=True) as world, lot.parked(world):
        world.set_weather(carla.WeatherParameters.ClearNoon)
        car = slow_drive.Real(Vehicle(world, frame=lot.frame(), at=lot.START[:2]))
        camera = lot_film.Hanging(world, 21.0, 8.0, 30.0, 21.0, 33.0)
        try:
            points = run.grid_path(run.MARGIN).path
            car.put(*points[0], lot.START[2])
            frames = lot_film.watched(car, camera, every=8, paint=lambda: lot_film.line(world, points, (230, 90, 20), width=0.45))
            slow_drive.drive(car, [(1.0, points)], speeds=(run.SPEED, 1.0), lookahead=run.LOOKAHEAD, max_time=40.0)
        finally:
            lot_film.remove(world, camera)
            car.remove()
    return frames


def film_city(port):
    graph = run.load_city()
    path = run.route_path(graph, lane_graph.search(graph, graph.links(), *run.city_ends(graph)))
    with town.town_world(port, run.CITY, rendering=True) as world:
        world.set_weather(carla.WeatherParameters.ClearNoon)
        car = slow_drive.Real(Vehicle(world, frame=Frame(0.0, 0.0), at=(path.x[0], path.y[0])))
        camera = lot_film.chase_camera(car.car)
        try:
            points = list(zip(path.x[::20], path.y[::20]))
            frames = lot_film.watched(car, camera, every=8, paint=lambda: lot_film.line(world, points, (20, 80, 220), frame=Frame(0.0, 0.0), z=0.1, width=0.2))
            run.drive_route(car, path)
        finally:
            lot_film.remove(world, camera)
            car.remove()
    return frames


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    lot_frames, city_frames = film_lot(args.port), film_city(args.port)
    print(len(lot_frames), len(city_frames))
    count = min(len(lot_frames), len(city_frames), 75)
    lot_film.save_small(run.RESULTS / "carla.gif", [lot_frames[:count], city_frames[:count]], ("A* on a grid", "A* on the lanes"))
