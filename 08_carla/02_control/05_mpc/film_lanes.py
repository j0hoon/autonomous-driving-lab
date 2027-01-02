"""Record the CARLA camera while LQR and MPC change lanes at once to pass a car that stands on the highway."""
import argparse

import carla

import run
import town
from adlab.path import straight
from bridge import Vehicle
from film import Filmed, chase_camera, save_film
from sensors import attached
from twin import closed_loop

LANE, STOPPED = 3.5, 34.0  # Our first lane, and where the middle of the other car stands in it [m].

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=2000)
    args = parser.parse_args()
    films = []
    with town.town_world(args.port, town.STRAIGHT.town, rendering=True) as world:
        frame, _ = town.lane(world, town.STRAIGHT)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        other = world.get_blueprint_library().find("vehicle.audi.etron")
        other.set_attribute("color", "180,30,30")
        for name in ("LQR", "wheel"):
            stopped = world.spawn_actor(other, frame.place(STOPPED, LANE, z=0.5))
            stopped.apply_control(carla.VehicleControl(hand_brake=True))
            car = Vehicle(world, frame=frame, at=(-30.0, LANE))
            try:
                with attached(camera := chase_camera(car)):
                    filmed = Filmed(car, camera)
                    closed_loop(filmed, run.CONTROLLERS[name][2](), straight(140.0), LANE, run.SPEED, max_time=7.0, lost=12.0)
                    films.append(filmed.frames)
            finally:
                car.actor.destroy()
                stopped.destroy()
    save_film(run.RESULTS / "carla.gif", films, ("LQR, knows no limits", "MPC, knows the limits"))
