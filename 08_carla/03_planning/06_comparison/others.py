"""The run.py of two neighbouring topics. They need other names here, because this folder has a run.py too."""
import importlib.util
import pathlib


def topic(folder):
    spec = importlib.util.spec_from_file_location(f"topic_{folder}", pathlib.Path(__file__).parents[1] / folder / "run.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


Counted = topic("03_rrt_star").Counted  # Counts the free area once where grown boxes overlap; rrt() itself counts it several times.
_street = topic("05_path_optimization")
furnish, draw_street = _street.furnish, _street.draw_street
