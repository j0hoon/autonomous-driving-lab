"""From the laser points on a car to the position of its centre."""
import numpy as np

HALF_LENGTH, HALF_WIDTH = 2.396, 0.95  # Body of the car we look at. CARLA's own box is 1.08 wide because it includes the mirrors.


def rotation(angle):
    return np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])


def mean_of_points(points):
    return points.mean(axis=0)


def fit_box(points, sensor, heading):
    """Centre of a box of known size and heading whose near faces touch the points, equation (2)."""
    turn = rotation(heading)
    local, eye = (points - sensor) @ turn, np.zeros(2)
    centre = np.zeros(2)
    for axis, half in enumerate((HALF_LENGTH, HALF_WIDTH)):
        low, high = np.percentile(local[:, axis], (2, 98))
        if low > eye[axis]:  # The sensor looks at the lower face.
            centre[axis] = low + half
        elif high < eye[axis]:
            centre[axis] = high - half
        else:  # It looks past both ends: the points show the whole side.
            centre[axis] = (low + high) / 2.0
    return sensor + turn @ centre
