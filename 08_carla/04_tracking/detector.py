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


ANGLES = np.deg2rad(np.arange(0.0, 90.0, 1.0))
AXES = np.array([[np.cos(ANGLES), np.sin(ANGLES)], [-np.sin(ANGLES), np.cos(ANGLES)]])


def heading_of(points, course):
    """Heading of the rectangle whose sides the points hug best, equation (4). A box looks the same after a quarter turn; `course` picks one."""
    along = np.einsum("ni,aik->nak", points - points.mean(axis=0), AXES)
    low, high = np.percentile(along, (1, 99), axis=0)
    distance = np.minimum(np.abs(along - low), np.abs(high - along)).min(axis=1)
    angle = ANGLES[np.argmax((1.0 / np.maximum(distance, 0.1)).sum(axis=0))]
    return angle + np.pi / 2.0 * np.round((course - angle) / (np.pi / 2.0))
