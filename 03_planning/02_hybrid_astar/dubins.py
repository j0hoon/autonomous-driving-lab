import numpy as np


def _mod(angle):
    return angle % (2.0 * np.pi)


def candidates(start, goal, radius):
    """Yield (turn signs, segment lengths) of the four curve-straight-curve words."""
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    d, direction = np.hypot(dx, dy) / radius, np.arctan2(dy, dx)
    a, b = start[2] - direction, goal[2] - direction
    sa, ca, sb, cb = np.sin(a), np.cos(a), np.sin(b), np.cos(b)
    for signs, squared in [
        ((1, 0, 1), 2.0 + d**2 - 2.0 * np.cos(a - b) + 2.0 * d * (sa - sb)),
        ((-1, 0, -1), 2.0 + d**2 - 2.0 * np.cos(a - b) + 2.0 * d * (sb - sa)),
        ((1, 0, -1), -2.0 + d**2 + 2.0 * np.cos(a - b) + 2.0 * d * (sa + sb)),
        ((-1, 0, 1), -2.0 + d**2 + 2.0 * np.cos(a - b) - 2.0 * d * (sa + sb)),
    ]:
        if squared < 0.0:
            continue
        p = np.sqrt(squared)
        if signs == (1, 0, 1):
            heading = np.arctan2(cb - ca, d + sa - sb)
        elif signs == (-1, 0, -1):
            heading = np.arctan2(ca - cb, d - sa + sb)
        elif signs == (1, 0, -1):
            heading = np.arctan2(-ca - cb, d + sa + sb) - np.arctan2(-2.0, p)
        else:
            heading = np.arctan2(ca + cb, d - sa - sb) - np.arctan2(2.0, p)
        yield signs, radius * np.array([_mod(signs[0] * (heading - a)), p, _mod(signs[2] * (b - heading))])


def advance(pose, curvature, length):
    """Move along a constant-curvature arc. length may be an array and may be negative."""
    x, y, yaw = pose
    turn = curvature * length
    chord = length * np.sinc(turn / (2.0 * np.pi))
    return x + chord * np.cos(yaw + turn / 2.0), y + chord * np.sin(yaw + turn / 2.0), yaw + turn


def sample(start, signs, lengths, radius, spacing=0.25):
    poses, pose = [np.array(start, dtype=float)[None]], tuple(start)
    for sign, length in zip(signs, lengths):
        s = np.linspace(0.0, length, max(2, int(np.ceil(length / spacing)) + 1))[1:]
        x, y, yaw = advance(pose, sign / radius, s)
        poses.append(np.column_stack([x, y, np.broadcast_to(yaw, s.shape)]))
        pose = tuple(poses[-1][-1])
    return np.concatenate(poses)
