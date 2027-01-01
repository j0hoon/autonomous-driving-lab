from dataclasses import dataclass, replace

import numpy as np


@dataclass(frozen=True)
class Driver:
    wanted_speed: float = 30.0
    headway: float = 1.2
    accel: float = 1.0
    brake: float = 1.5
    min_gap: float = 2.0


def idm(v, gap, v_lead, p=Driver()):
    """Acceleration of the Intelligent Driver Model, equations (1) and (2)."""
    wanted_gap = p.min_gap + np.maximum(0.0, v * p.headway + v * (v - v_lead) / (2.0 * np.sqrt(p.accel * p.brake)))
    return p.accel * (1.0 - (v / p.wanted_speed) ** 4 - (wanted_gap / gap) ** 2)


def equilibrium_gap(v, p=Driver()):
    return (p.min_gap + v * p.headway) / np.sqrt(1.0 - (v / p.wanted_speed) ** 4)


def sensitivities(v, p=Driver()):
    """Partial derivatives of the acceleration at equilibrium: to the gap, the own speed and the closing speed."""
    gap = equilibrium_gap(v, p)
    wanted = p.min_gap + v * p.headway
    to_gap = 2.0 * p.accel * wanted**2 / gap**3
    to_closing = -p.accel * wanted * v / (np.sqrt(p.accel * p.brake) * gap**2)
    to_speed = -4.0 * p.accel * v**3 / p.wanted_speed**4 - 2.0 * p.accel * wanted * p.headway / gap**2
    return to_gap, to_speed, to_closing


def wave_gain(v, omega, p=Driver()):
    """How much one car amplifies a small speed oscillation of the car ahead, equation (4)."""
    to_gap, to_speed, to_closing = sensitivities(v, p)
    return np.sqrt((to_gap**2 + (to_closing * omega) ** 2) / ((to_gap - omega**2) ** 2 + ((to_speed + to_closing) * omega) ** 2))


def stability_margin(v, p=Driver()):
    """Positive when waves of every length fade along the line of cars, equation (7)."""
    to_gap, to_speed, to_closing = sensitivities(v, p)
    return to_speed**2 + 2.0 * to_speed * to_closing - 2.0 * to_gap


def critical_accel(v, p=Driver()):
    """Smallest acceleration parameter that keeps traffic at speed v stable."""
    low, high = 0.01, 20.0
    for _ in range(50):
        middle = (low + high) / 2.0
        low, high = (low, middle) if stability_margin(v, replace(p, accel=middle)) > 0.0 else (middle, high)
    return high
