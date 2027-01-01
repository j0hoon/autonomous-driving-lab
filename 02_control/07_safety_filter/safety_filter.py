from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Limits:
    accel: float = 2.0  # Strongest acceleration of our car.
    brake: float = 5.0  # Braking our car can always deliver.
    lead_brake: float = 8.0  # Strongest braking expected from the car ahead.


def rss_distance(v, v_lead, delay, limits=Limits()):
    """Gap that prevents a crash when the car ahead brakes fully and we react after the delay, equation (2)."""
    fastest = v + limits.accel * delay
    return v * delay + limits.accel * delay**2 / 2.0 + fastest**2 / (2.0 * limits.brake) - v_lead**2 / (2.0 * limits.lead_brake)


def headway_barrier(headway):
    """h = gap - headway * v. Returns h, its rate without our input, and how fast our input lowers it."""
    return lambda gap, v, v_lead: (gap - headway * v, v_lead - v, headway)


def rss_barrier(delay, limits=Limits()):
    """h = gap - RSS distance, assuming that the car ahead brakes as hard as it can. delay = 0 is the stopping distance."""
    return lambda gap, v, v_lead: (gap - rss_distance(v, v_lead, delay, limits), -v, delay + (v + limits.accel * delay) / limits.brake)


def safe_command(wanted, barrier, alpha, limits=Limits()):
    """Closest acceleration to the wanted one that keeps dh/dt >= -alpha h, equation (5)."""
    h, rate, weight = barrier
    bound = (alpha * h + rate) / max(weight, 0.05)  # Near standstill the weight vanishes and sampled control would chatter.
    return float(np.clip(min(wanted, bound), -limits.brake, limits.accel))
