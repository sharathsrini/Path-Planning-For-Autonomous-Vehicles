"""The truck and its trailers. Every dimension here is made up for this demo."""
import math
from dataclasses import dataclass, field, replace

import numpy as np

from . import core

# Hitch and trailer lengths used by default, front to back. The first three are
# the ones the steady-circle test pins down.
HITCHES = (0.6, 0.4, 0.4, 0.4, 0.4)
TRAILERS = (1.5, 1.6, 1.4, 1.5, 1.5)

WIDTH = 0.8           # truck and trailers
TRUCK_FRONT = 1.4     # truck nose, ahead of its rear axle
TRUCK_BACK = 0.4      # truck tail, behind its rear axle
WHEELBASE = 1.2
STEER_MAX = math.radians(40.0)
JOINT_MAX = math.radians(75.0)
TRAILER_BACK = 0.3    # trailer box behind its axle
DRAWBAR = 0.5         # gap from the hitch to the trailer box
DRAWBAR_WIDTH = 0.1


@dataclass(frozen=True)
class Train:
    hitches: tuple = HITCHES[:3]    # a[i]: hitch behind axle i
    trailers: tuple = TRAILERS[:3]  # L[i]: axle of trailer i+1 behind that hitch
    width: float = WIDTH
    wheelbase: float = WHEELBASE
    steer_max: float = STEER_MAX
    joint_max: float = JOINT_MAX
    a: np.ndarray = field(init=False, repr=False, compare=False)
    L: np.ndarray = field(init=False, repr=False, compare=False)
    rects: np.ndarray = field(init=False, repr=False, compare=False)

    def __post_init__(self):
        if len(self.hitches) != len(self.trailers):
            raise ValueError("one hitch per trailer")
        if any(v <= DRAWBAR for v in self.trailers) or any(v < TRAILER_BACK for v in self.hitches):
            raise ValueError("trailer or hitch too short for its body")
        half = self.width / 2
        rects = [[0, -TRUCK_BACK, TRUCK_FRONT, half]]
        for i, length in enumerate(self.trailers, start=1):
            rects.append([i, -TRAILER_BACK, length - DRAWBAR, half])
            rects.append([i, length - DRAWBAR, length, DRAWBAR_WIDTH / 2])
        object.__setattr__(self, "a", np.array(self.hitches, dtype=float))
        object.__setattr__(self, "L", np.array(self.trailers, dtype=float))
        object.__setattr__(self, "rects", np.array(rects, dtype=float))

    @classmethod
    def standard(cls, count):
        """The default train with 0 to 5 trailers."""
        return cls(HITCHES[:count], TRAILERS[:count])

    @classmethod
    def uniform(cls, count, trailer, hitch):
        """Equal trailers, as set by the sliders on the page."""
        return cls((hitch,) * count, (trailer,) * count)

    @property
    def count(self):
        return len(self.trailers)

    @property
    def length(self):
        """Nose to tail when straight."""
        tail = TRAILER_BACK if self.count else TRUCK_BACK
        return TRUCK_FRONT + sum(self.hitches) + sum(self.trailers) + tail

    @property
    def curvature_max(self):
        return math.tan(self.steer_max) / self.wheelbase

    def with_longer_trailer(self, index, factor):
        lengths = list(self.trailers)
        lengths[index] *= factor
        return replace(self, trailers=tuple(lengths))

    def straight(self, x, y, heading):
        """A state with every body in line."""
        return np.array([x, y] + [heading] * (self.count + 1), dtype=float)

    def axles(self, state):
        out = np.zeros((self.count + 1, 2))
        core.axles(np.asarray(state, dtype=float), self.count, self.a, self.L, out)
        return out


def steady_radii(radius, hitches, trailers):
    """Axle radii once the train has settled into a circle.

    R[i]^2 = R[i-1]^2 + a[i-1]^2 - L[i]^2. None marks a trailer that cannot
    settle: the circle is too tight for it and it keeps folding inwards.
    """
    out = [radius]
    for a, length in zip(hitches, trailers):
        sq = None if out[-1] is None else out[-1] ** 2 + a * a - length * length
        out.append(math.sqrt(sq) if sq is not None and sq > 0 else None)
    return out


def tightest_steady_radius(hitches, trailers):
    """Smallest truck radius at which every trailer can settle into a circle."""
    worst = total = 0.0
    for a, length in zip(hitches, trailers):
        total += length * length - a * a
        worst = max(worst, total)
    return math.sqrt(worst)
