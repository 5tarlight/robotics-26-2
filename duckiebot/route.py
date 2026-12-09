"""Geometry and verification limits for the built-in courses, in metres."""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Route:
    name: str
    stop_x: float
    # Each bend is (start X, end X, peak Y offset).
    bends: tuple[tuple[float, float, float], ...]
    verification_seconds: float

    def center_y(self, x):
        for start, end, offset in self.bends:
            if start < x < end:
                fraction = (x - start) / (end - start)
                return offset * (1 - math.cos(math.tau * fraction)) / 2
        return 0.0

    def overview(self):
        extension = self.stop_x - 2.50
        eye = (2.7 + 0.65 * extension, -2.4 - 0.48 * extension, 2.6 + 0.48 * extension)
        target = (1.2 + extension / 2, 0.0, 0.0)
        return eye, target


ROUTES = {
    "basic": Route("basic", 2.50, ((0.50, 2.10, 0.19),), 22.0),
    "slalom": Route(
        "slalom", 5.95, ((0.55, 2.05, 0.23), (2.05, 3.65, -0.28), (3.65, 5.30, 0.23)), 40.0
    ),
}
