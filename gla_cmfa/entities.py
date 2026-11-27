"""Basic geometric entities of the network."""
from math import sqrt
from typing import List, Optional

from shapely.geometry import Point


class Vector:
    """A 2D vector."""

    def __init__(self, x: float, y: float):
        self.x = x
        self.y = y


class Sensor:
    """A sensor with sensing radius ``r`` and the list of targets it covers.

    Construct either as ``Sensor(x, y, r)`` or ``Sensor(point, r, cover)``.
    """

    def __init__(self, *args):
        if not isinstance(args[0], Point):
            self.x, self.y, self.r = args[0], args[1], args[2]
            self.cover: list = []
        else:
            self.x, self.y = args[0].x, args[0].y
            self.r = args[1]
            self.cover = args[2]

    def __hash__(self):
        return hash((self.x, self.y))

    def __eq__(self, other):
        if not isinstance(other, type(self)):
            return NotImplemented
        return self.x == other.x and self.y == other.y

    def find_cover(self, targets: List["Target"]) -> None:
        """Append every target within sensing range to ``self.cover``."""
        for t in targets:
            if t.distance(self) <= self.r + 0.0001:
                self.cover.append(t)


class Relay:
    """A relay node; construct as ``Relay(x, y)`` or ``Relay(point_like)``."""

    def __init__(self, *args):
        if len(args) == 2:
            self.x, self.y = args
        else:
            self.x, self.y = args[0].x, args[0].y


class Target:
    """A target that must be covered by ``q`` sensors (``o_q`` keeps the original ``q``)."""

    def __init__(self, x: float, y: float, q: int, r: float):
        self.x = x
        self.y = y
        self.q = q
        self.r = r
        self.o_q = q

    def distance(self, other) -> float:
        return sqrt((self.x - other.x) ** 2 + (self.y - other.y) ** 2)

    def intersect(self, other: "Target") -> List[Sensor]:
        """Intersection points of the two sensing disks (candidate sensor positions)."""
        d = self.distance(other)
        if abs(d - 2 * self.r) < 1e-7:
            return [Sensor((self.x + other.x) / 2, (self.y + other.y) / 2, self.r)]
        if d < 2 * self.r:
            mid = Point((self.x + other.x) / 2, (self.y + other.y) / 2)
            h = sqrt(self.r ** 2 - d ** 2 / 4)
            n1 = h / d
            n2 = -n1
            return [
                Sensor(mid.x + (self.y - other.y) * n, mid.y + (other.x - self.x) * n, self.r)
                for n in (n1, n2)
            ]
        return []
