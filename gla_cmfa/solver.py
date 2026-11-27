"""High-level driver: generate a random instance, solve it and export the result."""
import json
from typing import Optional, Sequence

import numpy as np
from shapely.geometry import Point

from gla_cmfa.entities import Target
from gla_cmfa.network import Net


class Solver:
    """Generate ``num_target`` random targets in a square area and place sensors/relays."""

    def __init__(
        self,
        num_target: int,
        q_max: int = 5,
        r_s: float = 40,
        r_c: float = 80,
        r_cl: float = 80,
        area: float = 1000,
        rand_q: bool = True,
        base: Sequence[float] = (0, 0),
    ):
        """
        Args:
            num_target: number of targets.
            q_max: maximum coverage requirement.
            r_s: sensing radius.
            r_c: communication radius.
            r_cl: cluster radius (must be >= ``2 * r_s``).
            area: side length of the square area.
            rand_q: draw each q uniformly from ``1..q_max`` (otherwise all equal ``q_max``).
            base: base station location.
        """
        if r_cl < 2 * r_s:
            raise ValueError("cluster radius must be at least twice the sensing radius (rcl >= 2 * rs)")
        self.base = Point(base[0], base[1])
        self.num_target = num_target
        self.q_max = q_max
        self.r_s, self.r_c, self.r_cl, self.area = r_s, r_c, r_cl, area
        if rand_q:
            self.q = np.random.randint(1, q_max + 1, num_target).tolist()
        else:
            self.q = [q_max] * num_target
        self.t_list = np.random.uniform(0, area, (num_target, 2)).tolist()
        self.targets = [Target(x, y, q, r_s) for (x, y), q in zip(self.t_list, self.q)]
        self.net: Optional[Net] = None

    def solve(self) -> Net:
        """Run both phases and return the resulting :class:`Net`."""
        net = Net(self.targets, self.r_s, self.r_c, self.r_cl, self.q, self.base)
        # Phase 1: sensors for Q-coverage
        net.build_disk_set()
        net.cut_disk_set(k=2)
        net.place_sensor()
        # Phase 2: relays for Q-connectivity
        net.create_cluster()
        net.build_graph()
        net.insert_edge()
        net.place_relay_nodes_in_clusters()
        net.place_relay_nodes_between_centers()
        self.net = net
        return net

    def to_dict(self) -> dict:
        """Serialisable result: targets, base, sensor and relay locations."""
        if self.net is None:
            raise RuntimeError("call solve() first")
        return {
            "targets": self.t_list,
            "base": [self.base.x, self.base.y],
            "sensors": [[s.x, s.y] for s in self.net.sList],
            "relays": [[r.x, r.y] for r in self.net.relay_nodes],
        }

    def save(self, path: str) -> None:
        """Write :meth:`to_dict` to ``path`` as JSON."""
        with open(path, "w") as f:
            json.dump(self.to_dict(), f)
