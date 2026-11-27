"""Geometry, set-cover LP and relay-placement helpers."""
import random
from math import cos, pi, sin, sqrt
from typing import Dict, List, Sequence

import numpy as np
from ortools.linear_solver import pywraplp
from shapely.geometry import Point

from gla_cmfa.entities import Relay, Vector
from gla_cmfa.max_flow import max_flow

EPS = 1e-4  # tolerance for "within sensing range" checks


# --------------------------------------------------------------- connectivity
def check_q_connect(i: int, adjacency_list: List[List[int]], q_ext: Sequence[int]):
    """Check that vertex ``i`` has ``q_ext[i]`` vertex-disjoint paths to the base (last vertex).

    Uses the standard vertex-splitting reduction to max flow.

    Returns:
        ``[satisfied, next_vertices]`` where ``next_vertices`` are the first hops of the flow.
    """
    k = len(adjacency_list)
    s, t = str(i), str(k - 1)
    vertices = [s, t]
    for u in range(k - 1):
        if str(u) != s:
            vertices.extend([f"{u}'", f"{u}''"])
    cap = {u: {v: 0 for v in vertices} for u in vertices}
    for u in range(k):
        for v in adjacency_list[u]:
            su, sv = str(u), str(v)
            if su not in (s, t) and sv not in (s, t):
                cap[f"{su}'"][f"{su}''"] = 1
                cap[f"{sv}'"][f"{sv}''"] = 1
                cap[f"{su}''"][f"{sv}'"] = 1
                cap[f"{sv}''"][f"{su}'"] = 1
            elif su == s and sv != t:
                cap[f"{sv}'"][f"{sv}''"] = 1
                cap[su][f"{sv}'"] = 1
            elif su == s and sv == t:
                cap[su][sv] = 1
            elif su == t and sv != s:
                cap[f"{sv}'"][f"{sv}''"] = 1
                cap[f"{sv}''"][su] = 1
            elif su == t and sv == s:
                cap[sv][su] = 1
    value, flow = max_flow(s, t, cap, vertices)
    next_vertex = [int(u.strip("'")) for u in vertices if flow[s][u] == 1]
    return [value >= q_ext[i], next_vertex]


# -------------------------------------------------------------------- geometry
def distance(a, b) -> float:
    return sqrt((a.x - b.x) ** 2 + (a.y - b.y) ** 2)


def get_random_point_in_polygon(poly) -> Point:
    """Rejection-sample a uniform point inside ``poly``."""
    minx, miny, maxx, maxy = poly.bounds
    while True:
        p = Point(random.uniform(minx, maxx), random.uniform(miny, maxy))
        if poly.contains(p):
            return p


def get_random_point_between_2_points(p1, p2) -> Point:
    u = np.random.rand()
    return Point(u * p1[0] + (1 - u) * p2[0], u * p1[1] + (1 - u) * p2[1])


def get_random_point_inside_circle(t, r: float) -> Point:
    """Random point in the disk of radius ``r`` around ``t``.

    NOTE: the same random number ``u`` drives both radius and angle; kept for
    compatibility with the published results (see README, "Known issues").
    """
    u = np.random.rand()
    r_rand = r * u
    phi = 2 * pi * u
    return Point(t.x + r_rand * sin(phi), t.y + r_rand * cos(phi))


# ----------------------------------------------------------------- set cover
def is_subset(x, region) -> bool:
    return all(i in region for i in x)


def delete(regions: list) -> list:
    """Drop every region that is a subset of another region."""
    erase = [x for x in regions for other in regions if x != other and is_subset(x, other)]
    for x in erase:
        if x in regions:
            regions.remove(x)
    return regions


def solve(targets: list, regions: list, q: Sequence[int]) -> List[int]:
    """Solve the integer program: fewest sensors so every target ``j`` is covered ``q[j]`` times.

    Returns the number of sensors to place in each region.
    """
    solver = pywraplp.Solver.CreateSolver("SCIP")
    x = [solver.IntVar(0, solver.infinity(), f"x{i}") for i in range(len(regions))]
    for j in range(len(targets)):
        solver.Add(solver.Sum([x[i] for i in range(len(regions)) if j in regions[i]]) >= q[j])
    solver.Minimize(solver.Sum(x))
    status = solver.Solve()
    if status != pywraplp.Solver.OPTIMAL:
        raise RuntimeError("Coverage integer program has no optimal solution")
    return [int(v.solution_value()) for v in x]


def check_cover_all(point, region, targets: list, r: float) -> bool:
    return all(targets[i].distance(point) <= r + EPS for i in region)


def find_vertex(region, targets: list, r: float) -> list:
    """Corner points of the region where all of its targets' disks overlap."""
    vertices = []
    for i in region:
        t = targets[i]
        candidates = []
        for other in targets:
            if 0.0001 < t.distance(other) <= 2 * r + 0.00001:
                candidates.extend(t.intersect(other))
        vertices.extend(p for p in candidates if check_cover_all(p, region, targets, r))
    return list(set(vertices))


def deg(i: int, adjacency_list) -> int:
    return len(adjacency_list[i])


# ------------------------------------------------------------ relay placement
def get_unused_node(check: list, nodes_for_each_target: list, i: int):
    """Return the first not-yet-used node of target ``i`` and mark it used."""
    for j in range(len(nodes_for_each_target[i])):
        if check[j] == 0:
            check[j] = 1
            return nodes_for_each_target[i][j]
    raise RuntimeError(f"No unused node left for target {i}")


def place_relay_nodes_between_2_points(s1, s2, rc: float, relay_nodes: list) -> None:
    """Chain relays every ``rc`` metres on the segment from ``s1`` to ``s2``."""
    d = distance(s1, s2)
    if d == 0:
        return
    k = int(d / rc)
    unit = Vector((s2.x - s1.x) / d, (s2.y - s1.y) / d)
    for i in range(1, k + 1):
        relay_nodes.append(Relay(s1.x + unit.x * i * rc, s1.y + unit.y * i * rc))


def nearest_sensor_in_set(s, sensors):
    return min(sensors, key=lambda other: distance(s, other))


def place_relay_nodes_between_sets(set1, set2, num: int, rc: float, relay_nodes: list) -> None:
    """Connect ``num`` random nodes of ``set1`` to distinct nearest nodes of ``set2``."""
    remaining = list(set2)
    for s in random.sample(set1, num):
        s1 = nearest_sensor_in_set(s, remaining)
        if distance(s, s1) > rc:
            place_relay_nodes_between_2_points(s, s1, rc, relay_nodes)
        remaining.remove(s1)


def place_relay_nodes_between_2_targets(i, j, n, base, nodes_for_each_target, rc, relay_nodes) -> None:
    """Chain relays between a random node of target ``i`` and one of target ``j`` (``n`` = base)."""
    if i != n and j != n:
        s1 = random.choice(nodes_for_each_target[i])
        s2 = random.choice(nodes_for_each_target[j])
    else:
        s1 = random.choice(nodes_for_each_target[j if i == n else i])
        s2 = base
    if distance(s1, s2) > rc:
        place_relay_nodes_between_2_points(s1, s2, rc, relay_nodes)
