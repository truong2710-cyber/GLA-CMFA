"""Ford-Fulkerson max flow on a dense capacity matrix (used for Q-connectivity checks)."""
from collections import deque
from typing import Dict, List, Optional, Tuple

Matrix = Dict[str, Dict[str, int]]


def find_path(vertices: List[str], flow: Matrix, s: str, t: str, cap: Matrix) -> Optional[Tuple[dict, dict]]:
    """Breadth-first search for an augmenting path from ``s`` to ``t``.

    Returns ``(parent, bottleneck)`` or ``None`` if ``t`` is unreachable. A
    parent prefixed with ``'-'`` means the edge is traversed backwards.
    """
    parent = {v: "0" for v in vertices}
    parent[s] = s
    bottleneck = {v: 9999 for v in vertices}
    visited = {v: False for v in vertices}
    visited[s] = True
    queue = deque([s])
    while queue:
        u = queue.popleft()
        for v in vertices:
            if visited[v]:
                continue
            if cap[u][v] > 0 and flow[u][v] < cap[u][v]:
                parent[v] = u
                bottleneck[v] = min(bottleneck[u], cap[u][v] - flow[u][v])
                queue.append(v)
                visited[v] = True
            if cap[v][u] > 0 and flow[v][u] > 0:
                parent[v] = "-" + u
                bottleneck[v] = min(bottleneck[u], flow[v][u])
                queue.append(v)
                visited[v] = True
    return (parent, bottleneck) if visited[t] else None


def increase_flow(flow: Matrix, s: str, t: str, parent: dict, bottleneck: dict) -> None:
    """Push ``bottleneck[t]`` units of flow along the path described by ``parent``."""
    amount = bottleneck[t]
    v = t
    u = parent[v]
    while v != s:
        if not u.startswith("-"):
            flow[u][v] += amount
        else:
            u = u[1:]
            flow[v][u] -= amount
        v = u
        u = parent[v]


def max_flow(s: str, t: str, cap: Matrix, vertices: List[str]) -> Tuple[int, Matrix]:
    """Maximum flow from ``s`` to ``t``.

    Args:
        s: source vertex.
        t: sink vertex.
        cap: capacity matrix ``cap[u][v]``.
        vertices: vertex names.

    Returns:
        ``(value, flow)`` with ``flow[u][v]`` the flow on each edge.
    """
    flow = {u: {v: 0 for v in vertices} for u in vertices}
    while True:
        path = find_path(vertices, flow, s, t, cap)
        if path is None:
            break
        increase_flow(flow, s, t, *path)
    return sum(flow[s][u] for u in vertices), flow
