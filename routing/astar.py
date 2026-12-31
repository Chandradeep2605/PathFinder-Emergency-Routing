"""
Core routing algorithms (A* and Dijkstra) with Haversine heuristic.

Designed to work with both OSMnx/NetworkX road graphs and lightweight
standard-library adjacency dicts (so unit tests run without extra deps).
"""

from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass
from typing import Any, Dict, Iterable, List, Optional, Set, Tuple

EARTH_RADIUS_METERS = 6_371_000.0


def haversine_meters(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters between two (lat, lon) points.

    This heuristic is admissible for road-network shortest paths because
    straight-line (great-circle) distance never overestimates actual road distance.
    """
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)

    a = (
        math.sin(dphi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    )
    return 2.0 * EARTH_RADIUS_METERS * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


@dataclass
class RouteResult:
    algorithm: str
    path: List[Any]
    total_distance_m: float
    nodes_explored: int
    runtime_ms: float
    found: bool = True


def _get_node_coords(graph: Any, node: Any) -> Tuple[float, float]:
    """Return (lat, lon) from a NetworkX graph node (y=lat, x=lon) or dict graph."""
    if hasattr(graph, "nodes"):
        data = graph.nodes[node]
        return float(data["y"]), float(data["x"])
    data = graph["nodes"][node]
    return float(data["y"]), float(data["x"])


def _iter_neighbors(graph: Any, node: Any) -> Iterable[Tuple[Any, float]]:
    """Yield (neighbor, edge_length_m) for MultiDiGraph, DiGraph, or dict graph."""
    if hasattr(graph, "adj"):
        adj = graph.adj[node]
        is_multi = hasattr(graph, "is_multigraph") and graph.is_multigraph()
        for nbr, edge_data in adj.items():
            if is_multi:
                best = min(
                    float(attr.get("effective_length", attr.get("length", 1.0)))
                    for attr in edge_data.values()
                )
                yield nbr, best
            else:
                yield nbr, float(
                    edge_data.get("effective_length", edge_data.get("length", 1.0))
                )
    else:
        for nbr, attr in graph["edges"].get(node, []):
            yield nbr, float(attr.get("effective_length", attr.get("length", 1.0)))


def _reconstruct_path(came_from: Dict[Any, Any], current: Any) -> List[Any]:
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path


def astar_search(
    graph: Any,
    start: Any,
    goal: Any,
    blocked_nodes: Optional[Set[Any]] = None,
) -> RouteResult:
    """Find shortest path from start to goal using A* with Haversine heuristic.

    f(n) = g(n) + h(n)
    - g(n): exact road cost accumulated from start to n
    - h(n): straight-line Haversine distance from n to goal (admissible)
    """
    t0 = time.perf_counter()
    blocked = blocked_nodes or set()

    if start in blocked or goal in blocked:
        return RouteResult("A*", [], float("inf"), 0, (time.perf_counter() - t0) * 1000.0, False)

    goal_lat, goal_lon = _get_node_coords(graph, goal)
    start_lat, start_lon = _get_node_coords(graph, start)

    # Min-heap entries: (f_score, tie_breaker, node)
    open_heap: List[Tuple[float, int, Any]] = []
    counter = 0
    h0 = haversine_meters(start_lat, start_lon, goal_lat, goal_lon)
    heapq.heappush(open_heap, (h0, counter, start))

    came_from: Dict[Any, Any] = {}
    g_score: Dict[Any, float] = {start: 0.0}
    closed: Set[Any] = set()
    nodes_explored = 0

    while open_heap:
        _, _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)
        nodes_explored += 1

        if current == goal:
            runtime_ms = (time.perf_counter() - t0) * 1000.0
            return RouteResult(
                algorithm="A*",
                path=_reconstruct_path(came_from, current),
                total_distance_m=g_score[current],
                nodes_explored=nodes_explored,
                runtime_ms=runtime_ms,
                found=True,
            )

        for neighbor, weight in _iter_neighbors(graph, current):
            if neighbor in closed or neighbor in blocked:
                continue
            tentative_g = g_score[current] + weight
            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                n_lat, n_lon = _get_node_coords(graph, neighbor)
                f_score = tentative_g + haversine_meters(n_lat, n_lon, goal_lat, goal_lon)
                counter += 1
                heapq.heappush(open_heap, (f_score, counter, neighbor))

    runtime_ms = (time.perf_counter() - t0) * 1000.0
    return RouteResult("A*", [], float("inf"), nodes_explored, runtime_ms, False)


def dijkstra_search(
    graph: Any,
    start: Any,
    goal: Any,
    blocked_nodes: Optional[Set[Any]] = None,
) -> RouteResult:
    """Baseline Dijkstra shortest-path search (A* with h(n) = 0) for benchmarking."""
    t0 = time.perf_counter()
    blocked = blocked_nodes or set()

    if start in blocked or goal in blocked:
        return RouteResult("Dijkstra", [], float("inf"), 0, (time.perf_counter() - t0) * 1000.0, False)

    open_heap: List[Tuple[float, int, Any]] = [(0.0, 0, start)]
    counter = 0
    came_from: Dict[Any, Any] = {}
    g_score: Dict[Any, float] = {start: 0.0}
    closed: Set[Any] = set()
    nodes_explored = 0

    while open_heap:
        dist, _, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)
        nodes_explored += 1

        if current == goal:
            runtime_ms = (time.perf_counter() - t0) * 1000.0
            return RouteResult(
                algorithm="Dijkstra",
                path=_reconstruct_path(came_from, current),
                total_distance_m=dist,
                nodes_explored=nodes_explored,
                runtime_ms=runtime_ms,
                found=True,
            )

        for neighbor, weight in _iter_neighbors(graph, current):
            if neighbor in closed or neighbor in blocked:
                continue
            tentative_g = dist + weight
            if tentative_g < g_score.get(neighbor, float("inf")):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                counter += 1
                heapq.heappush(open_heap, (tentative_g, counter, neighbor))

    runtime_ms = (time.perf_counter() - t0) * 1000.0
    return RouteResult("Dijkstra", [], float("inf"), nodes_explored, runtime_ms, False)
