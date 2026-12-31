"""
Hazard zone modeling and location-based emergency facility filtering.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Set, Tuple

from routing.astar import haversine_meters


@dataclass
class HazardZone:
    name: str
    lat: float
    lon: float
    radius_m: float = 250.0
    severity: str = "blocked"  # "blocked" or "high_risk"
    penalty_multiplier: float = 5.0


def apply_hazard_zones(
    graph: Any,
    hazards: List[HazardZone],
    protected_nodes: Optional[Set[Any]] = None,
) -> Set[Any]:
    """Return blocked node IDs and annotate effective_length on graph edges.

    - For severity == 'blocked': nodes inside the hazard radius are blocked
      (except explicitly protected start/goal nodes).
    - For severity == 'high_risk': edges touching nodes inside the hazard radius
      receive an inflated `effective_length` so A* avoids them unless no other
      path exists.
    """
    protected = protected_nodes or set()
    blocked_nodes: Set[Any] = set()
    penalized_nodes: Dict[Any, float] = {}

    if hasattr(graph, "nodes"):
        node_items = ((n, float(d["y"]), float(d["x"])) for n, d in graph.nodes(data=True))
    else:
        node_items = ((n, float(d["y"]), float(d["x"])) for n, d in graph["nodes"].items())

    for node_id, n_lat, n_lon in node_items:
        for hz in hazards:
            dist = haversine_meters(n_lat, n_lon, hz.lat, hz.lon)
            if dist <= hz.radius_m:
                if hz.severity == "blocked" and node_id not in protected:
                    blocked_nodes.add(node_id)
                elif hz.severity == "high_risk":
                    prev = penalized_nodes.get(node_id, 1.0)
                    penalized_nodes[node_id] = max(prev, hz.penalty_multiplier)

    # Reset and apply effective_length on edges
    if hasattr(graph, "edges"):
        is_multi = hasattr(graph, "is_multigraph") and graph.is_multigraph()
        if is_multi:
            for u, v, _, data in graph.edges(keys=True, data=True):
                base_len = float(data.get("length", 1.0))
                mult = max(penalized_nodes.get(u, 1.0), penalized_nodes.get(v, 1.0))
                data["effective_length"] = base_len * mult
        else:
            for u, v, data in graph.edges(data=True):
                base_len = float(data.get("length", 1.0))
                mult = max(penalized_nodes.get(u, 1.0), penalized_nodes.get(v, 1.0))
                data["effective_length"] = base_len * mult
    else:
        for u, nbrs in graph["edges"].items():
            for v, data in nbrs:
                base_len = float(data.get("length", 1.0))
                mult = max(penalized_nodes.get(u, 1.0), penalized_nodes.get(v, 1.0))
                data["effective_length"] = base_len * mult

    return blocked_nodes


def filter_locations(
    locations: List[Dict[str, Any]],
    origin_lat: float,
    origin_lon: float,
    category: Optional[str] = None,
    max_distance_km: Optional[float] = None,
) -> List[Dict[str, Any]]:
    """Filter emergency locations by category and distance from origin, sorted nearest first."""
    results: List[Dict[str, Any]] = []
    target_cat = (category or "all").strip().lower()

    for loc in locations:
        loc_cat = str(loc.get("category", "")).strip().lower()
        if target_cat not in ("", "all") and loc_cat != target_cat:
            continue

        dist_km = haversine_meters(origin_lat, origin_lon, loc["lat"], loc["lon"]) / 1000.0
        if max_distance_km is not None and dist_km > max_distance_km:
            continue

        enriched = dict(loc)
        enriched["straight_line_km"] = round(dist_km, 2)
        results.append(enriched)

    results.sort(key=lambda item: item["straight_line_km"])
    return results
