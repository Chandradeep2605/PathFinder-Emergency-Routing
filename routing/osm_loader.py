"""
OpenStreetMap road network loader with local GraphML caching via OSMnx.
Falls back cleanly to the built-in Pune sample graph if offline or OSMnx is unavailable.
"""

from __future__ import annotations

import os
import re
from pathlib import Path
from typing import Any, Tuple

from routing.astar import haversine_meters
from routing.sample_graph import build_sample_graph

CACHE_DIR = Path(__file__).resolve().parent.parent / "data" / "cache"


def _slugify(text: str) -> str:
    return re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")


def load_road_graph(
    center_lat: float = 18.5240,
    center_lon: float = 73.8567,
    dist_m: int = 3500,
    use_osm: bool = True,
    cache_name: str = "pune_central",
) -> Tuple[Any, str]:
    """Load a drivable road graph around (center_lat, center_lon).

    Returns (graph, source_label) where source_label is 'osm_cached',
    'osm_live', or 'sample_offline'.
    """
    if not use_osm:
        return build_sample_graph(), "sample_offline"

    try:
        import osmnx as ox  # type: ignore
    except ImportError:
        return build_sample_graph(), "sample_offline"

    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    cache_file = CACHE_DIR / f"{_slugify(cache_name)}_{dist_m}m.graphml"

    try:
        if cache_file.exists():
            graph = ox.load_graphml(cache_file)
            return graph, "osm_cached"

        graph = ox.graph_from_point(
            (center_lat, center_lon),
            dist=dist_m,
            network_type="drive",
            simplify=True,
        )
        ox.save_graphml(graph, cache_file)
        return graph, "osm_live"
    except Exception:
        # Graceful fallback when offline or Overpass API times out
        return build_sample_graph(), "sample_offline"


def find_nearest_node(graph: Any, lat: float, lon: float) -> Any:
    """Return the graph node closest to (lat, lon)."""
    try:
        import osmnx as ox  # type: ignore

        if hasattr(graph, "nodes"):
            return ox.distance.nearest_nodes(graph, X=lon, Y=lat)
    except Exception:
        pass

    best_node = None
    best_dist = float("inf")
    nodes_iter = (
        ((n, float(d["y"]), float(d["x"])) for n, d in graph.nodes(data=True))
        if hasattr(graph, "nodes")
        else ((n, float(d["y"]), float(d["x"])) for n, d in graph["nodes"].items())
    )
    for node_id, n_lat, n_lon in nodes_iter:
        dist = haversine_meters(lat, lon, n_lat, n_lon)
        if dist < best_dist:
            best_dist = dist
            best_node = node_id
    return best_node
