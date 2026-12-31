"""
Interactive Folium map renderer for emergency routes, facilities, and hazard zones.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional

from routing.astar import RouteResult
from routing.hazards import HazardZone


def _node_lat_lon(graph: Any, node_id: Any) -> List[float]:
    if hasattr(graph, "nodes"):
        data = graph.nodes[node_id]
        return [float(data["y"]), float(data["x"])]
    data = graph["nodes"][node_id]
    return [float(data["y"]), float(data["x"])]


def render_route_map_html(
    graph: Any,
    astar_result: RouteResult,
    origin_info: Dict[str, Any],
    dest_info: Dict[str, Any],
    hazards: List[HazardZone],
    filtered_locations: Optional[List[Dict[str, Any]]] = None,
) -> str:
    """Render an interactive Folium map and return its embeddable HTML string."""
    import folium  # type: ignore

    center_lat = (origin_info["lat"] + dest_info["lat"]) / 2.0
    center_lon = (origin_info["lon"] + dest_info["lon"]) / 2.0

    fmap = folium.Map(
        location=[center_lat, center_lon],
        zoom_start=14,
        tiles="OpenStreetMap",
    )

    # Plot hazard zones first so route line draws cleanly on top
    for hz in hazards:
        color = "#dc2626" if hz.severity == "blocked" else "#f59e0b"
        folium.Circle(
            location=[hz.lat, hz.lon],
            radius=hz.radius_m,
            color=color,
            fill=True,
            fill_color=color,
            fill_opacity=0.28,
            popup=f"Hazard: {hz.name} ({hz.severity}, {int(hz.radius_m)}m)",
        ).add_to(fmap)

    # Plot nearby filtered emergency facilities
    for loc in filtered_locations or []:
        if loc["id"] in (origin_info.get("id"), dest_info.get("id")):
            continue
        folium.CircleMarker(
            location=[loc["lat"], loc["lon"]],
            radius=6,
            color="#475569",
            fill=True,
            fill_color="#94a3b8",
            fill_opacity=0.85,
            popup=f"{loc['name']} ({loc['category']})",
        ).add_to(fmap)

    # Plot A* optimal route polyline
    if astar_result.found and astar_result.path:
        coords = [_node_lat_lon(graph, node) for node in astar_result.path]
        folium.PolyLine(
            locations=coords,
            color="#0ea5e9",
            weight=6,
            opacity=0.9,
            tooltip=f"A* Optimal Route ({astar_result.total_distance_m / 1000:.2f} km)",
        ).add_to(fmap)

    # Start & Destination markers
    folium.Marker(
        location=[origin_info["lat"], origin_info["lon"]],
        popup=f"Origin: {origin_info['name']}",
        icon=folium.Icon(color="green", icon="play"),
    ).add_to(fmap)

    folium.Marker(
        location=[dest_info["lat"], dest_info["lon"]],
        popup=f"Destination: {dest_info['name']}",
        icon=folium.Icon(color="red", icon="plus-sign"),
    ).add_to(fmap)

    return fmap._repr_html_()
