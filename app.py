"""
Path Finder – Emergency Route Optimization System
Flask web application powered by Python, OSMnx, NetworkX, and Folium.
"""

from __future__ import annotations

import os
from typing import Any, Dict, List

from flask import Flask, jsonify, render_template, request

from routing.astar import astar_search, dijkstra_search
from routing.hazards import HazardZone, apply_hazard_zones, filter_locations
from routing.map_renderer import render_route_map_html
from routing.osm_loader import find_nearest_node, load_road_graph
from routing.sample_graph import EMERGENCY_LOCATIONS

app = Flask(__name__)

# Cached road graphs keyed by mode ("osm" or "sample")
_GRAPH_CACHE: Dict[str, Any] = {}
_GRAPH_SOURCE: Dict[str, str] = {}

# Preset hazard zones around Central Pune for quick demonstration
PRESET_HAZARDS: List[Dict[str, Any]] = [
    {
        "name": "Sangam Bridge Flood / Roadblock",
        "lat": 18.5332,
        "lon": 73.8645,
        "radius_m": 250,
        "severity": "blocked",
    },
    {
        "name": "Shaniwar Wada Heavy Congestion",
        "lat": 18.5195,
        "lon": 73.8553,
        "radius_m": 300,
        "severity": "high_risk",
    },
    {
        "name": "Maldhakka Chowk Construction Block",
        "lat": 18.5235,
        "lon": 73.8665,
        "radius_m": 220,
        "severity": "blocked",
    },
]

_LOCATIONS_BY_ID = {loc["id"]: loc for loc in EMERGENCY_LOCATIONS}


def get_graph(use_osm: bool = True):
    key = "osm" if use_osm else "sample"
    if key not in _GRAPH_CACHE:
        graph, source = load_road_graph(use_osm=use_osm)
        _GRAPH_CACHE[key] = graph
        _GRAPH_SOURCE[key] = source
    return _GRAPH_CACHE[key], _GRAPH_SOURCE[key]


def _parse_hazards(raw_hazards: List[Dict[str, Any]]) -> List[HazardZone]:
    zones: List[HazardZone] = []
    for item in raw_hazards:
        try:
            zones.append(
                HazardZone(
                    name=str(item.get("name", "Hazard Zone")).strip() or "Hazard Zone",
                    lat=float(item["lat"]),
                    lon=float(item["lon"]),
                    radius_m=max(50.0, float(item.get("radius_m", 250.0))),
                    severity="blocked"
                    if item.get("severity") == "blocked"
                    else "high_risk",
                )
            )
        except (KeyError, TypeError, ValueError):
            continue
    return zones


@app.route("/")
def index():
    return render_template(
        "index.html",
        locations=EMERGENCY_LOCATIONS,
        preset_hazards=PRESET_HAZARDS,
    )


@app.route("/api/locations")
def api_locations():
    origin_id = request.args.get("origin_id", "coep_tech")
    category = request.args.get("category", "all")
    max_dist_raw = request.args.get("max_distance_km", "")
    max_dist = float(max_dist_raw) if max_dist_raw.strip() else None

    origin = _LOCATIONS_BY_ID.get(origin_id, EMERGENCY_LOCATIONS[0])
    filtered = filter_locations(
        locations=[loc for loc in EMERGENCY_LOCATIONS if loc["id"] != origin["id"]],
        origin_lat=origin["lat"],
        origin_lon=origin["lon"],
        category=category,
        max_distance_km=max_dist,
    )
    return jsonify({"origin": origin, "locations": filtered})


@app.route("/api/route", methods=["POST"])
def api_route():
    payload = request.get_json(silent=True) or {}
    origin_id = payload.get("origin_id", "coep_tech")
    dest_id = payload.get("dest_id", "sassoon_hospital")
    category = payload.get("category", "all")
    use_osm = bool(payload.get("use_osm", True))
    hazards = _parse_hazards(payload.get("hazards", []))

    origin = _LOCATIONS_BY_ID.get(origin_id, EMERGENCY_LOCATIONS[0])
    dest = _LOCATIONS_BY_ID.get(dest_id, EMERGENCY_LOCATIONS[1])

    graph, source_label = get_graph(use_osm=use_osm)
    start_node = find_nearest_node(graph, origin["lat"], origin["lon"])
    goal_node = find_nearest_node(graph, dest["lat"], dest["lon"])

    blocked_nodes = apply_hazard_zones(
        graph,
        hazards=hazards,
        protected_nodes={start_node, goal_node},
    )

    astar_res = astar_search(graph, start_node, goal_node, blocked_nodes=blocked_nodes)
    dijkstra_res = dijkstra_search(graph, start_node, goal_node, blocked_nodes=blocked_nodes)

    filtered_locs = filter_locations(
        locations=EMERGENCY_LOCATIONS,
        origin_lat=origin["lat"],
        origin_lon=origin["lon"],
        category=category,
    )

    map_html = render_route_map_html(
        graph=graph,
        astar_result=astar_res,
        origin_info=origin,
        dest_info=dest,
        hazards=hazards,
        filtered_locations=filtered_locs,
    )

    speedup_pct = 0.0
    if dijkstra_res.runtime_ms > 0 and astar_res.found:
        speedup_pct = round(
            (1.0 - (astar_res.runtime_ms / dijkstra_res.runtime_ms)) * 100.0, 1
        )

    node_reduction_pct = 0.0
    if dijkstra_res.nodes_explored > 0 and astar_res.found:
        node_reduction_pct = round(
            (1.0 - (astar_res.nodes_explored / dijkstra_res.nodes_explored)) * 100.0, 1
        )

    # Approximate emergency vehicle speed: 35 km/h in urban traffic
    eta_minutes = (
        round((astar_res.total_distance_m / 1000.0) / 35.0 * 60.0, 1)
        if astar_res.found
        else None
    )

    return jsonify(
        {
            "found": astar_res.found,
            "graph_source": source_label,
            "distance_km": round(astar_res.total_distance_m / 1000.0, 2)
            if astar_res.found
            else None,
            "eta_minutes": eta_minutes,
            "astar": {
                "runtime_ms": round(astar_res.runtime_ms, 3),
                "nodes_explored": astar_res.nodes_explored,
            },
            "dijkstra": {
                "runtime_ms": round(dijkstra_res.runtime_ms, 3),
                "nodes_explored": dijkstra_res.nodes_explored,
            },
            "speedup_pct": speedup_pct,
            "node_reduction_pct": node_reduction_pct,
            "blocked_nodes_count": len(blocked_nodes),
            "map_html": map_html,
        }
    )


if __name__ == "__main__":
    port = int(os.getenv("PORT", "5000"))
    debug = os.getenv("FLASK_DEBUG", "1") == "1"
    app.run(host="127.0.0.1", port=port, debug=debug)
