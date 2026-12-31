"""
Benchmark A* (Haversine heuristic) vs. Dijkstra on the road network.

Run:
    python benchmark.py
    python benchmark.py --offline
"""

from __future__ import annotations

import argparse
from typing import List, Tuple

from routing.astar import astar_search, dijkstra_search
from routing.osm_loader import find_nearest_node, load_road_graph
from routing.sample_graph import EMERGENCY_LOCATIONS

TEST_PAIRS: List[Tuple[str, str]] = [
    ("coep_tech", "sassoon_hospital"),
    ("coep_tech", "ruby_hall"),
    ("coep_tech", "deccan_hospital"),
    ("swargate_hub", "ruby_hall"),
    ("shivajinagar_police", "kasba_fire"),
]


def main() -> None:
    parser = argparse.ArgumentParser(description="Benchmark A* vs Dijkstra on road graph.")
    parser.add_argument("--offline", action="store_true", help="Use built-in offline Pune sample graph.")
    args = parser.parse_args()

    loc_map = {loc["id"]: loc for loc in EMERGENCY_LOCATIONS}
    graph, source = load_road_graph(use_osm=not args.offline)
    print(f"Loaded graph source: {source}\n")

    total_astar_ms = 0.0
    total_dijk_ms = 0.0
    total_astar_nodes = 0
    total_dijk_nodes = 0

    for src_id, dst_id in TEST_PAIRS:
        src = loc_map[src_id]
        dst = loc_map[dst_id]
        u = find_nearest_node(graph, src["lat"], src["lon"])
        v = find_nearest_node(graph, dst["lat"], dst["lon"])

        a_res = astar_search(graph, u, v)
        d_res = dijkstra_search(graph, u, v)

        total_astar_ms += a_res.runtime_ms
        total_dijk_ms += d_res.runtime_ms
        total_astar_nodes += a_res.nodes_explored
        total_dijk_nodes += d_res.nodes_explored

        print(
            f"{src_id:20s} -> {dst_id:18s} | "
            f"dist={a_res.total_distance_m / 1000:.2f} km | "
            f"A*: {a_res.nodes_explored:4d} nodes ({a_res.runtime_ms:.3f} ms) | "
            f"Dijkstra: {d_res.nodes_explored:4d} nodes ({d_res.runtime_ms:.3f} ms)"
        )

    time_gain = (1.0 - total_astar_ms / total_dijk_ms) * 100.0 if total_dijk_ms > 0 else 0.0
    node_gain = (1.0 - total_astar_nodes / total_dijk_nodes) * 100.0 if total_dijk_nodes > 0 else 0.0
    print("\nSummary:")
    print(f"  Avg runtime reduction : {time_gain:.1f}%")
    print(f"  Nodes explored saved  : {node_gain:.1f}%")


if __name__ == "__main__":
    main()
