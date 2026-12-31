"""
Built-in Pune (Shivajinagar / COEP Tech / Deccan / Swargate) sample road graph
and emergency facility dataset for instant offline demos and unit testing.
"""

from __future__ import annotations

from typing import Any, Dict, List, Tuple

from routing.astar import haversine_meters

# Curated Pune landmarks & emergency facilities
EMERGENCY_LOCATIONS: List[Dict[str, Any]] = [
    {
        "id": "coep_tech",
        "name": "COEP Technological University (Shivajinagar)",
        "category": "origin",
        "lat": 18.5293,
        "lon": 73.8565,
    },
    {
        "id": "sassoon_hospital",
        "name": "Sassoon General Hospital",
        "category": "hospital",
        "lat": 18.5256,
        "lon": 73.8717,
    },
    {
        "id": "ruby_hall",
        "name": "Ruby Hall Clinic",
        "category": "hospital",
        "lat": 18.5334,
        "lon": 73.8774,
    },
    {
        "id": "deccan_hospital",
        "name": "Deenanath Mangeshkar Hospital (Erandwane)",
        "category": "hospital",
        "lat": 18.5023,
        "lon": 73.8330,
    },
    {
        "id": "jehangir_hospital",
        "name": "Jehangir Hospital",
        "category": "hospital",
        "lat": 18.5300,
        "lon": 73.8762,
    },
    {
        "id": "kasba_fire",
        "name": "Central Fire Station (Bhavani Peth)",
        "category": "fire_station",
        "lat": 18.5094,
        "lon": 73.8648,
    },
    {
        "id": "shivajinagar_police",
        "name": "Shivajinagar Police HQ",
        "category": "police",
        "lat": 18.5315,
        "lon": 73.8482,
    },
    {
        "id": "swargate_hub",
        "name": "Swargate Junction",
        "category": "origin",
        "lat": 18.5018,
        "lon": 73.8636,
    },
]

# Nodes: node_id -> (lat, lon, label)
_SAMPLE_NODES: Dict[str, Tuple[float, float, str]] = {
    "coep_tech": (18.5293, 73.8565, "COEP Tech Gate"),
    "sanchet_chowk": (18.5310, 73.8530, "Sancheti Chowk"),
    "shivajinagar_police": (18.5315, 73.8482, "Shivajinagar Police HQ"),
    "shimla_office": (18.5280, 73.8460, "Shimla Office Chowk"),
    "jm_road": (18.5210, 73.8475, "JM Road / Balgandharva"),
    "fc_road": (18.5236, 73.8414, "FC Road / Goodluck Chowk"),
    "deccan_gymkhana": (18.5158, 73.8417, "Deccan Gymkhana"),
    "karve_statue": (18.5070, 73.8355, "Nal Stop / Erandwane"),
    "deccan_hospital": (18.5023, 73.8330, "Deenanath Mangeshkar Hospital"),
    "shaniwar_wada": (18.5195, 73.8553, "Shaniwar Wada"),
    "pune_station": (18.5289, 73.8744, "Pune Railway Station"),
    "sangam_bridge": (18.5332, 73.8645, "Sangam Bridge"),
    "sassoon_hospital": (18.5256, 73.8717, "Sassoon General Hospital"),
    "jehangir_hospital": (18.5300, 73.8762, "Jehangir Hospital"),
    "ruby_hall": (18.5334, 73.8774, "Ruby Hall Clinic"),
    "maldhakka_chowk": (18.5235, 73.8665, "Maldhakka Chowk"),
    "kasba_fire": (18.5094, 73.8648, "Central Fire Station"),
    "swargate_hub": (18.5018, 73.8636, "Swargate Junction"),
    "tilak_road": (18.5085, 73.8520, "Tilak Road"),
}

# Undirected road connections (converted to bidirectional edges with realistic road factor)
_SAMPLE_LINKS: List[Tuple[str, str]] = [
    ("coep_tech", "sanchet_chowk"),
    ("coep_tech", "sangam_bridge"),
    ("coep_tech", "shaniwar_wada"),
    ("sanchet_chowk", "shivajinagar_police"),
    ("sanchet_chowk", "jm_road"),
    ("shivajinagar_police", "shimla_office"),
    ("shimla_office", "fc_road"),
    ("shimla_office", "jm_road"),
    ("fc_road", "deccan_gymkhana"),
    ("jm_road", "deccan_gymkhana"),
    ("jm_road", "shaniwar_wada"),
    ("deccan_gymkhana", "karve_statue"),
    ("deccan_gymkhana", "tilak_road"),
    ("karve_statue", "deccan_hospital"),
    ("tilak_road", "shaniwar_wada"),
    ("tilak_road", "swargate_hub"),
    ("tilak_road", "kasba_fire"),
    ("shaniwar_wada", "maldhakka_chowk"),
    ("shaniwar_wada", "kasba_fire"),
    ("sangam_bridge", "pune_station"),
    ("sangam_bridge", "maldhakka_chowk"),
    ("maldhakka_chowk", "sassoon_hospital"),
    ("maldhakka_chowk", "kasba_fire"),
    ("sassoon_hospital", "pune_station"),
    ("sassoon_hospital", "jehangir_hospital"),
    ("pune_station", "jehangir_hospital"),
    ("jehangir_hospital", "ruby_hall"),
    ("pune_station", "ruby_hall"),
    ("kasba_fire", "swargate_hub"),
]


def build_sample_graph() -> Any:
    """Build a NetworkX MultiDiGraph (or plain dict graph if NetworkX isn't installed)."""
    try:
        import networkx as nx  # type: ignore

        graph = nx.MultiDiGraph()
        for node_id, (lat, lon, label) in _SAMPLE_NODES.items():
            graph.add_node(node_id, y=lat, x=lon, label=label)
        for u, v in _SAMPLE_LINKS:
            lat1, lon1, _ = _SAMPLE_NODES[u]
            lat2, lon2, _ = _SAMPLE_NODES[v]
            # Road length is slightly longer than straight-line distance
            road_len = round(haversine_meters(lat1, lon1, lat2, lon2) * 1.15, 1)
            graph.add_edge(u, v, length=road_len, effective_length=road_len)
            graph.add_edge(v, u, length=road_len, effective_length=road_len)
        return graph
    except ImportError:
        nodes = {
            nid: {"y": lat, "x": lon, "label": label}
            for nid, (lat, lon, label) in _SAMPLE_NODES.items()
        }
        edges: Dict[str, List[Tuple[str, Dict[str, float]]]] = {nid: [] for nid in _SAMPLE_NODES}
        for u, v in _SAMPLE_LINKS:
            lat1, lon1, _ = _SAMPLE_NODES[u]
            lat2, lon2, _ = _SAMPLE_NODES[v]
            road_len = round(haversine_meters(lat1, lon1, lat2, lon2) * 1.15, 1)
            edges[u].append((v, {"length": road_len, "effective_length": road_len}))
            edges[v].append((u, {"length": road_len, "effective_length": road_len}))
        return {"nodes": nodes, "edges": edges}
