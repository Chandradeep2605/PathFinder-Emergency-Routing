"""Unit tests for A* optimality, Haversine admissibility, hazard avoidance, and location filtering."""

import unittest

from routing.astar import astar_search, dijkstra_search, haversine_meters
from routing.hazards import HazardZone, apply_hazard_zones, filter_locations
from routing.sample_graph import EMERGENCY_LOCATIONS, build_sample_graph


class TestPathFinderRouting(unittest.TestCase):
    def setUp(self):
        self.graph = build_sample_graph()

    def test_haversine_admissibility(self):
        """Straight-line Haversine distance must never exceed actual shortest road distance."""
        res = astar_search(self.graph, "coep_tech", "deccan_hospital")
        self.assertTrue(res.found)

        coords = (
            self.graph.nodes if hasattr(self.graph, "nodes") else self.graph["nodes"]
        )
        h = haversine_meters(
            coords["coep_tech"]["y"],
            coords["coep_tech"]["x"],
            coords["deccan_hospital"]["y"],
            coords["deccan_hospital"]["x"],
        )
        self.assertLessEqual(h, res.total_distance_m)

    def test_astar_matches_dijkstra_optimal_cost(self):
        """A* with an admissible heuristic must return the exact same optimal distance as Dijkstra."""
        a_res = astar_search(self.graph, "coep_tech", "deccan_hospital")
        d_res = dijkstra_search(self.graph, "coep_tech", "deccan_hospital")

        self.assertTrue(a_res.found)
        self.assertTrue(d_res.found)
        self.assertAlmostEqual(a_res.total_distance_m, d_res.total_distance_m, places=2)
        self.assertLessEqual(a_res.nodes_explored, d_res.nodes_explored)

    def test_blocked_hazard_forces_detour(self):
        """Blocking a node on the shortest path should reroute cleanly around the hazard."""
        normal = astar_search(self.graph, "coep_tech", "ruby_hall")
        self.assertIn("sangam_bridge", normal.path)

        hazard = HazardZone(
            name="Sangam Bridge Block",
            lat=18.5332,
            lon=73.8645,
            radius_m=200.0,
            severity="blocked",
        )
        blocked = apply_hazard_zones(
            self.graph, [hazard], protected_nodes={"coep_tech", "ruby_hall"}
        )
        rerouted = astar_search(self.graph, "coep_tech", "ruby_hall", blocked_nodes=blocked)

        self.assertTrue(rerouted.found)
        self.assertNotIn("sangam_bridge", rerouted.path)
        self.assertGreater(rerouted.total_distance_m, normal.total_distance_m)

    def test_location_filtering_by_category_and_radius(self):
        hospitals = filter_locations(
            EMERGENCY_LOCATIONS,
            origin_lat=18.5293,
            origin_lon=73.8565,
            category="hospital",
            max_distance_km=3.0,
        )
        self.assertTrue(len(hospitals) >= 2)
        self.assertTrue(all(loc["category"] == "hospital" for loc in hospitals))
        distances = [loc["straight_line_km"] for loc in hospitals]
        self.assertEqual(distances, sorted(distances))


if __name__ == "__main__":
    unittest.main()
