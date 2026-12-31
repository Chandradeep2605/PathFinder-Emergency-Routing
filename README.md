# Path Finder – Emergency Route Optimization System

An AI-powered emergency route optimization and visualization web application built with **Python, Flask, OSMnx, NetworkX, and Folium**. It computes optimal emergency routes on real OpenStreetMap road networks using a custom **A\* search algorithm** with an admissible **Haversine distance heuristic**, supports **location-based emergency facility filtering**, and dynamically reroutes around **blocked or high-risk hazard zones**.

## Key Features
- **Custom A\* Search Engine (`routing/astar.py`):** Uses a min-heap priority queue (`heapq`) with `f(n) = g(n) + h(n)` where `h(n)` is great-circle Haversine distance in meters (guaranteed admissible, so A\* always finds the optimal path while exploring far fewer nodes than Dijkstra).
- **OpenStreetMap Integration (`routing/osm_loader.py`):** Fetches drivable road networks via OSMnx and caches `.graphml` files locally under `data/cache/` for fast reloads, with an automatic offline Pune sample graph fallback (`routing/sample_graph.py`).
- **Hazard Zone Marking & Avoidance (`routing/hazards.py`):** Mark circular zones as **Blocked** (nodes excluded from traversal) or **High Risk** (5x edge cost penalty) and immediately recompute safe detours.
- **Location-Based Filtering:** Filter nearby emergency destinations (Hospitals, Fire Stations, Police) by category and maximum radius, sorted nearest-first.
- **Real-Time Folium Map Rendering (`routing/map_renderer.py`):** Interactive map displaying the optimal route, origin/destination markers, nearby facilities, and translucent hazard circles.
- **A\* vs. Dijkstra Benchmark (`benchmark.py`):** Compare runtime and nodes explored directly on the road network.

## Project Structure
```text
PathFinder_Emergency_Routing/
├── app.py                  # Flask server & REST endpoints (/api/route, /api/locations)
├── benchmark.py            # CLI benchmark comparing A* vs. Dijkstra
├── requirements.txt        # Python dependencies
├── routing/
│   ├── astar.py            # Custom A* & Dijkstra implementations + Haversine heuristic
│   ├── hazards.py          # Hazard zone blocking/penalties & location filtering
│   ├── osm_loader.py       # OSMnx loader with local GraphML caching & offline fallback
│   ├── map_renderer.py     # Folium interactive map HTML generator
│   └── sample_graph.py     # Offline Central Pune road graph & emergency facilities
├── templates/
│   └── index.html          # Interactive web dashboard
└── tests/
    └── test_astar.py       # Unit tests (runs with Python standard library)
```

## Quick Start (Windows PowerShell)
```powershell
python -m venv venv
.\venv\Scripts\Activate.ps1
pip install -r requirements.txt
python app.py
```
Then open `http://127.0.0.1:5000` in your browser.

### Run Unit Tests & Benchmark
```powershell
python -m unittest discover -s tests -v
python benchmark.py --offline
python benchmark.py
```
