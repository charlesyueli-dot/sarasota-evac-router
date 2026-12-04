"""Step 17: MCP server for Claude Desktop.
Tool: find_evacuation_route(start_location, traffic_level)
  - start_location: an address or place name in the study area (needs internet to look it up),
                    or coordinates "27.3199, -82.5781" (latitude, longitude; works offline)
  - traffic_level:  evacuation level, 1 = normal day, 2 = 2x outbound traffic, ... (default 2)
It runs both routers from that point to the nearest exit from Zone C, using the simulated traffic
from step6_package.run_congestion (saved files are reused, so precompute the levels you will demo).

Setup: put this file in the baseline_v3 folder and add it to Claude Desktop's config (see README)."""
import contextlib, json, math, os, re, sys

os.chdir(os.path.dirname(os.path.abspath(__file__)))      # find network/, traffic/, inputs/
sys.path.insert(0, os.getcwd())

# Claude Desktop starts Python without SUMO's settings, so point to SUMO here
SUMO_DIR = os.environ.get("SUMO_HOME") or r"C:\Program Files (x86)\SUMO"
os.environ.setdefault("SUMO_HOME", SUMO_DIR)
sys.path.append(os.path.join(SUMO_DIR, "tools"))
os.environ["PATH"] = os.path.join(SUMO_DIR, "bin") + os.pathsep + os.environ.get("PATH", "")

with contextlib.redirect_stdout(sys.stderr):              # stdout is reserved for talking to Claude
    from common import *
    from step6_package import run_congestion

try:                                                      # mcp 2.x
    from mcp.server.mcpserver import MCPServer as Server
except ImportError:                                       # mcp 1.x
    from mcp.server.fastmcp import FastMCP as Server

server = Server("sarasota-evacuation")
BOX = (-82.62, 27.17, -82.39, 27.35)                      # W, S, E, N
ONLINE = "PORT" in os.environ                            # set by Render
SNAPSHOT = 3600                                           # traffic as it is 40 minutes into the evacuation
COORDS = re.compile(r"^\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*$")


def locate(text):
    """Return (lat, lon, label) for an address or 'lat, lon'."""
    m = COORDS.match(text)
    if m:
        return float(m.group(1)), float(m.group(2)), text.strip()
    query = text if "sarasota" in text.lower() or "florida" in text.lower() or ", fl" in text.lower() else f"{text}, Sarasota County, Florida"
    import urllib.parse, urllib.request                   # OpenStreetMap's Nominatim address search
    url = "https://nominatim.openstreetmap.org/search?" + urllib.parse.urlencode({"q": query, "format": "json", "limit": 1})
    req = urllib.request.Request(url, headers={"User-Agent": "sarasota-evac-router (student STEM fair project)"})
    hits = json.load(urllib.request.urlopen(req, timeout=20))
    if not hits:
        raise ValueError("no match")
    return float(hits[0]["lat"]), float(hits[0]["lon"]), query


ROAD_NAMES = json.load(open("road_names.json")) if os.path.exists("road_names.json") else {}


def road_names(route):
    names = []
    for eid in route:
        n = ROAD_NAMES.get(eid) or net.getEdge(eid).getName() or ""
        if n and (not names or names[-1] != n):
            names.append(n)
    return names


def exit_point(route):
    """Map coordinates where the route crosses the Zone C boundary."""
    e = net.getEdge(route[-1])
    kind, frac = info[route[-1]]
    from shapely.geometry import LineString
    line = LineString(e.getShape())
    x, y = line.interpolate(line.length * (frac if kind == "cross" else 0.0)).coords[0]
    lon, lat = net.convertXY2LonLat(x, y)
    return round(lat, 5), round(lon, 5)


@server.tool()
def find_evacuation_route(start_location: str, traffic_level: float = 2.0) -> dict:
    """Find the way out of Sarasota hurricane evacuation Zone C (Levels A-C) from a starting place,
    using a student traffic simulation (SUMO). Compares a shortest-distance route with a
    queue-aware route that avoids simulated traffic queues and red-light waits.

    start_location: address or place name in western Sarasota (Lido Key, Siesta Key, downtown,
                    mainland west of I-75), or "latitude, longitude".
    traffic_level:  evacuation traffic level: 1 = normal day, 2 = County planning level,
                    4 to 6 = heavy stress tests. The first request for a new level takes a few minutes."""
    try:
        lat, lon, label = locate(start_location)
    except Exception as exc:
        return {"error": f"Could not find '{start_location}'. Try a more exact address or 'latitude, longitude'. ({exc})"}
    if not (BOX[0] <= lon <= BOX[2] and BOX[1] <= lat <= BOX[3]):
        return {"error": f"{label} ({lat:.4f}, {lon:.4f}) is outside the model's study area "
                         "(Gulf to just past I-75, Pine View School to just north of Fruitville Rd)."}
    from shapely.geometry import Point
    lvl = level_of_point = None
    for l in "ABCDE":
        if l in level_poly and level_poly[l].contains(Point(lon, lat)):
            level_of_point = l
            break
    if not zp.contains(Point(lon, lat)):
        return {"start": label, "coordinates": [round(lat, 5), round(lon, 5)],
                "evacuation_level_here": level_of_point or "none",
                "result": "This place is outside the evacuating zone (Levels A-C), so no evacuation route is needed."}
    snap = snap_point(lon, lat, radius=300)
    if not snap:
        return {"error": f"No main road within 300 m of {label}; the model only has main roads."}
    edge, pos = snap
    frac = pos / edge.getLength()

    level = float(traffic_level)
    if ONLINE:                                            # the online copy has no SUMO: use the saved levels only
        saved = [1.0, 2.0, 4.0, 5.0, 6.0]
        level = min(saved, key=lambda v: abs(v - level))
    with contextlib.redirect_stdout(sys.stderr):
        data = run_congestion(level=level, seed=1, snapshot=SNAPSHOT)
    traffic_level = level
    roads = data["roads"]
    qcost = lambda e: roads[e.getID()]["queue_cost_s"]

    results = {}
    for name, route in (("shortest_distance_route", shortest_route(edge, frac)),
                        ("queue_aware_route", route_out(edge, qcost, frac))):
        if not route:
            results[name] = {"error": "no route out found"}
            continue
        results[name] = {"distance_km": round(route_length(route, frac) / 1000, 2),
                         "estimated_minutes": round(route_cost(route, qcost, frac) / 60, 1),
                         "roads": road_names(route),
                         "exits_zone_at": exit_point(route)}
    s, q = results.get("shortest_distance_route", {}), results.get("queue_aware_route", {})
    rec = "queue_aware_route" if q.get("estimated_minutes", 1e9) < s.get("estimated_minutes", 1e9) - 0.05 else "shortest_distance_route"
    return {"start": label,
            "coordinates": [round(lat, 5), round(lon, 5)],
            "evacuation_level_here": level_of_point,
            "zone_explained": ("'Zone C' in this project means the whole area evacuated when the County calls "
                               "Levels A, B and C. This start point is in Level " + str(level_of_point) +
                               ", which is inside that area. The routes lead to the edge of the Level A-C area."),
            "traffic_level": f"{float(traffic_level):g}x",
            "traffic_level_explained": "1x = normal day; 2x = County planning level for an evacuation; 4x-6x = stress tests.",
            "simulated_traffic_whole_study_area": data["summary"],
            **results,
            "recommended": rec,
            "same_route": s.get("roads") == q.get("roads") and s.get("distance_km") == q.get("distance_km"),
            "note": "This is a 9th-grade science fair project (Sarasota County STEM Fair), not an emergency service. Student model of western Sarasota: scaled-down traffic, guessed signal timing, main roads only. "
                    "Times are estimates from the simulated traffic 40 minutes into an evacuation, not real-time traffic."}


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--test":      # python evac_server.py --test "27.257, -82.537" 4
        loc = sys.argv[2] if len(sys.argv) > 2 else "27.25709, -82.536754"
        lv = float(sys.argv[3]) if len(sys.argv) > 3 else 4
        print(json.dumps(find_evacuation_route(loc, lv), indent=2))
    elif ONLINE:                                          # on Render: answer over the internet
        server.run("streamable-http", host="0.0.0.0", port=int(os.environ["PORT"]),
                   stateless_http=True, json_response=True)
    else:                                                 # on the computer: Claude Desktop
        server.run()
