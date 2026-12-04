"""Shared pieces for the evacuation experiment (Steps 10, 11, 12).
Run all scripts from the baseline_v3 folder (the one that contains network/ and traffic/)."""
import heapq, itertools, json, os
import sumolib
from shapely.geometry import shape, Point, LineString
from shapely.ops import unary_union
from shapely.prepared import prep

NET_FILE = "network/main_act.net.xml"
LEVELS_FILE = "inputs/evac_levels_A-E_100m.geojson"
EVAC = {"A", "B", "C"}          # levels that evacuate in this run (change per run)

net = sumolib.net.readNet(NET_FILE, withPrograms=True)
_gj = json.load(open(LEVELS_FILE))
level_poly = {f["properties"]["level"]: shape(f["geometry"]) for f in _gj["features"]}
zone = unary_union([level_poly[l] for l in EVAC])
# The 100 m map has small "holes" (single grid squares not in Levels A-C) inside the zone.
# They are not real safe areas, so fill every hole smaller than MIN_HOLE_HA hectares.
MIN_HOLE_HA = 100
def _fill_small_holes(z, min_ha):
    from shapely.geometry import Polygon, MultiPolygon
    import math
    k = 111320 ** 2 * math.cos(math.radians(27.3)) / 1e4          # square degrees -> hectares here
    parts = list(z.geoms) if isinstance(z, MultiPolygon) else [z]
    out = [Polygon(p.exterior, [r for r in p.interiors if Polygon(r).area * k >= min_ha]) for p in parts]
    return unary_union(out)
zone = _fill_small_holes(zone, MIN_HOLE_HA)
zp = prep(zone)
edges = [e for e in net.getEdges() if e.allows("passenger")]


def _lonlat(x, y):
    return net.convertXY2LonLat(x, y)


def classify(e):
    """('in',1) whole road inside; ('out',0) road starts outside;
    ('cross',f) starts inside and leaves the zone at fraction f of its length."""
    line = LineString(e.getShape())
    L = line.length
    n = max(2, int(L // 10) + 1)                  # a test point about every 10 m
    flags = []
    for i in range(n + 1):
        x, y = line.interpolate(L * i / n).coords[0]
        lon, lat = _lonlat(x, y)
        flags.append(zp.contains(Point(lon, lat)))
    if not flags[0]:
        return ("out", 0.0)
    if all(flags):
        return ("in", 1.0)
    return ("cross", flags.index(False) / n)


_cache = "evac_info_" + "".join(sorted(EVAC)) + "_v2.json"
if os.path.exists(_cache):
    info = {k: tuple(v) for k, v in json.load(open(_cache)).items()}
else:
    info = {e.getID(): classify(e) for e in edges}
    json.dump(info, open(_cache, "w"))


def level_of(e):
    """Which county level (A-E) the middle of a road is in, or None."""
    s = e.getShape()
    x, y = s[len(s) // 2]
    lon, lat = _lonlat(x, y)
    p = Point(lon, lat)
    for l in "ABCDE":
        if l in level_poly and level_poly[l].contains(p):
            return l
    return None


def route_out(start, cost, start_frac=0.0):
    """Cheapest route from the start of road `start` to the nearest point outside the
    evacuating zone. `cost(edge)` is the cost of driving a whole road
    (length for the shortest-distance router, travel time for the congestion-aware one).
    `start_frac` = how far along the start road the car begins (0 = start of road, 0.5 = halfway)."""
    sid = start.getID()
    tie = itertools.count()
    best, prev = {start.getID(): 0.0}, {}
    pq = [(0.0, next(tie), start, False)]
    while pq:
        c, _, e, done = heapq.heappop(pq)
        eid = e.getID()
        if done or info[eid][0] == "out":          # reached an exit point
            path = [eid]
            while path[-1] in prev:
                path.append(prev[path[-1]])
            return path[::-1]
        if c > best[eid]:
            continue
        kind, frac = info[eid]
        if kind == "cross":                          # leaves part-way along this road
            heapq.heappush(pq, (c + frac * cost(e), next(tie), e, True))
            continue
        for nxt in e.getOutgoing():
            nid = nxt.getID()
            if nid not in info:
                continue
            nc = c + cost(e) * ((1.0 - start_frac) if eid == sid else 1.0)
            if nc < best.get(nid, 1e18):
                best[nid], prev[nid] = nc, eid
                heapq.heappush(pq, (nc, next(tie), nxt, False))
    return None


def shortest_route(start, start_frac=0.0):
    return route_out(start, lambda e: e.getLength(), start_frac)


def freeflow_route(start, start_frac=0.0):
    return route_out(start, lambda e: e.getLength() / max(e.getSpeed(), 1.0), start_frac)


class TravelTimeAverage:
    """Keeps each road's travel time averaged over the last WINDOW seconds.
    A reading is taken every EVERY seconds (reading all roads every second would be slow)."""
    def __init__(self, window=300, every=10):
        from collections import deque
        self.every = every
        self.samples = deque(maxlen=max(1, window // every))
        self.sum = {eid: 0.0 for eid in info}
        self.hsamples = deque(maxlen=max(1, window // every))
        self.hsum = {eid: 0.0 for eid in info}

    def update(self, traci, t):
        if int(t) % self.every:
            return
        snap = {eid: traci.edge.getTraveltime(eid) for eid in info}
        if len(self.samples) == self.samples.maxlen:      # drop the oldest reading
            old = self.samples[0]
            for eid in info:
                self.sum[eid] -= old[eid]
        self.samples.append(snap)
        for eid in info:
            self.sum[eid] += snap[eid]
        halt = {eid: traci.edge.getLastStepHaltingNumber(eid) for eid in info}
        if len(self.hsamples) == self.hsamples.maxlen:
            old = self.hsamples[0]
            for eid in info:
                self.hsum[eid] -= old[eid]
        self.hsamples.append(halt)
        for eid in info:
            self.hsum[eid] += halt[eid]

    def get(self, eid):
        return self.sum[eid] / len(self.samples)

    def halting(self, eid):
        """Average number of stopped cars on the road over the window."""
        return self.hsum[eid] / len(self.hsamples)


def congestion_route(start, tta, start_frac=0.0):
    """Uses each road's travel time averaged over the last few minutes (tta = TravelTimeAverage)."""
    return route_out(start, lambda e: tta.get(e.getID()), start_frac)


def _signal_waits():
    """Expected wait at the traffic light at the END of each road: red^2 / (2 x cycle),
    from the signal programs stored in the network file (averaged over the road's turns)."""
    progs = {}
    for tls in net.getTrafficLights():
        p = list(tls.getPrograms().values())
        if p:
            progs[tls.getID()] = p[0].getPhases()
    waits, greens = {}, {}
    for e in edges:
        w, gs = [], []
        for conns in e.getOutgoing().values():
            for c in conns:
                tid, li = c.getTLSID(), c.getTLLinkIndex()
                if not tid or tid not in progs or li is None or li < 0:
                    continue
                phases = progs[tid]
                cycle = sum(ph.duration for ph in phases)
                green = sum(ph.duration for ph in phases if li < len(ph.state) and ph.state[li] in "Gg")
                red = cycle - green
                if cycle > 0:
                    w.append(red * red / (2.0 * cycle))
                    gs.append(green / cycle)
        waits[e.getID()] = sum(w) / len(w) if w else 0.0
        greens[e.getID()] = max(0.1, sum(gs) / len(gs)) if gs else 1.0
    return waits, greens


signal_wait, green_share = _signal_waits()
DISCHARGE = 0.5        # cars per second per lane that leave a queue when they can go (about 1,800 per hour)


def queue_cost(e, tta):
    """Queue-aware travel time of a road:
    drive time at the speed limit + expected wait at the light + time for the cars queued ahead to clear."""
    eid = e.getID()
    drive = e.getLength() / max(e.getSpeed(), 1.0)
    clear = tta.halting(eid) / (e.getLaneNumber() * DISCHARGE * green_share.get(eid, 1.0))
    return drive + signal_wait.get(eid, 0.0) + clear


def queue_route(start, tta, start_frac=0.0):
    return route_out(start, lambda e: queue_cost(e, tta), start_frac)





def snap_point(lon, lat, radius=100.0):
    """Snap a map point to the nearest car road that is fully inside the zone.
    Returns (edge, position in metres from the start of the road) or None."""
    from sumolib.geomhelper import polygonOffsetWithMinimumDistanceToPoint
    x, y = net.convertLonLat2XY(lon, lat)
    near = sorted(net.getNeighboringEdges(x, y, radius), key=lambda t: t[1])
    for e, d in near:
        if e.getID() in info and info[e.getID()][0] == "in" and e.getLength() >= 50:
            pos = polygonOffsetWithMinimumDistanceToPoint((x, y), e.getShape())
            return e, max(0.0, min(pos, e.getLength() - 15.0))
    return None


def route_length(route, start_frac=0.0):
    """Driving length in metres up to the exit point."""
    total = -start_frac * net.getEdge(route[0]).getLength()
    for i, eid in enumerate(route):
        L = net.getEdge(eid).getLength()
        kind, frac = info[eid]
        if kind == "cross" and i == len(route) - 1:
            L *= frac
        elif kind == "out":
            L = 0.0
        total += L
    return total


def has_exited(vid, traci):
    road = traci.vehicle.getRoadID(vid)
    kind = info.get(road, (None, 0))[0]
    if kind == "out":
        return True
    if kind == "cross":
        lane_len = traci.lane.getLength(traci.vehicle.getLaneID(vid))
        return traci.vehicle.getLanePosition(vid) >= info[road][1] * lane_len
    return False


def route_cost(route, cost, start_frac=0.0):
    """Predicted cost of a route with a given cost function (same rules as route_out)."""
    total = 0.0
    for i, eid in enumerate(route):
        e = net.getEdge(eid)
        kind, frac = info[eid]
        if kind == "out":
            break
        part = 1.0
        if i == 0:
            part -= start_frac
        if kind == "cross":
            part = frac - (start_frac if i == 0 else 0.0)
        total += cost(e) * max(part, 0.0)
    return total
