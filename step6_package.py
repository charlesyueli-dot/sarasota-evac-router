"""Step 16: the whole simulation packaged as one function.

    from step6_package import run_congestion
    data = run_congestion(level=4, seed=1, snapshot=3600)

It runs SUMO with the baseline traffic plus the evacuation traffic for that level, stops at the
snapshot time, and returns the congestion on every road (the same numbers the queue router uses).
The result is also saved as a JSON file, so asking again for the same level, seed and time loads
the file instead of re-running SUMO (a run takes a few minutes).

Run it from the baseline_v3 folder. Quick test from Command Prompt:
    python step6_package.py 4          (level 4x, seed 1, snapshot at 3600 s)
    python step6_package.py 2 1 3000   (level 2x, seed 1, snapshot at 3000 s)
"""
import json, os, random, subprocess, sys
import xml.etree.ElementTree as ET
import traci
from common import *

BASELINE = "traffic/baseline_traffic.rou.xml"
T0, T1 = 1200, 4800                     # evacuation window (s), same as step3_make_evac.py


def make_evac_file(level, seed=11):
    """Make the extra evacuating cars for a level (same rule as step3_make_evac.py).
    level m adds (m - 1) x the normal number of cars leaving Zone C in the window."""
    name = f"evac_{level:g}x.rou.xml"
    if os.path.exists(name):
        return name
    n_exit = 0
    for v in ET.parse(BASELINE).getroot().iter("vehicle"):
        if not T0 <= float(v.get("depart")) <= T1:
            continue
        k = [info[x][0] for x in v.find("route").get("edges").split() if x in info]
        if any(a == "in" and b != "in" for a, b in zip(k, k[1:])):
            n_exit += 1
    zone_edges = [e for e in edges if info[e.getID()][0] == "in" and e.getLength() >= 30]
    w = [e.getLength() for e in zone_edges]
    random.seed(seed)
    cars = []
    for i in range(int(round((level - 1) * n_exit))):
        o = random.choices(zone_edges, w)[0]
        r = freeflow_route(o)
        if r:
            cars.append((random.uniform(T0, T1), i, r))
    with open(name, "w") as f:
        f.write("<routes>\n")
        for dep, i, r in sorted(cars):
            f.write(f'<vehicle id="ev{i}" depart="{dep:.1f}" departLane="best"><route edges="{" ".join(r)}"/></vehicle>\n')
        f.write("</routes>\n")
    return name


def run_congestion(level=2.0, seed=1, snapshot=3600, window=300, use_cache=True):
    """Run the simulation at a traffic level and return the congestion on every road.

    level    : evacuation level (1 = normal day, 2 = 2x outbound traffic, ...)
    seed     : SUMO random seed
    snapshot : simulation time (s) at which the congestion is read (evacuation runs 1,200-4,800 s)
    window   : length of the moving average (s), 300 = 5 minutes like the queue router

    Returns a dict:
      level, seed, snapshot_s, window_s, evacuating_levels
      summary: cars_on_road, cars_stopped, avg_speed_ms
      roads:   {road_id: {zone ("in"/"cross"/"out"), length_m, lanes, speed_limit_ms,
                          stopped_avg, sumo_traveltime_s, freeflow_s, signal_wait_s, queue_cost_s}}
    """
    cache = f"congestion_{level:g}x_seed{seed}_t{snapshot}.json"
    if use_cache and os.path.exists(cache):
        return json.load(open(cache))

    routes = BASELINE
    if level > 1:
        routes += "," + make_evac_file(level)
    traci.start([sumolib.checkBinary("sumo"), "-n", NET_FILE, "-r", routes, "--begin", "0",
                 "--end", str(snapshot + 10), "--time-to-teleport", "-1", "--ignore-route-errors", "true",
                 "--seed", str(seed), "--no-step-log", "true", "--no-warnings", "true"],
                stdout=subprocess.DEVNULL)          # keep SUMO's messages out of the way
    tta = TravelTimeAverage(window=window, every=10)
    while traci.simulation.getTime() < snapshot:
        traci.simulation.step()
        tta.update(traci, traci.simulation.getTime())
    ids = traci.vehicle.getIDList()
    speeds = [traci.vehicle.getSpeed(v) for v in ids]
    summary = {"cars_on_road": len(ids),
               "cars_stopped": sum(1 for s in speeds if s < 0.1),
               "avg_speed_ms": round(sum(speeds) / len(speeds), 2) if speeds else 0.0}
    traci.close()

    roads = {}
    for eid, (kind, frac) in info.items():
        e = net.getEdge(eid)
        roads[eid] = {"zone": kind,
                      "length_m": round(e.getLength(), 1),
                      "lanes": e.getLaneNumber(),
                      "speed_limit_ms": round(e.getSpeed(), 2),
                      "stopped_avg": round(tta.halting(eid), 2),
                      "sumo_traveltime_s": round(tta.get(eid), 1),
                      "freeflow_s": round(e.getLength() / max(e.getSpeed(), 1.0), 1),
                      "signal_wait_s": round(signal_wait.get(eid, 0.0), 1),
                      "queue_cost_s": round(queue_cost(e, tta), 1)}
    data = {"level": level, "seed": seed, "snapshot_s": snapshot, "window_s": window,
            "evacuating_levels": sorted(EVAC), "summary": summary, "roads": roads}
    with open(cache, "w") as f:
        json.dump(data, f)
    return data


if __name__ == "__main__":
    lvl = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
    sd = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    snap = int(sys.argv[3]) if len(sys.argv) > 3 else 3600
    d = run_congestion(lvl, sd, snap)
    s = d["summary"]
    print(f"level {lvl:g}x, seed {sd}, at {snap} s: {s['cars_on_road']} cars on the road, "
          f"{s['cars_stopped']} stopped, average speed {s['avg_speed_ms']} m/s")
    worst = sorted(d["roads"].items(), key=lambda kv: kv[1]["queue_cost_s"] - kv[1]["freeflow_s"], reverse=True)[:5]
    print("most delayed roads (extra seconds over free flow):")
    for rid, r in worst:
        print(f"  {rid}: {r['queue_cost_s'] - r['freeflow_s']:.0f} s extra, {r['stopped_avg']:.1f} cars stopped on average")
    print("saved:", f"congestion_{lvl:g}x_seed{sd}_t{snap}.json")
