"""Build a drivable CARLA + SUMO map for a bounding box from OpenStreetMap.

    python -m coupledcarla.mapbuild experiments/eindhoven_centre.yaml

Steps (all with SUMO's netconvert; carla.Osm2Odr segfaults in 0.9.16 on Linux and Windows):
1. OSM extract from Overpass (cached in the map folder as map.osm; --force reuses it, --refetch fetches it again).
2. OSM -> SUMO net (geo.net.xml), keeping the configured road types, cycleways and guessed sidewalks; roads without
   maxspeed get the country's urban default limit instead of netconvert's rural one (urbanspeeds.py).
3. Pruning: dead-end chains are removed and only the largest strongly connected road graph is kept, so a car
   that follows lanes can always go on (at the cut edge of the box, roads would otherwise end in the void).
4. Pruned net -> OpenDRIVE (map.xodr), validated with carla.Map.
5. OpenDRIVE -> SUMO net with CARLA's netconvert_carla.py (map.net.xml), so SUMO and CARLA share road ids.
6. Paved lanes: OSM brick and sett roads as OpenDRIVE lane materials (road_surfaces.py; map.road_surfaces: false
   leaves them asphalt).
7. Scenery from real-world data (scenery.py, realworld.py): buildings, trees, street furniture, ground.
geo.net.xml keeps the projection, and CARLA (x, y) = (geo x, -geo y), see geo.py.

With map.elevation, every road node gets its ground height from a terrain model (AHN in the Netherlands,
the AWS Terrain Tiles elsewhere) before step 2, relative to the lowest point of the box, so the roads,
the OpenDRIVE and the SUMO net climb and fall as the real streets do. Bridges and tunnels keep a straight
grade between their ends (the terrain model would drop a bridge into the river), bridges raised by layer.

    python -m coupledcarla.mapbuild experiments/lyon.yaml --scenery    # redo only step 6
    python -m coupledcarla.mapbuild experiments/lyon.yaml --sumo-net   # redo only step 5 (SUMO's net, transit.json)
"""
import argparse
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

import requests

from . import config, realworld, urbanspeeds
from .tramnet import wanted as trams_wanted

OVERPASS = ["https://overpass-api.de/api/interpreter", "https://overpass.openstreetmap.fr/api/interpreter",
            "https://overpass.kumi.systems/api/interpreter",
            "https://overpass.private.coffee/api/interpreter",
            "https://maps.mail.ru/osm/tools/overpass/api/interpreter"]


def log(msg, t0=[time.time()]):
    print(f"[mapbuild {time.time() - t0[0]:6.1f}s] {msg}", flush=True)


def fetch_osm(bbox, path):
    if path.exists() and path.stat().st_size > 0:
        return
    s, w, n, e = bbox
    query = f'[out:xml][timeout:180];(way["highway"]({s},{w},{n},{e});>;);out body;'
    for attempt in range(2):
        for url in OVERPASS:
            try:
                r = requests.post(url, data={"data": query}, headers=realworld.UA, timeout=120)
                r.raise_for_status()
                if re.search(rb"<remark>\s*runtime error", r.content[:4000] + r.content[-4000:]):
                    log(f"Overpass {url}: a partial answer (runtime error: out of time or memory)")
                elif b"<way" in r.content:
                    path.write_bytes(r.content)
                    log(f"OSM from {url}: {len(r.content) / 1e6:.1f} MB")
                    return
            except requests.RequestException as err:
                log(f"Overpass {url} failed: {err}")
        time.sleep(15)
    raise RuntimeError("no Overpass server answered")


def _number(text):
    """'12', '12 m', '12.5;14' -> the first number, or None."""
    import re
    m = re.match(r"\s*([0-9]+(?:\.[0-9]+)?)", str(text or ""))
    return float(m.group(1)) if m else None


def fetch_buildings(bbox, geo_net, path):
    """OSM building footprints in CARLA metres with a height estimate, for the trial viewer and figures."""
    import sumolib
    if not path.exists():
        s, w, n, e = bbox
        query = f'[out:json][timeout:180];way["building"]({s},{w},{n},{e});out geom tags;'
        data = None
        for url in OVERPASS:
            try:
                r = requests.post(url, data={"data": query}, headers=realworld.UA, timeout=120)
                r.raise_for_status()
                data = r.json()
                if "runtime error" in str(data.get("remark", "")):      # a partial answer
                    raise ValueError(data["remark"])
                break
            except (requests.RequestException, ValueError) as err:
                log(f"Overpass buildings {url} failed: {err}")
        if data is None:
            return 0
        net = sumolib.net.readNet(str(geo_net), withInternal=False)
        out = []
        for el in data.get("elements", []):
            geom, tags = el.get("geometry"), el.get("tags", {})
            if not geom or len(geom) < 3:
                continue
            pts = []
            for g in geom:
                x, y = net.convertLonLat2XY(g["lon"], g["lat"])
                pts.append([round(x, 2), round(-y, 2)])
            h = _number(tags.get("height"))
            if h is None:
                levels = _number(tags.get("building:levels"))
                h = 3.2 * levels + 1.0 if levels is not None else 9.0
            out.append({"h": round(h, 1), "p": pts})
        path.write_text(json.dumps(out, separators=(",", ":")))
        log(f"{len(out)} building footprints")
    return len(json.loads(path.read_text()))


# Lane floors for OSM `width` tags (floor79, 2026-12-21): netconvert splits a way's `width` evenly over its lanes with
# no lower bound (a two-way street tagged width=2 got 1.0 m lanes, narrower than a car). A narrow minor street keeps
# its real width down to NARROW_LANE_M per lane (CROW: two cars pass at walking pace on 4.5 m), as carla-digitaltwins
# twins do (LaneRules.narrow_floor); other roads keep at least map.lane_width per lane (the twins' taper floor rule).
NARROW_LANE_M = 2.25
NARROW_CLASSES = {"residential", "living_street", "service", "unclassified", "pedestrian"}


def _osm_lanes(tags):
    """Lanes netconvert divides a way's width by: its `lanes` tag, else one per direction."""
    try:
        return max(1, int(float(tags["lanes"].split(";")[0])))
    except (KeyError, ValueError):
        return 1 if tags.get("oneway") in ("yes", "true", "1", "-1") or tags.get("junction") == "roundabout" else 2


def _osm_width(v):
    m = re.match(r"\s*([0-9]+(?:[.,][0-9]+)?)\s*(m|meters?)?\s*$", v or "")
    return float(m.group(1).replace(",", ".")) if m else None


def floor_osm_widths(osm_in, osm_out, lane_width, narrow=NARROW_LANE_M):
    """Copy the OSM file with each highway's `width` raised to its lanes x its floor (NARROW_CLASSES: `narrow`,
    others: `lane_width`) where it is below; returns the number of ways raised (0: nothing written)."""
    import xml.etree.ElementTree as ET
    tree = ET.parse(osm_in)
    raised = 0
    for w in tree.getroot().iter("way"):
        tags = {t.get("k"): t for t in w.findall("tag")}
        hw = tags.get("highway")
        width = _osm_width(tags["width"].get("v")) if "width" in tags else None
        if hw is None or width is None:
            continue
        vals = {k: t.get("v") for k, t in tags.items()}
        lo = (narrow if vals["highway"] in NARROW_CLASSES else lane_width) * _osm_lanes(vals)
        if width < lo - 1e-6:
            tags["width"].set("v", f"{lo:.2f}")
            raised += 1
    if raised:
        tree.write(osm_out, encoding="utf-8", xml_declaration=True)
    return raised


def add_elevation(osm_in, osm_out, dem, base):
    """Copy the OSM file with an `ele` tag (metres above `base`) on every node of a highway."""
    import math
    import xml.etree.ElementTree as ET
    import numpy as np
    tree = ET.parse(osm_in)
    root = tree.getroot()
    nodes = {n.get("id"): n for n in root.iter("node")}
    used, ways = set(), []
    for w in root.iter("way"):
        tags = {t.get("k"): t.get("v") for t in w.findall("tag")}
        if "highway" not in tags:
            continue
        refs = [nd.get("ref") for nd in w.findall("nd") if nd.get("ref") in nodes]
        used.update(refs)
        level = tags.get("bridge", "no") not in ("no", "false") or tags.get("tunnel", "no") not in ("no", "false")
        ways.append((refs, level, tags))
    ids = sorted(used)
    lat = np.array([float(nodes[i].get("lat")) for i in ids])
    lon = np.array([float(nodes[i].get("lon")) for i in ids])
    ele = dict(zip(ids, (dem.sample(lat, lon) - base).tolist()))
    # bridges and tunnels: chains of such ways get heights interpolated between their abutments
    ground_nodes = set(r for refs, level, _ in ways if not level for r in refs)
    parent = {}            # union-find over the nodes of connected bridge/tunnel ways

    def find(a):
        while parent.setdefault(a, a) != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    for refs, level, tags in ways:
        if level:
            for a, b in zip(refs, refs[1:]):
                parent[find(a)] = find(b)
    groups = {}
    layer_of = {}
    for refs, level, tags in ways:
        if level:
            try:
                layer = float(tags.get("layer", "1" if tags.get("bridge", "no") != "no" else "-1"))
            except ValueError:
                layer = 0.0
            for r in refs:
                groups.setdefault(find(r), set()).add(r)
                layer_of[r] = layer

    def metres(a, b):
        la, lb = float(nodes[a].get("lat")), float(nodes[b].get("lat"))
        dx = (float(nodes[b].get("lon")) - float(nodes[a].get("lon"))) * 111320 * math.cos(math.radians(la))
        return math.hypot(dx, (lb - la) * 110540)
    levelled = 0
    for members in groups.values():
        ends = [r for r in members if r in ground_nodes]
        if not ends:
            continue
        for r in members:
            if r in ground_nodes:
                continue
            d = [(metres(r, e), e) for e in ends]
            wsum = sum(1.0 / max(di, 1.0) ** 2 for di, _ in d)
            z = sum(ele[e] / max(di, 1.0) ** 2 for di, e in d) / wsum
            near = min(di for di, _ in d)
            if layer_of.get(r, 0) > 0:           # a bridge over another road: up to 5 m per layer, ramped
                z += 5.0 * layer_of[r] * min(1.0, near / 40.0)
            ele[r] = z
            levelled += 1
    for i, z in ele.items():
        n = nodes[i]
        for t in n.findall("tag"):
            if t.get("k") == "ele":
                n.remove(t)
        ET.SubElement(n, "tag", k="ele", v=f"{z:.2f}")
    tree.write(osm_out, encoding="utf-8", xml_declaration=True)
    log(f"elevation on {len(ele)} road nodes ({levelled} on bridges or in tunnels levelled)")


def netconvert(*args):
    subprocess.check_call(["netconvert", "--no-warnings", *args])


def prune(net_file):
    """Edge ids to keep: the largest strongly connected car graph without dead-end chains, plus bike-only edges."""
    import networkx as nx
    import sumolib

    net = sumolib.net.readNet(str(net_file))
    car = [e for e in net.getEdges() if e.allows("passenger")]
    other = [e.getID() for e in net.getEdges() if not e.allows("passenger")]
    und = nx.Graph()
    for e in car:
        und.add_edge(e.getFromNode().getID(), e.getToNode().getID())
    dead = set()
    while True:
        leaves = [n for n in und.nodes if und.degree(n) <= 1]
        if not leaves:
            break
        dead.update(leaves)
        und.remove_nodes_from(leaves)
    dig = nx.DiGraph()
    for e in car:
        a, b = e.getFromNode().getID(), e.getToNode().getID()
        if a not in dead and b not in dead:
            dig.add_edge(a, b)
    core = max(nx.strongly_connected_components(dig), key=len) if dig.number_of_nodes() else set()
    keep = [e.getID() for e in car if e.getFromNode().getID() in core and e.getToNode().getID() in core]
    log(f"pruning: {len(car)} car edges -> {len(keep)} kept ({len(dead)} dead-end nodes, "
        f"core of {len(core)} junctions); {len(other)} bike/foot-only edges kept")
    return keep + other


def name_signals(xodr):
    """netconvert writes <signal> without a name, and netconvert_carla.py skips every unnamed traffic light,
    so SUMO would get none; give each signal a name. Ids longer than 32 characters (netconvert joins junction ids:
    up to 158 in Eindhoven) become short ones, sig<n>: CARLA 1.0 warns about every long id on every lookup, which
    filled its log with gigabytes. The <controller>s refer to signals by id (<control signalId>), so they get the
    same short ids: a dangling one crashes the CARLA 0.9.16 server while it loads the map (std::out_of_range in
    unordered_map::at). SUMO's traffic lights are named after junctions."""
    import re
    text = xodr.read_text(encoding="utf-8")
    short = {}

    def repl(m):
        sid, rest = m.group(1), m.group(2)
        long_id = len(sid) > 32
        if long_id:
            sid = short.setdefault(sid, f"sig{len(short)}")
        named = re.search(r'\bname="([^"]*)"', rest)
        if named and (not long_id or named.group(1) != m.group(1)):
            return f'<signal id="{sid}"{rest}'      # its own name (a sign type, a short id) stays
        rest = re.sub(r'\s*\bname="[^"]*"', "", rest)
        return f'<signal id="{sid}" name="{sid}"{rest}'
    text, n = re.subn(r'<signal id="([^"]*)"([^>]*)', repl, text)
    text = re.sub(r'(<(?:control signalId|signalReference id)=")([^"]*)"',
                  lambda m: f'{m.group(1)}{short.get(m.group(2), m.group(2))}"', text)
    xodr.write_text(text, encoding="utf-8")
    log(f"named {n} OpenDRIVE signals ({len(short)} long ids shortened)")


def check_xodr(xodr):
    try:
        import carla
    except ImportError:          # macOS has no carla package: the map is built, CARLA checks it when it loads it
        log("OpenDRIVE: not checked (carla module not installed)")
        return {"lane_links": None, "waypoints": None, "lane_ends": None, "tl_signals": None}
    m = carla.Map("check", xodr.read_text(encoding="utf-8"))
    wps = m.generate_waypoints(5.0)
    ends = sum(1 for w in wps if w.lane_type == carla.LaneType.Driving and not w.next(5.0))
    tls = len(m.get_all_landmarks_of_type("1000001"))
    log(f"OpenDRIVE: {len(m.get_topology())} lane links, {len(wps)} waypoints, {ends} lane ends, "
        f"{tls} traffic-light signals")
    return {"lane_links": len(m.get_topology()), "waypoints": len(wps), "lane_ends": ends, "tl_signals": tls}


def build_scenery(cfg, out, meta, cmap=None, server_major=None, log=log):
    """Scenery and buildings for a built map (scenery.py), recorded in meta. On a baked CARLA level (map.carla_level)
    only trees, bushes, lamps, street furniture and signs: the level has its own buildings and ground."""
    mc = cfg["map"]
    if mc.get("carla_town"):     # a CARLA town has its own scenery: parked cars only (towns.py)
        from . import towns
        return towns.build_scenery(dict(cfg, map=dict(mc, bbox=mc.get("bbox") or meta.get("bbox"))), out, meta, cmap,
                                   server_major, log)
    from . import scenery
    from .geo import Geo
    if meta.get("bbox") and list(mc.get("bbox") or []) != list(meta["bbox"]):
        if mc.get("bbox"):
            log(f"map.bbox {mc['bbox']} is not the built map's {meta['bbox']}: the scenery follows the built roads "
                f"(rebuild with --force for the new box)")
        mc = dict(mc, bbox=meta["bbox"])
    if mc.get("carla_level"):
        mc = dict(mc, scenery=dict(mc.get("scenery") or {}, buildings=False, ground=False))
    cfg = dict(cfg, map=mc)
    elev = meta.get("elevation")
    dem = realworld.Dem.load(out / "real" / "dem.npz") if elev else None
    res = scenery.build(out, cfg, Geo(out / "geo.net.xml"), dem, elev["base_m"] if elev else 0.0, cmap, log,
                        server_major)
    meta["scenery"] = res["counts"]
    if mc.get("carla_level"):
        # a twin exported with TwinModel's water step has its water in the level (and in its OpenDRIVE, twinWater):
        # into scenery.json "water" for the ships; the scenery's own water (and a port tile's) is ground scenery,
        # which a baked level never gets, so nothing is laid twice (levelwater.py)
        from . import levelwater
        n_water = levelwater.into_scenery(out, log)
        if n_water:
            meta["scenery"] = dict(meta["scenery"], level_water_bodies=n_water)
        if n_water and (mc.get("scenery") or {}).get("port_tile"):
            log("scenery: map.scenery.port_tile is not laid on a baked level: the level has its own water")
    photo = (mc.get("scenery") or {}).get("photo_corrections")
    if photo:        # street-photo evidence (streetphotos.py): off by default
        from . import streetphotos
        ground = None
        if dem is not None:
            geo = Geo(out / "geo.net.xml")

            def dem_ground(x, y):
                return float(dem.sample(*geo.to_latlon(x, y))) - elev["base_m"]
            ground = dem_ground
        streetphotos.correct_map(out, [photo] if isinstance(photo, str) else list(photo), apply=True, meta=meta,
                                 ground=ground, log=log)
    meta["buildings"] = len(json.loads((out / "buildings.json").read_text()))
    srcs = set(res["sources"]) | ({elev["source"]} if elev else set())
    meta["sources"] = {k: {"what": realworld.SOURCES[k][0], "licence": realworld.SOURCES[k][1]}
                       for k in sorted(srcs) if k in realworld.SOURCES}
    if server_major is None:      # at build time, not in a trial: the crowd's places (Overture over S3: minutes)
        try:
            from . import crowdpeds
            crowdpeds.overture_places(mc["bbox"], out / "real" / "overture_places.json")
        except Exception as err:  # noqa: BLE001 - the crowd fetches (or skips) them itself
            log(f"crowd places not fetched ({type(err).__name__}: {err})")
        # the cycle network's OSM routes and ways (cycling.py): fetched by a map's first trial before, which then
        # waited minutes for Overpass, or ran with random bike trips when it was down (Eindhoven, 2026-12-22)
        try:
            from . import cycling
            cycling.osm_cycling(meta.get("bbox") or mc["bbox"], out / "real" / "osm_cycling.json")
        except Exception as err:  # noqa: BLE001 - a trial fetches it itself
            log(f"cycle routes not fetched ({type(err).__name__}: {err})")
    return meta


def _lefthand(net_file):
    import re
    head = Path(net_file).read_text(encoding="utf-8", errors="ignore")[:4000] if Path(net_file).exists() else ""
    m = re.search(r"<net [^>]*>", head)
    return bool(m and 'lefthand="true"' in m.group(0))


def xodr_lefthand(xodr_file):
    """Whether an OpenDRIVE drives on the left: its roads say rule="LHT" (a left-hand twin, carla-digitaltwins)."""
    p = Path(xodr_file)
    if not p.exists():
        return False
    with open(p, encoding="utf-8", errors="ignore") as f:
        head = f.read(2_000_000)
    return 'rule="LHT"' in head


def scenery_for_server(cfg, out, server_major, log=log):
    """True when the map's scenery.json suits a server of this major CARLA version (0 for 0.9.x, 1 for 1.0).
    Scenery built with the other version's mesh catalogue names meshes this server does not have, so it is
    rebuilt first from the cached real-world data (about a minute); with map.scenery.catalog pinned to the other
    version, or when the rebuild fails, the trial runs without scenery and says why. A file of the right version
    built before one of the code's scenery features gets them first (sceneryfeatures.ensure, map.stale_scenery)."""
    from . import scenery
    f = out / "scenery.json"
    if not f.exists():
        return False
    data = json.loads(f.read_text())
    built = data.get("catalog", "0.9.16")
    if cfg["map"].get("carla_level") and "snapped" not in data:
        log("scenery: at terrain-model heights; tools/snap_scenery.py stands it on the level's own ground")
    if scenery.major(built) == server_major:
        # built before a scenery feature of this code (generated signage, the tree climate, ...)? brought up to
        # date first (sceneryfeatures.py, map.stale_scenery)
        from . import sceneryfeatures
        got = sceneryfeatures.ensure(cfg, out, server_major, log)
        if got != "ok":
            log(f"scenery features: {got}")
        return True
    want = (cfg["map"].get("scenery") or {}).get("catalog", "auto")
    if want not in (None, "auto") and scenery.major(want) != server_major:
        log(f"scenery: map.scenery.catalog is {want} but the server is CARLA {server_major}.x; no scenery "
            f"(set catalog: auto)")
        return False
    log(f"scenery: scenery.json was built for CARLA {built}; rebuilding it for this CARLA {server_major}.x server")
    try:
        meta = json.loads((out / "meta.json").read_text())
        build_scenery(cfg, out, meta, server_major=server_major, log=log)
        (out / "meta.json").write_text(json.dumps(meta, indent=2))
        return True
    except Exception as err:  # noqa: BLE001 - the trial still drives, without scenery
        log(f"scenery: rebuild failed ({err}); no scenery this trial")
        return False


# SUMO's net gets no internal junctions: a vehicle that must yield waits at the stop line, not inside the junction.
# netconvert puts a turning vehicle's waiting point at the first crossing of its path, and on the junctions re-made
# from OpenDRIVE (and OSM's joined junctions) that point often lies within a neighbouring lane that its path does not
# cross (a cyclist turning left from a bike lane stood 1 m from a car lane's centre; a bus waiting to turn beside a
# nearly parallel lane): SUMO's vehicles on that lane look out only for vehicles on lanes that cross theirs and drove
# into the waiting one. tools/traffic_check.py on the 19 maps (300 s, seeds 42 and 7): SUMO collisions 179 -> 57,
# emergency braking 564 -> 582, teleports 189 -> 179, vehicles inserted and trip times unchanged (coupledcarla/
# junctions.py, tools/junction_check.py). map.internal_junctions: true keeps them. The OpenDRIVE (CARLA's roads), the
# normal lanes and the signal programs are the same either way.
NO_INTERNAL_JUNCTIONS = ["--default.connection.cont-pos", "0"]
# SUMO's junction lanes along the OpenDRIVE's connecting roads, where CARLA's lanes and kerbs are. netconvert's own
# junction shapes ran inside them in sharp turns (2026-12-05: twin_shibuya's 100 deg left turn 1.6 m inside CARLA's
# lane, so even a car on SUMO's lane had its side 1.1 m over the corner pavement; on the TU/e and Eindhoven twins
# a third fewer junction lanes put a car's side over CARLA's lane edge with them)
JUNCTION_SHAPES = ["--opendrive.internal-shapes"]


NET_STAMP = "net_source.json"      # what map.net.xml was built from (net_status, ensure_net)
GEOID = re.compile(r"\s*\+geoidgrids=[^\s\]<\"]+|\s*\+vunits=[^\s\]<\"]+")


def strip_geoid_file(path):
    """Removes geoid grids and vertical units from the PROJ strings of an OpenDRIVE or SUMO net file, in place. A
    twin's OpenDRIVE names e.g. +geoidgrids=egm96_15.gtx; a net built from it carries it in its projParameter and
    pyproj then fails without the grid (wsl5090's venv, 2026-11-28: mapbuild --transit stopped). x, y do not depend
    on the vertical datum. Returns True when the file changed."""
    path = Path(path)
    if not path.exists():
        return False
    text = path.read_text(encoding="utf-8", errors="replace")
    head, tail = text[:200000], text[200000:]      # the geoReference / location element is near the top
    new = GEOID.sub("", head)
    if new == head:
        return False
    st = path.stat()
    path.write_text(new + tail, encoding="utf-8")
    os.utime(path, (st.st_atime, st.st_mtime))       # its age still says which OpenDRIVE it came from (net_status)
    return True


def _xodr_hash(out):
    from . import levelxodr
    return levelxodr.map_signature(out)["hash"]


def stamp_net(out, tracks=None, lht=False, smooth=True, buses=None, stubs=None, trams=None):
    """Records which map.xodr (its signature: roads, lanes, geometry) map.net.xml was just built from, whether
    the OSM cycle tracks were added (tracks: cycletracks.add's summary, {} when there were none to add), for a
    left-hand OpenDRIVE (lht) how its sides were read (lhtxodr.VERSION), whether netsmooth smoothed it
    (smooth: netsmooth.VERSION), the contraflow bus lanes (buses: buscontraflow.apply's summary) and the joined stub
    junctions (stubs: stubjoin.apply's summary)."""
    out = Path(out)
    try:
        from . import cycletracks, lhtxodr, netsmooth
        stamp = {"xodr_hash": _xodr_hash(out), "net_size": (out / "map.net.xml").stat().st_size,
                 "built": time.strftime("%Y-%m-%d %H:%M:%S")}
        if tracks is not None:
            stamp["cycle_tracks"] = {"version": cycletracks.VERSION, **tracks}
        if lht:
            stamp["lht"] = lhtxodr.VERSION
        if smooth:
            stamp["smooth"] = netsmooth.VERSION
        from . import buscontraflow
        stamp["bus_contraflow"] = buses if buses is not None else {"version": buscontraflow.VERSION}
        from . import stubjoin
        stamp["stubjoin"] = stubs if stubs is not None else {"version": stubjoin.VERSION}
        if trams is not None:       # only with map.trams (tramnet.py): the stamp of every other map stays as it was
            stamp["trams"] = trams
    except (OSError, ValueError) as err:
        log(f"net stamp not written ({err})")
        return None
    (out / NET_STAMP).write_text(json.dumps(stamp))
    return stamp


def net_status(out, cycle_tracks=False, smooth=False, trams=None):
    """(ok, why): whether map.net.xml was built from the map's current map.xodr. By the stamp sumo_net() writes
    (the OpenDRIVE's signature, not its date), else, for maps built before stamps, by file times: a net older than
    map.xodr was built from another OpenDRIVE (2026-11-28: wsl5090's twin maps had 24 Nov OpenDRIVE with 16-17 Nov
    nets; on TUeCampus De Zaale ended 21 m short in the old net and SUMO drove 2219 m for a 326 m route). smooth:
    a stamped net must also have been smoothed by the current netsmooth (netsmooth.VERSION)."""
    out = Path(out)
    net, xodr = out / "map.net.xml", out / "map.xodr"
    if not net.exists():
        return False, "map.net.xml is missing"
    if not xodr.exists():
        return True, "no map.xodr to compare with"
    try:
        stamp = json.loads((out / NET_STAMP).read_text())
    except (OSError, ValueError):
        stamp = None
    if stamp:
        try:
            cur = _xodr_hash(out)
        except Exception as err:  # noqa: BLE001 - an unreadable OpenDRIVE: the run's own checks say so
            return True, f"map.xodr not read ({err})"
        if stamp.get("xodr_hash") != cur:
            return False, (f"map.net.xml ({stamp.get('built')}) was built from another map.xodr (signature "
                           f"{stamp.get('xodr_hash')}, now {cur})")
        if stamp.get("net_size") not in (None, net.stat().st_size):
            return False, "map.net.xml was replaced after it was built"
        if xodr_lefthand(xodr) and not _lefthand(net):
            return False, "map.net.xml drives on the right, its left-hand map.xodr (rule=LHT) on the left"
        if xodr_lefthand(xodr) and not _lefthand(out / "geo.net.xml"):
            from . import lhtxodr
            if stamp.get("lht") != lhtxodr.VERSION:
                return False, ("map.net.xml has the left-hand map.xodr's one-sided roads mirrored off the road "
                               "(built with --lefthand alone, lhtxodr.py)")
        if cycle_tracks:
            from . import cycletracks
            if (stamp.get("cycle_tracks") or {}).get("version") != cycletracks.VERSION:
                return False, "map.net.xml has no OSM cycle tracks yet (cycletracks.py)"
            from . import sidepaths
            if ((stamp.get("cycle_tracks") or {}).get("sidepaths") or {}).get("version") != sidepaths.VERSION:
                return False, "map.net.xml lets bikes on car lanes where OSM sends them to the side path (sidepaths.py)"
            from . import contraflow
            if ((stamp.get("cycle_tracks") or {}).get("contraflow") or {}).get("version") != contraflow.VERSION:
                return False, "map.net.xml has no way back for bikes on one-way streets that let them (contraflow.py; its parking lanes are closed too)"
        from . import buscontraflow
        if (stamp.get("bus_contraflow") or {}).get("version") != buscontraflow.VERSION:
            return False, ("map.net.xml has no bus lanes against the cars where one-way streets have them "
                           "(buscontraflow.py)")
        from . import stubjoin
        if (stamp.get("stubjoin") or {}).get("version") != stubjoin.VERSION:
            return False, ("map.net.xml has the OpenDRIVE's split-street stub roads between two junctions "
                           "(stubjoin.py joins those junctions)")
        if trams:
            from . import tramnet
            if (stamp.get("trams") or {}).get("version") != tramnet.VERSION:
                return False, "map.net.xml has no tram tracks yet (map.trams, tramnet.py)"
        if smooth:
            from . import netsmooth
            if stamp.get("smooth") != netsmooth.VERSION:
                return False, (f"map.net.xml was smoothed by an older netsmooth ({stamp.get('smooth', 1)}, now "
                               f"{netsmooth.VERSION}: speeds of roads their OpenDRIVE gives none)")
        return True, "map.net.xml was built from this map.xodr"
    if xodr_lefthand(xodr) and not _lefthand(net):
        return False, "map.net.xml drives on the right, its left-hand map.xodr (rule=LHT) on the left"
    t_net, t_x = net.stat().st_mtime, xodr.stat().st_mtime
    if cycle_tracks:
        return False, "map.net.xml has no build stamp (and so no OSM cycle tracks)"
    if t_net + 1.0 < t_x:
        return False, (f"map.net.xml ({time.strftime('%Y-%m-%d %H:%M', time.localtime(t_net))}) is older than "
                       f"map.xodr ({time.strftime('%Y-%m-%d %H:%M', time.localtime(t_x))})")
    return True, "map.net.xml is newer than map.xodr (no build stamp)"


def ensure_net(cfg, out, log=log):
    """Before a trial: SUMO's net (and transit.json, which names its edges) must be built from the map's
    map.xodr. map.stale_net: "rebuild" (default: geo.net.xml of an OpenDRIVE map, map.net.xml and transit.json
    again, then on), "warn" (log and run on), "stop". Also strips geoid grids from the nets' PROJ strings.
    Returns "ok", "rebuilt" or "stale"."""
    out = Path(out)
    ok, why = net_status(out, _cycle_tracks_wanted(out, cfg.get("map")),
                         smooth=(cfg.get("map") or {}).get("smooth_net", True), trams=trams_wanted(cfg.get("map")))
    for f in ("map.net.xml", "geo.net.xml"):
        if strip_geoid_file(out / f):
            log(f"{f}: geoid grid removed from its projection (pyproj needs no vertical datum for x, y)")
            stamp_file = out / NET_STAMP
            if f == "map.net.xml" and ok and stamp_file.exists():    # the same net: its stamp follows the new size
                st = json.loads(stamp_file.read_text())
                st["net_size"] = (out / f).stat().st_size
                stamp_file.write_text(json.dumps(st))
    if ok:
        return "ok"
    mode = (cfg.get("map") or {}).get("stale_net", "rebuild")
    msg = (f"SUMO's net does not match the map's OpenDRIVE: {why}. SUMO would route on roads the level does not "
           f"have (detours, dead ends)")
    if mode == "stop":
        raise SystemExit(msg + f". Fix: python -m coupledcarla.mapbuild {cfg.get('_path', '<experiment>')} --sumo-net")
    if mode == "warn":
        log("WARNING " + msg)
        return "stale"
    log(msg + ": rebuilding SUMO's net and transit.json from map.xodr")
    rebuild_net(cfg, out)
    return "rebuilt"


def rebuild_net(cfg, out):
    """geo.net.xml (an OpenDRIVE-built map's), map.net.xml and transit.json again from map.xodr (mapbuild
    --sumo-net)."""
    mc = cfg["map"]
    out = Path(out)
    meta = json.loads((out / "meta.json").read_text()) if (out / "meta.json").exists() else {}
    if meta.get("opendrive") and (out / "map.xodr").exists():     # a twin's geo.net.xml comes from the OpenDRIVE too
        if strip_geoid_file(out / "map.xodr"):
            from . import levelxodr
            levelxodr.store_signature(out)
        netconvert("--opendrive-files", str(out / "map.xodr"), "--offset.disable-normalization", "--no-internal-links",
                   "-o", str(out / "geo.net.xml"))
        strip_geoid_file(out / "geo.net.xml")
        if not (out / "twin_buildings.json").exists():     # a twin map built without its footprints (DelftCentre)
            src = Path(meta["opendrive"]).expanduser()
            fp = twin_footprints_source(src, meta.get("carla_level")) if src.exists() else None
            if fp is not None:
                import shutil
                shutil.copyfile(fp, out / "twin_buildings.json")
                meta["twin_buildings"] = len(json.loads(fp.read_text()))
                (out / "meta.json").write_text(json.dumps(meta, indent=2))
                log(f"twin_buildings.json: the twin's {meta['twin_buildings']} footprints from {fp}")
        if not (out / "twin_parking.json").exists():     # its plain car parks (stall lines), when found
            write_twin_parking(Path(meta["opendrive"]).expanduser(), meta.get("carla_level"), out)
    sumo_net(out, guess_tls=not mc.get("carla_town"), internal_junctions=mc.get("internal_junctions", False),
             smooth=mc.get("smooth_net", True), drop_uturns=mc.get("drop_uturns", False), **_trams(mc))
    if meta and mc.get("transit", True) and (meta.get("transit") is not None or (out / "transit.json").exists()):
        old = out / "transit.json"
        if old.exists():      # names the old net's edges: kept aside, so a failed rebuild leaves no stale copy
            old.replace(out / "transit.json.stale")
        build_transit(dict(cfg, map=dict(mc, bbox=meta.get("bbox") or mc.get("bbox"))), out, meta)
        (out / "meta.json").write_text(json.dumps(meta, indent=2))
        if not (out / "transit.json").exists():
            log("transit.json not rebuilt: trials use random buses (the old one is transit.json.stale)")
    return out


def _trams(mc):
    """sumo_net's argument for map.trams; nothing when it is off."""
    v = trams_wanted(mc)
    return {"trams": v} if v else {}


def _cycle_tracks_wanted(out, mc=None):
    v = (mc or {}).get("cycle_tracks", "auto")
    return v not in (False, None, "off", "false")


def sumo_net(out, guess_tls=True, internal_junctions=False, smooth=True, drop_uturns=False, cycle_tracks=True,
             trams=None):
    """OpenDRIVE -> map.net.xml with CARLA's road ids, by the vendored netconvert_carla.py (CARLA 1.0 does not ship
    it). The SUMO net never gets the sidewalks (see config.py); bus-only lanes (OpenDRIVE "restricted") are open to
    buses, taxis and emergency vehicles (bridge/util/data/*.typ.xml). No internal junctions unless internal_junctions
    (NO_INTERNAL_JUNCTIONS). Junction lanes follow the OpenDRIVE's connecting roads (JUNCTION_SHAPES).

    Left-hand maps keep geo.net.xml as SUMO's net instead: netconvert reads OpenDRIVE as right-hand traffic, and the
    net it re-made from a left-hand map's OpenDRIVE fell apart (Auckland: the largest strongly connected part had
    8 of 582 car edges, against 604 of 608 in geo.net.xml), so randomTrips found almost no valid trips. geo.net.xml
    is the net the OpenDRIVE was written from, so its lanes lie where CARLA's do (the bridge offset is then 0); only
    the road ids differ, which matters only for CARLA-run traffic lights (tls_manager: carla). Without internal
    junctions netconvert re-writes it (same edges, lanes and lights)."""
    from . import netsmooth
    if strip_geoid_file(out / "map.xodr"):   # a hand-copied twin OpenDRIVE may still name a geoid grid
        from . import levelxodr
        levelxodr.store_signature(out)       # same roads (the signature ignores the geoid), new size
    extra = ([] if internal_junctions else NO_INTERNAL_JUNCTIONS) + (netsmooth.NET_ARGS if smooth else [])
    lht = xodr_lefthand(out / "map.xodr") and not _lefthand(out / "geo.net.xml")
    if lht:
        # a left-hand twin's own OpenDRIVE (rule="LHT"; its geo.net.xml, if any, is not the net it was written from):
        # netconvert reads OpenDRIVE as right-hand traffic, and SUMO's cars then drove on the right half of every
        # road in Shibuya (2026-11-29: 331 of 332 two-way roads). --lefthand alone mirrors each road's lanes across
        # its reference line, which put one-sided roads' lanes off the road (2026-12-01: 209 lanes through
        # buildings); netconvert_carla.py --lefthand swaps the sides first (lhtxodr.py), so the lanes lie where
        # CARLA has them. The later passes re-read a left-hand SUMO net: they keep --lefthand.
        extra = extra + ["--lefthand"]
        log("left-hand OpenDRIVE (rule=LHT): SUMO's net built with its sides swapped and --lefthand (lhtxodr.py)")
    if _lefthand(out / "geo.net.xml"):
        if extra:
            netconvert("--sumo-net-file", str(out / "geo.net.xml"), *extra, "-o", str(out / "map.net.xml"))
        else:
            (out / "map.net.xml").write_bytes((out / "geo.net.xml").read_bytes())
        log("left-hand map: SUMO runs geo.net.xml (the OpenDRIVE's source net)")
    else:
        subprocess.check_call([sys.executable, str(Path(__file__).parent / "bridge" / "util" / "netconvert_carla.py"),
                               str(out / "map.xodr"), "--output", str(out / "map.net.xml"),
                               *(["--guess-tls"] if guess_tls else []), "--no-sidewalks",
                               *(["--lefthand"] if lht else []),
                               f"--netconvert-args={' '.join(a for a in extra + JUNCTION_SHAPES if a != '--lefthand')}"])
        log("OpenDRIVE -> CARLA-consistent SUMO net" + ("" if internal_junctions else " (no internal junctions)"))
    stubs = None    # split-street stub roads of the OpenDRIVE: their two junctions are one in SUMO (stubjoin.py)
    try:
        from . import stubjoin
        stubs = stubjoin.apply(out, netconvert, extra, log)
    except Exception as err:  # noqa: BLE001 - the net as netconvert made it still drives
        log(f"stub roads: junctions not joined ({type(err).__name__}: {err})")
        from . import stubjoin
        stubs = {"version": stubjoin.VERSION, "error": type(err).__name__}
    tracks = None
    if cycle_tracks:   # the real cycle tracks beside the roads, for bikes only (cycletracks.py)
        try:
            from . import cycletracks
            meta = json.loads((out / "meta.json").read_text()) if (out / "meta.json").exists() else {}
            bbox = meta.get("bbox") or (_bbox_of(out / "geo.net.xml") if (out / "geo.net.xml").exists() else None)
            if bbox:
                tracks = cycletracks.add(out, bbox, netconvert, extra, log) or {}
        except Exception as err:  # noqa: BLE001 - the net without them: bikes on the roads' lanes
            log(f"cycle tracks not added ({type(err).__name__}: {err})")
            tracks = None
        if tracks is not None:     # cyclists both ways on one-way streets that let them (OSM oneway:bicycle=no)
            try:
                from . import contraflow
                tracks["contraflow"] = contraflow.apply(out, netconvert, extra, log, bbox=bbox)
            except Exception as err:  # noqa: BLE001 - one-way streets stay one-way for bikes too
                log(f"contraflow cycling: not added ({type(err).__name__}: {err})")
                tracks["contraflow"] = {"version": contraflow.VERSION, "error": type(err).__name__}
        if tracks is not None:     # bikes keep to their bike lanes where that cuts no route (cycle77)
            try:
                from . import cycletracks
                tracks["bike_lanes"] = {k: v for k, v in cycletracks.keep_bikes_on_bike_lanes(
                    out, netconvert, extra, log).items() if k != "patch"}
            except Exception as err:  # noqa: BLE001 - bikes may use the car lanes beside their bike lanes
                log(f"bike lanes: car lanes left open to bikes ({type(err).__name__}: {err})")
        if tracks is not None:     # then cycle paths joined at junctions, bikes off the car lanes where OSM sends them
            try:                   # to the path beside the road (bicycle=use_sidepath|no, lost in the OpenDRIVE)
                from . import sidepaths
                tracks["sidepaths"] = sidepaths.apply(out, netconvert, extra, log, bbox=bbox)
            except Exception as err:  # noqa: BLE001 - bikes may use those car lanes as before
                log(f"side paths: car lanes left open to bikes ({type(err).__name__}: {err})")
                tracks["sidepaths"] = {"version": sidepaths.VERSION, "error": type(err).__name__}   # not every run
    buses = None    # buses both ways where a one-way street has a bus lane against the cars (buscontraflow.py)
    try:
        from . import buscontraflow
        meta = json.loads((out / "meta.json").read_text()) if (out / "meta.json").exists() else {}
        bbox = meta.get("bbox") or (_bbox_of(out / "geo.net.xml") if (out / "geo.net.xml").exists() else None)
        if bbox:
            buses = buscontraflow.apply(out, netconvert, extra, log, bbox=bbox,
                                        lefthand=_lefthand(out / "map.net.xml"))
    except Exception as err:  # noqa: BLE001 - one-way streets stay one-way for buses too
        log(f"contraflow bus lanes: not added ({type(err).__name__}: {err})")
        from . import buscontraflow
        buses = {"version": buscontraflow.VERSION, "error": type(err).__name__}
    tram, tram_lines = None, None    # tram tracks (map.trams only: tramnet.py)
    if trams:
        from . import tramnet
        try:
            meta = json.loads((out / "meta.json").read_text()) if (out / "meta.json").exists() else {}
            bbox = meta.get("bbox") or _bbox_of(out / "geo.net.xml")
            tram = tramnet.apply(out, netconvert, extra, log, bbox=bbox, source=trams)
            tram_lines = tram.pop("_lines", None)
        except Exception as err:  # noqa: BLE001 - the net without trams
            log(f"trams: not added ({type(err).__name__}: {err})")
            tram = {"version": tramnet.VERSION, "error": type(err).__name__}
    if smooth:      # no sideways jumps or kinks in SUMO's paths, slower sharp turns and bends (netsmooth.py)
        rules = None
        try:        # speeds of roads the OpenDRIVE leaves without one (junctionrules.py)
            from . import junctionrules
            node_patch, edge_patch, _ = junctionrules.plan(out, out / "map.net.xml", out / "map.xodr",
                                                           junctionrules.country(out), _lefthand(out / "map.net.xml"),
                                                           log)
            rules = (node_patch, edge_patch)
        except Exception as err:  # noqa: BLE001 - the net keeps netconvert's speeds and priority junctions
            log(f"road speeds not applied ({type(err).__name__}: {err})")
        try:
            netsmooth.smooth(out / "map.net.xml", extra, log, drop_uturns=drop_uturns, rules=rules)
        except Exception as err:  # noqa: BLE001 - the net as netconvert made it still drives
            log(f"net smoothing failed ({err}); map.net.xml as netconvert made it")
    strip_geoid_file(out / "map.net.xml")
    if tram_lines:
        try:
            tram.update(tramnet.write_lines(out, tram_lines, tram["source"], tram["feeds"], bbox, log=log))
        except Exception as err:  # noqa: BLE001 - tracks without lines: no trams run
            log(f"trams: lines not matched ({type(err).__name__}: {err})")
    stamp_net(out, tracks, lht, smooth=smooth, buses=buses, stubs=stubs, trams=tram)  # a failed
    # smoothing is not tried again before the next VERSION


def build_transit(cfg, out, meta):
    """Bus lines, stops and timetable frequencies for a built map (transit.py), recorded in meta."""
    from . import transit
    try:
        meta["transit"] = transit.build(out, cfg["map"]["bbox"])
    except Exception as err:  # noqa: BLE001 - the map still drives, with random buses
        import traceback
        traceback.print_exc()
        log(f"public transport failed ({err}); trials use random bus trips")
        return meta
    srcs = meta.setdefault("sources", {})
    if meta["transit"]["feeds"]:
        srcs["gtfs"] = {"what": realworld.SOURCES["gtfs"][0], "licence": realworld.SOURCES["gtfs"][1]}
    return meta


def _bbox_of(geo_net):
    """[south, west, north, east] of a projected SUMO net."""
    import sumolib
    net = sumolib.net.readNet(str(geo_net), withInternal=False, withPedestrianConnections=False)
    (x0, y0), (x1, y1) = net.getBBoxXY()
    lon0, lat0 = net.convertXY2LonLat(x0, y0)
    lon1, lat1 = net.convertXY2LonLat(x1, y1)
    return [round(min(lat0, lat1), 6), round(min(lon0, lon1), 6), round(max(lat0, lat1), 6), round(max(lon0, lon1), 6)]


def twin_footprints_source(xodr, level=None):
    """A carla-digitaltwins twin's footprint file for its OpenDRIVE: <Name>.buildings.json next to it, else the one in
    the folder the map maker made the twin in (twinmaker.build_dir, by its config; twinmaker did not copy it beside
    twins/<Name>.xodr before 2026-12-21: DelftCentre), when that folder's OpenDRIVE is this one. None when none."""
    xodr = Path(xodr)
    near = xodr.with_suffix(".buildings.json")
    if near.exists():
        return near
    try:
        from . import twinmaker
        cfg = twinmaker.load_config() or {}
        if not (cfg.get("digitaltwins") or cfg.get("builds")):
            return None
        out = twinmaker.build_dir(cfg, level or xodr.stem)
        cand, twin_x = out / f"{xodr.stem}.buildings.json", out / f"{xodr.stem}.xodr"
        if cand.exists() and twin_x.exists() and twin_x.read_bytes() == xodr.read_bytes():
            return cand
    except Exception:  # noqa: BLE001 - no map maker set up here: no footprints
        pass
    return None


def twin_surfaces_source(xodr, level=None):
    """A carla-digitaltwins twin's surfaces.geojson (its <Name>.twin folder) for its OpenDRIVE: next to it, else in
    the folder the map maker made the twin in, when that folder's OpenDRIVE is this one. None when none."""
    xodr = Path(xodr)
    near = xodr.with_suffix(".twin") / "surfaces.geojson"
    if near.exists():
        return near
    try:
        from . import twinmaker
        cfg = twinmaker.load_config() or {}
        if not (cfg.get("digitaltwins") or cfg.get("builds")):
            return None
        d = twinmaker.build_dir(cfg, level or xodr.stem)
        cand, twin_x = d / f"{xodr.stem}.twin" / "surfaces.geojson", d / f"{xodr.stem}.xodr"
        if cand.exists() and twin_x.exists() and twin_x.read_bytes() == xodr.read_bytes():
            return cand
    except Exception:  # noqa: BLE001 - no map maker set up here: no surfaces
        pass
    return None


def write_twin_parking(xodr, level, out):
    """twin_parking.json in the map folder: the twin's own parking surfaces (stalllines.py), when its surfaces are
    found (twin_surfaces_source). Returns how many, or None."""
    src = twin_surfaces_source(xodr, level) if Path(xodr).exists() else None
    if src is None:
        return None
    from . import stalllines
    rings = stalllines.surfaces_from_geojson(src)
    stalllines.write(out, rings, src)
    log(f"twin_parking.json: the twin's {len(rings)} parking surfaces from {src}")
    return len(rings)


def build_from_opendrive(cfg, out):
    """A map from a given OpenDRIVE file instead of OSM: a baked CARLA level's own road network (map.opendrive,
    e.g. a carla-digitaltwins twin, with map.carla_level naming the level). SUMO's net is made from the same file,
    so SUMO and the level share their roads. geo.net.xml is the same net without netconvert's shift to the
    origin, so its (x, y) equal the OpenDRIVE's and CARLA (x, y) = (geo x, -geo y) holds as for OSM maps.
    The level brings its own buildings and ground; the scenery adds trees, bushes, lamps, furniture and signs.
    Its heights are absolute (a twin's OpenDRIVE elevations are the terrain model's, e.g. AHN), so the terrain
    model is used with base 0 where OSM maps subtract meta.elevation.base_m."""
    import re
    mc = cfg["map"]
    src = Path(mc["opendrive"]).expanduser()
    if not src.is_absolute():
        src = Path(cfg["_root"]) / src
    xodr = out / "map.xodr"
    # without geoid grids (SUMO's and pyproj's PROJ have none; the vertical datum does not matter for x, y). The
    # server reads the level's own copy, this one is SUMO's.
    xodr.write_text(re.sub(r"\s*\+geoidgrids=[^\s\]<]+|\s*\+vunits=[^\s\]<]+", "", src.read_text(encoding="utf-8")),
                    encoding="utf-8")
    name_signals(xodr)
    stats = check_xodr(xodr)
    from . import levelxodr     # what the run compares with the level's own OpenDRIVE (levelxodr.check)
    xsig = levelxodr.store_signature(out)
    netconvert("--opendrive-files", str(xodr), "--offset.disable-normalization", "--no-internal-links",
               "-o", str(out / "geo.net.xml"))
    # a carla-digitaltwins twin's solid building footprints after its road clearance cut (<Name>.buildings.json next
    # to its OpenDRIVE): what tools/trial_buildings.py and the clip checks test actors against, and what SUMO's
    # cycle tracks keep out of (cycletracks.building_cut), so copied before the net is built
    twin_fp = twin_footprints_source(src, mc.get("carla_level"))
    if twin_fp is not None:
        import shutil
        shutil.copyfile(twin_fp, out / "twin_buildings.json")
    write_twin_parking(src, mc.get("carla_level"), out)     # its plain car parks, for the stall lines
    sumo_net(out, guess_tls=not mc.get("carla_town"),   # a CARLA town's lights are its own signals: none guessed
             internal_junctions=mc.get("internal_junctions", False), smooth=mc.get("smooth_net", True),
             drop_uturns=mc.get("drop_uturns", False), **_trams(mc))
    bbox = mc.get("bbox") or _bbox_of(out / "geo.net.xml")
    meta = {"name": mc["name"], "lefthand": bool(mc.get("lefthand")), "buildings": 0, "bbox": bbox,
            "built": time.strftime("%Y-%m-%d %H:%M:%S"), "opendrive": str(src), "carla_level": mc.get("carla_level"),
            **({"town": mc["carla_town"]} if mc.get("carla_town") else {}),
            "files": {"geo_net": "geo.net.xml", "xodr": "map.xodr", "sumo_net": "map.net.xml"},
            "xodr": stats, "xodr_signature": xsig, "elevation": None}
    if mc.get("elevation"):
        try:
            meta["elevation"] = absolute_elevation(bbox, out)
        except Exception as err:  # noqa: BLE001 - offline: scenery stands at the nearest road's height
            log(f"terrain model failed ({err}); scenery stands at the nearest road's height")
    sc = mc.get("scenery") or {}
    if sc.get("enabled", True):
        try:
            build_scenery(cfg, out, meta)
        except Exception as err:  # noqa: BLE001 - the level drives without the extra scenery
            import traceback
            traceback.print_exc()
            log(f"scenery failed ({err}); the level has its own scenery only (redo with --scenery)")
    if mc.get("transit", True):
        build_transit(dict(cfg, map=dict(mc, bbox=bbox)), out, meta)
    if twin_fp is not None:
        meta["twin_buildings"] = len(json.loads(twin_fp.read_text()))
    (out / "meta.json").write_text(json.dumps(meta, indent=2))
    log(f"done (from {src.name}): {out}")
    return out


def forget_other_box(out, bbox, log=log):
    """Drop the cached OSM extract and real-world data when they were fetched for another box. They are cached by
    file name only, so after a change of map.bbox a rebuild (--force, which reuses map.osm) built the old box's
    roads and scenery under the new box's meta.json. The box they are for is kept in real/bbox.json (maps built
    before: meta.json's)."""
    import shutil
    stamp = out / "real" / "bbox.json"
    old = None
    if stamp.exists():
        old = json.loads(stamp.read_text()).get("bbox")
    elif (out / "meta.json").exists():
        meta = json.loads((out / "meta.json").read_text())
        old = None if meta.get("opendrive") else meta.get("bbox")
    if old and (len(old) != 4 or any(abs(float(a) - float(b)) > 1e-7 for a, b in zip(old, bbox))):
        log(f"map.bbox changed ({old} -> {list(bbox)}): fetching the OSM extract and real-world data again")
        for f in ("map.osm", "map_ele.osm"):
            (out / f).unlink(missing_ok=True)
        shutil.rmtree(out / "real", ignore_errors=True)
    stamp.parent.mkdir(parents=True, exist_ok=True)
    stamp.write_text(json.dumps({"bbox": list(bbox)}))


def absolute_elevation(bbox, out):
    """meta.elevation for a map whose heights are absolute metres (a baked level's): the terrain model, base 0."""
    import numpy as np
    dem, source = realworld.dem(bbox, out / "real" / "dem.npz")
    s, w, n, e = bbox
    grid = dem.sample(*np.meshgrid(np.linspace(s, n, 40), np.linspace(w, e, 40)))
    return {"source": source, "base_m": 0.0, "min_m": round(float(grid.min()), 1),
            "max_m": round(float(grid.max()), 1), "absolute": True}


def build(cfg, force=False, scenery_only=False, transit_only=False, refetch=False, sumo_only=False):
    mc = cfg["map"]
    out = config.map_dir(cfg)
    out.mkdir(parents=True, exist_ok=True)
    if sumo_only and (out / "meta.json").exists():     # SUMO's net again from the map's OpenDRIVE (or geo.net.xml)
        rebuild_net(cfg, out)     # and transit.json, which names the net's edges (it went stale before 2026-11-28)
        log(f"SUMO net (and public transport) rebuilt: {out}")
        return out
    if transit_only and (out / "meta.json").exists():
        meta = json.loads((out / "meta.json").read_text())
        # nets built before bus lanes were open to buses (a CARLA town's without guessed lights)
        sumo_net(out, guess_tls=not mc.get("carla_town"), internal_junctions=mc.get("internal_junctions", False),
                 smooth=mc.get("smooth_net", True),
                 drop_uturns=mc.get("drop_uturns", False), **_trams(mc))
        build_transit(dict(cfg, map=dict(mc, bbox=meta.get("bbox") or mc["bbox"])), out, meta)   # a twin's box
        (out / "meta.json").write_text(json.dumps(meta, indent=2))
        log(f"public transport rebuilt: {out}")
        return out
    if scenery_only and (out / "meta.json").exists():
        meta = json.loads((out / "meta.json").read_text())
        if mc.get("opendrive") and mc.get("elevation") and not meta.get("elevation"):   # built before this
            meta["elevation"] = absolute_elevation(meta["bbox"], out)
        build_scenery(cfg, out, meta)
        (out / "meta.json").write_text(json.dumps(meta, indent=2))
        log(f"scenery rebuilt: {out}")
        return out
    if (out / "meta.json").exists() and not force:
        log(f"{out} already built (use --force to rebuild)")
        return out
    if mc.get("carla_town") and not mc.get("opendrive"):   # a CARLA town: its own OpenDRIVE (towns.py)
        from . import towns
        cfg = dict(cfg, map=dict(mc, opendrive=str(towns.opendrive_file(cfg, out, log))))
        mc = cfg["map"]
    if mc.get("opendrive"):
        return build_from_opendrive(cfg, out)
    if not mc["bbox"]:
        sys.exit("map.bbox is required")

    forget_other_box(out, mc["bbox"])
    osm = out / "map.osm"
    if refetch:
        osm.unlink(missing_ok=True)
    elif osm.exists() and osm.stat().st_size > 0:
        log(f"OSM: reusing {osm.name} ({osm.stat().st_size / 1e6:.1f} MB; --refetch for a fresh extract)")
    fetch_osm(mc["bbox"], osm)
    elevation = None
    if mc.get("elevation"):
        import numpy as np
        try:
            dem, source = realworld.dem(mc["bbox"], out / "real" / "dem.npz", floor=mc.get("elevation_floor_m"))
        except Exception as err:  # noqa: BLE001 - the terrain servers did not answer: build it flat, say so
            log(f"elevation failed ({type(err).__name__}: {err}); the map is flat (rebuild later for its hills)")
            dem = None
    if mc.get("elevation") and dem is not None:
        import numpy as np
        s, w, n, e = mc["bbox"]
        grid = dem.sample(*np.meshgrid(np.linspace(s, n, 40), np.linspace(w, e, 40)))
        base = float(np.floor(grid.min()))
        elevation = {"source": source, "base_m": base, "min_m": round(float(grid.min()), 1),
                     "max_m": round(float(grid.max()), 1)}
        if dem.meta.get("floor_m") is not None:     # raised to a floor (assumed): say so in meta.json
            elevation.update(floor_m=dem.meta["floor_m"], floor_raised_share=dem.meta.get("floor_raised_share"))
        add_elevation(osm, out / "map_ele.osm", dem, base)
        osm = out / "map_ele.osm"

    raised = floor_osm_widths(osm, out / "map_w.osm", float(mc["lane_width"]))
    if raised:
        log(f"OSM widths: {raised} ways tagged narrower than their lanes' floor raised to it ({NARROW_LANE_M} m per "
            f"lane on minor streets, {mc['lane_width']} m elsewhere)")
        osm = out / "map_w.osm"
    types = ["highway." + t for t in mc["road_types"]] + (["highway.cycleway"] if mc["cycleways"] else [])
    common = ["--geometry.remove", "--ramps.guess", "--edges.join", "--junctions.join", "--roundabouts.guess",
              "--tls.guess-signals", "--tls.discard-simple", "--tls.join", "--junctions.corner-detail", "5",
              "--default.lanewidth", str(mc["lane_width"])]
    geo_net = out / "geo.net.xml"
    speed_args, speed_defaults = urbanspeeds.netconvert_args(cfg, out, log)
    netconvert("--osm-files", str(osm), *(["--osm.elevation"] if elevation else []), *speed_args,
               "--keep-edges.by-type", ",".join(types), "--remove-edges.isolated",
               "--osm.bike-access", "--proj.utm", *(["--sidewalks.guess"] if mc["sidewalks"] else []),
               *(["--lefthand"] if mc.get("lefthand") else []),
               *common, "-o", str(out / "osm.net.xml"))
    log("OSM -> SUMO net")

    if mc["trim_dead_ends"]:
        keep = out / "keep_edges.txt"
        keep.write_text("\n".join(prune(out / "osm.net.xml")))
        netconvert("--sumo-net-file", str(out / "osm.net.xml"), "--keep-edges.input-file", str(keep),
                   "--keep-edges.components", "1", "-o", str(geo_net))
    else:
        geo_net.write_bytes((out / "osm.net.xml").read_bytes())

    xodr = out / "map.xodr"
    netconvert("--sumo-net-file", str(geo_net), "--opendrive-output", str(xodr))
    name_signals(xodr)
    stats = check_xodr(xodr)

    sumo_net(out, internal_junctions=mc.get("internal_junctions", False), smooth=mc.get("smooth_net", True),
             drop_uturns=mc.get("drop_uturns", False), **_trams(mc))
    if mc.get("road_surfaces", True):       # brick and sett lanes as OpenDRIVE lane materials (road_surfaces.py)
        try:
            from . import road_surfaces
            road_surfaces.annotate(out, log=log, red_cycle=bool(mc.get("red_cycle_surface", False)),
                                    asphalt=bool(mc.get("asphalt_surfaces", False)))
        except Exception as err:  # noqa: BLE001 - plain asphalt lanes still drive
            log(f"road surfaces not set ({type(err).__name__}: {err})")
    meta = {"name": mc["name"], "lefthand": bool(mc.get("lefthand")), "buildings": 0, "bbox": mc["bbox"],
            "built": time.strftime("%Y-%m-%d %H:%M:%S"),
            "files": {"osm": "map.osm", "geo_net": "geo.net.xml", "xodr": "map.xodr", "sumo_net": "map.net.xml"},
            "xodr": stats, "elevation": elevation}
    if speed_defaults:
        meta["speed_defaults"] = speed_defaults
    sc = mc.get("scenery") or {}
    if sc.get("enabled", True):
        try:
            build_scenery(cfg, out, meta)
        except Exception as err:  # noqa: BLE001 - a map without scenery still drives
            import traceback
            traceback.print_exc()
            log(f"scenery failed ({err}); the map has roads only (redo with --scenery)")
    elif mc.get("buildings"):
        meta["buildings"] = fetch_buildings(mc["bbox"], geo_net, out / "buildings.json")
    if mc.get("transit", True):
        build_transit(cfg, out, meta)
    (out / "meta.json").write_text(json.dumps(meta, indent=2))
    log(f"done: {out}")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("experiment")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--scenery", action="store_true", help="redo only the scenery of a built map")
    ap.add_argument("--transit", action="store_true", help="redo only the public transport of a built map")
    ap.add_argument("--refetch", action="store_true", help="fetch the OSM extract again (--force reuses map.osm)")
    ap.add_argument("--sumo-net", action="store_true", help="redo only SUMO's net (map.net.xml) of a built map")
    args = ap.parse_args()
    build(config.load(args.experiment), args.force or args.refetch, args.scenery, args.transit, args.refetch,
          args.sumo_net)


if __name__ == "__main__":
    main()
