"""Speed limits for roads their OpenDRIVE gives none (and junctions where traffic from the right or left goes first,
planned but off: JUNCTIONS).

Applied by netsmooth.smooth in the netconvert pass it already makes (mapbuild.sumo_net), so every SUMO net built from a
map's OpenDRIVE gets them; the OpenDRIVE (CARLA's roads) is not changed.

Speeds. A twin's OpenDRIVE (TwinModel) carries a road's speed only where OSM tags a maxspeed; netconvert gives the
other roads its type file's 50 km/h. On the TU/e campus that put the untagged service road De Lampendriessen (road
249, 95 m to a cycle path) at 50 km/h between 30 km/h streets, and 150 of the campus net's car edges at 50. A Dutch
30 zone is signed at its entrances, not on each street inside it, so OSM leaves the streets inside untagged as often
as not. Here a road without an OpenDRIVE speed takes the highest limit of the roads it meets at either end that do
have one (repeated, so a chain of untagged roads gets it too), and only ever lower than netconvert's value: a road
between a 30 and a 50 km/h street stays at 50.

Junctions. netconvert's OpenDRIVE import makes every junction without signals a priority junction: none of the
twins had a single right-before-left junction (TU/e 465 priority junctions, Eindhoven 761). netconvert's own rule for
OSM nets builds one where every incoming road is slower than --junctions.right-before-left.speed-threshold (49
km/h) and the roads have the same priority; that is the rule here (RBL_SPEED), for junctions where at least three
car roads meet. Which side goes first is the country's: the Vienna Convention on Road Traffic (art. 18.4) gives way
to vehicles from the right where traffic keeps to the right and from the left where it keeps to the left (Japan's
Road Traffic Act art. 36: from the left); Australia and New Zealand, left-hand, give way to the right; the United
Kingdom, Ireland, the United States and Canada have no such default in practice (signs or all-way stops decide), and
neither do the other left-hand countries here, so their junctions stay as netconvert made them (NO_RULE). In the
Netherlands a junction with a give-way, stop or priority-road sign of the NDW register (real/ndw_signs.json: B6, B7,
B1-B4) within SIGN_M stays a priority junction; elsewhere such signs are not known here.

The bridge's gap acceptance (gapaccept.py) is for minor links of priority junctions and does not change these.

Off (JUNCTIONS = False) since SUMO handles such junctions badly when cars come from several sides at once: in 300 s
traffic checks (2026-12-06, tools/traffic_check.py, same seeds) Salamanca's 80 right-before-left junctions took its
teleports from 2 to 28 (25 of them at those junctions, mostly "waited too long (yield)") and its emergency stops
from 14 to 61, the TU/e campus 8 to 15, Eindhoven 17 to 18; Shibuya's 63 left-before-right junctions crashed SUMO
1.28 at 202 s. The plan stays here for when that is solved (SUMO's own deadlock handling, or fewer junctions).
"""
import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

JUNCTIONS = False          # right/left-before-... junctions: off, see the module doc
RBL_SPEED = 49.0 / 3.6     # m/s: netconvert's --junctions.right-before-left.speed-threshold (default)
SIGN_M = 30.0              # m: an NDW priority sign this close to a junction keeps it a priority junction
PRIORITY_SIGNS = {"B1", "B2", "B3", "B4", "B5", "B6", "B7"}   # RVV 1990: priority road / junction, give way, stop
NO_RULE = {"GBR", "IRL", "USA", "CAN"}
RIGHT_ON_LEFT_HAND = {"AUS", "NZL"}       # left-hand traffic, but give way to the right
LEFT_ON_LEFT_HAND = {"JPN"}               # left-hand traffic, give way to the left (art. 36)


def rule(iso3, lefthand):
    """'right', 'left' (who goes first at an equal junction) or None (leave the junctions as netconvert made them)."""
    if not iso3 or iso3 in NO_RULE:
        return None
    if lefthand:
        return "left" if iso3 in LEFT_ON_LEFT_HAND else "right" if iso3 in RIGHT_ON_LEFT_HAND else None
    return "right"


def _road_of(edge_id):
    m = re.match(r"^-?(\d+)(?:#\d+)?$", edge_id)
    return m.group(1) if m else None


def xodr_speeds(xodr):
    """{road id: True} for the OpenDRIVE's roads that carry a speed (a <speed> in their type or lanes)."""
    out = {}
    for _, el in ET.iterparse(str(xodr)):
        if el.tag == "road":
            out[el.get("id")] = el.find(".//speed") is not None
            el.clear()
    return out


def _ndw_signs(mdir, net):
    f = Path(mdir) / "real" / "ndw_signs.json"
    if not f.exists():
        return []
    pts = []
    for s in json.loads(f.read_text()).get("signs") or []:
        if s.get("c") in PRIORITY_SIGNS and s.get("lat") is not None:
            try:
                pts.append(net.convertLonLat2XY(float(s["lon"]), float(s["lat"])))
            except Exception:  # noqa: BLE001 - a net without a projection: no signs
                return []
    return pts


def plan(mdir, net_path, xodr, iso3, lefthand, log=print):
    """(node patches {id: type}, lane patches {edge id: {lane index: speed m/s}}, counts) for the net at net_path.
    Only car lanes faster than the new limit are slowed: a parking lane at walking speed or a footway keeps its own."""
    import sumolib
    net = sumolib.net.readNet(str(net_path))
    counts = {"untagged_slowed": 0, "rbl": 0, "kept_by_signs": 0, "rule": rule(iso3, lefthand) or "none",
              "country": iso3}
    edges = {e.getID(): e for e in net.getEdges() if e.getFunction() == "" and e.allows("passenger")}
    tagged = xodr_speeds(xodr) if Path(xodr).exists() else {}
    roads = {eid: _road_of(eid) for eid in edges}
    known = [r for r in roads.values() if r is not None and r in tagged]
    def car_lanes(e):
        return [ln for ln in e.getLanes() if ln.allows("passenger")]
    speed = {eid: max(ln.getSpeed() for ln in car_lanes(e)) for eid, e in edges.items()}
    edge_patch = {}
    if tagged and len(known) >= 0.5 * len(edges):        # the net's edges are the OpenDRIVE's roads (by id)
        fixed = {eid for eid, r in roads.items() if r is not None and tagged.get(r)}
        free = [eid for eid in edges if eid not in fixed and roads[eid] is not None and roads[eid] in tagged]
        for _ in range(6):
            changed = False
            for eid in free:
                e = edges[eid]
                around = [x for n in (e.getFromNode(), e.getToNode()) for x in n.getIncoming() + n.getOutgoing()
                          if x.getID() in fixed and _road_of(x.getID()) != roads[eid]]
                if not around:
                    continue
                v = max(speed[x.getID()] for x in around)
                if v < speed[eid] - 0.05:
                    speed[eid] = v
                    edge_patch[eid] = {ln.getIndex(): round(v, 2) for ln in car_lanes(e) if ln.getSpeed() > v + 0.05}
                    changed = True
                fixed.add(eid)
            free = [eid for eid in free if eid not in fixed]
            if not changed and not free:
                break
        counts["untagged_slowed"] = len(edge_patch)
    side = rule(iso3, lefthand) if JUNCTIONS else None
    node_patch = {}
    if side:
        signs = _ndw_signs(mdir, net)
        for n in net.getNodes():
            if n.getType() != "priority":
                continue
            inc = [e for e in n.getIncoming() if e.getID() in edges]
            car_roads = {_road_of(e.getID()) or e.getID() for e in inc + [e for e in n.getOutgoing() if e.getID() in edges]}
            if len(car_roads) < 3 or not inc:
                continue
            if any(speed[e.getID()] > RBL_SPEED for e in inc) or len({e.getPriority() for e in inc}) > 1:
                continue
            x, y = n.getCoord()[:2]
            if any(math.hypot(sx - x, sy - y) <= SIGN_M for sx, sy in signs):
                counts["kept_by_signs"] += 1
                continue
            node_patch[n.getID()] = "right_before_left" if side == "right" else "left_before_right"
        counts["rbl"] = len(node_patch)
    log(f"road speeds: {counts['untagged_slowed']} roads without an OpenDRIVE speed at their neighbours' limit"
        + (f"; junction rules ({iso3 or 'country unknown'}): {counts['rbl']} junctions of equal roads "
           f"{side}-before-{'left' if side == 'right' else 'right'}" if side else "")
        + (f", {counts['kept_by_signs']} kept by NDW priority signs" if counts["kept_by_signs"] else ""))
    return node_patch, edge_patch, counts


def patch_files(tmp, node_patch, edge_patch):
    """netconvert arguments that apply the patches (plain-XML files in tmp), or []."""
    args = []
    if node_patch:
        p = Path(tmp) / "rules.nod.xml"
        p.write_text("<nodes>\n" + "".join(f'  <node id="{k}" type="{v}"/>\n' for k, v in node_patch.items())
                     + "</nodes>\n")
        args += ["--node-files", str(p)]
    if edge_patch:
        p = Path(tmp) / "rules.edg.xml"
        p.write_text("<edges>\n" + "".join(f'  <edge id="{k}">' + "".join(f'<lane index="{i}" speed="{v:.2f}"/>'
                                                                          for i, v in sorted(lanes.items()))
                                            + "</edge>\n" for k, lanes in edge_patch.items()) + "</edges>\n")
        args += ["--edge-files", str(p)]
    return args


def country(mdir):
    """The map's ISO3 country, offline when the cache exists (crowdpeds.locate: nearest CROWD locality, Nominatim)."""
    mdir = Path(mdir)
    try:
        meta = json.loads((mdir / "meta.json").read_text())
        bbox = meta.get("bbox")
        if not bbox:
            return None
        from . import crowdpeds
        return crowdpeds.locate(None, bbox, mdir / "real" / "crowdpeds_country.json")[0]
    except Exception:  # noqa: BLE001 - unknown country: no junction rule
        return None
