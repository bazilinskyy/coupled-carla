"""Traffic lights from SUMO, drawn in CARLA.

CARLA's traffic-light actors in a world built from OpenDRIVE (generate_opendrive_world) are not usable: they
have no OpenDRIVE id, so the bridge cannot link them to SUMO, and set_state() does not change them; they stay
red. SUMO is therefore the only source of truth for signals here:
- each approach's signal stands at its stop line, coloured from SUMO, for lights near a participant. Style "head"
  (simulation.traffic_lights.style): a signal head on a pole at the kerb (CARLA 0.9.16's traffic-light backboard
  and pole meshes, spawned once), one per group of an approach's lanes that always show the same colour, its
  active lamp drawn as a round lens of debug lines (signalfaces.py: a disc of six thick lines; until 2026-11-28 a
  single square line, which showed as a flat rectangle). Where the meshes are missing (another CARLA version) the
  head is drawn: a dark box on a dark line. Style "marker": a line pole with a big glowing disc per signalled lane;
- the heads stand at the stop line, which is before the crosswalk where one crosses the approach (stoplines.py:
  SUMO's lane stopOffset), not at the end of SUMO's lane; bus-only lanes get the region's bus head (the Dutch white
  bar signal, "OV-licht": horizontal bar, dot, vertical bar), else its car head;
- every signalised crossing (a crosswalk a signalised stream crosses: pedsignals.crossing_heads) gets a pedestrian
  head at both ends, on the kerb, facing across to the people at the other end: the walking figure lit while every
  stream crossing it shows red (as the crowd's walkers cross), else the standing one; the region's head (NL, UK, JP),
  else the region-free one, else drawn;
- the level's own CARLA traffic lights near our heads (a twin's big generic heads on mast arms) are hidden: their
  meshes only (enable_environment_objects); the actors and their logic stay for CARLA's Traffic Manager and agents;
- next_light() gives a participant's next light (id, distance, state) from its SUMO twin, for the autopilot,
  the log and the HUD.

On CARLA 1.0 with the CoupledCarla street content (streetlook.py, data/street_props.json) the heads are the
region's own (region: "NL", "UK", "JP"): the Dutch black-and-white banded pole with a car head (three 200 mm lenses
on a yellow back plate) or, over a cycle lane, the cyclist head (200 mm lenses with a bicycle in each); the UK's car
head (200 mm) and Japan's (300 mm, horizontal) on their own poles. The lit lens is drawn on the mesh's own lens (its
centre and diameter from street_props.json): a round disc, or on a pictogram lens (cyclist, pedestrian) the lit
pictogram (signalfaces.py). A server whose content predates a head mesh (street_props.json "replaces": the 300 mm
NL/UK car heads before 2026-11-28) spawns the older mesh with its own lens positions. Where the server lacks the
content (CARLA 0.9.16, a 1.0 package without it) CARLA's pole and backboard as before.

Debug colours go through look.debug_colour: CARLA 0.9.16 shows a debug channel of 1 as about 200 of 255 and
saturates from 3, so the old (0, 255, 0) was a blinding square with a bloom halo.
"""
import math
from pathlib import Path

import carla
import traci

from . import look
from . import signalfaces
from . import stoplines

COLOURS = {"G": carla.Color(0, 255, 0), "g": carla.Color(0, 255, 0), "y": carla.Color(255, 190, 0),
           "Y": carla.Color(255, 190, 0), "r": carla.Color(255, 0, 0), "R": carla.Color(255, 0, 0),
           "u": carla.Color(255, 120, 0), "s": carla.Color(255, 0, 0), "o": carla.Color(80, 80, 80),
           "O": carla.Color(80, 80, 80)}
RANK = {"G": 5, "g": 4, "y": 3, "Y": 3, "u": 2, "r": 1, "R": 1, "s": 1, "o": 0, "O": 0}

# head style: the lamp of each state, its place (top, middle, bottom) and wanted colour (look.debug_colour)
LAMP_ROW = {"r": 0, "R": 0, "s": 0, "y": 1, "Y": 1, "u": 1, "g": 2, "G": 2}
# lit lamp colours. CARLA 1.0 multiplies a debug colour by 1000 (DebugShapeDrawer BrightMultiplier), so every channel
# above 0 shows: (230, 20, 0) put 78 units of green into the red, which tone-mapped orange (twin_shibuya, 2026-11-29;
# check stills: pure red reads red, (255, 110-120, 0) amber, (0, 230-255, 80) green). On 0.9.16 look.debug_colour
# compresses these to the same (2, 0, 0), (2, 1, 0), (0, 2, 0) as before.
LAMP_RGB = {0: (255, 0, 0), 1: (255, 120, 0), 2: (0, 230, 80)}
POLE_MESH = "/Game/Carla/Static/Pole/TrafficLight/SM_TrafficLight__VPole_Main.SM_TrafficLight__VPole_Main"
HEAD_MESH = "/Game/Carla/Static/TrafficLight/SM_TrafficLight_holster.SM_TrafficLight_holster"
POLE_SCALE, HEAD_SCALE = 0.5, 0.65       # a 3.1 m pole; a 0.5 x 0.9 m backboard
POLE_DZ = -0.23                          # the pole mesh starts 0.47 m above its pivot
POLE_LEN, POLE_BASE = 6.2, 0.47          # the pole mesh's length and its foot above the pivot at scale 1
HEAD_Z = 2.6                             # the backboard's pivot above the road; its centre is 0.13 m lower
LAMP_DZ = (0.33, 0.08, -0.17)            # top, middle, bottom lamp from the backboard's centre (by eye)
LAMP_FRONT = 0.28                        # in front of the pole, on the backboard's face (its local +y)
LAMP_SIZE = 0.2                          # the lit lamp: a 0.2 m round lens in the world (thick debug lines;
                                         # a debug point keeps its size on screen, so far lamps were big blobs)


# regional heads (CARLA 1.0 street content): the head's origin (its pole's axis, at the back plate) this high above the
# road, so a car head's plate (1.44 m) spans 2.0-3.5 m on the 3.6 m pole and a cyclist head's (1.14 m) 1.9-3.0 m
REGION_HEAD_Z = {"car": 2.75, "bike": 2.45, "ped": 2.3, "bus": 2.75}
# pedestrian heads higher where the rules say so: Japan's bottom >= 2.5 m (usually 2.7-3.2 m), the US's housing
# bottom 7-10 ft (MUTCD 4I.08)
PED_HEAD_Z = {"JP": 2.95, "US": 2.6}
BUTTON_Z = 1.2           # the Dutch push-button box's button above the footway (about 1.25 m)
LENS_D = {"car": 0.30, "bike": 0.20, "ped": 0.20, "bus": 0.20}    # lens diameter (m) of an entry without lens_d
LENS_FRONT = signalfaces.LIT_FRONT                         # the lit lens this far in front of the mesh's lens (m)

# Which heads a country gets (CARLA 1.0 with the street content), by the map's ISO 3166 country:
#   NL  the Netherlands: black heads on black-and-white banded poles; car heads on a black back plate with a white
#       border (the UK head's), cyclist and pedestrian heads without a plate, a yellow push-button box (photos of
#       's-Hertogenbosch, Rotterdam, Amsterdam; a Hoorn tender spec); near-side kerb poles (CROW);
#   UK  the UK and Ireland: black heads, black plate with a white border, black poles;
#   JP  Japan: 250 mm flat LED horizontal heads, light grey, green-amber-red from the left, on an overhanging arm on
#       the far side of the junction (信号機設置の指針: the far-side head is the primary one, arms 2.0 / 3.5 m, head
#       bottom >= 5.1 m); pedestrian heads with wait/walk time bars (NPA 2024); a blue-green "go" (青);
#   US  the USA and Canada: 12 in Federal Yellow heads hung from mast arms on the far side, one over each lane
#       (MUTCD 4D.13/4D.14: primary faces 40-180 ft past the stop line, housing bottom >= 15 ft; NYC DOT spec 2017);
#       pedestrian signals with the upraised hand, the walking person and a countdown (MUTCD 4I);
#   EU  everywhere else (Spain, Switzerland, Finland, ... and countries without a set of their own): a black 200 mm
#       head on a black back plate with a white border (Finland's Traficom dimensions, Bern's contrast plates, Spain's
#       contrast plates; the UK head) on a galvanised pole (Bern: galvanised, RAL 7042 when painted; Spain:
#       galvanised), at the near-side kerb, the region-free pedestrian head.
SIGNAL_REGION = {"NLD": "NL", "GBR": "UK", "IRL": "UK", "JPN": "JP", "USA": "US", "CAN": "US"}
# meshes a region takes from another's set: role -> region
BORROW = {"NL": {"signal_car": "UK"},
          "EU": {"signal_car": "UK", "signal_pole": "JP", "signal_ped": "Any"},
          "US": {"signal_pole": "JP"}}
# a region's head missing from the server's content: this region's instead (US -> EU's kerb heads)
FALLBACK_REGION = {"US": "EU"}
MOUNT = {"JP": "arm", "US": "mast"}      # far-side arm or mast (signalmount); elsewhere "kerb"
# lit colours that differ from LAMP_RGB, per region and lamp row (look.debug_colour; see LAMP_RGB)
GO_JP = (0, 225, 190)                    # Japan's blue-green "go" (LED ~500 nm)
HAND_US, WALK_US = (255, 95, 0), (235, 240, 255)      # Portland orange hand, lunar white walking person
REGION_RGB = {("JP", "car"): {2: GO_JP}, ("JP", "ped"): {2: GO_JP}, ("US", "ped"): {0: HAND_US, 2: WALK_US}}


def region_for(iso3):
    """The signal-head set of a country (ISO 3166 alpha-3): "NL", "UK", "JP", "US", "EU" (any other known country),
    or None (unknown)."""
    iso3 = (iso3 or "").upper()
    if not iso3:
        return None
    return SIGNAL_REGION.get(iso3, "EU")


def _head_style(head, pole, mode, region=None):
    lenses = [tuple(v) for v in head["lenses"]]
    st = {"pole": pole, "head": head["path"], "head_z": REGION_HEAD_Z[mode], "lenses": lenses,
          "lens_d": float(head.get("lens_d") or LENS_D[mode]),
          "faces": list(head.get("faces") or signalfaces.faces_for(mode, len(lenses))), "mode": mode,
          "mount": "kerb", "masts": [], "hang": tuple(head.get("hang") or (0.0, 0.0, 0.0)),
          "rgb": dict(REGION_RGB.get((region, "ped" if mode == "ped" else "car"), {})), "region": region,
          "countdown": head.get("countdown"), "bars": head.get("bars"), "button": None}
    if mode == "ped" and region in PED_HEAD_Z:
        st["head_z"] = PED_HEAD_Z[region]
    return st


def regional_style(region, mode, props=None):
    """How a region's head of a mode ("car", "bike", "bus", "ped") looks on CARLA 1.0: {"pole": mesh path or None
    (CARLA's), "head": mesh path, "head_z", "lenses": [(x, y, z) of each lens from the head's origin, red first],
    "lens_d": lens diameter (m), "faces": [pictogram key or None per lens], "mode", "mount": "kerb", "arm" or "mast",
    "masts": [(arm length, mesh path, arm height)] for a far-side mount, "hang": a hung head's hanger top from its
    origin, "rgb": {lamp row: lit colour} where it is not LAMP_RGB's, "countdown" / "bars": a pedestrian head's
    countdown digits or wait bars (manifest), "button": a push-button box's style or None, "alt": the style to spawn
    instead on a server without this head (the mesh it replaces; a bus head's: the region's car head; a US head's:
    the EU one) or None}, or None (no such head: CARLA's). A region without a cyclist or bus head uses its car head;
    pedestrian heads come from the region, else from the region-free set ("Any"; also for region None), never a car
    head. A region takes some meshes from another's set (BORROW). props: streetlook.props()."""
    if not region and mode != "ped":
        return None
    if props is None:
        from . import streetlook
        props = streetlook.props()

    def of(role, reg):          # by region and role, not name: a head's mesh name says its lens size
        reg = BORROW.get(reg, {}).get(role, reg)
        return next((v for _k, v in sorted(props.items()) if v.get("region") == reg and v.get("role") == role),
                    None)

    def masts(reg):
        return sorted((float(v["arm"]), v["path"], float(v["arm_z"])) for _k, v in props.items()
                      if v.get("region") == reg and v.get("role") == "signal_mast" and v.get("arm"))

    def style(head, reg, m, region_=None):
        region_ = region_ or reg
        pole = of("signal_pole", region_)
        pole = pole["path"] if pole else None
        st = _head_style(head, pole, m, region_)
        old = head.get("replaces")
        st["alt"] = _head_style(old, pole, m, region_) if old and old.get("lenses") else None
        return st

    if mode == "ped":
        chain = []
        for reg in ([region] if region else []) + ["Any"]:
            for role in ("signal_ped_wait", "signal_ped"):      # Japan's head with wait bars, else the plain one
                head = of(role, reg)
                if head and head.get("lenses") and head["path"] not in [c["head"] for c in chain]:
                    chain.append(style(head, reg, "ped", region if reg == region else None))
        for a, b in zip(chain, chain[1:]):      # a server without the region's head: the region-free one
            tail = a
            while tail.get("alt"):
                tail = tail["alt"]
            tail["alt"] = b
        btn = of("signal_button", region) if region else None
        for c in chain if btn and btn.get("lenses") else ():
            if c["region"] == region:
                c["button"] = {"head": btn["path"], "lenses": [tuple(v) for v in btn["lenses"]],
                               "lens_d": float(btn.get("lens_d") or 0.07)}
        return chain[0] if chain else None
    mode = mode if mode in ("bike", "bus") else "car"
    car = of("signal_car", region)
    car = style(car, region, "car") if car and car.get("lenses") else None
    fallback = FALLBACK_REGION.get(region)
    if fallback:
        fb = regional_style(fallback, mode, props)
        if car is None:
            return fb
        tail = car
        while tail.get("alt"):
            tail = tail["alt"]
        tail["alt"] = fb
    if car is not None and MOUNT.get(region) and masts(region):
        car["mount"], car["masts"] = MOUNT[region], masts(region)
    head = of(f"signal_{mode}", region) if mode != "car" else None
    if not head or not head.get("lenses"):      # no cyclist or bus head in this region: the car head
        return car
    st = style(head, region, mode)
    if st["alt"] is None and mode == "bus":     # content without the bus head: the car head
        st["alt"] = car
    return st


def lens_points(origin, yaw, style):
    """Each lens's centre, a little in front of it, for a head of `style` whose origin is at `origin` (x, y, z) and
    whose mesh is turned to `yaw` (its face looks along the mesh's local +y)."""
    r = math.radians(yaw)
    c, sn = math.cos(r), math.sin(r)
    x, y, z = origin
    return [(x + lx * c - (ly + LENS_FRONT) * sn, y + lx * sn + (ly + LENS_FRONT) * c, z + lz)
            for lx, ly, lz in style["lenses"]]


def regional_points(x, y, z, travel_yaw, style, ground=None):
    """head_points for a regional head: {"yaw", "pole" (its foot on the ground), "head" (origin), "lamps" (each
    lens's centre, a little in front of it)}. The head and its lenses face +y of the mesh, towards the traffic."""
    yaw = (travel_yaw + 90.0) % 360.0
    hz = z + style["head_z"]
    return {"yaw": yaw, "pole": (x, y, z if ground is None else ground), "head": (x, y, hz),
            "lamps": lens_points((x, y, hz), yaw, style)}


def lens_of(row, n_lenses):
    """The lens that shows a lamp row (0 red, 1 amber, 2 green) on a head of n lenses (a two-lens pedestrian head:
    red, green; no amber), or None."""
    if row is None:
        return None
    if n_lenses == 2:
        return {0: 0, 2: 1}.get(row)
    return row if row < n_lenses else None


def lane_mode(lane):
    """"bike" for a sumolib lane only cyclists use, "bus" for a bus lane (buses, not cars), else "car"."""
    try:
        if lane.allows("bicycle") and not lane.allows("passenger") and not lane.allows("bus"):
            return "bike"
        return "bus" if lane.allows("bus") and not lane.allows("passenger") else "car"
    except Exception:  # noqa: BLE001
        return "car"


def lamp_row(state):
    """0 (red, top), 1 (amber), 2 (green, bottom) or None (off) for a SUMO signal state character."""
    return LAMP_ROW.get(state)


def head_points(x, y, z, travel_yaw, ground=None):
    """Where a head on a kerb pole at (x, y), z the road's height, facing traffic that travels along travel_yaw
    (CARLA deg) has its pole, backboard and three lamps: {"yaw": the meshes' yaw, "pole": (x, y, z), "pole_scale",
    "head": (x, y, z), "lamps": [(x, y, z) top, middle, bottom]}. The backboard's face is its local +y, so it turns
    by travel + 90. ground: the height of the ground under the pole when it is not the road's (the scenery's
    ground tiles lie 0.15 m or more under the road): the pole reaches down to it, a little longer (its top and the
    head stay where they are; at the road's height, poles stood up to 0.5 m in the air)."""
    yaw = (travel_yaw + 90.0) % 360.0
    r = math.radians(yaw)
    fx, fy = -math.sin(r), math.cos(r)              # the face's normal: towards the oncoming traffic
    centre = z + HEAD_Z - 0.2 * HEAD_SCALE
    lamps = [(x + fx * LAMP_FRONT, y + fy * LAMP_FRONT, centre + dz) for dz in LAMP_DZ]
    scale, pz = POLE_SCALE, z + POLE_DZ
    if ground is not None and abs(ground - z) > 0.02:
        top = pz + POLE_SCALE * (POLE_BASE + POLE_LEN)      # the pole's top as it stands on the road
        scale = max(0.3, (top - ground) / POLE_LEN)
        pz = ground - scale * POLE_BASE                     # the pivot, under the mesh's foot
    return {"yaw": yaw, "pole": (x, y, pz), "pole_scale": scale, "head": (x, y, z + HEAD_Z), "lamps": lamps}


def lamp_segment(lamp, yaw, size=LAMP_SIZE):
    """The ends of a debug line `size` long across a backboard turned to `yaw`, centred at `lamp` (x, y, z): one
    thick line of this kind drew the lit lamp as a size x size square until 2026-11-28 (a flat rectangle on the
    screen); signalfaces.disc_lines now draws it round from several. draw_point is no use for a lamp: CARLA draws
    a point at a constant size on the screen (Unreal's batched points), so a lamp 100 m away showed as a glowing
    block as big as a car."""
    r = math.radians(yaw)
    ux, uy = math.cos(r) * size / 2, math.sin(r) * size / 2      # the backboard's local x: along its face
    x, y, z = lamp
    return (x - ux, y - uy, z), (x + ux, y + uy, z)


def group_lanes(lanes, phases):
    """Group an approach's signalled lanes into signals: lanes whose state is the same in every phase share a head.

    lanes: [(lane index on its edge, [link indices])]; phases: [state string] of the light's program. Returns
    [[lane index, ...]] sorted from the kerb (lane 0) outwards."""
    return group_links([(index, [("", i) for i in idxs]) for index, idxs in lanes], {"": phases} if phases else {})


def group_links(lanes, phases):
    """group_lanes for an approach whose lanes several traffic lights control (on maps from OpenDRIVE every signal
    is a SUMO programme of its own, so one approach has a light per turn): lanes [(lane index, [(tls, link index)])],
    phases {tls: [state string]}. Lanes whose links show the same states in every phase of every light share a head;
    without programmes, a head per lane. (Grouped per light, an approach stood up to four heads on one spot.)"""
    def sig(links):
        by = {}
        for tls, i in links:
            by.setdefault(tls, []).append(i)
        return tuple((tls, tuple(max((p[i] for i in idxs if i < len(p)), key=lambda s: RANK.get(s, 0),
                                     default="o").lower() for p in phases[tls]))
                     for tls, idxs in sorted(by.items()))
    groups = {}
    for index, links in sorted(lanes, key=lambda t: t[0]):
        known = phases and all(tls in phases for tls, _ in links)
        groups.setdefault(sig(links) if known else ("lane", index), []).append(index)
    return sorted(groups.values())


HEAD_BEYOND_KERB_M = 0.6   # a head's pole this far past the carriageway's edge: in the kerb strip (CROW, MUTCD 2 ft)
HEAD_OUTS = (0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0)   # a kerb head's pole: this much further out to leave
                                                          # a cycle track or parking strip beside the lane


def head_candidates(kerb, max_back=5.0):
    """(metres back from the stop line, metres further out) to try for a head's pole, nearest first: at the stop
    line, then out (kerb side only: past a cycle track or parking strip, up to 4 m) and back."""
    outs = HEAD_OUTS if kerb else (0.0,)
    backs = [b for b in (0.0, 1.0, 2.0, 3.5, 5.0) if b <= max(0.0, max_back)]
    return [(b, o) for b in backs for o in outs]


# a pedestrian head drawn where the server has no mesh for it: two 200 mm lenses, its lit figure on the pole
DRAWN_PED = {"pole": None, "head": "", "head_z": 2.3, "lenses": [(0.0, 0.1, 0.13), (0.0, 0.1, -0.13)], "lens_d": 0.2,
             "faces": ["ped_stand", "ped_walk"], "mode": "ped", "alt": None}
LEVEL_LIGHT_M = 35.0     # a level's own traffic light this close to one of our heads is the same junction's
SIDE_BY_SIDE = 0.7       # a second head at the same kerb stands this much further out (backboards 0.5 m wide)


def head_spot(k, groups, by_index, place, on_road):
    """(location, travel yaw) of group k's head: the kerb group (k 0) at the kerb; the others on the far side of
    the approach's innermost lane (a median or the far kerb of a one-way street), each on its own spot, or, where
    that spot is on a lane (no median: the other direction's lanes are right there), at the kerb beside the first
    head. (Placing a middle group's head beside its own lanes stood it on the road between two lanes.)
    place(lane, kerb, out) and on_road(location) come from Signals."""
    if k == 0:
        return place(by_index[groups[0][0]][1], True)
    inner = by_index[max(by_index)][1]
    far = near = 0
    for j in range(1, k + 1):       # where the earlier groups went decides this one's spot
        loc, yaw = place(inner, False, SIDE_BY_SIDE * far)
        if on_road(loc):
            near += 1
            loc, yaw = place(by_index[groups[0][0]][1], True, SIDE_BY_SIDE * near)
        else:
            far += 1
    return loc, yaw


def carriageway_types(carla_mod=None):
    """The CARLA lane types no pole may stand on (placement.carriageway)."""
    from .placement import carriageway
    return carriageway(carla_mod or carla)


def plan_heads(cmap, net, offset, controlled, programmes, stop_offsets=None, lefthand=False, style="head",
               on_cycle=None):
    """Where the vehicle (and cyclist, bus) heads stand: {"heads": [(tls, [link indices], carla.Location of the
    pole's foot, travel yaw)], "head_links", "head_modes", "lanes"} (Signals' attributes of the same names).

    controlled: {tls: [[(incoming lane id, outgoing lane id)] per link index]} (traci getControlledLinks, or
    sumolib's connections offline); programmes: {tls: [state string per phase]}. Each approach's head stands at its
    stop line (the lane's stopOffset before a crosswalk, stoplines.py), on the kerb side of the traffic (left on
    left-hand maps), HEAD_BEYOND_KERB_M past the carriageway: past the lane and any cycle track, parking strip or
    shoulder beside it (carriageway_types), never on one. The kerb (near-side) head is the primary signal in every
    country we model (Vienna Convention art. 23 / CROW, Japan's 信号機設置の指針, MUTCD 4D.13 lets the near-side head
    supplement the far-side ones). on_cycle(x, y) (optional, CARLA x, y): a cycle path the OpenDRIVE lacks is there
    (signkerb.cycle_lookup: the Dutch BGT fietspad, the net's bike-only lanes); no head stands on one either.
    Offline use (no SUMO, no server): tools/signal_placement_audit.py."""
    stop_offsets = dict(stop_offsets or {})
    off_lane = carriageway_types()
    lanes_out = {}
    approaches = {}   # edge id -> {lane index: (lane, [(tls, link index)])}
    for tls, links_of in controlled.items():
        by_lane, out_edge = {}, {}
        for idx, links in enumerate(links_of):
            for in_lane, out_lane in links:
                by_lane.setdefault(in_lane, []).append(idx)
                out_edge[idx] = out_lane.rsplit("_", 1)[0]
        for lane_id, idxs in by_lane.items():
            try:
                lane = net.getLane(lane_id)
            except KeyError:
                continue
            stop_at = lane.getLength() - stop_offsets.get(lane_id, 0.0)     # the stop line (stoplines.py)
            lanes_out.setdefault(lane_id, []).append((tls, idxs, stop_at, {out_edge.get(i) for i in idxs}))
            entry = approaches.setdefault(lane.getEdge().getID(), {}).setdefault(lane.getIndex(), (lane, []))
            entry[1].extend((tls, i) for i in idxs)

    def on_road(loc):
        return (cmap.get_waypoint(loc, project_to_road=False, lane_type=off_lane) is not None or
                (on_cycle is not None and on_cycle(loc.x, loc.y)))

    def place(lane, kerb, out=0.0):
        """The stop line's end on the lane's kerb side (kerb True) or its other side, HEAD_BEYOND_KERB_M (+ out)
        beyond the lane; where that is on a carriageway lane of CARLA's map (a cycle track or parking strip beyond,
        or a junction's turning lanes, which flare out past the stop line), further out (kerb side, HEAD_OUTS) and
        up to 5 m back from the stop line. The stop line is the lane's end, or its stop offset before it
        (stoplines.py: before the crosswalk; on the lane before when the offset is longer than the lane)."""
        off = stop_offsets.get(lane.getID(), 0.0)
        chain, total = lane_chain(lane, off)
        sign = 1 if kerb != lefthand else -1
        first = None
        for back, extra in head_candidates(kerb, min(5.0, total - off - 1.0)):
            x1, y1, ux, uy = stoplines.point_back(chain, off + back)
            rx, ry = uy, -ux                            # unit vector to the right of travel (SUMO)
            side = (lane.getWidth() / 2 + HEAD_BEYOND_KERB_M + out + extra) * sign
            sx, sy = x1 + rx * side, y1 + ry * side
            loc = carla.Location(x=sx - offset[0], y=-(sy - offset[1]))
            if first is None:
                first = (loc, ux, uy)
            if not on_road(loc):
                break
        else:
            loc, ux, uy = first
        wp = cmap.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Any)
        loc.z = wp.transform.location.z if wp is not None else 0.0      # the road's height (elevation)
        yaw = math.degrees(math.atan2(-uy, ux))                       # CARLA yaw of travel (y flipped)
        return loc, yaw

    heads, head_links, head_modes = [], [], []

    head_lanes = []

    def add(links, loc, yaw, mode="car", lane_ids=()):
        by = {}
        for tls, i in links:
            by.setdefault(tls, []).append(i)
        pairs = [(tls, sorted(set(idxs))) for tls, idxs in sorted(by.items())]
        heads.append((pairs[0][0], pairs[0][1], loc, yaw))
        head_links.append(pairs)
        head_modes.append(mode)
        head_lanes.append(list(lane_ids))

    for _edge, lanes in approaches.items():
        if style == "marker":          # one marker per signalled lane, as before
            for _index, (lane, links) in sorted(lanes.items()):
                add(links, *place(lane, True), lane_mode(lane), [lane.getID()])
            continue
        phases = {t: programmes[t] for t in sorted({t for _lane, links in lanes.values() for t, _ in links})
                  if programmes.get(t)}
        by_index = {index: ([], lane) for index, (lane, _links) in lanes.items()}
        groups = group_links([(index, links) for index, (_lane, links) in lanes.items()], phases)
        for k, group in enumerate(groups):
            links = [lk for index in group for lk in lanes[index][1]]
            modes = {lane_mode(lanes[index][0]) for index in group}
            mode = modes.pop() if len(modes) == 1 else "car"
            add(links, *head_spot(k, groups, by_index, place, on_road), mode,
                [lanes[index][0].getID() for index in group])
    return {"heads": heads, "head_links": head_links, "head_modes": head_modes, "lanes": lanes_out,
            "head_lanes": head_lanes}


def lane_chain(lane, off):
    """The shapes of a lane and the lanes before it (first ones only) until they reach off + 6 m back from its end:
    stoplines.point_back's chain for a stop line `off` m before the lane's end."""
    chain, cur, total = [lane.getShape()], lane, lane.getLength()
    while total < off + 6.0 and len(chain) < 6:
        try:
            inc = cur.getIncoming()
        except AttributeError:
            break
        if not inc:
            break
        cur = inc[0]
        chain.append(cur.getShape())
        total += cur.getLength()
    return chain, total


def plan_mounts(cmap, net, offset, plan, kind, masts, stop_offsets=None, lefthand=False, on_cycle=None,
                hang=(0.0, 0.0, 0.0), why=None):
    """Far-side heads (signalmount): Japan's overhanging arms (kind "arm") and the US's mast arms ("mast") on a pole at
    the far-side kerb of each approach, a head over each signal group's lanes (Japan) or over each lane (the US).
    plan: plan_heads' result; masts: [(arm length, mesh path, arm height)] sorted; hang: a hung head's hanger top from
    its origin (the US head's). Returns {"masts": [(mesh path, (x, y, z) of the pole's foot, the arm's yaw,
    [head indices on it])],
    "heads": {head index: [(x, y, z) of each head's origin]}} (CARLA coordinates); a head missing from "heads" stays
    at its kerb (no free far-side spot, a far side further than signalmount.MAX_FAR_M, no arm reaches its lanes;
    why: {reason: [head indices]} when given). A US approach wider than the longest arm gets a second pole on its
    other side where that is off the carriageway (a one-way street's left kerb, a median)."""
    from . import signalmount as SM
    stop_offsets = dict(stop_offsets or {})
    off_lane = carriageway_types()

    def free(x, y):             # SUMO coordinates: off every carriageway lane and cycle path
        loc = carla.Location(x=x - offset[0], y=-(y - offset[1]))
        if cmap.get_waypoint(loc, project_to_road=False, lane_type=off_lane) is not None:
            return False
        return not (on_cycle is not None and on_cycle(loc.x, loc.y))

    def to_carla(x, y, z):
        return (x - offset[0], -(y - offset[1]), z)

    out = {"masts": [], "heads": {}}
    if not masts:
        return out
    by_edge = {}
    for h, lane_ids in enumerate(plan.get("head_lanes") or []):
        if not lane_ids:
            continue
        try:
            lane = net.getLane(lane_ids[0])
        except KeyError:
            continue
        by_edge.setdefault(lane.getEdge().getID(), []).append(h)
    note = why.setdefault if why is not None else (lambda k, v: v)
    for edge_id, hs in by_edge.items():
        edge = net.getEdge(edge_id)
        lane_of = {i: net.getLane(i) for h in hs for i in plan["head_lanes"][h]}
        used = sorted({ln.getIndex() for ln in lane_of.values()})
        # from the kerbmost signalled lane (an OpenDRIVE net's lane 0 may be a footway or a parking lane)
        lanes = sorted((ln for ln in edge.getLanes() if used[0] <= ln.getIndex() <= used[-1]),
                       key=lambda ln: ln.getIndex())
        kerb, inner = lanes[0], lanes[-1]
        off = stop_offsets.get(kerb.getID(), 0.0)
        chain, total = lane_chain(kerb, off)
        x1, y1, ux, uy = stoplines.point_back(chain, off)
        sign = -1.0 if lefthand else 1.0
        ksx, ksy = uy * sign, -ux * sign             # unit vector to the kerb side
        lat, acc = {kerb.getIndex(): 0.0}, kerb.getWidth() / 2   # lane index -> centre's offset towards the kerb
        for ln in lanes[1:]:
            lat[ln.getIndex()] = -(acc + ln.getWidth() / 2)
            acc += ln.getWidth()
        try:
            shape = edge.getToNode().getShape()
        except AttributeError:
            shape = []

        def side_mast(side, want):
            """A pole at the far side of the kerb side (side 1) or the other (-1: a one-way street's left, a
            median) with the arm over the lanes `want` ({lane id: offset}): (pole x, y, ground z, arm entry,
            {lane id: distance along the arm}) or a reason string."""
            edge_off = kerb.getWidth() / 2 if side > 0 else lat[inner.getIndex()] - inner.getWidth() / 2
            ex, ey = ksx * side, ksy * side
            lx, ly = x1 + ksx * edge_off, y1 + ksy * edge_off
            across = SM.ray_exit(lx, ly, ux, uy, shape) if len(shape) >= 3 else None
            if across is None or across < 3.0:
                across = SM.DEFAULT_ACROSS_M
            if across > SM.MAX_FAR_M:   # merged junctions, a plaza: the far side is not this approach's junction
                return "too_far"
            pole = SM.far_pole(lx, ly, ux, uy, ex, ey, across, free)
            if pole is None:
                return "no_free_spot"
            px, py, _along, o = pole
            s_pole = edge_off + o * side
            dist = {i: abs(s_pole - v) for i, v in want.items()}
            loc = carla.Location(x=px - offset[0], y=-(py - offset[1]))
            wp = cmap.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Any)
            return px, py, (wp.transform.location.z if wp is not None else 0.0), (-ex, -ey), dist

        want = {i: lat[ln.getIndex()] for i, ln in lane_of.items()}
        m = side_mast(1, want)
        if isinstance(m, str):
            note(m, []).extend(hs)
            continue
        # a head whose own stop line lies far back (before a crosswalk well ahead of the junction): its far side is
        # not this pole (MUTCD: at most 180 ft past the stop line); it stays at its kerb
        cx, cy, _ = to_carla(m[0], m[1], 0.0)
        far = SM.MAX_FAR_M + SM.FAR_PAST_M + SM.FAR_STEPS[-1]
        keep = []
        for h in hs:
            loc, yaw = plan["heads"][h][2], math.radians(plan["heads"][h][3])
            if (cx - loc.x) * math.cos(yaw) + (cy - loc.y) * math.sin(yaw) > far:
                note("too_far", []).append(h)
            else:
                keep.append(h)
        if not keep:
            continue
        hs = keep
        want = {i: v for i, v in want.items() if any(i in plan["head_lanes"][h] for h in hs)}
        if kind == "arm":
            px, py, gz, (ax, ay), dist = m
            dists = [sum(dist[i] for i in plan["head_lanes"][h]) / len(plan["head_lanes"][h]) for h in hs]
            arm = SM.pick_arm(max(dists) + SM.JP_HEAD_W / 2 + SM.END_KEEP_M, masts)
            for h, (d, row) in zip(hs, SM.jp_heads(dists, arm[0])):
                out["heads"][h] = [to_carla(px + ax * d, py + ay * d, gz + arm[2] - row * SM.JP_ROW_DZ)]
            out["masts"].append((arm[1], to_carla(px, py, gz), math.degrees(math.atan2(-ay, ax)), list(hs)))
            continue
        # the US: a head over each lane the arm reaches; a one-way street's other lanes from a pole on its left
        hx, hy, hz = hang
        placed = {}                     # lane id -> head origin
        for k, mast in enumerate((m, None)):
            todo = {i: v for i, v in want.items() if i not in placed}
            if not todo:
                break
            if mast is None:
                mast = side_mast(-1, todo)
                if isinstance(mast, str):
                    break
            px, py, gz, (ax, ay), dist = mast
            far = max(dist[i] for i in todo)
            arm = SM.pick_arm(far + 0.21 + SM.END_KEEP_M, masts)
            ids = sorted(todo, key=lambda i: dist[i])
            reach = {ids[j]: d for j, d in SM.us_heads([dist[i] for i in ids], arm[0])}
            if not reach:
                continue
            hs_here = []
            for h in hs:
                yaw = math.radians((plan["heads"][h][3] + 90.0) % 360.0)
                c, sn = math.cos(yaw), math.sin(yaw)
                for i in plan["head_lanes"][h]:
                    if i in reach:
                        tx, ty, tz = to_carla(px + ax * reach[i], py + ay * reach[i], gz + arm[2] - 0.06)
                        placed[i] = (tx - (hx * c - hy * sn), ty - (hx * sn + hy * c), tz - hz)
                        hs_here.append(h)
            out["masts"].append((arm[1], to_carla(px, py, gz), math.degrees(math.atan2(-ay, ax)),
                                 sorted(set(hs_here))))
        for h in hs:
            spots = [placed[i] for i in plan["head_lanes"][h] if i in placed]
            if spots:
                out["heads"][h] = spots
            else:
                note("out_of_reach", []).append(h)
    return out


def plan_ped_heads(cmap, net, offset, crossings, heads=(), on_cycle=None):
    """pedsignals.crossing_heads on this map: [(carla.Location of the pole's foot, travel yaw, [(tls, link index)])],
    the lane lookups at the road's own height (geo.nearest_waypoint); a head that would share a vehicle head's spot
    (heads: plan_heads' "heads") steps 0.7 m aside."""
    from . import pedsignals
    from .geo import nearest_waypoint
    paved = carriageway_types()

    def height(x, y):
        wp = nearest_waypoint(cmap, x, y, lane_type=carla.LaneType.Any, carla=carla)
        return wp.transform.location.z if wp is not None else 0.0

    def on_road(x, y):          # no pole on a lane, a parking lane or a shoulder
        return cmap.get_waypoint(carla.Location(x=x, y=y, z=height(x, y)), project_to_road=False,
                                 lane_type=paved) is not None
    out = []
    for x, y, yaw, ctl in pedsignals.crossing_heads(crossings, pedsignals.net_links(net, offset), on_road,
                                                    on_cycle=on_cycle):
        loc = carla.Location(x=x, y=y, z=height(x, y))
        for _tls, _idxs, hl, _yaw in heads:      # not in a vehicle head's pole
            if math.hypot(hl.x - loc.x, hl.y - loc.y) < 0.6:
                r = math.radians(yaw)
                loc = carla.Location(x=loc.x - math.sin(r) * 0.7, y=loc.y + math.cos(r) * 0.7, z=loc.z)
                break
        out.append((loc, yaw, ctl))
    return out


def sumo_controlled(net):
    """plan_heads' controlled and programmes from a sumolib net (offline: the net's own programmes)."""
    controlled, programmes = {}, {}
    for tls in net.getTrafficLights():
        links = {}
        for in_lane, out_lane, idx in tls.getConnections():
            links.setdefault(idx, []).append((in_lane.getID(), out_lane.getID()))
        n = max(links) + 1 if links else 0
        controlled[tls.getID()] = [links.get(i, []) for i in range(n)]
        progs = tls.getPrograms()
        if progs:
            prog = progs[sorted(progs)[0]]
            programmes[tls.getID()] = [ph.state for ph in prog.getPhases()]
    return controlled, programmes


class Signals:
    def __init__(self, world, net, offset, radius=120.0, every=5, step=0.02, debug=None, style="head",
                 lefthand=False, log=print, surface=None, region=None, stop_offsets=None, crossings=None,
                 on_cycle=None):
        """net: the sumolib net SUMO runs (map.net.xml); offset: the bridge's SUMO->CARLA shift; debug: where to
        draw (the runner passes the side connection's, see side.py), else world.debug; style: "head" or
        "marker" (or "none": no drawing, next_light only); lefthand: the kerb is on the left of the lanes; surface:
        placement.GroundSurface of the scenery's ground tiles (the poles stand on them); region: "NL", "UK", "JP"
        (streetlook.region) for the region's heads on a CARLA 1.0 server with the street content, None: CARLA's;
        stop_offsets: {lane id: m} the net's stop lines before the lanes' ends (stoplines.read_offsets of the net
        SUMO runs): the heads stand there and next_light() measures to them; crossings: the map's crosswalk polygons
        in CARLA coordinates (stoplines.crossings, y flipped): the signalised ones get pedestrian heads at both ends
        (style "head"); on_cycle(x, y): a cycle path the OpenDRIVE lacks is there (signkerb.cycle_lookup): no
        head stands on one."""
        self.debug = world.debug if debug is None else debug
        cmap = world.get_map()
        self.surface = surface
        from .placement import paved
        surfaced = paved(carla)
        self._on_road_any = lambda loc: cmap.get_waypoint(loc, project_to_road=False,
                                                          lane_type=surfaced) is not None
        self.radius, self.every = radius, every
        self.life = every * step * 1.6
        # "none": nothing drawn or spawned, the level's own traffic-light actors show SUMO's states (a CARLA town,
        # towns.py); the heads are still placed (the dashboard's live map shows them)
        self.style = style if style in ("head", "marker", "none") else "head"
        self.region = region
        self.styles = []        # per head its regional_style once spawned, else None (CARLA's head)
        self.stop_offsets = dict(stop_offsets or {})
        self.actors = []
        controlled, programmes = {}, {}
        for tls in traci.trafficlight.getIDList():
            controlled[tls] = [[(i, o) for i, o, _via in links]
                               for links in traci.trafficlight.getControlledLinks(tls)]
            try:
                programmes[tls] = [p.state for p in traci.trafficlight.getAllProgramLogics(tls)[0].phases]
            except (traci.TraCIException, IndexError):
                pass
        self.on_cycle = on_cycle
        plan = plan_heads(cmap, net, offset, controlled, programmes, self.stop_offsets, lefthand, self.style,
                          on_cycle=on_cycle)
        self.heads = plan["heads"]              # (tls_id, [link indices], Location at the stop line, travel yaw)
        self.head_links = plan["head_links"]    # per head every (tls_id, [link indices]) it shows
        self.head_modes = plan["head_modes"]    # per head "car", "bike" (its lanes are cyclists' only) or "bus"
        # SUMO lane id -> [(tls_id, [link indices], stop line's position, {edges the links lead to})]
        self.lanes = plan["lanes"]
        # far-side heads (Japan's arms, the US's mast arms): {"masts", "heads"} of plan_mounts, the others at the kerb
        self.mounts, self.origins = {"masts": [], "heads": {}}, [None] * len(self.heads)
        top = regional_style(region, "car") if (self.style == "head" and region) else None
        if top is not None and top["mount"] != "kerb":
            try:
                self.mounts = plan_mounts(cmap, net, offset, plan, top["mount"], top["masts"], self.stop_offsets,
                                          lefthand, on_cycle, top["hang"])
                log(f"traffic lights: {len(self.mounts['heads'])} of {len(self.heads)} heads on "
                    f"{len(self.mounts['masts'])} far-side {'arms' if top['mount'] == 'arm' else 'mast arms'}")
            except Exception as e:  # noqa: BLE001 - kerb heads as before
                log(f"traffic lights: far-side heads not placed ({e}); kerb heads")
        self._mast_of = {h: k for k, m in enumerate(self.mounts["masts"]) for h in m[3]}
        road = None
        self.ped_heads = []     # (carla Location of the pole's foot, travel yaw, [(tls, link index)]) per pedestrian head
        if self.style == "head" and crossings:
            self.ped_heads = self._place_ped_heads(cmap, net, offset, crossings, road)
        self.ped_styles = [None] * len(self.ped_heads)
        self.meshes = self.style == "head" and self._spawn_heads(world, log)
        if self.ped_heads:      # independent of the vehicle heads (CARLA 1.0 has no stock pole: those may be drawn)
            n = self._spawn_ped_heads(world, log) if self.style == "head" else 0
            log(f"traffic lights: {len(self.ped_heads)} pedestrian heads at the signalised crossings "
                f"({n} as meshes, the rest drawn)")
        self.hidden = self._hide_level_lights(world, log) if self.style == "head" else 0
        self._tick = 0
        # what the pedestrian heads show: pedsignals.aspect, the crowd's own rule (run.py sets the trial's timing)
        from .scramble import DEFAULTS as _crossing
        self.ped_timing = {k: float(_crossing[k]) for k in ("lead_s", "walk_s", "flash_s", "clear_s", "cycle_s")}
        self._logic = None

    def _spawn_heads(self, world, log):
        """Pole and backboard meshes at every head (static, spawned once). False when the server lacks them."""
        try:
            bp = world.get_blueprint_library().find("static.prop.mesh")
        except (RuntimeError, IndexError):
            return False
        self.styles = [None] * len(self.heads)
        self._have, self._missing = set(), set()       # head meshes this server has spawned / lacks
        regional = self.region is not None
        self._masts_up, self._mast_missing = set(), False
        if not hasattr(self, "mounts"):         # (a Signals made without __init__: tests)
            self.mounts, self._mast_of = {"masts": [], "heads": {}}, {}
        self.origins = [None] * len(self.heads)
        for h, (tls, idxs, loc, yaw) in enumerate(self.heads):
            st = regional_style(self.region, self.head_modes[h]) if regional else None
            if st is not None:
                if st["mount"] != "kerb" and h in self.mounts["heads"] and not self._mast_missing:
                    if self._spawn_mounted(world, bp, h, yaw, st, log):
                        continue
                if st["mount"] != "kerb":       # at the kerb after all: a standing head (a hung one's alt)
                    st = st["alt"] if st["hang"][2] > 0 and st.get("alt") else dict(st, mount="kerb")
                ok = self._spawn_chain(world, bp, h, loc, yaw, st, self.styles, log)
                if ok:
                    continue
                if ok is None and not self._have:     # the server lacks the content: CARLA's heads from here on
                    log(f"traffic lights: no {self.region} signal meshes on this server; CARLA's heads")
                    regional = False
            p = head_points(loc.x, loc.y, loc.z, yaw, self._ground(loc))
            for mesh, scale, at in ((POLE_MESH, p["pole_scale"], p["pole"]), (HEAD_MESH, HEAD_SCALE, p["head"])):
                bp.set_attribute("mesh_path", mesh)
                bp.set_attribute("scale", str(scale))
                a = world.try_spawn_actor(bp, carla.Transform(carla.Location(*at), carla.Rotation(yaw=p["yaw"])))
                if a is None:
                    if not self.actors:
                        log(f"traffic lights: no {mesh.rsplit('.', 1)[-1]} on this server; heads are drawn")
                        return False
                    continue
                self.actors.append(a)
        if self.mounts["heads"]:
            log(f"traffic lights: {sum(o is not None for o in self.origins)} heads hang on "
                f"{len(self._masts_up)} far-side arms")
        n = sum(st is not None for st in self.styles)
        if n:
            log(f"traffic lights: {n} of {len(self.heads)} heads are {self.region} ones "
                f"({sum(st is not None and st['mode'] == 'bike' for st in self.styles)} for cyclists, "
                f"{sum(st is not None and st['mode'] == 'bus' for st in self.styles)} bus bar signals)")
        return True

    def _spawn_mounted(self, world, bp, h, yaw, st, log):
        """Head h on its far-side arm (plan_mounts): its head(s), then the pole with the arm (once per approach). False
        when a mesh did not spawn (the server lacks the head or the arm: the head goes to the kerb)."""
        origins = self.mounts["heads"][h]
        myaw = (yaw + 90.0) % 360.0
        spawned = []

        def put(mesh, at, ry):
            bp.set_attribute("mesh_path", mesh)
            bp.set_attribute("scale", "1.0")
            return world.try_spawn_actor(bp, carla.Transform(carla.Location(*at), carla.Rotation(yaw=ry)))
        for o in origins:
            a = put(st["head"], o, myaw)
            if a is None:
                for b in spawned:
                    b.destroy()
                return False
            spawned.append(a)
        k = self._mast_of.get(h)
        if k is not None and k not in self._masts_up:
            path, foot, arm_yaw, _hs = self.mounts["masts"][k]
            a = put(path, foot, arm_yaw)
            if a is None:
                for b in spawned:
                    b.destroy()
                if not self._masts_up:
                    self._mast_missing = True
                    log(f"traffic lights: no {path.rsplit('.', 1)[-1]} on this server; heads at the kerb "
                        f"(re-import the street props)")
                return False
            self._masts_up.add(k)
            spawned.append(a)
        self.actors += spawned
        self.styles[h], self.origins[h] = st, list(origins)
        self._have.add(st["head"])
        return True

    def _spawn_chain(self, world, bp, h, loc, yaw, st, styles, log):
        """_spawn_regional with style st, else (a server whose content lacks that head) its alt, and so on: True,
        False (blocked here) or None (no such mesh on the server)."""
        chain = [st]
        while chain[-1].get("alt"):
            chain.append(chain[-1]["alt"])
        chain = [c for c in chain if c["head"] not in self._missing] or chain[-1:]
        ok = None
        for k, c in enumerate(chain):
            ok = self._spawn_regional(world, bp, h, loc, yaw, c, styles)
            if ok is None and k + 1 < len(chain):       # content older than this head: the one it replaces
                self._missing.add(c["head"])
                log(f"traffic lights: no {c['head'].rsplit('.', 1)[-1]} on this server; "
                    f"{chain[k + 1]['head'].rsplit('.', 1)[-1]} instead (re-import the street props)")
                continue
            break
        return ok

    def _spawn_regional(self, world, bp, h, loc, yaw, st, styles=None):
        """The region's pole and head at head h: True; False when one did not spawn here (blocked: CARLA's head);
        None when the server seems to lack the head mesh (it never spawned on this server). styles: where head h's
        style is recorded (self.styles; self.ped_styles for pedestrian heads)."""
        p = regional_points(loc.x, loc.y, loc.z, yaw, st, self._ground(loc))
        parts = [(st["head"], 1.0, p["head"], p["yaw"])]
        if st["pole"]:
            parts.insert(0, (st["pole"], 1.0, p["pole"], p["yaw"]))
        else:                   # CARLA's pole, the head on it
            c = head_points(loc.x, loc.y, loc.z, yaw, self._ground(loc))
            parts.insert(0, (POLE_MESH, c["pole_scale"], c["pole"], c["yaw"]))
        spawned = []
        for mesh, scale, at, myaw in parts:
            bp.set_attribute("mesh_path", mesh)
            bp.set_attribute("scale", str(scale))
            a = world.try_spawn_actor(bp, carla.Transform(carla.Location(*at), carla.Rotation(yaw=myaw)))
            if a is None:
                for b in spawned:
                    b.destroy()
                return False if st["head"] in getattr(self, "_have", ()) else None
            spawned.append(a)
        self.actors += spawned
        (self.styles if styles is None else styles)[h] = st
        getattr(self, "_have", set()).add(st["head"])
        return True

    def _place_ped_heads(self, cmap, net, offset, crossings, road=None):
        return plan_ped_heads(cmap, net, offset, crossings, self.heads, on_cycle=getattr(self, "on_cycle", None))

    def _spawn_ped_heads(self, world, log):
        """The region's (or the region-free) pedestrian head and pole at every pedestrian head: how many spawned;
        the others are drawn (draw())."""
        style = regional_style(self.region, "ped")
        if style is None:
            return 0
        try:
            bp = world.get_blueprint_library().find("static.prop.mesh")
        except (RuntimeError, IndexError):
            return 0
        n = buttons = 0
        btn = style.get("button")
        for k, (loc, yaw, _ctl) in enumerate(self.ped_heads):
            ok = self._spawn_chain(world, bp, k, loc, yaw, style, self.ped_styles, log)
            if ok is None and not any(self.ped_styles):
                log(f"traffic lights: no pedestrian head mesh ({style['head'].rsplit('.', 1)[-1]}) on this server; "
                    f"pedestrian heads are drawn")
                break
            n += bool(ok)
            if ok and btn:          # the push-button box on the pole, facing the footway the walkers come from
                g = self._ground(loc)
                at = (loc.x, loc.y, (loc.z if g is None else g) + BUTTON_Z)
                bp.set_attribute("mesh_path", btn["head"])
                bp.set_attribute("scale", "1.0")
                a = world.try_spawn_actor(bp, carla.Transform(carla.Location(*at), carla.Rotation(yaw=(yaw - 90.0) % 360.0)))
                if a is None and not buttons:
                    btn = None      # the server lacks it
                elif a is not None:
                    self.actors.append(a)
                    buttons += 1
        if buttons:
            log(f"traffic lights: {buttons} push-button boxes on the pedestrian heads' poles")
        return n

    def _hide_level_lights(self, world, log, radius=None):
        """Hide the meshes of the level's own CARLA traffic lights (a twin's, baked from its OpenDRIVE signals: the
        big generic heads on mast arms) within `radius` of our heads, which stand for the same signals: each
        junction then shows only the local heads. The traffic-light actors stay (their states, trigger volumes and
        stop waypoints, which CARLA's Traffic Manager and agents read); only their environment objects, the mesh
        components of each light (world.enable_environment_objects: hidden in game, no collision), go. Returns
        how many lights were hidden."""
        radius = LEVEL_LIGHT_M if radius is None else radius
        try:
            lights = list(world.get_actors().filter("traffic.traffic_light*"))
        except RuntimeError:
            return 0
        ours = [h[2] for h in self.heads] + [p[0] for p in self.ped_heads]
        near = [a.get_transform().location for a in lights
                if any(math.hypot(a.get_location().x - o.x, a.get_location().y - o.y) <= radius for o in ours)]
        if not near:
            return 0
        grid = {}
        for label in ("TrafficLight", "Poles"):
            lab = getattr(carla.CityObjectLabel, label, None)
            if lab is None:
                continue
            try:
                objs = world.get_environment_objects(lab)
            except RuntimeError:
                continue
            for e in objs:
                t = e.transform.location
                grid.setdefault((round(t.x), round(t.y)), []).append((t, e.id))
        ids = set()
        for loc in near:                # a light's environment objects carry the light actor's own transform
            for gx in (round(loc.x) - 1, round(loc.x), round(loc.x) + 1):
                for gy in (round(loc.y) - 1, round(loc.y), round(loc.y) + 1):
                    for t, i in grid.get((gx, gy), ()):
                        if abs(t.x - loc.x) < 0.3 and abs(t.y - loc.y) < 0.3 and abs(t.z - loc.z) < 1.0:
                            ids.add(i)
        if ids:
            world.enable_environment_objects(ids, False)
        log(f"traffic lights: the level's own lights near our heads hidden: {len(near)} of {len(lights)} light "
            f"actors ({len(ids)} mesh objects; the actors and their logic stay)")
        return len(near) if ids else 0

    def _ground(self, loc):
        """The ground tiles' top under a pole off the lanes (scenery.json's ground_planes), else None (the road's)."""
        if self.surface is None or self._on_road_any(loc):
            return None
        return self.surface.z(loc.x, loc.y)

    def destroy(self):
        for a in self.actors:
            try:
                a.destroy()
            except RuntimeError:
                pass
        self.actors = []

    def _state(self, states, links):
        """The state a head shows: the most permissive of its links' (green if any of its turns may go)."""
        out = "o"
        for tls, idxs in links:
            if tls not in states:
                states[tls] = traci.trafficlight.getRedYellowGreenState(tls)
            out = max([out] + [states[tls][i] for i in idxs if i < len(states[tls])], key=lambda s: RANK.get(s, 0))
        return out

    def start_log(self, path, clock):
        """Write every drawn head's state (sim time from clock(), head, its first light, lamp state) to a CSV, to
        check against SUMO's own record of its lights (tls_states.xml, signalplan.tls_states_additional)."""
        self._log = open(path, "w", buffering=1)
        self._log.write("time,head,links,state\n")
        self._clock = clock
        # the pedestrian heads beside it: walk, flash (the lit half of the flashing), flash-off, clear or dont
        self._plog = open(Path(path).with_name("ped_heads.csv"), "w", buffering=1)
        self._plog.write("time,head,links,aspect,lit\n")

    def stop_log(self):
        if getattr(self, "_log", None):
            self._log.close()
            self._log = None
        if getattr(self, "_plog", None):
            self._plog.close()
            self._plog = None

    def prefetch(self, centres):
        """The states of the lights whose heads are near the centres, read now (the pipelined bridge calls it at
        each SUMO step, where TraCI calls cost no wait); draw() then uses them."""
        if self.style == "none" or not centres:
            self.cached = {}
            return
        states = {}
        for (_tls, _idxs, loc, _yaw), links in zip(self.heads, self.head_links):
            if any(math.hypot(loc.x - c.x, loc.y - c.y) <= self.radius for c in centres):
                for tls, _ in links:
                    if tls not in states:
                        states[tls] = traci.trafficlight.getRedYellowGreenState(tls)
        self.cached = states

    def draw(self, centres):
        if self.style == "none":        # the level's own light actors show SUMO's states (heads kept: livemap)
            return
        self._tick += 1
        if self._tick % self.every or not centres:
            return
        cached = getattr(self, "cached", None)
        states = dict(cached) if cached is not None else {}
        log = getattr(self, "_log", None)
        now = self._clock() if log else None
        for h, ((_tls, _idxs, loc, yaw), links) in enumerate(zip(self.heads, self.head_links)):
            if not any(math.hypot(loc.x - c.x, loc.y - c.y) <= self.radius for c in centres):
                continue
            st = self._state(states, links)
            if log:
                log.write(f"{now:.2f},{h},{'|'.join(t + ':' + ' '.join(map(str, i)) for t, i in links)},{st}\n")
            if self.style == "marker":
                self.debug.draw_line(loc, loc + carla.Location(z=3.0), thickness=0.08,
                                     color=carla.Color(40, 40, 40), life_time=self.life)
                self._lit((loc.x, loc.y, loc.z + 3.3), yaw + 90.0, 0.35, None,    # world-sized, not a
                          COLOURS.get(st, COLOURS["o"]))                          # screen-sized point
                continue
            rst = self.styles[h] if h < len(self.styles) else None
            if rst is not None:     # the region's head: its own lens lit (on each head of a far-side mount)
                row = lamp_row(st)
                lens = lens_of(row, len(rst["lenses"]))
                if lens is not None:
                    rgb = signalfaces.BAR_RGB if rst["mode"] == "bus" else rst.get("rgb", {}).get(row, LAMP_RGB[row])
                    origins = self.origins[h] if h < len(self.origins) and self.origins[h] else None
                    myaw = (yaw + 90.0) % 360.0
                    for lamps in ([lens_points(o, myaw, rst) for o in origins] if origins else
                                  [regional_points(loc.x, loc.y, loc.z, yaw, rst)["lamps"]]):
                        self._lit(lamps[lens], myaw, rst["lens_d"], rst["faces"][lens],
                                  carla.Color(*look.debug_colour(rgb)))
                continue
            p = head_points(loc.x, loc.y, loc.z, yaw)
            if not self.meshes:     # no meshes on this server: a dark pole and housing, drawn
                self.debug.draw_line(loc, carla.Location(*p["head"]) - carla.Location(z=0.5), thickness=0.1,
                                     color=carla.Color(0, 0, 0), life_time=self.life)
                self.debug.draw_box(carla.BoundingBox(carla.Location(*p["lamps"][1]), carla.Vector3D(0.12, 0.12, 0.42)),
                                    carla.Rotation(yaw=p["yaw"]), thickness=0.12, color=carla.Color(0, 0, 0),
                                    life_time=self.life)
            row = lamp_row(st)
            if row is not None:
                self._lit(p["lamps"][row], p["yaw"], LAMP_SIZE, None, carla.Color(*look.debug_colour(LAMP_RGB[row])))
        if self.style == "head":
            self._draw_ped(centres, states)

    def ped_aspect(self, ctl, now, logic=None):
        """(aspect, lit row or None) of a pedestrian head over a crossing controlled by ctl: pedsignals.links_aspect
        (a declared programme's walk / walk-flash / walk-clear by name, else the crowd's own rule on the phases ahead
        and behind) -> the walking figure (row 2) on "walk", the walking figure flashing at 1 Hz on "flash" (lit in
        the first half of each second), the standing figure (row 0) on "clear" and "dont"."""
        from .pedsignals import head_row, links_aspect, sumo_logic
        if self._logic is None and logic is None:
            self._logic = sumo_logic()
        a, rem = links_aspect(ctl, logic or self._logic, self.ped_timing)
        self._ped_rem = rem
        return a, head_row(a, now)

    def _draw_ped(self, centres, states):
        """The pedestrian heads near the centres: what ped_aspect says (walk, flashing walk, don't walk), the rule by
        which the crowd's walkers cross (PedSignals). A head the server has no mesh for is drawn (a dark pole and
        housing)."""
        from .pedsignals import sumo_logic
        if self._logic is None:
            self._logic = sumo_logic()
        now = traci.simulation.getTime()
        seen = {}

        def logic(tls):       # once per light and draw
            if tls not in seen:
                seen[tls] = self._logic(tls)
            return seen[tls]
        plog = getattr(self, "_plog", None)
        for k, (loc, yaw, ctl) in enumerate(self.ped_heads):
            if not any(math.hypot(loc.x - c.x, loc.y - c.y) <= self.radius for c in centres):
                continue
            try:
                asp, row = self.ped_aspect(ctl, now, logic)
            except Exception:  # noqa: BLE001 - SUMO gone at the end of a trial
                continue
            if plog:
                plog.write(f"{now:.2f},{k},{'|'.join(f'{t}:{i}' for t, i in ctl[:4])},{asp},"
                           f"{'' if row is None else row}\n")
            st = self.ped_styles[k] if k < len(self.ped_styles) else None
            if st is not None and st.get("countdown"):      # the US: the flashing hand in the change interval
                row = 2 if asp == "walk" else (0 if asp != "flash" or (now % 1.0) < 0.5 else None)
            rgb = (st or {}).get("rgb", {}).get(row if row is not None else 2, LAMP_RGB[row if row is not None else 2])
            colour = carla.Color(*look.debug_colour(rgb))
            if st is None:
                st = DRAWN_PED
                p = regional_points(loc.x, loc.y, loc.z, yaw, st)
                self.debug.draw_line(loc, carla.Location(*p["head"]) - carla.Location(z=0.3), thickness=0.1,
                                     color=carla.Color(0, 0, 0), life_time=self.life)
                mid = [(a + b) / 2 for a, b in zip(p["lamps"][0], p["lamps"][1])]
                self.debug.draw_box(carla.BoundingBox(carla.Location(*mid), carla.Vector3D(0.1, 0.08, 0.24)),
                                    carla.Rotation(yaw=p["yaw"]), thickness=0.1, color=carla.Color(0, 0, 0),
                                    life_time=self.life)
            p = regional_points(loc.x, loc.y, loc.z, yaw, st)
            lens = lens_of(row, len(st["lenses"])) if row is not None else None    # None: the flashing's dark half
            if lens is not None:
                self._lit(p["lamps"][lens], p["yaw"], st["lens_d"], st["faces"][lens], colour)
            self._draw_ped_extra(st, p, asp, getattr(self, "_ped_rem", 0.0), ctl, logic)

    def _draw_ped_extra(self, st, p, asp, rem, ctl, logic):
        """A pedestrian head's time display: the US countdown (the seconds of the flashing hand, MUTCD 4I.06) or
        Japan's bars (blue-green beside the upper window counting down the walk, red beside the lower one counting
        down the wait: NPA 2024)."""
        t = self.ped_timing
        origin = p["head"]
        if st.get("countdown") and asp == "flash":
            cx, cy, cz, ch = st["countdown"]
            at = lens_points(origin, p["yaw"], {"lenses": [(cx, cy, cz)]})[0]
            secs = max(0.0, rem - t.get("clear_s", 0.0))
            col = carla.Color(*look.debug_colour(HAND_US))
            for a, b, w in signalfaces.countdown_lines(at, p["yaw"], ch, secs):
                self.debug.draw_line(carla.Location(*a), carla.Location(*b), thickness=w, color=col,
                                     life_time=self.life)
            return
        bars = st.get("bars")
        if not bars:
            return
        n = int(bars.get("n", 10))
        if asp == "walk":
            walk = max(1e-3, t.get("walk_s", 1.0))
            frac = (rem - t.get("flash_s", 0.0) - t.get("clear_s", 0.0)) / walk
            cols, rgb = bars["green"], st.get("rgb", {}).get(2, GO_JP)
        elif asp in ("dont", "clear"):
            from .pedsignals import links_wait
            left, total = links_wait(ctl, logic, t)
            frac = left / total if total > 0 else 0.0
            cols, rgb = bars["red"], LAMP_RGB[0]
        else:
            return
        lit = math.ceil(max(0.0, min(1.0, frac)) * n - 1e-9)
        col = carla.Color(*look.debug_colour(rgb))
        front = st["lenses"][0][1]
        for x, z0, z1 in cols:
            centre = lens_points(origin, p["yaw"], {"lenses": [(0.0, front, 0.0)]})[0]
            for a, b, w in signalfaces.bar_lines(centre, p["yaw"], x, z0, z1, n, lit):
                self.debug.draw_line(carla.Location(*a), carla.Location(*b), thickness=w, color=col,
                                     life_time=self.life)

    def _lit(self, centre, face_yaw, diameter, face, colour):
        """A lit lens at centre on a face turned to face_yaw: a round disc of thick lines, or its lit pictogram
        (signalfaces.lit_lines)."""
        for a, b, t in signalfaces.lit_lines(centre, face_yaw, diameter, face):
            self.debug.draw_line(carla.Location(*a), carla.Location(*b), thickness=t, color=colour,
                                 life_time=self.life)

    def next_light(self, sumo_vehicle_id):
        """(tls id, distance m, state char) of the light at the end of the vehicle's SUMO lane, or None.

        SUMO's getNextTLS() returns nothing for vehicles placed with moveToXY (the participants' twins), so
        this looks at the lane the twin is on: the light that ends it, if any.
        """
        try:
            lane = traci.vehicle.getLaneID(sumo_vehicle_id)
            hits = self.lanes.get(lane)
            if not hits:
                return None
            dist = max(0.0, hits[0][2] - traci.vehicle.getLanePosition(sumo_vehicle_id))
            if len(hits) > 1:       # a light per turn: the one towards the twin's next edge, if its route says
                route, ri = traci.vehicle.getRoute(sumo_vehicle_id), traci.vehicle.getRouteIndex(sumo_vehicle_id)
                nxt = route[ri + 1] if 0 <= ri < len(route) - 1 else None
                hits = [h for h in hits if nxt in h[3]] or hits
            best = None
            for tls, idxs, _length, _to in hits:    # else the most restrictive of them (stop if any turn is red)
                state = traci.trafficlight.getRedYellowGreenState(tls)
                st = max((state[i] for i in idxs if i < len(state)), key=lambda c: RANK.get(c, 0), default="o")
                if best is None or RANK.get(st, 0) < RANK.get(best[1], 0):
                    best = (tls, st)
        except traci.TraCIException:
            return None
        return best[0], dist, best[1]
