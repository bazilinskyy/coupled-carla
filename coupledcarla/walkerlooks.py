"""Who the pedestrians are: walkers that look like the people on the street of the map's place.

Every walker coupled-carla spawns on its own (the CROWD crowd, the crowd window's walkers, the living city's groups,
children, wheelchair users, bus passengers and door walkers, the old beside-the-road crowd, CARLA-town AI walkers,
scripted walkers given a blueprint pattern) gets its blueprint from here instead of a uniform pick from CARLA's
library:

  1. the place     the nearest place in data/walker_demographics.yaml whose radius holds the map's centre (Tokyo,
                   Eindhoven, Amsterdam, Salamanca, Zurich, Helsinki, New York, Lyon, Kigali, Chernihiv, ...), else
                   the map's country (crowdpeds.locate: the experiment's city.country, CROWD's localities, OSM) from
                   "countries", else its region; a CARLA town or an unknown place uses the world mix ("generic")
  2. the mix       the residents' mix (census or registry counts by nationality / origin / race and ethnicity,
                   turned into broad appearance groups) and the visitors' mix (tourism statistics by origin), weighted
                   by the share of visitors on the street (visitor nights per year / 365 against the population, times
                   the place's hotspot factor); every number with its source and year in the YAML
  3. the walkers   data/walker_looks.csv tags every walker blueprint of CARLA 0.9.16 and 1.0 (and imported ones) with
                   a broad appearance group, the groups it can also pass for, a coarse skin tone, age group,
                   presentation and clothing: appearance only, from CARLA's own catalogue stills
  4. the sampling  each walking unit (a single walker, or a group: livingcity.dress_groups) is a resident or a visitor
                   (the visitor share), its leader's group is drawn from that component's mix, and its members share
                   the leader's group (family_same_group, default 0.9) or draw again from the same component; a
                   child is a child walker of that group (none: the member walks as an adult of the group), a
                   wheelchair user one that can use a wheelchair (none: the walker walks)

Groups: east_asian (East and Southeast Asian), south_asian, black, white, mena (Middle Eastern / North African),
latin_american, mixed_unclear. Appearance is not nationality, and the numbers are approximate: the goal is a crowd
that looks plausible for the place (README "Who the pedestrians are").

traffic.walkers.looks: {enabled: true, place: auto | <place key> | <ISO3> | generic | uniform,
                        mix: null | {group: share}, family_same_group: 0.9, also_weight: 0.25, seed: null,
                        outfit_share_max: 0.12, colour_share_max: 0.2}

Colours (2026-12-23): no striking colour (COLOUR_FAMILY: red with maroon, orange, yellow) takes more than
colour_share_max of the crowd's adults, and the outfits' warmth follows the season of simulation.time (trial_season):
in delft_canal and twin_tue_campus two in five walkers wore red, in June, some in puffer jackets.

Outfits (round 77): data/walker_looks.csv's `outfit` key groups blueprints that read as one outfit from the street
(CARLA 1.0's 0036/0037/0038 are one man in one checked shirt with braces). Within a group and presentation every
outfit weighs the same (its blueprints share that weight), and no adult outfit takes more than outfit_share_max of a
trial's crowd (every spawner shares the count), or its share of the place's mix where the group has too few outfits
for that (Looks.needs), never over OUTFIT_SHARE_CEILING: an over-full outfit gives way to another outfit of the same
group and presentation (or one that also passes for the group), then, keeping the presentation, to another group's
walker by the place's mix, then to any presentation. Twin Shibuya's crowd was 45-54 % one man (2026-12-13: 94 % East
Asian on stock CARLA 1.0's 5 East Asian outfits, the men's side all AsiaM02's checked shirt and braces); now no outfit
is over 23 % there and the mix stays (with the held imported walkers 0100-0104: 9 East Asian outfits, 12-16 %).
null: no cap.

Held walkers: data/walker_holds.json lists walker blueprints that must not be spawned for now (the 12 imported
Rocketbox walkers 0100-0111 rendered dark hair-card blobs on the pkg45 content, 2026-11-28; the fix needs the content
re-imported on the server). traffic.walkers.hold: auto (default: hold those of the file) | none (spawn every walker,
for a server whose content is fixed) | [ids or id suffixes] (hold these instead). With auto, a server that tells by a
marker prop that its content is fixed (liveries.see; "walkers" in data/vehicle_liveries.json's clean_in) has them walk
again, and CARLA 0.9, which numbers the same people differently, has a list of its own ("held_0.9"). Every spawn path takes its walkers
through allowed(), with looks on or off. Next to each other, crowds avoid the same blueprint (choose(avoid=...)).
"""
import csv
import math
import random
import zlib
from functools import lru_cache
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"
GROUPS = ("east_asian", "south_asian", "black", "white", "mena", "latin_american", "mixed_unclear")
OUTFIT_SHARE_MAX = 0.12       # an adult outfit's largest share of a crowd: ~3x the fair share of CARLA 1.0's 25 outfits
COLOUR_SHARE_MAX = 0.2        # a striking colour's largest share of a crowd (COLOUR_FAMILY; quiet ones repeat)
COLOUR_FAMILY = {"red": "red", "maroon": "red", "orange": "orange", "yellow": "yellow"}
OUTFIT_SHARE_CEILING = 0.25   # ... raised to its share of the place's mix where the group has few outfits, up to this
DEFAULTS = {"enabled": True, "place": "auto", "mix": None, "family_same_group": 0.9, "also_weight": 0.25,
            "seed": None, "outfit_share_max": OUTFIT_SHARE_MAX, "colour_share_max": COLOUR_SHARE_MAX}
MAX_VISITOR_SHARE = 0.6
UNKNOWN_WEIGHT = 0.5          # a walker blueprint the catalogue does not know: mixed_unclear, at this weight


def _log(msg):
    print(f"[walkers] {msg}", flush=True)


# --- data --------------------------------------------------------------------------------------------------------

@lru_cache(maxsize=None)
def catalogue():
    """[row dict] of data/walker_looks.csv (lines starting with # are comments)."""
    with open(DATA / "walker_looks.csv", newline="", encoding="utf-8") as f:
        lines = [ln for ln in f if ln.strip() and not ln.lstrip().startswith("#")]
    rows = []
    for r in csv.DictReader(lines):
        r["also_reads_as"] = tuple(g for g in (r.get("also_reads_as") or "").split(";") if g)
        r["skin_tone"] = int(r["skin_tone"]) if r.get("skin_tone") else None
        r["crowd_weight"] = float(r.get("crowd_weight") or 1.0)
        rows.append(r)
    return rows


@lru_cache(maxsize=None)
def demographics():
    import yaml
    return yaml.safe_load((DATA / "walker_demographics.yaml").read_text(encoding="utf-8"))


def normalise(mix):
    """{group: share} summing to 1 over GROUPS (unknown keys are an error, negatives 0)."""
    bad = [g for g in mix if g not in GROUPS]
    if bad:
        raise ValueError(f"unknown appearance group(s) {bad}; groups are {GROUPS}")
    tot = sum(max(0.0, float(v)) for v in mix.values())
    if tot <= 0:
        raise ValueError("an appearance mix needs a positive share")
    return {g: max(0.0, float(mix.get(g, 0.0))) / tot for g in GROUPS}


def region_of(iso3, data=None):
    data = data or demographics()
    for name, reg in data["regions"].items():
        if iso3 in reg.get("countries", ()):
            return name
    return None


def resolve(origin, data=None):
    """The appearance mix of an origin: a group name, a named mix, an ISO3 country, a region, an alias of one, or
    other_rest (the world mix)."""
    data = data or demographics()
    origin = data.get("aliases", {}).get(origin, origin)
    if origin in GROUPS:
        return {g: 1.0 if g == origin else 0.0 for g in GROUPS}
    if origin in ("other_rest", "generic"):
        return normalise(data["generic"]["mix"])
    for section in ("mixes", "countries", "regions"):
        if origin in data.get(section, {}):
            return normalise(data[section][origin]["mix"])
    if isinstance(origin, str) and len(origin) == 3 and origin.isupper():
        reg = region_of(origin, data)
        if reg:
            return normalise(data["regions"][reg]["mix"])
    raise KeyError(f"walker_demographics.yaml: no mix for origin {origin!r}")


def blend(weighted):
    """{group: share} of [(weight, mix)]."""
    out = {g: 0.0 for g in GROUPS}
    tot = sum(w for w, _ in weighted)
    for w, m in weighted:
        for g in GROUPS:
            out[g] += w * m.get(g, 0.0) / (tot or 1.0)
    return out


def part_mix(part, data=None):
    """A residents or visitors entry's mix: from 'shares' ({group: share}) or 'counts'/'origins' ({origin: n})."""
    data = data or demographics()
    if part.get("shares"):
        return normalise(part["shares"])
    counts = part.get("counts") or part.get("origins") or {}
    return blend([(float(n), resolve(o, data)) for o, n in counts.items() if float(n) > 0])


def visitor_share(vis):
    """The share of the people on the place's street who are foreign visitors (see the YAML's header)."""
    if not vis:
        return 0.0
    if vis.get("visitor_share") is not None:
        return min(MAX_VISITOR_SHARE, max(0.0, float(vis["visitor_share"])))
    nights = vis.get("foreign_nights_per_year")
    if nights is None:
        nights = float(vis.get("foreign_visitors_per_year", 0)) * float(vis.get("nights", 1))
    present = float(nights) / 365.0
    pop = float(vis.get("population") or 0)
    if present <= 0 or pop <= 0:
        return 0.0
    return min(MAX_VISITOR_SHARE, present / (pop + present) * float(vis.get("hotspot_factor", 1.0)))


def street(key, data=None):
    """{key, name, residents, visitors, visitor_share, mix, sources} for a place key, 'country:ISO3', 'region:name',
    'generic' or 'uniform' (mix None: every blueprint equally likely, as before)."""
    data = data or demographics()
    if key == "uniform":
        return {"key": key, "name": "uniform (every walker blueprint equally likely)", "residents": None,
                "visitors": None, "visitor_share": 0.0, "mix": None, "sources": []}
    if key == "generic":
        g = data["generic"]
        m = normalise(g["mix"])
        return {"key": key, "name": g["name"], "residents": m, "visitors": None, "visitor_share": 0.0, "mix": m,
                "sources": [g.get("source", "")]}
    if key.startswith("country:") or key.startswith("region:"):
        kind, code = key.split(":", 1)
        sect = data["countries" if kind == "country" else "regions"].get(code)
        if sect is None and kind == "country":
            reg = region_of(code, data)
            if reg is None:
                return street("generic", data)
            sect, key = data["regions"][reg], f"region:{reg}"
        m = normalise(sect["mix"])
        src = sect.get("source") or data.get("region_note", "")
        return {"key": key, "name": key, "residents": m, "visitors": None, "visitor_share": 0.0, "mix": m,
                "sources": [src]}
    p = data["places"][key]
    res = part_mix(p["residents"], data)
    vis = part_mix(p["visitors"], data) if p.get("visitors") and (p["visitors"].get("origins") or
                                                                   p["visitors"].get("shares")) else None
    v = visitor_share(p.get("visitors")) if vis else 0.0
    mix = blend([(1.0 - v, res)] + ([(v, vis)] if vis else []))
    sources = [s for part in ("residents", "visitors") for s in (p.get(part) or {}).get("sources", [])]
    return {"key": key, "name": p.get("name", key), "residents": res, "visitors": vis, "visitor_share": v,
            "mix": mix, "sources": sources}


def _km(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(math.radians(lon2 - lon1) / 2) ** 2
    return 12742.0 * math.asin(min(1.0, math.sqrt(a)))


def place_at(lat, lon, iso3=None, data=None):
    """(key, how) of the place for a map centred at (lat, lon) in country iso3 (or None)."""
    data = data or demographics()
    best, bd = None, None
    for key, p in data["places"].items():
        m = p["match"]
        d = _km(lat, lon, m["lat"], m["lon"])
        if d <= m["km"] and (bd is None or d < bd):
            best, bd = key, d
    if best:
        return best, f"place {data['places'][best].get('name', best)} ({bd:.0f} km)"
    if iso3 and iso3 in data["countries"]:
        return f"country:{iso3}", f"country {iso3}"
    if iso3 and region_of(iso3, data):
        return f"region:{region_of(iso3, data)}", f"region of {iso3}"
    return "generic", "no known place or country: the world mix"


def settings(tc):
    w = ((tc or {}).get("traffic") or {}).get("walkers") or {}
    got = w.get("looks")
    if got is False:
        got = {"enabled": False}
    return {**DEFAULTS, **(got or {})}


def street_for(tc, mdir=None, log=_log):
    """The street mix for a trial: traffic.walkers.looks.place/mix, else located from the map (see place_at)."""
    cfg = settings(tc)
    data = demographics()
    if cfg.get("mix"):
        m = normalise(cfg["mix"])
        return {"key": "config", "name": "traffic.walkers.looks.mix", "residents": m, "visitors": None,
                "visitor_share": 0.0, "mix": m, "sources": ["experiment config"], "how": "experiment config"}
    want = cfg.get("place", "auto")
    if want and want != "auto":
        key = want if (want in data["places"] or want in ("generic", "uniform") or ":" in want) else \
            (f"country:{want.upper()}" if len(want) == 3 else want)
        s = street(key, data)
        s["how"] = "traffic.walkers.looks.place"
        return s
    m = (tc or {}).get("map") or {}
    if m.get("carla_town"):
        s = street("generic", data)
        s["how"] = "a CARLA town (no real place): the world mix"
        return s
    bbox = m.get("bbox")
    if not bbox and mdir is not None and (Path(mdir) / "meta.json").exists():
        import json
        bbox = json.loads((Path(mdir) / "meta.json").read_text()).get("bbox")
    if not bbox:
        s = street("generic", data)
        s["how"] = "no map box: the world mix"
        return s
    lat, lon = (bbox[0] + bbox[2]) / 2, (bbox[1] + bbox[3]) / 2
    iso3 = None
    try:
        from . import crowdpeds
        cache = Path(mdir) / "real" / "crowdpeds_country.json" if mdir is not None else None
        iso3 = crowdpeds.locate(tc, bbox, cache)[0]
    except Exception:  # noqa: BLE001 - no country: places by position only, else the world mix
        iso3 = None
    key, how = place_at(lat, lon, iso3, data)
    s = street(key, data)
    s["how"], s["iso3"] = how, iso3
    return s


# --- the walkers -------------------------------------------------------------------------------------------------

def _attr(bp, name):
    try:
        if bp.has_attribute(name):
            a = bp.get_attribute(name)
            return a.as_str() if hasattr(a, "as_str") else str(a)
    except (RuntimeError, AttributeError):
        pass
    return ""


HOLDS = DATA / "walker_holds.json"
AUTO = "auto"
_hold = None          # blueprint ids held this trial (None: from the file, set by setup())


@lru_cache(maxsize=None)
def _holds(path):
    import json
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def holds_from_file():
    """{blueprint id: why} of data/walker_holds.json for the server liveries.see saw last (none: CARLA 1.0 as Epic's
    content ships it), less the walkers whose clothes its content has without the marks ({} without the file)."""
    from . import liveries
    if liveries.old_numbers():
        return dict(_holds(HOLDS).get("held_0.9") or {})
    free = liveries.freed("walkers")
    return {k: v for k, v in (_holds(HOLDS).get("held") or {}).items() if k not in free}


def held_ids(tc=None):
    """The walker blueprint ids (or id suffixes such as "0101") held by traffic.walkers.hold (see the module doc)."""
    w = ((tc or {}).get("traffic") or {}).get("walkers") or {}
    want = w.get("hold", "auto")
    if want in (None, False, "none", "off", []):
        return set()
    if isinstance(want, (list, tuple, set)):
        return {str(x) for x in want}
    return set(holds_from_file())


def is_held(bp_id, held=None):
    held = _hold if held is None else held
    if held is None or held == AUTO:          # asked anew: the server may have told its content since setup()
        held = holds_from_file()
    bid = str(bp_id)
    return bid in held or bid.rsplit(".", 1)[-1] in held


def is_imported(bp_id):
    """True for a walker coupled-carla imported itself (walker_looks.csv carla "cc": 0100-0111), not CARLA's stock."""
    bid = str(bp_id)
    return any(r["carla"] == "cc" and (r["blueprint"] == bid or r["blueprint"].rsplit(".", 1)[-1] == bid)
               for r in catalogue())


def allowed(bps, held=None):
    """The walker blueprints of bps that are not held (see the module doc); all of them when every one is held."""
    bps = list(bps)
    ok = [b for b in bps if not is_held(getattr(b, "id", b), held)]
    return ok or bps


def library_walkers(lib, held=None):
    """[{id, age, gender, wheelchair}] of the walker blueprints a server offers (held ones left out)."""
    out = []
    for bp in allowed(sorted(lib.filter("walker.pedestrian.*"), key=lambda b: b.id), held):
        out.append({"id": bp.id, "age": _attr(bp, "age").lower(), "gender": _attr(bp, "gender").lower(),
                    "wheelchair": _attr(bp, "can_use_wheelchair").lower() == "true"})
    return out


def entries_for(walkers, rows=None):
    """The catalogue entries of the walkers a server offers: the CARLA version whose rows agree best with the
    blueprints' ids and age attributes (0.9.16 and 1.0 number the same people differently), plus imported
    walkers (rows of any other version), plus untagged walkers as mixed_unclear. Returns (entries, version,
    untagged ids)."""
    rows = catalogue() if rows is None else rows
    by_ver = {}
    for r in rows:
        by_ver.setdefault(r["carla"], {})[r["blueprint"]] = r
    have = {w["id"]: w for w in walkers}

    def score(ver):
        s = 0
        for bid, r in by_ver[ver].items():
            w = have.get(bid)
            if w is None:
                s -= 1
            elif not w["age"] or not r["carla_age"] or w["age"] == r["carla_age"]:
                s += 1
            else:
                s -= 2
        return s
    stock = [v for v in by_ver if v in ("0.9.16", "1.0")]
    version = max(stock, key=score) if stock else None
    out, untagged = [], []
    for w in walkers:
        r = (by_ver.get(version) or {}).get(w["id"])
        if r is None:      # an imported walker: a row of another (non-stock) version
            r = next((by_ver[v][w["id"]] for v in by_ver if v not in stock and w["id"] in by_ver[v]), None)
        if r is None:
            untagged.append(w["id"])
            r = {"blueprint": w["id"], "group": "mixed_unclear", "also_reads_as": (), "crowd_weight": UNKNOWN_WEIGHT,
                 "age_group": "child" if w["age"] == "child" else "adult", "presentation": w["gender"],
                 "clothing": "", "special": "", "skin_tone": None, "colour": "", "warmth": "", "outfit": ""}
        child = (w["age"] == "child") if w["age"] else r.get("age_group") == "child"
        wheel = w["wheelchair"] if w["age"] else str(r.get("wheelchair", "")).lower() == "true"
        out.append({"id": w["id"], "group": r["group"], "also": tuple(r.get("also_reads_as") or ()),
                    "weight": float(r.get("crowd_weight", 1.0)), "child": child, "wheelchair": wheel,
                    "presentation": r.get("presentation") or w["gender"], "clothing": r.get("clothing", ""),
                    "special": r.get("special", ""), "mesh": r.get("mesh") or w["id"],
                    "colour": r.get("colour") or "", "warmth": r.get("warmth") or "",
                    "outfit": r.get("outfit") or w["id"]})
    return out, version, untagged


# --- one view's people: varied, as a street is (round 76) -------------------------------------------------------

# A frame of a street rarely shows the same outfit twice; CARLA 1.0 has 37 stock walkers, and a place's main group
# 9 of them at most (white: 5 women's and 4 men's outfits on 4 bodies). Round 73's realism renders drew each walker on
# its own from the place's mix, so a view of 15 walkers in Eindhoven repeated outfits, and three of the four white
# men's outfits are red or maroon, as is the omafiets rider (walker 0048's outfit): "the same red jacket" (crowd76).
MESH_REPEAT = 0.35       # a body already in the view (another outfit of the same person): its weight times this
COLOUR_REPEAT = 0.35     # per walker of the view in the same dominant colour
PRESENTATION_LEAN = 0.7  # per walker the view has more of this presentation than of the other
CLOSE_REPEAT_M = 15.0    # an outfit twice in a view this close: another group's walker stands in (_stand_in) ...
STAND_IN_MAX = 0.2       # ... for at most this share of the view's walkers (the place's mix still shows)
SEASON_WEIGHTS = {       # outfit warmth by the season of the view (an assumption: few wear shorts in a Dutch December)
    "winter": {"light": 0.25, "mid": 1.0, "warm": 1.5},
    "summer": {"light": 1.5, "mid": 1.0, "warm": 0.2},
    "spring": {"light": 0.7, "mid": 1.0, "warm": 0.7},
    "autumn": {"light": 0.7, "mid": 1.0, "warm": 0.7},
}
TROPICS_LAT = 23.5


def season(local_time="", lat=None):
    """The season of a view: winter / spring / summer / autumn from its local time's month and the hemisphere
    (meteorological seasons), summer within the tropics; None without a month."""
    try:
        month = int(str(local_time)[5:7])
    except ValueError:
        return None
    if not 1 <= month <= 12:
        return None
    if lat is not None and abs(float(lat)) < TROPICS_LAT:
        return "summer"
    names = ("winter", "spring", "summer", "autumn")
    k = (month % 12) // 3
    if lat is not None and float(lat) < 0:
        k = (k + 2) % 4
    return names[k]


def trial_season(tc):
    """The season of a trial's crowd from simulation.time ("now": today) and the map's latitude; None without a date
    (a clock time alone, no time at all): outfits as the catalogue weighs them."""
    when = str(((tc or {}).get("simulation") or {}).get("time") or "")
    if when == "now":
        from datetime import date
        when = date.today().isoformat()
    bbox = ((tc or {}).get("map") or {}).get("bbox")
    return season(when, (bbox[0] + bbox[2]) / 2 if bbox else None)


def outfit(entry):
    """An entry's outfit key (data/walker_looks.csv `outfit`; the blueprint id when it has none)."""
    return entry.get("outfit") or entry.get("id")


class InView:
    """What one view already shows: blueprints and outfits (and where), bodies (meshes), dominant colours,
    presentations."""

    def __init__(self):
        self.bps, self.outfits, self.meshes, self.colours, self.pres = {}, {}, {}, {}, {}
        self.where = {}
        self.walkers = self.stand_ins = 0

    def add(self, entry, xy=None):
        """entry: a catalogue entry (entries_for) or {id, mesh, colour, presentation} (a bike's rider)."""
        o = outfit(entry)
        for d, k in ((self.bps, entry.get("id")), (self.outfits, o), (self.meshes, entry.get("mesh")),
                     (self.colours, entry.get("colour")), (self.pres, entry.get("presentation"))):
            if k:
                d[k] = d.get(k, 0) + 1
        if xy is not None and o:
            self.where.setdefault(o, []).append(tuple(xy))

    def repeats(self):
        """Walkers of the view that wear an outfit someone else in it already wears."""
        return sum(n - 1 for n in self.outfits.values() if n > 1)


def _gap(where, xy):
    """Metres from xy to the nearest of the points where (inf without any)."""
    if not where or xy is None:
        return math.inf
    return min(math.hypot(xy[0] - a, xy[1] - b) for a, b in where)


def view_weights(cands, view, season_name=None, xy=None):
    """[(entry, weight)] of candidates [(entry, weight)] for the next walker of a view: no outfit (its `outfit` key:
    near-copies count as one) twice while the pool has one the view does not show yet; when every one is shown, the least shown ones, far from their
    copies. Within that, a body already in the view, a colour already in it and the presentation it has more of
    weigh less (MESH_REPEAT, COLOUR_REPEAT, PRESENTATION_LEAN), and the outfit's warmth follows the season."""
    if not cands:
        return []
    used = [view.outfits.get(outfit(e), 0) for e, _ in cands]
    low = min(used)
    pool = [(e, w) for (e, w), u in zip(cands, used) if u == low]
    sw = SEASON_WEIGHTS.get(season_name or "", {})
    out = []
    for e, w in pool:
        w = float(w)
        w *= MESH_REPEAT ** view.meshes.get(e.get("mesh"), 0) if e.get("mesh") else 1.0
        w *= COLOUR_REPEAT ** view.colours.get(e.get("colour"), 0) if e.get("colour") else 1.0
        p = e.get("presentation")
        if p:
            more = view.pres.get(p, 0) - sum(n for q, n in view.pres.items() if q != p)
            w *= PRESENTATION_LEAN ** max(0, more)
        w *= sw.get(e.get("warmth") or "", 1.0)
        if low > 0:               # a repeat: as far as can be from the copies already standing
            w *= min(1.0, _gap(view.where.get(outfit(e)), xy) / 30.0) ** 2 + 1e-3
        out.append((e, w))
    return out


class Looks:
    """Chooses walker blueprints for a street mix (see the module doc). entries: entries_for()[0]; street: street()."""

    def __init__(self, entries, street, cfg=None, seed=1):
        self.cfg = {**DEFAULTS, **(cfg or {})}
        self.entries, self.street = list(entries), street
        self.rng = random.Random(seed if self.cfg.get("seed") is None else self.cfg["seed"])
        self.gaps = {"child": 0, "wheelchair": 0, "group": {}}
        self.picked, self.drawn = [], []      # blueprint ids, and the group each was drawn for
        self.by_id = {e["id"]: e for e in self.entries}
        self.outfit_n = {}                    # adult outfit -> walkers given it so far (every spawner of the trial)
        self.adults_n = 0
        self.colour_n = {}                    # striking colour (COLOUR_FAMILY) -> adults given it so far
        self.season = self.cfg.get("season")  # winter | spring | summer | autumn | None: SEASON_WEIGHTS of the crowd
        ccap = self.cfg.get("colour_share_max", COLOUR_SHARE_MAX)
        self.colour_max = None if ccap in (None, False, "none", "off") else float(ccap)
        self.gave_way = 0                     # picks that gave way to another outfit (outfit_share_max)
        cap = self.cfg.get("outfit_share_max", OUTFIT_SHARE_MAX)
        self.share_max = None if cap in (None, False, "none", "off") else float(cap)

    # candidates ---------------------------------------------------------------------------------------------------
    def candidates(self, group, child=False, wheelchair=False):
        """[(entry, weight)] for a group: walkers tagged with it, then (at also_weight) those that also pass for it;
        within the tagged ones female and male presentations get equal halves when both exist, and within a
        presentation every outfit an equal part (its crowd weight), shared by the blueprints that wear it."""
        pool = [e for e in self.entries if e["child"] == child and (not wheelchair or e["wheelchair"])]
        prim = [e for e in pool if e["group"] == group]
        also = [e for e in pool if e["group"] != group and group in e["also"]]
        out = []
        pres = {}
        for e in prim:
            pres.setdefault(e["presentation"], {}).setdefault(outfit(e), []).append(e)
        for fits in pres.values():
            ow = {o: sum(e["weight"] for e in es) / len(es) for o, es in fits.items()}
            tot = sum(ow.values()) or 1.0
            for o, es in fits.items():
                out += [(e, ow[o] / tot / len(es) / len(pres)) for e in es]
        if also:       # each counts also_weight of one tagged walker (times its crowd weight); alone when none is
            per = 1.0 / len(prim) if prim else 1.0
            aw = float(self.cfg["also_weight"]) if prim else 1.0
            more = [(e, aw * e["weight"] * per) for e in also]
            # within a presentation the tagged ones have, the passers-for share its half (the halves stay halves)
            for p in pres:
                tot = sum(w for e, w in out + more if e["presentation"] == p)
                k = (1.0 / len(pres)) / tot if tot > 0 else 1.0
                out = [(e, w * k if e["presentation"] == p else w) for e, w in out]
                more = [(e, w * k if e["presentation"] == p else w) for e, w in more]
            out += more
        return out

    def _for_season(self, cands):
        """cands [(entry, weight)] of the crowd with the outfits' warmth by the trial's season (SEASON_WEIGHTS: few
        puffer jackets in June), every presentation keeping its share."""
        sw = SEASON_WEIGHTS.get(self.season or "", {})
        if not sw or not cands:
            return cands
        out = []
        for p in dict.fromkeys(e["presentation"] for e, _ in cands):
            cp = [(e, w) for e, w in cands if e["presentation"] == p]
            got = [(e, w * sw.get(e.get("warmth") or "", 1.0)) for e, w in cp]
            tot, kept = sum(w for _, w in cp), sum(w for _, w in got)
            out += [(e, w * tot / kept) for e, w in got] if kept > 0 else cp
        return out

    def _draw(self, cands, rng):
        es, ws = zip(*cands)
        return rng.choices(es, weights=ws)[0]

    def draw_group(self, visitor, rng=None):
        rng = rng or self.rng
        mix = (self.street["visitors"] if visitor and self.street.get("visitors") else
               self.street["residents"]) or self.street["mix"]
        return rng.choices(GROUPS, weights=[mix[g] for g in GROUPS])[0]

    # outfits in the crowd -----------------------------------------------------------------------------------------
    def outfit_of(self, bp_id):
        e = self.by_id.get(bp_id)
        return outfit(e) if e else None

    def needs(self):
        """{outfit: its share of the crowd if the place's mix were spread evenly over the outfits that can show it}:
        each group's share, half per presentation (as candidates()), shared by that presentation's outfits among the
        group's walkers and those that also pass for it. Twin Shibuya on stock CARLA 1.0: 94 % East Asian on two
        women's outfits (0032, 0033) and three men's (0036-0038's braces, 0034's puffer, 0035) -> 23 % and 16 %."""
        if getattr(self, "_needs", None) is not None:
            return self._needs
        mix = self.street.get("mix")
        out = {}
        if mix is None:
            fits = {outfit(e) for e in self.entries if not e["child"]}
            out = {o: 1.0 / len(fits) for o in fits} if fits else {}
        else:
            for g in GROUPS:
                if mix.get(g, 0.0) <= 0:
                    continue
                pres = {}
                for e, w in self.candidates(g):
                    if w > 0:
                        pres.setdefault(e["presentation"], set()).add(outfit(e))
                for fits in pres.values():
                    for o in fits:
                        out[o] = out.get(o, 0.0) + mix[g] / len(pres) / len(fits)
        self._needs = out
        return out

    def cap(self, entry):
        """An adult outfit's largest share of the crowd: outfit_share_max, or its share of the place's mix (needs())
        where the group has too few outfits for that, at most OUTFIT_SHARE_CEILING; None: no cap."""
        if self.share_max is None:
            return None
        return min(max(OUTFIT_SHARE_CEILING, self.share_max),
                   max(self.share_max, self.needs().get(outfit(entry), 0.0)))

    def over(self, entry):
        """Whether one more walker in this adult outfit would take it past its cap() of the crowd, or its striking
        colour past colour_share_max (the first walkers: no outfit or striking colour twice until the crowd is big
        enough for a second). Twin TU/e 2026-12-23: every outfit within its cap, yet 41 % of the walkers in red or
        maroon, as four of the ten outfits of the main group are."""
        if entry["child"]:
            return False
        fam = COLOUR_FAMILY.get(entry.get("colour"))
        if fam and self.colour_max is not None and \
                self.colour_n.get(fam, 0) + 1 > max(1.0, self.colour_max * (self.adults_n + 1)):
            return True
        c = self.cap(entry)
        if c is None:
            return False
        return self.outfit_n.get(outfit(entry), 0) + 1 > max(1.0, c * (self.adults_n + 1))

    def took(self, bp_id):
        """Counts a walker given bp_id (an adult's outfit towards outfit_share_max)."""
        e = self.by_id.get(bp_id)
        if e is None or e["child"]:
            return
        o = outfit(e)
        self.outfit_n[o] = self.outfit_n.get(o, 0) + 1
        fam = COLOUR_FAMILY.get(e.get("colour"))
        if fam:
            self.colour_n[fam] = self.colour_n.get(fam, 0) + 1
        self.adults_n += 1

    def swapped(self, old_id, new_id):
        """The last pick, old_id, is shown as new_id instead (bikeriders.py): the counts follow."""
        e = self.by_id.get(old_id)
        if e is not None and not e["child"]:
            self.outfit_n[outfit(e)] -= 1
            fam = COLOUR_FAMILY.get(e.get("colour"))
            if fam:
                self.colour_n[fam] -= 1
            self.adults_n -= 1
            self.took(new_id)
        if self.picked and self.picked[-1] == old_id:
            self.picked[-1] = new_id

    def alike(self, bp_id, group):
        """The adult entries that may stand in for bp_id, picked for a group, without a change in who the crowd is: the
        same presentation, tagged with the group or only passing for it as bp_id is, fit for the season."""
        e = self.by_id[bp_id]
        got = [x for x, w in self._for_season(self.candidates(group)) if w > 0 and
               x["presentation"] == e["presentation"] and (x["group"] == group) == (e["group"] == group)]
        if e not in got:                    # it gave way to another group (over())
            got = [x for x in self.entries if not x["child"] and x["presentation"] == e["presentation"] and
                   x["group"] == e["group"]]
        return got

    def _balanced(self, cands, group, rng, ok=lambda e: True, visitor=False):
        """A draw from cands; when its outfit is over-full (over()), another: the group's walkers (tagged and also
        passing for it) of the same presentation, then another group's of that presentation (by the place's mix),
        then any presentation; when every outfit is over-full, the least used of cands. ok: which entries may be
        used here at all (the neighbours' outfits left out)."""
        e = self._draw(cands, rng)
        if not self.over(e):
            return e
        p = e["presentation"]
        mix = None
        if self.street.get("mix"):
            mix = (self.street["visitors"] if visitor and self.street.get("visitors") else
                   self.street["residents"]) or self.street["mix"]
        mine = self._for_season(self.candidates(group)) if mix is not None else \
            [(x, 1.0) for x in self.entries if not x["child"]]
        others = []
        if mix is not None:
            for g in GROUPS:
                if g != group and mix.get(g, 0.0) > 0:
                    others += [(x, w * mix[g]) for x, w in self._for_season(self.candidates(g))]

        def fits(pool, same):
            return [(x, w) for x, w in pool if w > 0 and ok(x) and not self.over(x) and
                    (not same or x["presentation"] == p)]
        for pool, same in ((mine, True), (others, True), (mine, False), (others, False)):
            got = fits(pool, same)
            if got:
                self.gave_way += 1
                return self._draw(got, rng)
        low = min(self.outfit_n.get(outfit(x), 0) for x, _ in cands)
        return self._draw([(x, w) for x, w in cands if self.outfit_n.get(outfit(x), 0) == low], rng)

    def choose(self, group, child=False, wheelchair=False, rng=None, avoid=(), balance=True, visitor=False):
        """A blueprint id for a walker of this group (None: no child / wheelchair walker of it exists). An adult of a
        group no walker can pass for falls back to mixed_unclear, then to any adult. avoid: blueprint ids (or
        meshes) of the walkers next to this one: another of the group's walkers when there is one (no identical
        clones side by side: four of the same man at a Shibuya kerb, 2026-11-29), and none in their outfits.
        balance: keep every adult outfit within outfit_share_max of the crowd (see _balanced; off for a scripted
        walker's fixed pick)."""
        rng = rng or self.rng
        avoid_o = {self.outfit_of(a) for a in avoid} - {None}

        def clear(e):
            return e["id"] not in avoid and e.get("mesh") not in avoid and outfit(e) not in avoid_o

        def fresh(cands):
            """cands without the neighbours' walkers and outfits, per presentation: each presentation keeps its
            share even when the neighbours wear all its outfits (Shibuya's East Asian women have 2 outfits: leaving
            them out turned the twin's crowd 64 % male, 2026-12-13); it then repeats an outfit, not a blueprint."""
            if not avoid:
                return cands
            out = []
            for p in dict.fromkeys(e["presentation"] for e, _ in cands):
                cp = [c for c in cands if c[0]["presentation"] == p]
                got = [c for c in cp if clear(c[0])] or \
                    [c for c in cp if c[0]["id"] not in avoid and outfit(c[0]) not in avoid_o] or \
                    [c for c in cp if c[0]["id"] not in avoid] or cp
                # walkers tagged with the group first: with the neighbours' walkers left out, one that only "also"
                # passes for the group (0101's hi-vis vest at the Shibuya scramble, 2026-11-29) must not take over
                got = [c for c in got if c[0]["group"] == group] or got
                tot, kept = sum(w for _, w in cp), sum(w for _, w in got)
                out += [(e, w * tot / kept) for e, w in got] if kept > 0 else got
            return out

        def done(e, grp):
            if balance and not child and not wheelchair:
                e = self._balanced(e, grp, rng, clear if avoid else (lambda x: True), visitor)
            else:
                e = self._draw(e, rng)
            self.took(e["id"])
            return e["id"]
        if self.street.get("mix") is None:            # uniform
            pool = fresh([(e, 1.0) for e in self.entries if e["child"] == child and (not wheelchair or e["wheelchair"])])
            return done(pool, group) if pool else None
        c = fresh(self._for_season(self.candidates(group, child, wheelchair)))
        if c:
            return done(c, group)
        if child or wheelchair:
            return None
        self.gaps["group"][group] = self.gaps["group"].get(group, 0) + 1
        c = self.candidates("mixed_unclear") or [(e, e["weight"]) for e in self.entries if not e["child"]]
        c = fresh(c)
        return done(c, "mixed_unclear") if c else None

    def mesh_of(self, bp_id):
        for e in self.entries:
            if e["id"] == bp_id:
                return e.get("mesh")
        return None

    # plans --------------------------------------------------------------------------------------------------------
    def dress(self, walkers):
        """Sets "bp" (and "look", "visitor") on crowdpeds plan dicts, group-aware (a member's "follow" names its
        leader's index in this list). A living-city child or wheelchair user keeps its role when the group has such
        a walker, else walks as an adult / on foot. Plans with another explicit "bp" are left alone."""
        v = float(self.street.get("visitor_share") or 0.0)
        same = float(self.cfg["family_same_group"])
        unit = {}               # leader index -> the blueprints (and meshes) of its group: no clones in a group
        for i, w in enumerate(walkers):
            if w.get("bp") and not (w.get("child") or w.get("wheelchair")):
                continue
            f = w.get("follow")
            lead = walkers[f[0]] if f is not None and 0 <= f[0] < len(walkers) and f[0] != i else None
            key = f[0] if lead is not None else i
            avoid = unit.setdefault(key, set())
            if lead is not None and lead.get("look"):
                visitor = bool(lead.get("visitor"))
                group = lead["look"] if self.rng.random() < same else self.draw_group(visitor)
            else:
                visitor = self.rng.random() < v
                group = self.draw_group(visitor)
            bp = None
            if w.get("child"):
                bp = self.choose(group, child=True, avoid=avoid)
                if bp is None:
                    self.gaps["child"] += 1
                    w["child"] = False
                    if w.get("follow") and lead is not None:      # back to an adult's place beside the leader
                        w["follow"] = (f[0], 0.75 if f[1] >= 0 else -0.75, max(0.0, f[2] - 0.2))
            if bp is None and w.get("wheelchair"):
                bp = self.choose(group, wheelchair=True, avoid=avoid)
                if bp is None:
                    self.gaps["wheelchair"] += 1
                    w["wheelchair"] = False
                    w.pop("speed_factor", None)
            if bp is None:
                bp = self.choose(group, avoid=avoid, visitor=visitor)
            if bp:
                avoid.update({bp, self.mesh_of(bp)} - {None})
            w["bp"], w["look"], w["visitor"] = bp, group, visitor
            self.picked.append(bp)
            self.drawn.append(group)
        return walkers

    def pick(self, w=None, rng=None, balance=True):
        """A blueprint id for one walker spawned on its own (w: its plan, if any: follows its "look")."""
        rng = rng or self.rng
        visitor = bool((w or {}).get("visitor")) if (w or {}).get("look") else \
            rng.random() < float(self.street.get("visitor_share") or 0)
        group = (w or {}).get("look") or self.draw_group(visitor, rng)
        bp = self.choose(group, child=bool((w or {}).get("child")), rng=rng, balance=balance, visitor=visitor) or \
            self.choose(group, rng=rng, balance=balance, visitor=visitor)
        self.picked.append(bp)
        self.drawn.append(group)
        return bp

    def pick_keyed(self, key):
        """A blueprint id fixed by a key (a scripted walker's id): the same walker every run."""
        return self.pick(rng=random.Random(zlib.crc32(str(key).encode())), balance=False)

    # one view -----------------------------------------------------------------------------------------------------
    def _view_choose(self, group, view, rng, season_name=None, xy=None, child=False, visitor=False):
        """A catalogue entry for the next walker of a view (view_weights over the group's candidates, then
        mixed_unclear, then any adult, as choose() falls back); None when no walker fits. When every walker of the
        group is in the view already and the copy would stand within CLOSE_REPEAT_M of its twin, a walker of
        another group the view does not show yet stands in (drawn by the place's mix): clones side by side read
        worse than a slightly different crowd (crowd76: Eindhoven's pedestrian streets, 9 white outfits). An outfit
        past outfit_share_max of the view gives way the same way, whatever the stand-in share."""
        tiers = [self.candidates(group, child)]
        if not child:
            tiers += [self.candidates("mixed_unclear"), [(e, e["weight"]) for e in self.entries if not e["child"]]]
        for k, cands in enumerate(tiers):
            ws = [(e, w) for e, w in view_weights(cands, view, season_name, xy) if w > 0]
            if not ws:
                continue
            if k:
                self.gaps["group"][group] = self.gaps["group"].get(group, 0) + 1
            e = self._draw(ws, rng)
            n_o = view.outfits.get(outfit(e), 0)
            c = None if child else self.cap(e)
            full = c is not None and n_o + 1 > max(1.0, c * (view.walkers + 1))
            close = n_o and _gap(view.where.get(outfit(e)), xy) < CLOSE_REPEAT_M and \
                view.stand_ins + 1 <= STAND_IN_MAX * (view.walkers + 1)
            if (full or close) and not child and self.street.get("mix"):
                other = self._stand_in(group, view, rng, season_name, xy, visitor)
                if other is not None:
                    view.stand_ins += 1
                    return other
            return e
        return None

    def _stand_in(self, group, view, rng, season_name, xy, visitor):
        """An adult of another group (drawn by the place's mix among the groups with a walker the view does not show)
        that the view does not show yet; None when every walker is shown."""
        mix = (self.street["visitors"] if visitor and self.street.get("visitors") else
               self.street["residents"]) or self.street["mix"]
        groups = {}
        for g in GROUPS:
            if g == group or mix.get(g, 0.0) <= 0:
                continue
            c = [(e, w) for e, w in self.candidates(g) if not view.outfits.get(outfit(e), 0)]
            if c:
                groups[g] = c
        if not groups:
            return None
        g = rng.choices(list(groups), weights=[mix[g] for g in groups])[0]
        ws = [(e, w) for e, w in view_weights(groups[g], view, season_name, xy) if w > 0]
        return self._draw(ws, rng) if ws else None

    def dress_view(self, units, rng, season_name=None, view=None):
        """Blueprint ids for one view's walkers. units: [[(x, y), ...] per walking unit] (a single walker or a
        group); the unit's leader is a resident or a visitor, its group drawn from that mix, members share it
        (family_same_group) or draw again; every walker by view_weights (view: an InView, e.g. with the view's bike
        riders already in it). Returns [[bp id or None per member] per unit]."""
        view = view if view is not None else InView()
        v = float(self.street.get("visitor_share") or 0.0)
        same = float(self.cfg["family_same_group"])
        out = []
        for members in units:
            visitor = rng.random() < v
            lead_group = self.draw_group(visitor, rng) if self.street.get("mix") else None
            ids = []
            for k, xy in enumerate(members):
                if self.street.get("mix") is None:        # uniform looks: every walker alike, still no repeats
                    cands = [(e, 1.0) for e in self.entries if not e["child"]]
                    ws = view_weights(cands, view, season_name, xy)
                    e = self._draw(ws, rng) if ws else None
                    group = None
                else:
                    group = lead_group if k == 0 or rng.random() < same else self.draw_group(visitor, rng)
                    e = self._view_choose(group, view, rng, season_name, xy, visitor=visitor)
                if e is not None:
                    view.add(e, xy)
                    view.walkers += 1
                    self.picked.append(e["id"])
                    self.drawn.append(group or e["group"])
                ids.append(e["id"] if e is not None else None)
            out.append(ids)
        return out

    # reports ------------------------------------------------------------------------------------------------------
    def group_of(self, bp_id):
        for e in self.entries:
            if e["id"] == bp_id:
                return e["group"]
        return None

    def realised(self, bp_ids=None):
        """{group: share} of the walkers' primary groups (bp_ids: blueprint ids, default every pick so far)."""
        ids = [b for b in (self.picked if bp_ids is None else bp_ids) if b]
        out = {g: 0.0 for g in GROUPS}
        for b in ids:
            g = self.group_of(b)
            if g in out:
                out[g] += 1.0 / len(ids)
        return out, len(ids)

    def summary(self, bp_ids=None):
        """The walkers' mix by their catalogue group against the target, and (for the walkers drawn so far) by the
        group they were drawn for: they differ where a walker that also passes for a group stood in for it."""
        real, n = self.realised(bp_ids)
        tgt = self.street.get("mix")
        drawn = {g: self.drawn.count(g) / len(self.drawn) for g in GROUPS} if self.drawn else None
        parts = []
        for g in GROUPS:
            t = tgt[g] if tgt else None
            if (t or 0) >= 0.005 or real[g] >= 0.005:
                parts.append(f"{g} {real[g] * 100:.0f} %" + (f" (target {t * 100:.0f} %" if t is not None else "")
                             + (f", drawn {drawn[g] * 100:.0f} %" if drawn and t is not None else "")
                             + (")" if t is not None else ""))
        gaps = []
        if self.gaps["child"]:
            gaps.append(f"{self.gaps['child']} children walk as adults (no child walker of their group)")
        if self.gaps["wheelchair"]:
            gaps.append(f"{self.gaps['wheelchair']} wheelchair users walk (no wheelchair walker of their group)")
        for g, k in self.gaps["group"].items():
            gaps.append(f"{k} {g} walkers drawn from mixed_unclear (no walker of the group)")
        fits = {}
        for b in (self.picked if bp_ids is None else bp_ids):
            e = self.by_id.get(b)
            if e is not None and not e["child"]:
                fits[outfit(e)] = fits.get(outfit(e), 0) + 1
        if fits:
            top, k = max(fits.items(), key=lambda kv: kv[1])
            gaps.append(f"most common outfit {top} {100 * k / sum(fits.values()):.0f} % of {sum(fits.values())} adults"
                        + (f" (cap {100 * self.share_max:.0f} %, {self.gave_way} picks gave way)"
                           if self.share_max is not None else ""))
        return f"{n} walkers: " + ", ".join(parts) + ("; " + "; ".join(gaps) if gaps else "")


# --- the trial's looks (set by run.py, used by every spawner) ----------------------------------------------------

_street = None
_cfg = dict(DEFAULTS)
_bound = {}


def setup(tc, mdir=None, log=_log):
    """Works out this trial's street mix (before the world is loaded); returns it, or None when looks are off."""
    global _street, _cfg, _hold
    _bound.clear()
    _cfg = settings(tc)
    _cfg.setdefault("season", trial_season(tc))
    now = held_ids(tc)
    _hold = AUTO if (((tc or {}).get("traffic") or {}).get("walkers") or {}).get("hold", AUTO) == AUTO else now
    if now:
        log(f"walker looks: {len(now)} walker blueprints held (traffic.walkers.hold, data/walker_holds.json): "
            + ", ".join(sorted(now)[:12]) + (" (unless the server's content has them clean)" if _hold == AUTO else ""))
    if not _cfg.get("enabled", True):
        _street = None
        log("walker looks: off (every walker blueprint equally likely)")
        return None
    try:
        _street = street_for(tc, mdir, log)
    except Exception as err:  # noqa: BLE001 - a broken data file must not stop a trial
        log(f"walker looks: no street mix ({type(err).__name__}: {err}); every walker equally likely")
        _street = None
        return None
    s = _street
    if s.get("mix"):
        top = sorted(s["mix"].items(), key=lambda kv: -kv[1])
        log(f"walker looks: {s['name']} ({s.get('how', '')}); street mix "
            + ", ".join(f"{g} {p * 100:.0f} %" for g, p in top if p >= 0.005)
            + (f"; visitors {s['visitor_share'] * 100:.0f} % of the people" if s.get("visitor_share") else ""))
    else:
        log(f"walker looks: {s['name']}")
    return s


def country():
    """The country (ISO3) setup() found this trial's map in, or None."""
    return (_street or {}).get("iso3")


def for_library(lib, seed=1, log=_log):
    """The trial's Looks bound to the server's blueprint library on first use (one server per trial; None when looks
    are off or not set up)."""
    if _street is None:
        return None
    key = "trial"
    if key not in _bound:
        entries, version, untagged = entries_for(library_walkers(lib))
        if not entries:
            return None
        lk = Looks(entries, _street, _cfg, seed)
        lk.version, lk.untagged = version, untagged
        have = {g: sum(1 for e in entries if e["group"] == g and not e["child"]) for g in GROUPS}
        log(f"walker looks: CARLA {version} catalogue, {len(entries)} walker blueprints; adults per group "
            + ", ".join(f"{g} {k}" for g, k in have.items() if k))
        if untagged:
            log(f"walker looks: {len(untagged)} walker blueprints not in data/walker_looks.csv (as mixed_unclear): "
                + ", ".join(untagged[:8]) + (" ..." if len(untagged) > 8 else ""))
        _bound[key] = lk
    return _bound[key]


def choose_blueprint(lib, rng, bps=None, key=None, plan=None):
    """A walker blueprint for a spawner that used to pick rng.choice(bps): the trial's looks when set, else that
    uniform pick (bps: the walker blueprints, default the library's; key: a fixed pick, e.g. a scripted walker's
    id; plan: a crowd plan whose "look" or "child" it follows)."""
    lk = for_library(lib)
    if lk is not None:
        bid = lk.pick_keyed(key) if key is not None else lk.pick(plan, rng=rng)
        if bid:
            try:
                return lib.find(bid)
            except (RuntimeError, IndexError):
                pass
    bps = allowed(bps if bps is not None else sorted(lib.filter("walker.pedestrian.*"), key=lambda b: b.id))
    if key is not None:
        return bps[zlib.crc32(str(key).encode()) % len(bps)]
    return rng.choice(bps)


def report(actors, log=_log, lib=None, what="crowd"):
    """Logs the realised mix of spawned walker actors against the target; returns (realised, n)."""
    if _street is None or not _bound:
        return None
    lk = _bound["trial"]
    ids = []
    for a in actors:
        try:
            ids.append(a.type_id)
        except RuntimeError:
            pass
    log(f"walker looks ({what}): " + lk.summary(ids))
    return lk.realised(ids)
