"""People per view calibrated to street photos: how many walkers and cyclists a realism render puts in a view
(stillpeople.py), scaled so that the same detector finds as many people in the render as in the place's photos.

stillpeople's model gives each view an expected number of walkers (the crowd's walkers per km of kerb x the kerb in
view x its attraction x the place type's persons factor, landuse.py) and cyclists (the bike window's floor). Those
rates come from CROWD's dashcam footage and assumed place-type multipliers, and round 73 (r73p) showed them off in
both directions: the objects score (realism_score.py objects, OWLv2 boxes) found on TU/e 0.6 people and 0.5 cyclists
per view in the renders against 0.5 and 0.2 in the photos, but in Eindhoven's centre, Salamanca and Shibuya 3-7 times
fewer people than the photos. So the expectation is multiplied by a factor fitted on the photos:

  counted   people (and cyclists) whose box is at least MIN_BOX of the image high, in the photo and in its render,
            after the objects score's own thresholds and NMS (objectscore.keep_boxes): the detector finds a near
            person in a photo and in a render alike, but misses far CARLA walkers more often than far real people
            (r73p: 6 % of the render's counted people under 20 px on TU/e against 41 % of the photo's)
  factor    photo people / render people, the render's count first divided by the factor it was rendered with
            (renders.csv people_factor / bike_factor; 1 before round 76): a ratio of sums, shrunk towards its prior
            by PSEUDO people (k = (P + a k0) / (R + a)), so a place with few counted people keeps close to the prior
            and none at all gives the prior; clamped to CLAMP
  levels    global (all places' views) <- place type (landuse.classify_point of each view: campus, pedestrian_zone,
            station, shopping, arterial, residential, urban, industrial; prior the global factor) <- place (the
            photos' place; prior the mean type factor of its views, weighted by its render people)
  used      a view inside a calibrated place (its photos' centre, radius = their farthest + PLACE_MARGIN_M) takes the
            place's factor: the twin, its 0.9.16 map and any generated map of the same streets alike; any other
            view (a generated map of another city, a held-out place) its place type's factor, else the global one

The fit is pure (fit, lookup); tools/people_calibrate.py reads the rounds and writes data/people_calibration.json.
No place name or number is written here: every factor comes from that file, which says what it was fitted on.
"""
import json
import math
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data" / "people_calibration.json"
MIN_BOX = 0.04          # box height / image height: a 1.7 m person within about 40 m of a 90 deg camera
PSEUDO = 5.0            # counted people of prior weight in each shrunk ratio
CLAMP = (0.1, 10.0)
PLACE_MARGIN_M = 300.0
KINDS = ("walkers", "cyclists")
CLASS_OF = {"walkers": "person", "cyclists": "cyclist"}


def counted(dets, width, height, min_box=MIN_BOX):
    """{"person": n, "cyclist": n} of raw detections [(class, score, box)] of one image (objects_dets.json), after
    the objects score's thresholds and NMS, counting only boxes at least min_box of the height."""
    from . import objectscore
    kept = objectscore.keep_boxes([(d[0], float(d[1]), d[2]) for d in dets], width, height)
    out = {"person": 0, "cyclist": 0}
    for c, _, b in kept:
        if c in out and (float(b[3]) - float(b[1])) >= min_box * float(height):
            out[c] += 1
    return out


def shrunk(p, r, prior, pseudo=PSEUDO, clamp=CLAMP):
    """(P + a k0) / (R + a), clamped: photo count p over render count r, pulled towards prior by pseudo people."""
    k = (float(p) + pseudo * float(prior)) / (float(r) + pseudo)
    return min(clamp[1], max(clamp[0], k))


def _km(lat1, lon1, lat2, lon2):
    x = (lon2 - lon1) * 111.32 * math.cos(math.radians((lat1 + lat2) / 2))
    return math.hypot(x, (lat2 - lat1) * 110.54)


def fit(views, pseudo=PSEUDO, clamp=CLAMP):
    """The calibration of view rows [{place, type, lat, lon, photo_person, photo_cyclist, render_person,
    render_cyclist, people_factor, bike_factor}] (render counts as rendered, with the factors they were rendered
    with): {"global": {...}, "types": {type: {...}}, "places": {place: {...}}} with, per level and kind, the
    factor, the views, the photo and render counts behind it."""
    views = [v for v in views if v.get("lat") is not None]
    fac = {"walkers": "people_factor", "cyclists": "bike_factor"}

    def sums(vs, kind):
        c = CLASS_OF[kind]
        p = sum(float(v[f"photo_{c}"]) for v in vs)
        r = sum(float(v[f"render_{c}"]) / max(1e-6, float(v.get(fac[kind]) or 1.0)) for v in vs)
        return p, r

    out = {"global": {"views": len(views)}, "types": {}, "places": {}}
    for kind in KINDS:
        p, r = sums(views, kind)
        out["global"][kind] = {"factor": shrunk(p, r, 1.0, pseudo, clamp), "photo": p, "render": r}
    by_type = {}
    for v in views:
        by_type.setdefault(v.get("type") or "urban", []).append(v)
    for t, vs in sorted(by_type.items()):
        e = out["types"][t] = {"views": len(vs)}
        for kind in KINDS:
            p, r = sums(vs, kind)
            e[kind] = {"factor": shrunk(p, r, out["global"][kind]["factor"], pseudo, clamp), "photo": p, "render": r}
    by_place = {}
    for v in views:
        by_place.setdefault(v["place"], []).append(v)
    for name, vs in sorted(by_place.items()):
        lat = sum(float(v["lat"]) for v in vs) / len(vs)
        lon = sum(float(v["lon"]) for v in vs) / len(vs)
        rad = max(_km(lat, lon, float(v["lat"]), float(v["lon"])) for v in vs) * 1000.0 + PLACE_MARGIN_M
        e = out["places"][name] = {"lat": round(lat, 6), "lon": round(lon, 6), "radius_m": round(rad), "views": len(vs)}
        types = {}
        for v in vs:
            types[v.get("type") or "urban"] = types.get(v.get("type") or "urban", 0) + 1
        e["types"] = types
        for kind in KINDS:
            p, r = sums(vs, kind)
            # the prior: what the type factors alone would give this place (its render people under each type)
            c = CLASS_OF[kind]
            wr = [(out["types"][v.get("type") or "urban"][kind]["factor"],
                   float(v[f"render_{c}"]) / max(1e-6, float(v.get(fac[kind]) or 1.0))) for v in vs]
            tot = sum(w for _, w in wr)
            prior = (sum(k * w for k, w in wr) / tot if tot > 0 else
                     sum(k for k, _ in wr) / len(wr))
            e[kind] = {"factor": shrunk(p, r, prior, pseudo, clamp), "prior": prior, "photo": p, "render": r}
    return out


_LOADED = {}


def load(path=None):
    """The calibration file (data/people_calibration.json by default); {} without one."""
    path = Path(path or DATA)
    key = (str(path), path.stat().st_mtime if path.exists() else None)
    if key not in _LOADED:
        try:
            _LOADED[key] = json.loads(path.read_text())
        except (OSError, ValueError):
            _LOADED[key] = {}
    return _LOADED[key]


def lookup(cal, lat=None, lon=None, place_type=None):
    """({"walkers": factor, "cyclists": factor}, source): the calibrated place holding lat, lon (the nearest when
    several do), else the place type's factor, else the global one, else 1 (no calibration)."""
    cal = cal or {}
    if lat is not None and lon is not None:
        best = None
        for name, e in (cal.get("places") or {}).items():
            d = _km(float(lat), float(lon), float(e["lat"]), float(e["lon"])) * 1000.0
            if d <= float(e["radius_m"]) and (best is None or d < best[0]):
                best = (d, name, e)
        if best is not None:
            return {k: float(best[2][k]["factor"]) for k in KINDS}, f"place {best[1]}"
    t = (cal.get("types") or {}).get(place_type or "")
    if t:
        return {k: float(t[k]["factor"]) for k in KINDS}, f"type {place_type}"
    g = cal.get("global")
    if g:
        return {k: float(g[k]["factor"]) for k in KINDS}, "global"
    return {k: 1.0 for k in KINDS}, "none"
