"""No real brands on vehicles: the makers' badges of CARLA's vehicles and the neutral names they are shown by.

CARLA's vehicle library is modelled on real cars and named after them (vehicle.sprinter.mercedes,
BP_MercedesSprinter, MI_MercedesSprinter_*). Several carry their maker's badge, emblem or lettering: in a texture
region (a roundel on a wheel cap, a grille badge in the details atlas), in a material slot of its own (a logo
material) or as a mesh part. The project shows no brands, so

- the badges are neutralised in the CARLA 1.0 content (win5090, lin5080 and lin5080-2 editor trees, then the
  package): the texture region blanked to its surroundings, the slot given the plain body or chrome material, or the
  part hidden; data/vehicle_badges.json lists every spawnable vehicle with what was found and done
  (tools/vehicle_badges.py checks a content tree against it, and flags vehicles that are not listed);
- what people read (README, captions, log lines quoted in the README) names vehicles by kind, never by maker:
  display_name() maps a blueprint id to its neutral name. Blueprint ids stay as CARLA names them: experiments
  and the server need them.
"""
import json
from functools import lru_cache
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data"

# blueprint id -> neutral name, by body kind (sizes: data/blueprint_sizes_1.0.json); 0.9 ids by compat.ALIASES
KIND_WORDS = {"car": "car", "van": "van", "truck": "lorry", "bus": "bus", "motorcycle": "motorcycle",
              "bicycle": "bicycle"}


@lru_cache(maxsize=None)
def table():
    """data/vehicle_badges.json ({} without it)."""
    try:
        return json.loads((DATA / "vehicle_badges.json").read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def vehicles():
    """{blueprint id or parked mesh path: entry} of the table."""
    return dict(table().get("vehicles") or {})


def _base(bp_id):
    return str(bp_id).split("#")[0]


def display_name(bp_id, base_type=None):
    """The neutral name a vehicle is shown by ("large van", "electric saloon"): the table's display name, else that
    of its 1.0 stand-in (compat.ALIASES), else its body kind; never the maker or model."""
    bid = _base(bp_id)
    v = vehicles()
    if bid in v and v[bid].get("display"):
        return v[bid]["display"]
    from . import compat
    for alt in compat.ALIASES.get(bid, []):
        if alt in v and v[alt].get("display"):
            return v[alt]["display"]
    if base_type is None:
        from . import drivers
        for ver in ("1.0", "0.9.16"):
            s = drivers.sizes(ver).get(bid)
            if s and s.get("base_type"):
                base_type = s["base_type"]
                break
    return KIND_WORDS.get(str(base_type or "car").lower(), "vehicle")


def badges(bp_id):
    """The badges found on a vehicle ([] for a clean or unlisted one): dicts with where/asset/what/fix."""
    return list((vehicles().get(_base(bp_id)) or {}).get("badges") or [])


def unlisted(ids):
    """The ids of `ids` the table does not list (new vehicles nobody has checked for badges)."""
    v = vehicles()
    return sorted({_base(i) for i in ids} - set(v))
