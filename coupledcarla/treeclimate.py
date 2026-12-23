"""Which trees can stand at a place: its winter, from the weather record, decides palms and Mediterranean pines.

CARLA's tree meshes include palms (fan and coconut palms in 0.9.16, PalmTree01/02 in 1.0) and old town pines with a
bare trunk and a tufted, umbrella-like crown (0.9.16's SM_Pine_{S,M,L}_vN, 1.0's SM_Pine01_*), which from a drone read
as palms; the spruce-like SM_TreePine* and SM_Pine02_* are fine anywhere.
A street tree's family comes from the city's tree register or OSM's genus/species tags (scenery.GENUS); this module
keeps the result plausible for the climate:

* **palms** only where the coldest month averages at least PALM_MIN_C (8 C: the Mediterranean coast, the
  subtropics and tropics). Elsewhere a mapped palm (a Trachycarpus in a Dutch register, say) becomes a small
  ornamental tree and the default mixes have none;
* **umbrella pines** only where the coldest month averages at least STONE_PINE_MIN_C (5 C: Mediterranean and Japanese
  pines); elsewhere a pine is one of the catalogue's spruce-like conifers (scenery.TREES / meshes10.TREES "pine"
  minus the umbrella ones);
* **tropical** trees (figs, jacarandas: SM_Aporosa) only where it is at least TROPICAL_MIN_C (15 C);
* **palm-like** broadleaves nowhere: CARLA 1.0's SM_Beech01_A (a near-black crown on a long bare trunk) and the brown,
  sparse SM_PlatanusBase01_A/B read as palms from a drone in every climate (twin_drones over Eindhoven's station
  square, 2026-11-29); a beech or plane becomes another broadleaf of its height. SM_PlatanusBase01_C too (trees77,
  2026-12-12): its crown is as sparse and yellow-brown, which read as autumn or bare in the summer street photos'
  renders once a re-plant from the tree register made every Eindhoven plane one (round r77t: summer views whose
  vegetation is more red than green 4 % -> 23 %). A plane is therefore another broadleaf of its height on CARLA 1.0
  (scenery._tree).

The coldest month is the lowest monthly mean of ten years of daily mean temperature at the map's centre (Open-Meteo
archive, ERA5; CC BY 4.0), cached in the map's real/climate.json. Without it (offline) a latitude rule stands in.
"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

PALM_MIN_C = 8.0
STONE_PINE_MIN_C = 5.0
TROPICAL_MIN_C = 15.0
ARCHIVE = "https://archive-api.open-meteo.com/v1/archive"
YEARS = ("2014-01-01", "2023-12-31")
# The pines with a bare trunk and a flat, tufted crown (CARLA's old town pines: 0.9.16's SM_Pine_{S,M,L}_vN, 1.0's
# SM_Pine01_*), which read as palms from a drone (Eindhoven's twin_drones clip, 2026-11-28; a side-by-side render on
# win5090 showed SM_TreePine0N_Lod1 and SM_Pine02_* as spruce-like conifers: those stay everywhere)
UMBRELLA_PINE = re.compile(r"^SM_Pine01_|^SM_Pine_[SML]_v\d")


# Broadleaves that read as palms from above (module doc): left out of every family and swapped in built maps
PALM_LIKE = re.compile(r"^SM_Beech01_A$|^SM_PlatanusBase01_[ABC]$")
BROADLEAF = ("oak", "maple", "plane", "ash", "sassafras")     # the families a palm-like broadleaf is swapped from


def is_palm_like(name: str) -> bool:
    return bool(PALM_LIKE.match(name or ""))


def is_umbrella_pine(name: str) -> bool:
    return bool(UMBRELLA_PINE.match(name or ""))


class _UmbrellaPines:
    """``name in STONE_PINES`` for any catalogue's mesh name."""

    def __contains__(self, name) -> bool:
        return is_umbrella_pine(name)


STONE_PINES = _UmbrellaPines()


@dataclass(frozen=True)
class Climate:
    coldest_c: Optional[float]          # lowest monthly mean (C); None: unknown (the latitude rule decides)
    lat: float = 50.0
    source: str = ""

    def _warm(self, limit: float, lat_limit: float) -> bool:
        if self.coldest_c is not None:
            return self.coldest_c >= limit
        return abs(self.lat) < lat_limit

    @property
    def palms(self) -> bool:
        return self._warm(PALM_MIN_C, 30.0)

    @property
    def stone_pines(self) -> bool:
        return self._warm(STONE_PINE_MIN_C, 38.0)

    @property
    def tropical(self) -> bool:
        return self._warm(TROPICAL_MIN_C, 23.5)

    def as_dict(self) -> dict:
        return {"coldest_month_c": self.coldest_c, "source": self.source, "palms": self.palms,
                "stone_pines": self.stone_pines, "tropical": self.tropical}


def coldest_month(daily_dates, daily_temps) -> Optional[float]:
    """Lowest monthly mean of a daily series (ISO dates, temperatures; None values skipped)."""
    sums: dict = {}
    for d, t in zip(daily_dates, daily_temps):
        if t is None:
            continue
        m = int(str(d)[5:7])
        s, n = sums.get(m, (0.0, 0))
        sums[m] = (s + float(t), n + 1)
    means = [s / n for s, n in sums.values() if n]
    return round(min(means), 1) if len(means) == 12 else None


def for_place(lat: float, lon: float, cache: Optional[Path] = None, fetch: bool = True) -> Climate:
    """The climate at (lat, lon): cached, else from the Open-Meteo archive, else the latitude rule."""
    if cache is not None and Path(cache).exists():
        try:
            d = json.loads(Path(cache).read_text())
            if abs(d.get("lat", 999) - lat) < 0.2 and abs(d.get("lon", 999) - lon) < 0.2:
                return Climate(d.get("coldest_month_c"), lat, d.get("source", "cache"))
        except ValueError:
            pass
    c = None
    if fetch:
        try:
            import requests
            r = requests.get(ARCHIVE, params={"latitude": round(lat, 3), "longitude": round(lon, 3),
                                              "start_date": YEARS[0], "end_date": YEARS[1],
                                              "daily": "temperature_2m_mean", "timezone": "UTC"},
                             headers={"User-Agent": "coupled-carla"}, timeout=120)
            r.raise_for_status()
            j = r.json()["daily"]
            c = coldest_month(j["time"], j["temperature_2m_mean"])
        except Exception:  # noqa: BLE001 - offline: the latitude rule
            c = None
    clim = Climate(c, lat, "Open-Meteo archive (ERA5) %s to %s" % YEARS if c is not None else "latitude rule")
    if cache is not None and c is not None:
        Path(cache).parent.mkdir(parents=True, exist_ok=True)
        Path(cache).write_text(json.dumps({"lat": lat, "lon": lon, "coldest_month_c": c, "source": clim.source}))
    return clim


def family(fam, climate: Optional[Climate]):
    """A tree family (or a list of them) made fit for the climate: palms and tropical trees left out where they do
    not grow (a mapped one becomes a small ornamental tree)."""
    if climate is None:
        return fam
    if isinstance(fam, list):
        kept = [f for f in fam if (f != "palm" or climate.palms) and (f != "tropical" or climate.tropical)]
        return kept or ["maple", "oak"]
    if fam == "palm" and not climate.palms:
        return "ornamental"
    if fam == "tropical" and not climate.tropical:
        return "ornamental"
    return fam


def meshes(fam: str, names, climate: Optional[Climate]):
    """A family's meshes without the palm-like broadleaves (none left: [], the caller's fallback decides) and without
    the umbrella pines where they do not grow (all of them if nothing would be left)."""
    names = [m for m in names if not is_palm_like(m)]
    if climate is None or fam != "pine" or climate.stone_pines:
        return list(names)
    kept = [m for m in names if m not in STONE_PINES]
    return kept or list(names)


PALMS = ("Palm",)           # mesh names of palms and tropical trees (tools/tree_check.py, fix_items)
TROPICAL = ("Aporosa",)


def fix_items(data: dict, cat, climate: Climate) -> int:
    """Swap the trees of a scenery.json dict (in place) that the climate rules out, keeping each tree's spot, height
    (scale) and turn: an umbrella pine becomes one of the catalogue's other pines, a palm or tropical tree a small
    ornamental tree, a palm-like broadleaf (any climate) another broadleaf. cat: the file's scenery.Catalog. Returns how many changed (tools/tree_check.py --fix and
    sceneryfeatures' tree_climate)."""
    import zlib
    from . import scenery
    trees = scenery._ms(cat).TREES
    names = [m.rsplit("/", 1)[-1].split(".")[0] for m in data["meshes"]]

    def allowed(fam):
        return [m for m in meshes(fam, trees.get(fam, ()), climate) if m in cat]
    pines = [m for m in allowed("pine") if m not in STONE_PINES] or allowed("cypress")
    small = allowed("ornamental") or allowed("maple")
    broad = [m for f in BROADLEAF for m in allowed(f)]
    changed = 0
    for it in data["items"]:
        if not isinstance(it, list) or len(it) < 7 or it[6] != "tree":
            continue
        name = names[it[0]]
        bad_pine = name in STONE_PINES and not climate.stone_pines
        bad_palm = any(k in name for k in PALMS) and not climate.palms
        bad_trop = any(k in name for k in TROPICAL) and not climate.tropical
        bad_look = is_palm_like(name)
        if not (bad_pine or bad_palm or bad_trop or bad_look):
            continue
        pool = pines if bad_pine else broad if bad_look else small
        if not pool:
            continue
        h_old = cat.size(name)[2] * float(it[5])
        key = zlib.crc32(f"{it[1]:.1f},{it[2]:.1f}".encode())
        new = min(pool, key=lambda m: abs(cat.size(m)[2] - h_old) + (zlib.crc32(f"{key}{m}".encode()) % 10) / 10.0)
        path = cat.path(new)
        if path not in data["meshes"]:
            data["meshes"].append(path)
            names.append(new)
        it[0] = data["meshes"].index(path)
        it[5] = round(max(0.5, min(1.6, h_old / cat.size(new)[2])), 3)
        changed += 1
    return changed
