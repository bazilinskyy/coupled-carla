"""Ordering a map of a new place from the scene assistant (assistant.py): the language model looks the place up and puts
an order on the page; only the person, with the button there, starts the build (coupledcarla.mapmaker).

    o = MapOrder()
    o.find("Zadar harbour")                          -> places with a number each
    o.propose(1, "medium")                           -> the order that the page shows
    o.start(done=lambda map_name, problem: ...)      -> builds in the background; o.view() tells how far it is

Looking a place up sends its name to OpenStreetMap's search (Nominatim, else Photon); building downloads open data of the
place, as the map maker always does. Only generated maps: a twin needs CARLA's editor.

The places of our own catalogues come first: the ports, straits and canals of experiments/ports.yaml (built with their
water, its depth and lanes for ships), the canal
cities of experiments/canals.yaml and the cities of experiments/cities.yaml. They have one size.
"""
import subprocess
import sys
import threading
import time
import unicodedata
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PLAIN = {"the", "and", "strait", "straits", "canal", "canals", "harbour", "harbor", "port", "city", "map", "near", "entrance", "river",
         "sea", "town"}          # words that name no place by themselves
ON_WATER = ("canal", "strait", "harbour", "harbor", "port ")
SAME = {"bosporus": "bosphorus", "oresund": "øresund", "sound": "øresund", "maas": "maas",
        "meuse": "maas", "shimonoseki": "kanmon"}


def _words(text):
    t = unicodedata.normalize("NFKD", str(text or "").casefold().replace("ø", "o").replace("ı", "i"))
    t = "".join(c if c.isalnum() else " " for c in t if not unicodedata.combining(c))
    return [w for w in t.split() if len(w) > 2 and w not in PLAIN]


def catalogue(query, root=ROOT):
    """Places of our catalogues whose name has every telling word of the query: [{slug, kind, name, full, lat, lon}]."""
    import yaml
    asked = [_words(SAME.get(w, w))[0] for w in _words(query)]
    out = []
    for kind, key in (("ports", "ports"), ("canals", "cities"), ("cities", "cities")):
        try:
            cat = yaml.safe_load((Path(root) / "experiments" / f"{kind}.yaml").read_text(encoding="utf-8"))
        except (OSError, yaml.YAMLError):
            continue
        for p in cat.get(key) or []:
            name, all_ = _words(p["name"]), _words(f"{p['name']} {p['country']}")
            if asked and all(w in all_ for w in asked) and any(w in name for w in asked):
                what = {"canal": "canal", "strait": "strait", "river": "river"}.get(p.get("waterway"), "port") \
                    if kind == "ports" else "city"
                more = {"ports": ", with its water and lanes for ships", "canals": ", with boats on its canals or harbour"}
                out.append({"slug": p["slug"], "kind": kind, "name": p["name"], "lat": p["lat"], "lon": p["lon"],
                            "full": f"{p['name']}, {p['country']}",
                            "prepared": f"a {what} of our own list" + more.get(kind, "")})
    if any(w in str(query).casefold() for w in ON_WATER) and any(p["kind"] != "cities" for p in out):
        out = [p for p in out if p["kind"] != "cities"]          # the Panama Canal, not Panama City
    return out


def build_prepared(kind, slug, root=ROOT):
    """Build a catalogue place's map, as `python -m coupledcarla.ports --only <slug>` does: the map's name."""
    meta, t0 = Path(root) / "maps" / slug / "meta.json", time.time()
    got = subprocess.run([sys.executable, "-m", f"coupledcarla.{kind}", "--only", slug], cwd=root, text=True,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if got.returncode or not meta.exists() or (meta.stat().st_mtime < t0 - 5 and "FAILED" in got.stdout):
        last = [x for x in got.stdout.splitlines() if x.strip()][-1:] or ["no output"]
        raise RuntimeError(f"building {slug} failed: {last[0][:300]}")
    return slug

SIZES = {"small": "about 1 km across", "medium": "1.4 km across", "large": "2 km across"}


class MapOrder:
    def __init__(self, maker=None, root=ROOT, prepare=build_prepared):
        self.root, self.prepare = Path(root), prepare
        self._maker, self.lock = maker, threading.RLock()
        self.found, self.order, self.steps, self.state, self.text = [], None, [], None, ""

    @property
    def maker(self):
        if self._maker is None:
            from . import mapmaker
            self._maker = mapmaker
        return self._maker

    def find(self, query):
        got = catalogue(query, self.root)
        try:
            got = got + self.maker.search(query, limit=5)       # Halifax may be the other one
        except self.maker.MapMakerError as e:
            if not got:
                raise ValueError(" ".join(x for x in (str(e), getattr(e, "advice", "")) if x)) from None
        with self.lock:
            self.found = got
        return [{"number": i, "place": p.get("full") or p.get("name"), "lat": round(float(p["lat"]), 5),
                 "lon": round(float(p["lon"]), 5), **({"prepared": p["prepared"]} if p.get("slug") else {})} for i, p in enumerate(got, 1)]

    def propose(self, number, size="medium", name=None):
        with self.lock:
            if self.state == "building":
                raise ValueError("a map is being built already; wait until it is ready")
            if not 1 <= number <= len(self.found):
                raise ValueError("look the place up first (find_place) and give the number of one of its results")
            if size not in SIZES:
                raise ValueError(f"size must be one of: {', '.join(SIZES)}")
            p = self.found[number - 1]
            if p.get("slug"):
                size, name = "medium", p["name"]            # its map has one size and its own name
            self.order = {"place": p.get("full") or p.get("name"), "name": name or p.get("name"), "size": size,
                          "across": SIZES[size], "lat": float(p["lat"]), "lon": float(p["lon"]),
                          "minutes": self.maker.estimate_minutes(self.maker.size_km(size))}
            if p.get("slug"):
                self.order.update(slug=p["slug"], kind=p["kind"], prepared=p["prepared"])
            self.state, self.text, self.steps = "asked", "", []
            return dict(self.order)

    def cancel(self):
        with self.lock:
            if self.state != "asked":
                return False
            self.state, self.order = None, None
            return True

    def _emit(self, ev):
        if ev.get("state") in ("running", "done", "skipped", "failed"):
            with self.lock:
                self.steps = [s for s in self.steps if s["title"] != ev["title"]] + [
                    {"title": ev["title"], "state": ev["state"], "text": ev.get("text") or ""}]

    def start(self, done=None):
        """Build the order in a thread; done(map name or None, what went wrong or None) at the end."""
        with self.lock:
            if self.state != "asked":
                return False
            missing = self.maker.check_setup()
            if missing:
                self.state, self.text = "failed", f"Missing on this computer: {', '.join(missing)}. Run the one-time setup."
                return False
            self.state, o = "building", dict(self.order)

        def work():
            name = problem = None
            try:
                if o.get("slug"):
                    title = "Roads, buildings" + (", water and its depth" if o["kind"] == "ports" else " and trees")
                    self._emit({"state": "running", "title": title})
                    name = self.prepare(o["kind"], o["slug"], self.root)
                    self._emit({"state": "done", "title": title})
                else:
                    name = self.maker.make_map(lat=o["lat"], lon=o["lon"], size=o["size"], name=o["name"], twin=False,
                                               emit=self._emit).stem
            except Exception as e:  # noqa: BLE001 - told on the page and to the model
                problem = " ".join(x for x in (str(e) or type(e).__name__, getattr(e, "advice", "")) if x)
            with self.lock:
                self.state = "failed" if problem else "ready"
                self.text = problem or name
            if done:
                done(name, problem)
        threading.Thread(target=work, daemon=True).start()
        return True

    def view(self):
        with self.lock:
            return {"state": self.state, "order": self.order, "steps": list(self.steps), "text": self.text}
