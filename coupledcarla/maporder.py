"""Ordering a map of a new place from the scene assistant (assistant.py): the language model looks the place up and puts
an order on the page; only the person, with the button there, starts the build (coupledcarla.mapmaker).

    o = MapOrder()
    o.find("Zadar harbour")                          -> places with a number each
    o.propose(1, "medium")                           -> the order that the page shows
    o.start(done=lambda map_name, problem: ...)      -> builds in the background; o.view() tells how far it is

Looking a place up sends its name to OpenStreetMap's search (Nominatim, else Photon); building downloads open data of the
place, as the map maker always does. Only generated maps: a twin needs CARLA's editor.
"""
import threading

SIZES = {"small": "about 1 km across", "medium": "1.4 km across", "large": "2 km across"}


class MapOrder:
    def __init__(self, maker=None):
        self._maker, self.lock = maker, threading.RLock()
        self.found, self.order, self.steps, self.state, self.text = [], None, [], None, ""

    @property
    def maker(self):
        if self._maker is None:
            from . import mapmaker
            self._maker = mapmaker
        return self._maker

    def find(self, query):
        try:
            got = self.maker.search(query, limit=5)
        except self.maker.MapMakerError as e:
            raise ValueError(" ".join(x for x in (str(e), getattr(e, "advice", "")) if x)) from None
        with self.lock:
            self.found = got
        return [{"number": i, "place": p.get("full") or p.get("name"), "lat": round(float(p["lat"]), 5),
                 "lon": round(float(p["lon"]), 5)} for i, p in enumerate(got, 1)]

    def propose(self, number, size="medium", name=None):
        with self.lock:
            if self.state == "building":
                raise ValueError("a map is being built already; wait until it is ready")
            if not 1 <= number <= len(self.found):
                raise ValueError("look the place up first (find_place) and give the number of one of its results")
            if size not in SIZES:
                raise ValueError(f"size must be one of: {', '.join(SIZES)}")
            p = self.found[number - 1]
            self.order = {"place": p.get("full") or p.get("name"), "name": name or p.get("name"), "size": size,
                          "across": SIZES[size], "lat": float(p["lat"]), "lon": float(p["lon"]),
                          "minutes": self.maker.estimate_minutes(self.maker.size_km(size))}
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
                path = self.maker.make_map(lat=o["lat"], lon=o["lon"], size=o["size"], name=o["name"], twin=False,
                                           emit=self._emit)
                name = path.stem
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
