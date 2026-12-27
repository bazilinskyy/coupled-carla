"""The radar and electronic chart on the bridge of a participant's ship, drawn by her station (stationux.py) over the
camera's picture:

    displays:
      cluster: true                          # the conning panel (data/incar/conning.json), through incar.py
      radar: {range_m: 1500, vector_min: 3, orientation: north_up, chart: true, cpa_alarm_m: 200,
              rect: [0.78, 0.6, 0.21], show: normal}

Own ship in the middle, range rings, the other ships' outlines (a triangle when too small to see) with vectors as long
as they sail in vector_min minutes, the track that they sent (shipintent.py) dotted and what they say they are doing, in red when they would pass within cpa_alarm_m in less than ten minutes; under them
the map's water (chart: true): the land's edge as in scenery.json, without depths, buoys or fairway lines, so it is a
picture for a study and no navigational chart. Beyond the edge of the map nothing is known: hatched grey, not land. The
panel stands below the horizon, so that it hides no ship ahead; the key R makes it larger, hides it and brings it back
(show: normal | large | hidden is how it starts). It shows the simulation's true positions: no clutter, no shadows, no
errors. The host sends the ships five to ten times a second (ship_hud) and the water once (ship_chart).
"""
import math

DEFAULTS = {"range_m": 1500.0, "vector_min": 3.0, "orientation": "north_up", "chart": True, "cpa_alarm_m": 200.0,
            "rect": [0.78, 0.60, 0.21], "show": "normal"}
SHOWS = ("normal", "large", "hidden")       # the key R goes round these
LARGE = 1.8                                 # how much larger `large` is, up to the whole height
ALARM_TCPA_S = 600.0
LAND, WATER, RING, OWN, SHIP, ALARM = (74, 70, 52), (12, 32, 48), (60, 96, 104), (240, 240, 240), (120, 230, 140), \
    (255, 70, 60)
SENT = (120, 200, 255)                       # what the others sent
UNKNOWN, HATCH = (30, 32, 36), (52, 55, 60)
RESCUE = (90, 150, 255)            # a rescue craft's ring and name


def spec(value):
    """`displays.radar` over DEFAULTS, or None."""
    if not value:
        return None
    return {**DEFAULTS, **(value if isinstance(value, dict) else {})}


def by_depth(rings):
    """[(ring, whether it is water)], outer rings first: a ring inside a ring is an island, one inside that a pond."""
    def inside(p, ring):
        c, j = False, len(ring) - 1
        for i in range(len(ring)):
            (xi, yi), (xj, yj) = ring[i][:2], ring[j][:2]
            if (yi > p[1]) != (yj > p[1]) and p[0] < (xj - xi) * (p[1] - yi) / (yj - yi) + xi:
                c = not c
            j = i
        return c
    depth = [sum(inside(r[0], q) for j, q in enumerate(rings) if j != i) for i, r in enumerate(rings)]
    return [(rings[i], depth[i] % 2 == 0) for i in sorted(range(len(rings)), key=lambda i: depth[i])]


class Radar:
    def __init__(self, cfg, size):
        self.sp = spec(cfg)
        self.size = size
        self.water, self.box = [], None
        self.state = None             # the newest ship_hud's `radar`
        self.set_show(self.sp["show"])

    def set_show(self, show):
        """Its size and place: `large` grows up and to the left from the lower right corner."""
        self.show = show
        (w0, h0), (x, y, w) = self.size, self.sp["rect"][:3]
        side = max(40, min(int(w * w0), h0))
        at = min(int(x * w0), w0 - side), min(int(y * h0), h0 - side)
        self.side = min(int(side * LARGE), h0) if show == "large" else side
        self.at = max(0, at[0] + side - self.side), max(0, at[1] + side - self.side)
        self.panel = self.font = None

    def key(self):
        """The key R: the next of SHOWS; returns it."""
        self.set_show(SHOWS[(SHOWS.index(self.show) + 1) % len(SHOWS)])
        return self.show

    def on_message(self, msg):
        if msg.get("type") == "ship_chart":
            self.water = by_depth([r for r in msg.get("water") or [] if len(r) >= 3])
            self.box, self.panel = msg.get("box"), None
        elif msg.get("radar"):
            self.state, self.panel = msg["radar"], None

    def screen(self, x, y):
        """Panel pixels of a CARLA place (x east, y south)."""
        ox, oy, yaw = self.state["own"][:3]
        k = self.side / 2.0 / float(self.sp["range_m"])
        dx, dy = (x - ox) * k, (y - oy) * k
        if self.sp["orientation"] == "head_up":
            a = math.radians(-90.0 - yaw)
            dx, dy = dx * math.cos(a) - dy * math.sin(a), dx * math.sin(a) + dy * math.cos(a)
        return self.side / 2.0 + dx, self.side / 2.0 + dy

    def alarm(self, ship):
        return ship["cpa"] < float(self.sp["cpa_alarm_m"]) and 0.0 < ship["tcpa"] < ALARM_TCPA_S

    def _ship(self, pg, surf, x, y, yaw, vx, vy, lpp, beam, colour):
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        k = max(1.0, 9.0 / (lpp * self.side / 2.0 / float(self.sp["range_m"])))        # at least 9 pixels long
        shape = [(0.5, 0.0), (0.3, 0.5), (-0.5, 0.5), (-0.5, -0.5), (0.3, -0.5)]
        ring = [(k * f * lpp, k * q * beam) for f, q in shape]
        pg.draw.polygon(surf, colour, [self.screen(x + a * c - b * s, y + a * s + b * c) for a, b in ring],
                        0 if k > 1.0 else 2)
        m = 60.0 * float(self.sp["vector_min"])
        pg.draw.line(surf, colour, self.screen(x, y), self.screen(x + vx * m, y + vy * m), 1)

    def _render(self, pg):
        n, st = self.side, self.state
        if self.font is None:
            pg.font.init()
            self.font = pg.font.SysFont("dejavusans,arial,helvetica,sans", max(9, n // 26), bold=True)
        surf = pg.Surface((n, n), pg.SRCALPHA)
        chart = bool(self.sp["chart"] and self.water)
        surf.fill((*(UNKNOWN if chart and self.box else LAND if chart else (8, 14, 16)), 235))
        if chart and self.box:                      # within the map: land where there is no water
            for k in range(-n, n, 9):
                pg.draw.line(surf, (*HATCH, 235), (k, n), (k + n, 0), 1)
            x0, y0, x1, y1 = self.box
            pg.draw.polygon(surf, (*LAND, 235), [self.screen(*p) for p in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))])
        for ring, wet in self.water if chart else ():
            pg.draw.polygon(surf, (*(WATER if wet else LAND), 235), [self.screen(p[0], p[1]) for p in ring])
        mid = (n // 2, n // 2)
        for k in (1, 2, 3, 4):
            pg.draw.circle(surf, RING, mid, int(n / 2 * k / 4), 1)
        x, y, yaw, vx, vy, lpp, beam = st["own"]
        r = float(self.sp["range_m"])
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        pg.draw.line(surf, RING, mid, self.screen(x + r * c, y + r * s), 1)
        for o in st["ships"]:
            for p in o.get("track") or ():
                pg.draw.circle(surf, SENT, [int(v) for v in self.screen(*p)], max(1, n // 200))
            self._ship(pg, surf, *(o[k] for k in ("x", "y", "yaw", "vx", "vy", "l", "b")),
                       ALARM if self.alarm(o) else SHIP)
            if o.get("rescue"):                     # a rescue craft with her blue light on (shiprescue.py)
                at = [int(v) for v in self.screen(o["x"], o["y"])]
                pg.draw.circle(surf, RESCUE, at, max(7, n // 40), 2)
                surf.blit(self.font.render(str(o["id"]).upper(), True, RESCUE), (at[0] + n // 36, at[1] - n // 20))
        self._ship(pg, surf, x, y, yaw, vx, vy, lpp, beam, OWN)
        h = self.font.get_linesize()
        lines = [(f"{r:.0f} m   {'N UP' if self.sp['orientation'] == 'north_up' else 'H UP'}   "
                  f"{self.sp['vector_min']:g} min", OWN)]
        near = sorted((o for o in st["ships"] if o["tcpa"] > 0.0), key=lambda o: o["tcpa"])[:3]
        lines += [(f"{o['id']}  CPA {o['cpa']:.0f} m  {o['tcpa'] / 60.0:.1f} min", ALARM if self.alarm(o) else SHIP)
                  for o in near]
        lines += [(f"{o['id']}: {o['says']}", SENT) for o in st["ships"] if o.get("says")][:2]
        for i, (text, col) in enumerate(lines):
            surf.blit(self.font.render(text, True, col), (4, 2 if i == 0 else n - h * (len(lines) - i) - 2))
        pg.draw.rect(surf, RING, (0, 0, n, n), 1)
        return surf

    def draw(self, surface):
        if self.state is None or self.show == "hidden":
            return
        import pygame
        if self.panel is None:
            self.panel = self._render(pygame)
        surface.blit(self.panel, self.at)


def check(value, where, error):
    """Problems in `displays.radar`."""
    if value in (None, False, True):
        return
    if not isinstance(value, dict):
        error(where, "needs true or a mapping")
        return
    for k in sorted(set(value) - set(DEFAULTS)):
        error(where, f"unknown key {k!r} ({', '.join(DEFAULTS)})")
    sp = spec(value)
    for k in ("range_m", "vector_min", "cpa_alarm_m"):
        if isinstance(sp[k], bool) or not isinstance(sp[k], (int, float)) or sp[k] <= 0:
            error(where, f"{k} must be above 0")
    if sp["orientation"] not in ("north_up", "head_up"):
        error(where, "orientation must be north_up or head_up")
    if sp["show"] not in SHOWS:
        error(where, f"show must be {', '.join(SHOWS)}")
    if not isinstance(sp["rect"], (list, tuple)) or len(sp["rect"]) < 3:
        error(where, "rect needs [x, y, width] in shares of the screen")
