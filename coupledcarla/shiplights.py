"""The navigation lights of ships under way by the collision regulations (COLREGs), as seen from a ship's bridge or
deck: which lights a ship of her length carries, over which arcs they show, and how far they reach in the visibility
of the trial. The picture of a participant's ship (at the host's window, at a station, in saved frames) draws them over
the camera's image, as a light kilometres away is smaller than a pixel of it.

    ships:
      lights: auto            # from sunset to sunrise and in restricted visibility | true always | false never

From the rules:
- Rule 20: from sunset to sunrise, and in restricted visibility. The rule gives no number for that: here a visibility
  under 1,000 m or rain of 2.5 mm/h or more, as for the cars (nightlights.py); our choice. Sunset: the sun's centre
  0.833 deg under the horizon.
- Rule 21, the arcs: masthead 225 deg ahead (to 22.5 deg abaft the beam on both sides), sidelights 112.5 deg each,
  green to starboard and red to port, sternlight 135 deg astern.
- Rule 22, the ranges by length (RANGES_NM). Rule 23: a second masthead light, abaft of and higher than the forward one,
  from 50 m; below that one.
- Annex I: the least intensity for a range, I = 3.43e6 T D^2 K^-D with T = 2e-7 lux and K = 0.8 (a meteorological
  visibility of about 13 nautical miles). Every lamp here is as bright as that and no brighter. In other visibility K
  is 0.05^(1/V): the visibility V is where 5 % of the light is left. The forward light's height above the hull (the
  breadth, 6 to 12 m), its place (within a quarter of the length from the stem) and the distance between the masthead
  lights (half the length, at most 100 m); the sidelights at most at three quarters of its height. Section 9: ahead a
  sidelight is cut off between 1 and 3 deg outside its arc, here at 2, so that both show from dead ahead; the other
  arcs end sharply here (there: within 5 deg).
Our choices: the after masthead light 4.5 m higher or more, the places within those limits, the size a light is drawn.
A ship at anchor (`lies`, ships.py) shows rule 30's all-round white lights instead, a moored one none.
Not here: the lights for towing, fishing, pilots or a ship aground, the exemptions of inland rules (a barge
shows the lights of a sea-going ship of her length), and what hides a light besides other ships' hulls (buildings,
quays, superstructures).
"""
import math

from .ehmi_design import project
from .nightlights import FOG_LIGHTS_M, RAIN_LIGHTS_MMH, visibility_from_fog

NM = 1852.0
K_CLEAR = 0.8
SUNSET_DEG = -0.833
RANGES_NM = [                   # rule 22: (from this length, masthead, sidelights, sternlight)
    (50.0, 6.0, 3.0, 3.0), (20.0, 5.0, 2.0, 2.0), (12.0, 3.0, 2.0, 2.0), (0.0, 2.0, 1.0, 2.0)]
WHITE, RED, GREEN = (255, 248, 225), (255, 40, 30), (40, 255, 90)
BLUE, BLUE_HZ, BLUE_NM = (70, 110, 255), 2.0, (3.0, 1.0)
SPILL_DEG = 2.0                 # how far a sidelight shows past dead ahead
LAMP_M = 0.3                    # a lamp seen from close by


def fit(length, beam, freeboard, bridge_x, bridge_up):
    """[(name, forward, starboard, up, rgb, arc from, arc to, range nm)] in m from amidships on the waterline; the arc in
    degrees clockwise from ahead. bridge_x, bridge_up: the eye on her bridge (shippilot.bridge_eye)."""
    mast_nm, side_nm, stern_nm = next(r[1:] for r in RANGES_NM if length >= r[0])
    over = min(12.0, max(6.0, beam))
    two = length >= 50.0
    fx, fup = (0.465 * length, freeboard + over) if two else (bridge_x - 1.0, max(bridge_up + 6.0, freeboard + over))
    out = [("masthead", fx, 0.0, fup, WHITE, -112.5, 112.5, mast_nm)]
    if two:
        out.append(("masthead aft", min(bridge_x - 1.0, fx - min(100.0, 0.5 * length)), 0.0,
                    max(bridge_up + 10.9, fup + 4.5), WHITE, -112.5, 112.5, mast_nm))
    side_up = min(bridge_up + 1.0, freeboard + 0.75 * (fup - freeboard))
    out += [("green", bridge_x - 3.0, 0.47 * beam, side_up, GREEN, -SPILL_DEG, 112.5, side_nm),
            ("red", bridge_x - 3.0, -0.47 * beam, side_up, RED, -112.5, SPILL_DEG, side_nm),
            ("stern", -0.5 * length, 0.0, freeboard + 1.5, WHITE, 112.5, 247.5, stern_nm)]
    return out


def lying(length, beam, freeboard, how):
    """The lights of a ship that lies still, rows as fit()'s. At anchor (rule 30): an all-round white light forward, and
    from 50 m a second one aft, lower than the first (Annex I 2(k): the forward one 4.5 m higher and, from 50 m, at least
    6 m above the hull); seen as far as rule 22's all-round lights. Moored to a quay: none, the rules ask for none there."""
    if how != "anchored":
        return []
    nm = 3.0 if length >= 50.0 else 2.0
    if length < 50.0:
        return [("anchor", 0.3 * length, 0.0, freeboard + max(2.0, min(6.0, beam)), WHITE, -180.0, 180.0, nm)]
    up = freeboard + max(10.5, min(12.0, beam))
    return [("anchor", 0.465 * length, 0.0, up, WHITE, -180.0, 180.0, nm),
            ("anchor aft", -0.45 * length, 0.0, up - 4.5, WHITE, -180.0, 180.0, nm)]


def blue(length, freeboard, bridge_x, bridge_up, night):
    """The blue flashing light of a rescue craft (shiprescue.py), a row as fit()'s: all round, above the wheelhouse. How
    far it shows by night and by day is our choice."""
    return "blue", round(bridge_x - 1.5, 2), 0.0, round(bridge_up + 2.5, 2), BLUE, -180.0, 180.0, \
        BLUE_NM[0 if night else 1]


def flashes(name, t):
    """Whether a light is lit at time t: the blue one flashes."""
    return name != "blue" or (t * BLUE_HZ) % 1.0 < 0.5


def transmissivity(visibility_m):
    """K, the share of light left after a nautical mile; None: Annex I's 0.8."""
    if visibility_m is None:
        return K_CLEAR
    return min(K_CLEAR, 0.05 ** (NM / max(1.0, float(visibility_m))))


def strength(distance_m, range_nm, k=K_CLEAR):
    """The light at the eye over the least one that is seen: 1 at range_nm in Annex I's visibility."""
    d = max(distance_m, 1.0) / NM
    return (range_nm / d) ** 2 * k ** d / K_CLEAR ** range_nm


def lit(weather, mode="auto"):
    """(whether ships show their lights, the visibility in m or None) for a carla.WeatherParameters."""
    vis = visibility_from_fog(getattr(weather, "fog_density", 0.0))
    if mode in (True, "on"):
        return True, vis
    if mode in (False, None, "off"):
        return False, vis
    dark = float(getattr(weather, "sun_altitude_angle", 90.0)) < SUNSET_DEG
    rain = float(getattr(weather, "precipitation", 0.0) or 0.0) / 20.0 >= RAIN_LIGHTS_MMH
    return dark or rain or (vis is not None and vis < FOG_LIGHTS_M), vis


def _hidden(eye, p, ship):
    """Whether another ship's hull (a box up to her deck) stands between the eye and the point."""
    c, s = math.cos(math.radians(ship["yaw"])), math.sin(math.radians(ship["yaw"]))

    def local(q):
        dx, dy = q[0] - ship["x"], q[1] - ship["y"]
        return dx * c + dy * s, -dx * s + dy * c, q[2] - ship["z"]
    a, b = local(eye), local(p)
    lo, hi = 0.0, 1.0
    for i, (m0, m1) in enumerate(((-ship["l"] / 2, ship["l"] / 2), (-ship["b"] / 2, ship["b"] / 2), (-50.0, ship["fb"]))):
        d = b[i] - a[i]
        if abs(d) < 1e-9:
            if not m0 <= a[i] <= m1:
                return False
            continue
        t0, t1 = sorted(((m0 - a[i]) / d, (m1 - a[i]) / d))
        lo, hi = max(lo, t0), min(hi, t1)
    return hi > lo


def seen(ships, eye, k=K_CLEAR, own=None):
    """[(x, y, z, rgb, strength, ship id, light)] of the lights that show at the eye (CARLA x, y, z). ships: {id, x, y,
    z (waterline), yaw, l, b, fb, lights: fit()'s rows}; own: the id of the ship the eye is on (she hides nothing)."""
    out = []
    for o in ships:
        c, s = math.cos(math.radians(o["yaw"])), math.sin(math.radians(o["yaw"]))
        for name, fwd, stb, up, rgb, a0, a1, nm in o["lights"]:
            p = (o["x"] + fwd * c - stb * s, o["y"] + fwd * s + stb * c, o["z"] + up)
            bearing = math.degrees(math.atan2(eye[1] - p[1], eye[0] - p[0])) - o["yaw"]
            if (bearing - a0) % 360.0 > a1 - a0:
                continue
            e = strength(math.dist(p, eye), nm, k)
            if e >= 1.0 and not any(_hidden(eye, p, q) for q in ships if q is not o and q["id"] != own):
                out.append((*p, tuple(rgb), e, o["id"], name))
    return out


class Overlay:
    """Draws the lights of the host's newest message over a picture. Between two messages the ships go on at their
    speeds."""

    def __init__(self):
        self.msg, self.t = None, 0.0

    def on_message(self, msg, t):
        self.msg, self.t = msg, t

    def now(self, t):
        dt = max(0.0, min(1.0, t - self.t))
        return [dict(o, x=o["x"] + o["vx"] * dt, y=o["y"] + o["vy"] * dt) for o in self.msg["ships"]]

    def draw(self, surface, cam, fov, t):
        """cam: (x, y, z, pitch, yaw, roll) of the camera."""
        if not self.msg:
            return
        import pygame
        size = surface.get_size()
        f = size[0] / (2.0 * math.tan(math.radians(fov) / 2.0))
        cores = []
        for x, y, z, rgb, e, _, name in seen(self.now(t), cam[:3], self.msg["k"], self.msg.get("own")):
            if not flashes(name, t):
                continue
            at = project((x, y, z), cam, size, fov)
            if at is None or not (0 <= at[0] < size[0] and 0 <= at[1] < size[1]):
                continue
            r = max(1.0 + min(1.0, 0.3 * math.log10(e)), f * LAMP_M / 2 / at[2]) * size[1] / 720.0
            g = int(3 * r) + 1
            glow = pygame.Surface((2 * g + 1, 2 * g + 1))
            share = min(1.0, 0.15 + 0.15 * math.log10(e))
            for q in range(g, 0, -1):
                w = share * 0.5 * (1.0 - q / (g + 1.0)) ** 2
                pygame.draw.circle(glow, tuple(int(v * w) for v in rgb), (g, g), q)
            surface.blit(glow, (int(at[0]) - g, int(at[1]) - g), special_flags=pygame.BLEND_RGB_ADD)
            cores.append((rgb == WHITE, rgb, (int(at[0]), int(at[1])), max(1, int(round(r)))))
        for _, rgb, at, r in sorted(cores, reverse=True):          # the sidelights last: their colour tells her heading
            pygame.draw.circle(surface, rgb, at, r)
