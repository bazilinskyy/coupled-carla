"""The coupled-carla ships as glTF meshes, made with numpy from the hull's particulars (no third-party model):
the hulls of coupledcarla/shipmodel.py, as a tanker (KVLCC2, 320 m) or a container ship (KCS, 230 m: stacks of
40 ft containers on deck in mixed colours, four tiers, the accommodation aft).

    python -m tools.ship_mesh OUT_DIR          # writes SM_CCShip_<Hull>.glb and ship_meshes.json
    python -m tools.ship_mesh OUT_DIR craft    # only the small craft (tools/craft_mesh.py)

The hull is lofted from sections: a parallel middle body (KVLCC2 is full, C_b 0.81), a blunt bow with a bulb and a
stern with a transom above the water; the sections are boxy amidships (a tight bilge) and rounder towards the ends.
On it: a deck with a forecastle, a pipe rack and catwalk, the accommodation aft (five decks, the bridge with wings),
the funnel, masts, the rudder and the propeller, and navigation lights (red port, green starboard, white masthead and
stern). It shows a generic VLCC of KVLCC2's dimensions, not a particular ship. Origin amidships on the waterline,
x forward, y left, z up, metres (the drones' convention: tools/drone_mesh.py writes the glTF axes).
Material slots: Antifouling, Boottop, Hull, Deck, House, Glass, Funnel, FunnelBand, Mast, Rudder, Propeller, NavRed,
NavGreen, NavWhite (tools/ue_ship_assets.py assigns the materials).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from coupledcarla import shipmodel as sm                                  # noqa: E402
from coupledcarla.smallcraft import CRAFT                                 # noqa: E402
from tools.craft_mesh import build_craft                                  # noqa: E402
from tools.drone_mesh import Mesh, box, superellipsoid, tube, write_glb  # noqa: E402

COLOURS = {      # for previews (Unreal gets materials): sRGB 0-1
    "Antifouling": (0.55, 0.13, 0.10), "Boottop": (0.08, 0.08, 0.09), "Hull": (0.13, 0.17, 0.24),
    "Deck": (0.33, 0.45, 0.32), "House": (0.92, 0.92, 0.90), "Glass": (0.10, 0.14, 0.18),
    "Funnel": (0.90, 0.90, 0.88), "FunnelBand": (0.10, 0.25, 0.55), "Mast": (0.75, 0.62, 0.22),
    "Rudder": (0.55, 0.13, 0.10), "Propeller": (0.72, 0.53, 0.25), "NavRed": (1.0, 0.1, 0.1),
    "NavGreen": (0.1, 1.0, 0.2), "NavWhite": (1.0, 1.0, 0.95),
    "BoxRed": (0.62, 0.16, 0.12), "BoxBlue": (0.12, 0.28, 0.55), "BoxGreen": (0.18, 0.42, 0.25),
    "BoxGrey": (0.55, 0.56, 0.57), "BoxWhite": (0.86, 0.86, 0.84), "BoxOrange": (0.85, 0.45, 0.12),
    "HullWhite": (0.90, 0.91, 0.92), "Hatch": (0.42, 0.30, 0.20)}
BOXES = ["BoxRed", "BoxBlue", "BoxGreen", "BoxGrey", "BoxWhite", "BoxOrange"]
STYLES = {"KVLCC2": "tanker", "KCS": "container", "FEEDER": "container", "ROPAX": "ropax", "CRUISE": "cruise",
          "BARGE": "barge", "TUG": "tug", "TANKER": "tanker",
          "LIFEBOAT": "tug", "POLICE_BOAT": "tug", "FIRE_BOAT": "tug"}       # others: tanker
# per style: topside paint, forecastle height (m), bulbous bow, container tiers
STYLE_HULL = {"tanker": ("Hull", 3.0, True, 0), "container": ("Hull", 3.0, True, 4), "ropax": ("HullWhite", 2.0, True, 0),
              "cruise": ("HullWhite", 2.0, True, 0), "barge": ("Hull", 0.0, False, 0), "tug": ("Hull", 1.6, False, 0)}
BOOTTOP_M = 2.0          # black band above the waterline (the light-ballast waterline lies below the design one)


# -- hull form ---------------------------------------------------------------------------------------------------

class HullForm:
    """Half-breadth y(x, z) of a full-form tanker from its particulars. x from midship (forward +), z from the design
    waterline (up +)."""

    def __init__(self, hull, forecastle=3.0, topside="Hull"):
        self.h = hull
        self.forecastle, self.topside = forecastle, topside
        L, B = hull.lpp, hull.beam
        self.L, self.b, self.d, self.fb = L, B / 2, hull.draught, hull.freeboard
        mid = min(0.6, max(0.0, 2.4 * hull.cb - 1.4))          # parallel middle body share: about 0.54 for C_b 0.81
        self.x_fwd = (0.5 * mid + 0.04) * L                     # where the bow starts to narrow
        self.x_aft = -(0.5 * mid - 0.02) * L                    # where the run starts
        self.x_fp = L / 2 + 0.006 * L                           # the stem at the deck (the hull ends at FP + a bit)
        self.x_ap = -L / 2 - 0.012 * L                          # the transom at the deck
        self.loa = self.x_fp - self.x_ap

    def plan(self, x, z):
        """Share (0-1) of the half beam at x, z: 1 in the middle body, falling to the stem and the stern."""
        if self.x_aft <= x <= self.x_fwd:
            return 1.0
        if x > self.x_fwd:              # bow: blunt (a superellipse of exponent 2.3 in plan), finer low down
            t = min(1.0, (x - self.x_fwd) / (self.x_fp - self.x_fwd))
            p = 2.3 - 0.5 * max(0.0, -z / self.d)
            return max(0.0, 1.0 - t ** p) ** (1.0 / p)
        t = min(1.0, (self.x_aft - x) / (self.x_aft - self.x_ap))     # stern: a finer run below, a transom above
        transom = 0.62 * min(1.0, max(0.0, (z + 0.15 * self.d) / (0.15 * self.d + self.fb)))
        p = 2.0 if z > 0 else 1.6
        return transom + (1.0 - transom) * max(0.0, 1.0 - t ** p) ** (1.0 / p)

    def section(self, x, z):
        """Half breadth (m): below the water a superellipse of exponent n (8 amidships: a tight bilge; 2.6 at the
        ends: U-shaped), above it straight sides with a little flare at the bow."""
        b = self.b * self.plan(x, z)
        end = max(0.0, (abs(x) - 0.3 * self.L) / (0.2 * self.L))
        if z < 0:
            n = 8.0 - 5.4 * min(1.0, end)
            return b * max(0.0, 1.0 - (-z / self.d) ** n) ** (1.0 / n)
        flare = 1.0 + (0.06 * min(1.0, end) if x > 0 else 0.0) * z / self.fb
        return min(self.b, b * flare)

    def deck_z(self, x):
        """The deck: the forecastle (3 m on a tanker) higher over the bow."""
        return self.fb + (self.forecastle if x > self.L / 2 - 0.09 * self.L else 0.0)

    def waterline(self, n=200):
        xs = np.linspace(self.x_ap, self.x_fp, n)
        return xs, np.array([self.section(x, 0.0) for x in xs])


def _strip(m, mat, a, b, flip=False):
    """Quads between two polylines a and b (k x 3 each), normals from the quads."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    for i in range(len(a) - 1):
        p = np.array([a[i], a[i + 1], b[i + 1], b[i]])
        nrm = np.cross(p[1] - p[0], p[3] - p[0])
        if np.linalg.norm(nrm) < 1e-9:
            nrm = np.cross(p[2] - p[1], p[3] - p[1])
        nrm = nrm / max(1e-9, np.linalg.norm(nrm))
        idx = [0, 2, 1, 0, 3, 2] if flip else [0, 1, 2, 0, 2, 3]
        m.add(mat, p, np.tile(-nrm if flip else nrm, (4, 1)), [[0, 0], [1, 0], [1, 1], [0, 1]], idx)


def hull_shell(m, f, nx=140):
    """The shell, both sides, with the antifouling / boot-top / topside split, the deck, the transom."""
    # stations: denser at the ends
    u = np.linspace(-1.0, 1.0, nx)
    xs = 0.5 * (f.x_fp + f.x_ap) + 0.5 * f.loa * np.sign(u) * (1.0 - (1.0 - np.abs(u)) ** 1.6)
    boot = min(BOOTTOP_M, 0.45 * f.fb)                  # on a low inland ship the band stays under the deck
    zs = np.unique(np.concatenate([np.linspace(-f.d, 0.0, 18), [boot]]))
    for k in range(len(zs) - 1):
        z0, z1 = zs[k], zs[k + 1]
        mat = "Antifouling" if z1 <= 0 else "Boottop"
        for side in (1, -1):
            a = [(x, side * f.section(x, z0), z0) for x in xs]
            b = [(x, side * f.section(x, z1), z1) for x in xs]
            _strip(m, mat, a, b, flip=side < 0)
    # topsides up to the deck (the forecastle steps up)
    top = [(x, f.deck_z(x)) for x in xs]
    for side in (1, -1):
        a = [(x, side * f.section(x, boot), boot) for x in xs]
        b = [(x, side * f.section(x, min(z, f.fb)), z) for x, z in top]
        _strip(m, f.topside, a, b, flip=side < 0)
    # deck
    a = [(x, -f.section(x, f.fb), z) for x, z in top]
    b = [(x, f.section(x, f.fb), z) for x, z in top]
    _strip(m, "Deck", a, b)
    # transom: the stern's last section, a fan from its centre line
    x = xs[0]
    ring = [(x, f.section(x, z), z) for z in np.linspace(-f.d, f.deck_z(x), 24)]
    ring = ring + [(x, -y, z) for (_, y, z) in ring[::-1]]
    c = np.mean(np.array(ring), axis=0)
    for i in range(len(ring) - 1):
        p = np.array([c, ring[i + 1], ring[i]])
        m.add(f.topside, p, np.tile((-1.0, 0.0, 0.0), (3, 1)), [[0.5, 0.5], [0, 0], [1, 0]], [0, 1, 2])


def superstructure(m, f, decks=5, width=0.72):
    L, B, fb = f.L, 2 * f.b, f.fb
    x0 = f.x_ap + 0.025 * L                          # aft face of the accommodation
    house_l, house_w, deck_h = 0.075 * L, width * B, 2.9
    for k in range(decks):                           # stacked decks, each a little shorter
        lk = house_l * (1 - 0.05 * k)
        box(m, "House", (x0 + lk / 2, 0, fb + deck_h * (k + 0.5)), (lk, house_w, deck_h))
        box(m, "Glass", (x0 + lk + 0.02, 0, fb + deck_h * (k + 0.55)), (0.06, house_w * 0.92, 0.9))
        for side in (1, -1):
            box(m, "Glass", (x0 + lk / 2, side * (house_w / 2 + 0.02), fb + deck_h * (k + 0.55)), (lk * 0.85, 0.06, 0.9))
    zb = fb + deck_h * decks
    bl = 0.6 * house_l                                # the bridge, full width with its wings
    box(m, "House", (x0 + house_l - bl / 2, 0, zb + deck_h / 2), (bl, house_w, deck_h))
    box(m, "House", (x0 + house_l - 3.0, 0, zb + deck_h * 0.75), (4.0, B * 0.98, deck_h * 0.5))      # wings
    box(m, "Glass", (x0 + house_l + 0.03, 0, zb + deck_h * 0.6), (0.06, house_w * 0.96, 1.4))
    box(m, "House", (x0 + house_l - bl / 2, 0, zb + deck_h + 0.3), (bl * 1.05, house_w * 1.02, 0.6))  # roof
    # radar mast on the bridge roof, lights
    top = zb + deck_h + 0.6
    mx = x0 + house_l - bl / 2
    tube(m, "Mast", (mx, 0, top), (mx, 0, top + 9.0), 0.35, 0.25)
    box(m, "Mast", (mx, 0, top + 6.0), (0.4, 7.0, 0.3))
    box(m, "NavWhite", (mx, 0, top + 9.2), (0.6, 0.6, 0.6))
    for side, mat in ((1, "NavRed"), (-1, "NavGreen")):           # y left: port red, starboard green
        box(m, mat, (x0 + house_l - 3.0, side * (B * 0.49 - 0.4), zb + deck_h + 0.2), (0.8, 0.5, 0.6))
    # funnel aft of the house, a band near its top
    fx = x0 + 0.25 * house_l
    fz = zb + deck_h
    tube(m, "Funnel", (fx, 0, fz - 2), (fx - 1.0, 0, fz + 10.0), 3.8, 3.4)
    tube(m, "FunnelBand", (fx - 0.7, 0, fz + 6.0), (fx - 0.85, 0, fz + 8.0), 3.62, 3.58)
    # stern light
    box(m, "NavWhite", (f.x_ap + 0.4, 0, fb + 1.5), (0.4, 0.6, 0.6))
    return {"bridge_x": x0 + house_l, "bridge_z": zb + deck_h, "house_x0": x0, "house_len": house_l}


def deck_gear(m, f):
    L, fb = f.L, f.fb
    x0, x1 = f.x_ap + 0.12 * L, f.L / 2 - 0.1 * L
    box(m, "Mast", ((x0 + x1) / 2, 0, fb + 1.4), (x1 - x0, 1.6, 0.25))             # catwalk
    for y in (-3.0, -1.5, 1.5, 3.0):                                               # pipes along the deck
        tube(m, "Deck", (x0, y, fb + 0.6), (x1, y, fb + 0.6), 0.35, seg=10, caps=False)
    for dx in (-1.5, 1.5):                                                         # manifold pipes and its crane
        tube(m, "Deck", (0.02 * L + dx, -f.b * 0.85, fb + 1.2), (0.02 * L + dx, f.b * 0.85, fb + 1.2), 0.45, seg=10)
    box(m, "Mast", (0.02 * L, 0, fb + 0.5), (5.0, 2 * f.b * 0.85, 1.0))
    tube(m, "Mast", (0.02 * L, f.b * 0.6, fb), (0.02 * L, f.b * 0.6, fb + 12.0), 0.5)
    # foremast with the forward masthead light, anchor windlasses on the forecastle
    fx = f.L / 2 - 0.035 * L
    tube(m, "Mast", (fx, 0, f.deck_z(fx)), (fx, 0, f.deck_z(fx) + 14.0), 0.45, 0.3)
    box(m, "NavWhite", (fx, 0, f.deck_z(fx) + 14.3), (0.6, 0.6, 0.6))
    for y in (-6.0, 6.0):
        box(m, "Mast", (f.L / 2 - 0.02 * L, y, f.deck_z(fx) + 0.9), (3.0, 2.5, 1.8))


def appendages(m, f, bulb=True):
    h = f.h
    span = min(h.h_rudder, 0.95 * f.d)
    chord = h.a_rudder / span                                                        # KVLCC2: 8.65 m (Table 2)
    xr = f.x_ap + 0.01 * f.L + chord / 4                                             # rudder at the stern
    box(m, "Rudder", (xr, 0, -f.d + 0.05 * f.d + span / 2), (chord, max(0.3, 0.14 * chord), span))
    xp = xr + chord / 2 + 0.35 * h.d_prop                                            # propeller ahead of it
    zp = -f.d + h.d_prop / 2 + 0.03 * f.d
    tube(m, "Propeller", (xp - 0.1 * h.d_prop, 0, zp), (xp + 0.12 * h.d_prop, 0, zp), 0.1 * h.d_prop,
         0.11 * h.d_prop)                                                            # hub
    for k in range(4):
        a = k * math.pi / 2 + math.pi / 4
        tip = (xp, h.d_prop / 2 * math.cos(a), zp + h.d_prop / 2 * math.sin(a))
        tube(m, "Propeller", (xp, 0, zp), tip, 0.11 * h.d_prop, 0.06 * h.d_prop, seg=8)
    if bulb:                                                                         # KVLCC2: 7 x 4.6 x 4.6 m
        superellipsoid(m, "Antifouling", (f.x_fp - 0.003 * f.L, 0, -0.62 * f.d),
                       (0.022 * f.L, 0.08 * 2 * f.b, 0.22 * f.d), e1=1.0, e2=1.0)


def containers(m, f, house_end, tiers=4, seed=7):
    """40 ft containers (12.19 x 2.44 x 2.59 m) on deck from just forward of the accommodation to the forecastle,
    in bays of two with a gap for the lashing bridges, as many rows as fit in 92 % of the local beam."""
    rng = np.random.default_rng(seed)
    cl, cw, ch, gap = 12.19, 2.44, 2.59, 0.9
    x = house_end + 3.0
    x_end = f.L / 2 - 0.09 * f.L - 2.0
    n = 0
    while x + cl <= x_end:
        half = min(f.section(x, f.fb), f.section(x + cl, f.fb))
        rows = int((2 * half * 0.92) // (cw + 0.05))
        tiers_here = tiers - (1 if x + cl > x_end - 2 * (cl + gap) else 0)    # lower towards the bow
        for r in range(rows):
            y = (r - (rows - 1) / 2) * (cw + 0.05)
            for t in range(tiers_here):
                box(m, BOXES[int(rng.integers(len(BOXES)))], (x + cl / 2, y, f.fb + 0.4 + ch * (t + 0.5)),
                    (cl - 0.1, cw - 0.04, ch - 0.04))
                n += 1
        x += cl + gap
    return n


def _windows(m, x0, x1, z, half_w, h=0.9):
    """Window bands along both sides of a block (x0..x1) at height z, and across its front at x1."""
    for side in (1, -1):
        box(m, "Glass", ((x0 + x1) / 2, side * (half_w + 0.02), z), (0.94 * (x1 - x0), 0.06, h))
    box(m, "Glass", (x1 + 0.02, 0, z), (0.06, 1.8 * half_w, h))


def _bridge_and_lights(m, f, x_front, z_top, half_w, mast_h):
    """The bridge's wings, a mast on its roof with the masthead light, sidelights, the stern light."""
    box(m, "House", (x_front - 1.5, 0, z_top - 1.0), (3.0, 2 * f.b * 0.98, 1.4))           # wings
    mx = x_front - 0.3 * half_w
    tube(m, "Mast", (mx, 0, z_top), (mx, 0, z_top + mast_h), 0.03 * mast_h + 0.1, 0.02 * mast_h + 0.08)
    box(m, "NavWhite", (mx, 0, z_top + mast_h + 0.25), (0.5, 0.5, 0.5))
    for side, mat in ((1, "NavRed"), (-1, "NavGreen")):
        box(m, mat, (x_front - 1.5, side * (f.b * 0.98 - 0.3), z_top - 0.1), (0.6, 0.4, 0.5))
    box(m, "NavWhite", (f.x_ap + 0.3, 0, f.fb + 1.0), (0.3, 0.5, 0.5))


def ropax(m, f, decks=5):
    """A ro-ro passenger ferry: the superstructure over most of the length (cabins and lounges in window bands),
    the bridge forward on top, the funnel aft, the stern door."""
    L, fb, hw = f.L, f.fb, f.b * 0.96
    x0, x1, dh = f.x_ap + 0.06 * L, f.x_ap + 0.80 * L, 2.8
    for k in range(decks):
        a, b = x0 + 0.01 * L * k, x1 - 0.012 * L * k
        box(m, "House", ((a + b) / 2, 0, fb + dh * (k + 0.5)), (b - a, 2 * hw * (1 - 0.02 * k), dh))
        _windows(m, a, b, fb + dh * (k + 0.55), hw * (1 - 0.02 * k))
    z = fb + dh * decks
    xb = x1 - 0.012 * L * decks
    box(m, "House", (xb - 0.06 * L, 0, z + dh / 2), (0.12 * L, 2 * hw * 0.85, dh))         # bridge deck
    box(m, "Glass", (xb + 0.02, 0, z + dh * 0.6), (0.06, 2 * hw * 0.8, 1.3))
    _bridge_and_lights(m, f, xb, z + dh, hw, 8.0)
    fx = x0 + 0.12 * L
    for y in (-0.25 * hw, 0.25 * hw):                                                    # twin funnels
        tube(m, "Funnel", (fx, y, z), (fx - 1.5, y, z + 9.0), 2.2, 2.0)
        tube(m, "FunnelBand", (fx - 1.1, y, z + 6.5), (fx - 1.3, y, z + 8.0), 2.06, 2.03)
    box(m, "Hull", (f.x_ap + 0.2, 0, fb / 2 + 1.0), (0.3, 0.55 * 2 * f.b, fb + 2.0))       # stern door
    return {"bridge_x": xb, "bridge_z": z + dh, "house_x0": x0, "house_len": x1 - x0}


def cruise(m, f, decks=11):
    """A cruise ship: a tall superstructure in tiers of balconies and windows, lifeboats along its sides, the
    bridge forward, the funnel aft."""
    L, fb, hw = f.L, f.fb, f.b * 0.99
    x0, x1, dh = f.x_ap + 0.04 * L, f.x_ap + 0.88 * L, 2.9
    for k in range(decks):
        a = x0 + 0.004 * L * k
        b = x1 - (0.006 * L * k if k < decks - 3 else 0.012 * L * k)
        w = hw * (1 - 0.012 * k)
        box(m, "House", ((a + b) / 2, 0, fb + dh * (k + 0.5)), (b - a, 2 * w, dh))
        _windows(m, a, b, fb + dh * (k + 0.5), w, h=1.4 if 3 <= k < decks - 2 else 0.9)
    for k in range(10):                                                                  # lifeboats (deck 4)
        x = x0 + 0.15 * L + k * 0.06 * L
        for side in (1, -1):
            box(m, "BoxOrange", (x, side * (hw + 1.4), fb + dh * 3.4), (0.04 * L, 3.2, 2.6))
    z = fb + dh * decks
    xb = x1 - 0.012 * L * decks
    _bridge_and_lights(m, f, xb, z, hw, 10.0)
    fx = x0 + 0.14 * L
    box(m, "Funnel", (fx, 0, z + 5.5), (0.07 * L, 0.32 * 2 * hw, 11.0))
    box(m, "FunnelBand", (fx, 0, z + 9.5), (0.072 * L, 0.33 * 2 * hw, 1.8))
    return {"bridge_x": xb, "bridge_z": z, "house_x0": x0, "house_len": x1 - x0}


def barge(m, f):
    """An inland motor cargo vessel: hatch covers over the hold from the bow to the accommodation, the
    accommodation aft with the wheelhouse raised above it, a small exhaust, the mast forward."""
    L, fb, b = f.L, f.fb, f.b
    hx0, hx1 = f.x_ap + 0.14 * L, f.x_fp - 0.07 * L
    box(m, "Hatch", ((hx0 + hx1) / 2, 0, fb + 0.8), (hx1 - hx0, 2 * b * 0.86, 1.6))       # hatch covers
    for k in range(1, 12):                                                               # their seams
        x = hx0 + k * (hx1 - hx0) / 12
        box(m, "Mast", (x, 0, fb + 1.62), (0.15, 2 * b * 0.86, 0.06))
    ax0, ax1 = f.x_ap + 0.01 * L, f.x_ap + 0.12 * L
    box(m, "House", ((ax0 + ax1) / 2, 0, fb + 1.3), (ax1 - ax0, 2 * b * 0.84, 2.6))      # accommodation
    _windows(m, ax0, ax1, fb + 1.5, b * 0.84)
    wx = ax1 - 2.5
    box(m, "House", (wx, 0, fb + 2.6 + 2.6), (4.2, 2 * b * 0.6, 2.4))                   # wheelhouse, raised
    tube(m, "Mast", (wx, 0, fb + 2.6), (wx, 0, fb + 4.0), 0.6, 0.6)                    # its column
    for side in (1, -1):
        box(m, "Glass", (wx, side * (b * 0.6 + 0.02), fb + 5.4), (3.8, 0.06, 1.2))
    box(m, "Glass", (wx + 2.12, 0, fb + 5.4), (0.06, 2 * b * 0.56, 1.2))
    tube(m, "Funnel", (ax0 + 2.0, b * 0.5, fb + 2.6), (ax0 + 2.0, b * 0.5, fb + 5.0), 0.35)
    mx = f.x_fp - 0.04 * L                                                               # foremast
    tube(m, "Mast", (mx, 0, fb), (mx, 0, fb + 6.0), 0.15, 0.1)
    box(m, "NavWhite", (mx, 0, fb + 6.2), (0.35, 0.35, 0.35))
    for side, mat in ((1, "NavRed"), (-1, "NavGreen")):
        box(m, mat, (wx, side * (b * 0.6 + 0.2), fb + 6.3), (0.4, 0.3, 0.4))
    box(m, "NavWhite", (f.x_ap + 0.3, 0, fb + 1.2), (0.3, 0.4, 0.4))
    return {"bridge_x": wx + 2.1, "bridge_z": fb + 6.4, "house_x0": ax0, "house_len": ax1 - ax0}


def tug(m, f):
    """A harbour tug: a deckhouse forward of midship, the wheelhouse on it with windows all round, fenders along
    the sheer and a thick bow fender, the towing winch and staple aft, twin exhausts."""
    L, fb, b = f.L, f.fb, f.b
    x0, x1 = -0.12 * L, 0.22 * L
    box(m, "House", ((x0 + x1) / 2, 0, fb + 1.4), (x1 - x0, 2 * b * 0.66, 2.8))
    _windows(m, x0, x1, fb + 1.6, b * 0.66)
    wx0, wx1 = 0.02 * L, 0.2 * L
    box(m, "House", ((wx0 + wx1) / 2, 0, fb + 2.8 + 1.4), (wx1 - wx0, 2 * b * 0.6, 2.8))
    for side in (1, -1):
        box(m, "Glass", ((wx0 + wx1) / 2, side * (b * 0.6 + 0.02), fb + 4.5), (0.9 * (wx1 - wx0), 0.06, 1.4))
    for x in (wx0 - 0.02, wx1 + 0.02):
        box(m, "Glass", (x, 0, fb + 4.5), (0.06, 2 * b * 0.56, 1.4))
    xs = np.linspace(f.x_ap + 0.5, f.x_fp - 0.5, 40)                                     # sheer fender
    for side in (1, -1):
        for xa, xb in zip(xs[:-1], xs[1:]):
            tube(m, "Boottop", (xa, side * f.section(xa, fb), fb - 0.3), (xb, side * f.section(xb, fb), fb - 0.3),
                 0.35, seg=8, caps=False)
    superellipsoid(m, "Boottop", (f.x_fp - 0.4, 0, fb - 0.6), (1.2, 0.5 * b, 1.4), e1=1.0, e2=1.0)
    box(m, "Mast", (-0.3 * L, 0, fb + 0.8), (2.4, 3.0, 1.6))                             # towing winch
    box(m, "Mast", (-0.4 * L, 0, fb + 2.0), (0.4, 2 * b * 0.7, 0.4))                     # towing staple
    for y in (-0.3 * b, 0.3 * b):
        tube(m, "Funnel", (x0 + 1.0, y, fb + 2.8), (x0 + 0.6, y, fb + 6.5), 0.35, 0.3)
    _bridge_and_lights(m, f, wx1, fb + 5.6, b * 0.6, 5.0)
    return {"bridge_x": wx1, "bridge_z": fb + 5.6, "house_x0": x0, "house_len": x1 - x0}


def build_ship(hull, style=None):
    """The mesh of a hull: style tanker (a pipe deck) or container (stacks of containers); default by name."""
    style = style or STYLES.get(hull.name, "tanker")
    topside, forecastle, bulb, tiers = STYLE_HULL[style]
    f = HullForm(hull, forecastle=forecastle, topside=topside)
    m = Mesh()
    hull_shell(m, f)
    if style == "container":
        small = hull.lpp < 180.0                                         # a feeder: five decks, three tiers
        info = superstructure(m, f, decks=5 if small else 7, width=0.8)
        info["containers"] = containers(m, f, info["house_x0"] + info["house_len"], tiers=3 if small else tiers)
    elif style in ("ropax", "cruise", "barge", "tug"):
        info = {"ropax": ropax, "cruise": cruise, "barge": barge, "tug": tug}[style](m, f)
    else:
        info = superstructure(m, f)
        deck_gear(m, f)
    info["style"] = style
    appendages(m, f, bulb=bulb)
    info.update({"loa": f.loa, "x_ap": f.x_ap, "x_fp": f.x_fp, "freeboard": f.fb, "draught": f.d,
                 "beam": 2 * f.b})
    return m, f, info


SHIPS = ("KVLCC2", "KCS", "ROPAX", "BARGE", "TUG", "FEEDER", "CRUISE", "TANKER")
SMALL = {c.name: c for c in CRAFT.values()}


def build(out_dir, hulls=(*SHIPS, *SMALL)):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    info = {}
    for name in hulls:
        m, f, meta = build_craft(SMALL[name]) if name in SMALL else build_ship(sm.preset(name))
        meta["triangles"] = write_glb(m, out / f"SM_CCShip_{name}.glb")
        info[name] = meta
        print(f"{name}: {meta['triangles']} triangles, Loa {meta['loa']:.1f} m")
    (out / "ship_meshes.json").write_text(json.dumps(info, indent=1))
    return info


if __name__ == "__main__":
    build(sys.argv[1] if len(sys.argv) > 1 else "build/ships", *([tuple(SMALL)] if "craft" in sys.argv[2:] else []))
