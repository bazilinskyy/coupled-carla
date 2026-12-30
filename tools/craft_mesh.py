"""The small craft of coupledcarla/smallcraft.py as glTF meshes, made with numpy from their particulars (no third-party
model): a private motor yacht with a flybridge, a water taxi, a RIB, a sailing yacht, a rowing boat and an uncrewed
workboat. The sails and the oars move, so smallcraft.lines draws those. Called by tools/ship_mesh.py; the same axes (origin amidships on the waterline, x forward, y left, z up,
metres) and material slots, so tools/ue_ship_assets.py imports them like the ships.

CARLA sets an actor's scale back to 1 whenever it is moved, so the cubes of the `shapes` look only hold for boats that
lie still: with these meshes on the server a craft under way looks like a boat.
"""
import numpy as np

from tools.drone_mesh import Mesh, box, sphere, tube

# craft: topside paint, deck, the bow's rise of the sheer (share of the freeboard), the transom's width (share of the beam),
# where the hull starts to narrow (share of the length from amidships), the chine's height and width
STYLE = {"motor_yacht": ("HullWhite", "Hatch", 0.45, 0.92, 0.02, (0.12, 0.88)),
         "water_taxi": ("BoxOrange", "BoxGrey", 0.35, 0.95, 0.10, (0.10, 0.90)),
         "rib": ("Hull", "BoxGrey", 0.45, 0.80, 0.10, (0.08, 0.85)),
         "yacht": ("HullWhite", "Hatch", 0.25, 0.62, -0.10, (-0.05, 0.80)),
         "rowing_boat": ("Hatch", "Hatch", 0.45, 0.55, -0.05, (0.02, 0.75)),
         "workboat": ("BoxOrange", "BoxGrey", 0.30, 0.95, 0.18, (0.05, 0.92))}


def quad(m, mat, p):
    """A four-cornered face seen from both sides."""
    p = np.asarray(p, float)
    n = np.cross(p[2] - p[0], p[3] - p[1])
    n = n / max(1e-9, np.linalg.norm(n))
    uv = [[0, 0], [1, 0], [1, 1], [0, 1]]
    m.add(mat, p, np.tile(n, (4, 1)), uv, [0, 1, 2, 0, 2, 3])
    m.add(mat, p, np.tile(-n, (4, 1)), uv, [0, 2, 1, 0, 3, 2])


def cabin(m, mat, x0, x1, z0, z1, w0, w1, rake=(0.0, 0.0), glass=None):
    """A deckhouse from x0 to x1 and z0 to z1, half as wide as w0 below and w1 above; rake: how far its front and its back lean
    in at the top; glass: (share from, share to) of its height as a band of windows all round."""
    def ring(s, out=0.0):
        z, w = z0 + s * (z1 - z0), w0 + s * (w1 - w0) + out
        a, b = x0 + s * rake[1] - out, x1 - s * rake[0] + out
        return np.array([(a, -w, z), (b, -w * 0.88, z), (b, w * 0.88, z), (a, w, z)])
    lo, hi = ring(0), ring(1)
    for k in range(4):
        quad(m, mat, [lo[k], lo[(k + 1) % 4], hi[(k + 1) % 4], hi[k]])
    quad(m, mat, hi)
    if glass:
        lo, hi = ring(glass[0], 0.02), ring(glass[1], 0.02)
        for k in range(4):
            a, b = lo[k] * 0.96 + lo[(k + 1) % 4] * 0.04, lo[k] * 0.04 + lo[(k + 1) % 4] * 0.96
            c, d = hi[k] * 0.04 + hi[(k + 1) % 4] * 0.96, hi[k] * 0.96 + hi[(k + 1) % 4] * 0.04
            quad(m, "Glass", [a, b, c, d])


class Lines:
    """The hull's lines: the keel, the chine and the sheer along her length."""

    def __init__(self, c):
        self.c = c
        self.paint, self.deck, self.rise, self.stern, self.narrow, (self.zc, self.wc) = STYLE[c.craft]
        self.L, self.b = c.lpp, c.beam / 2

    def share(self, x, p=2.2):
        """Of the half beam at x: the transom's at the stern, full amidships, nothing at the stem."""
        x0 = self.narrow * self.L
        if x >= x0:
            return max(0.0, 1.0 - ((x - x0) / (self.L / 2 - x0)) ** p)
        return self.stern + (1.0 - self.stern) * (1.0 - ((x0 - x) / (x0 + self.L / 2)) ** 2)

    def sheer(self, x):
        t = max(0.0, x / (self.L / 2))
        return self.c.freeboard * (1.0 + self.rise * t ** 2)

    def section(self, x):
        """(half breadth, height) of the keel, the chine and the sheer; the stem rises over the last quarter."""
        t = max(0.0, (x - 0.25 * self.L) / (0.25 * self.L))
        keel = -self.c.draught * (0.55 if self.c.craft == "yacht" else 0.9) * (1.0 - t ** 1.6) + t ** 1.6 * 0.25 * self.sheer(x)
        chine = max(keel, self.zc * self.c.freeboard + 0.45 * self.c.freeboard * t ** 1.5)
        s = self.share(x)
        return [(0.0, keel), (self.b * self.wc * self.share(x, 1.7) if s else 0.0, chine), (self.b * s, self.sheer(x))]


def hull(m, f, n=36):
    xs = -f.L / 2 + f.L * (1.0 - (1.0 - np.linspace(0.0, 1.0, n)) ** 1.35)
    rows = [f.section(x) for x in xs]
    for i in range(n - 1):
        for side in (1, -1):
            p = [[(xs[j], side * y, z) for y, z in rows[j]] for j in (i, i + 1)]
            quad(m, "Boottop", [p[0][0], p[1][0], p[1][1], p[0][1]])
            quad(m, f.paint, [p[0][1], p[1][1], p[1][2], p[0][2]])
            a, b = p[0][2], p[1][2]                              # a rubbing strake along the sheer
            quad(m, "House", [(a[0], a[1] * 1.012, a[2] - 0.09), (b[0], b[1] * 1.012, b[2] - 0.09),
                              (b[0], b[1] * 1.012, b[2]), (a[0], a[1] * 1.012, a[2])])
        d = [0.10 if f.c.craft != "rowing_boat" else 0.5 * f.sheer(xs[j]) for j in (i, i + 1)]     # the deck lies lower
        quad(m, f.deck, [(xs[i], -rows[i][2][0], rows[i][2][1] - d[0]), (xs[i + 1], -rows[i + 1][2][0], rows[i + 1][2][1] - d[1]),
                         (xs[i + 1], rows[i + 1][2][0], rows[i + 1][2][1] - d[1]), (xs[i], rows[i][2][0], rows[i][2][1] - d[0])])
    r = rows[0]
    quad(m, f.paint, [(xs[0], -r[1][0], r[1][1]), (xs[0], r[1][0], r[1][1]), (xs[0], r[2][0], r[2][1]), (xs[0], -r[2][0], r[2][1])])
    quad(m, "Boottop", [(xs[0], 0, r[0][1]), (xs[0], r[1][0], r[1][1]), (xs[0], 0, r[1][1]), (xs[0], -r[1][0], r[1][1])])


def rail(m, f, x0, x1, h, n=7, inset=0.12, r=0.018):
    """A pulpit: stanchions and a rail round the bow from x0 to x1."""
    xs = np.linspace(x0, x1, n)
    for side in (1, -1):
        top = [(x, side * max(0.0, f.b * f.share(x) - inset), f.sheer(x) + h) for x in xs]
        for k, p in enumerate(top):
            tube(m, "Mast", (p[0], p[1], p[2] - h - 0.05), p, r, seg=6)
            if k:
                tube(m, "Mast", top[k - 1], p, r, seg=6)


def lights(m, f, x, z, top, y=None):
    """Side lights at x, z and the white one at top. y: half the width of what carries them there (a cabin's or a
    console's side), else the deck's edge."""
    y = f.b * f.share(x) * 0.8 if y is None else y
    for side, mat in ((1, "NavRed"), (-1, "NavGreen")):
        box(m, mat, (x, side * y, z), (0.12, 0.10, 0.08))
    sphere(m, "NavWhite", top, 0.05, nu=8, nv=6)


def person(m, x, y, z, coat, seated=False):
    h = 0.55 if seated else 0.95
    if not seated:
        box(m, "Hull", (x, y, z + 0.4), (0.22, 0.34, 0.8))
        z += 0.8
    box(m, coat, (x, y, z + h * 0.32), (0.26, 0.44, h * 0.62))
    sphere(m, "BoxOrange", (x, y, z + h * 0.62 + 0.15), 0.12, nu=8, nv=6)


def motor_yacht(m, f):
    L, b, d = f.L, f.b, f.c.freeboard
    cabin(m, "HullWhite", -0.24 * L, 0.20 * L, d - 0.1, d + 1.15, 0.80 * b, 0.70 * b, rake=(1.5, 0.1), glass=(0.40, 0.88))
    cabin(m, "HullWhite", 0.12 * L, 0.36 * L, d, d + 0.42, 0.52 * b, 0.42 * b, rake=(0.9, 0.0))           # the foredeck's trunk
    z = d + 1.15                                                                              # the flybridge on the saloon's roof
    box(m, "HullWhite", (-0.115 * L, 0, z + 0.05), (0.42 * L, 1.62 * b, 0.12))
    for side in (1, -1):
        box(m, "HullWhite", (-0.13 * L, side * 0.76 * b, z + 0.32), (0.36 * L, 0.07, 0.5))
    cabin(m, "HullWhite", 0.045 * L, 0.085 * L, z, z + 0.72, 0.76 * b, 0.62 * b, rake=(0.35, 0.0))
    quad(m, "Glass", [(0.068 * L, -0.60 * b, z + 0.72), (0.068 * L, 0.60 * b, z + 0.72), (0.05 * L, 0.55 * b, z + 0.95), (0.05 * L, -0.55 * b, z + 0.95)])
    box(m, "Hatch", (-0.16 * L, 0, z + 0.3), (1.0, 1.3 * b, 0.4))                                   # the bench
    for side in (1, -1):                                                                      # the radar arch
        tube(m, "HullWhite", (-0.27 * L, side * 0.78 * b, z), (-0.21 * L, side * 0.62 * b, z + 1.75), 0.10, seg=8)
        tube(m, "Mast", (-0.44 * L, side * 0.72 * b, d - 0.1), (-0.32 * L, side * 0.72 * b, z), 0.03, seg=6)
    box(m, "HullWhite", (-0.21 * L, 0, z + 1.78), (0.45, 1.34 * b, 0.12))
    tube(m, "House", (-0.21 * L, 0, z + 1.84), (-0.21 * L, 0, z + 2.05), 0.28, seg=14)
    box(m, "Hatch", (-0.515 * L, 0, 0.28), (0.05 * L, 1.6 * b, 0.10))                                # the bathing platform
    rail(m, f, 0.10 * L, 0.485 * L, 0.62)
    lights(m, f, 0.03 * L, z + 0.4, (-0.21 * L, 0, z + 2.5), y=0.80 * b)


def water_taxi(m, f):
    L, b, d = f.L, f.b, f.c.freeboard
    cabin(m, "House", -0.30 * L, 0.18 * L, d - 0.1, d + 1.35, 0.82 * b, 0.70 * b, rake=(0.8, 0.1), glass=(0.38, 0.86))
    box(m, "BoxOrange", (-0.09 * L, 0, d + 1.30), (0.40 * L, 1.45 * b, 0.10))
    tube(m, "Mast", (-0.12 * L, 0, d + 1.3), (-0.12 * L, 0, d + 2.1), 0.03, seg=6)
    rail(m, f, 0.24 * L, 0.47 * L, 0.5, n=4)
    lights(m, f, 0.06 * L, d + 0.9, (-0.12 * L, 0, d + 2.15), y=0.74 * b)


def rib(m, f):
    L, b, d = f.L, f.b, f.c.freeboard
    xs = np.linspace(-0.5 * L, 0.485 * L, 16)
    for side in (1, -1):                                                                      # the tubes, up over the bow
        p = [(x, side * max(0.0, b * f.share(x) - 0.10), f.sheer(x) - 0.12) for x in xs]
        for a, c in zip(p, p[1:]):
            tube(m, "BoxOrange", a, c, 0.24, seg=10)
    cabin(m, "House", -0.10 * L, 0.04 * L, d - 0.1, d + 0.75, 0.38, 0.32, rake=(0.25, 0.0))
    box(m, "Hull", (-0.20 * L, 0, d + 0.2), (0.7, 0.5, 0.5))
    person(m, -0.13 * L, 0.0, d - 0.05, "Hull")
    box(m, "Hull", (-0.52 * L, 0, d + 0.25), (0.45, 0.45, 0.9))                                    # the outboard engine
    lights(m, f, -0.04 * L, d + 0.6, (-0.42 * L, 0, d + 1.6), y=0.34)
    tube(m, "Mast", (-0.42 * L, 0, d), (-0.42 * L, 0, d + 1.55), 0.03, seg=6)


def yacht(m, f):
    L, b, d = f.L, f.b, f.c.freeboard
    cabin(m, "HullWhite", -0.08 * L, 0.24 * L, d - 0.1, d + 0.45, 0.62 * b, 0.48 * b, rake=(0.9, 0.1), glass=(0.35, 0.8))
    mast, top = 0.08 * L, 1.35 * L                          # smallcraft.lines draws the sails there, set to the wind
    tube(m, "Mast", (mast, 0, d), (mast, 0, top), 0.07, 0.05, seg=8)
    for p in ((0.49 * L, 0, f.sheer(0.49 * L)), (-0.49 * L, 0, d), (mast, 0.9 * b, d), (mast, -0.9 * b, d)):
        tube(m, "Mast", p, (mast, 0, top - 0.3), 0.012, seg=5)
    person(m, -0.32 * L, -0.35 * b, d - 0.2, "BoxRed", seated=True)
    rail(m, f, 0.36 * L, 0.47 * L, 0.55, n=3)
    lights(m, f, 0.40 * L, f.sheer(0.4 * L), (mast, 0, top + 0.1))
    quad(m, "Boottop", [(-0.10 * L, 0, -0.3), (0.08 * L, 0, -0.3), (0.05 * L, 0, -f.c.draught), (-0.09 * L, 0, -f.c.draught)])     # the keel


def rowing_boat(m, f):
    L, b, d = f.L, f.b, f.c.freeboard
    for x in (-0.28 * L, 0.0, 0.22 * L):
        box(m, "Hatch", (x, 0, 0.8 * d), (0.25, 1.8 * b * f.share(x), 0.05))
    person(m, 0.0, 0.0, 0.85 * d, "BoxBlue", seated=True)                      # smallcraft.lines draws the oars, in time with the strokes


def workboat(m, f):
    L, b, d = f.L, f.b, f.c.freeboard
    cabin(m, "House", -0.32 * L, -0.06 * L, d - 0.1, d + 0.8, 0.55 * b, 0.45 * b, rake=(0.3, 0.1))
    tube(m, "Mast", (-0.18 * L, 0, d + 0.8), (-0.18 * L, 0, d + 2.4), 0.05, seg=8)
    box(m, "House", (-0.18 * L, 0, d + 1.9), (0.12, 1.2, 0.12))                                     # the radar
    sphere(m, "Glass", (-0.18 * L, 0, d + 2.2), 0.14, nu=10, nv=8)                                # the camera
    box(m, "BoxBlue", (0.15 * L, 0, d + 0.2), (1.2, 1.2 * b, 0.5))                                   # her load
    rail(m, f, 0.20 * L, 0.46 * L, 0.6, n=4)
    lights(m, f, -0.12 * L, d + 0.7, (-0.18 * L, 0, d + 2.5), y=0.47 * b)


def build_craft(c):
    """The mesh of a smallcraft.Craft, its lines and particulars."""
    f, m = Lines(c), Mesh()
    hull(m, f)
    globals()[c.craft](m, f)
    v = np.concatenate([np.concatenate(p[0]) for p in m.parts.values()])
    return m, f, {"style": c.craft, "loa": round(float(np.ptp(v[:, 0])), 2), "beam": c.beam, "freeboard": c.freeboard,
                  "draught": c.draught, "height": round(float(v[:, 2].max()), 2)}
