"""What a lit signal lens looks like: a round lens, or a lit pictogram inside it (no CARLA, no SUMO here).

signals.py draws the lit aspect of every head with CARLA's debug lines (the head meshes are static props that cannot
change their material at run time). CARLA's debug drawing has lines, points, boxes, arrows and text, but no filled
disc, and a thick line is drawn as a flat quad: the line's length one way, its thickness the other. Until
2026-11-28 the lit aspect was one such line as long as it was thick, a 0.24 m square in front of a 300 mm lens: on
the Eindhoven twin clip a flat bright-green rectangle with the visor's black edges cut into its corners (the
user: "traffic lights show an unrealistic rectangle for the lights"). Now:

- a plain lens (car heads) is lit as a round disc of DISC_ROWS thin horizontal lines stacked across the face, each
  as long as the circle's chord at its height (LIT_FILL of the lens's diameter, inside the visor), so the lit aspect
  is as round and as big as the lens (disc_lines). Unreal draws a thick debug line with a square cap of its
  thickness at each end, facing the camera (FBatchedElements' thick lines): the 2026-11-28 disc of six thick lines
  (DISC_ANGLES) grew by half a line's thickness at both ends of each, so the lit red of twin_shibuya's JP head was
  an orange blob 1.6 times wider than tall (2026-11-29). Every line is now shortened by its caps, and the lines are
  thin, so a cap adds little;
- a pictogram lens (Dutch cyclist heads: a bicycle; pedestrian heads: a standing red and a walking green figure;
  Dutch bus signals: white bars)
  lights only its pictogram, in thick strokes on the dark lens, as the real heads' LEDs behind a black mask do
  (pictogram_lines). The head meshes (tools/street_props.py) carry the same pictograms (PICTOGRAMS) on a black mask
  disc in the lens's colour, so the unlit lens shows the faint symbol and the lit one the bright symbol on top of it.

Pictograms are in units of the lens's radius: x to the viewer's right (the head's local +x: the face looks along its
local +y), z up, the lens's centre at (0, 0). A primitive is ("seg", (x0, z0), (x1, z1), width) or
("dot", (x, z), radius).
"""
import math

DISC_ANGLES = (13.0, 26.0, 39.0, 51.0, 64.0, 77.0)  # (until 2026-11-29) the six-rectangle disc's corners
DISC_ROWS = 9           # lines across a lit disc (more: rounder, a cap's corner smaller; each is one debug line)
CAP = 0.5               # Unreal's thick line runs this many thicknesses past each end (its square end caps)
LIT_FILL = 0.92         # the lit disc's diameter / the lens's (the lens's rim and visor stay dark)
PICTO_FILL = 0.82       # a pictogram's unit circle / the lens's radius (inside the black mask's rim)
MASK_FRONT = 0.003      # the head mesh's black mask in front of its lens (m), its pictogram 1 mm further
LIT_FRONT = 0.015       # a lit disc or pictogram this far in front of the lens (m): in front of the mask, behind
                        # the visor's edge (16 cm out)


def _ring(cx, cz, r, n, w):
    pts = [(cx + r * math.cos(2 * math.pi * k / n), cz + r * math.sin(2 * math.pi * k / n)) for k in range(n + 1)]
    return [("seg", a, b, w) for a, b in zip(pts, pts[1:])]


# the Dutch cyclist light's bicycle (RVV 1990 art. 72 / BABW: a bicycle symbol in the lens), riding to the right
_R, _F, _B, _S, _H = (-0.46, -0.28), (0.46, -0.28), (-0.06, -0.28), (-0.22, 0.14), (0.30, 0.14)
BICYCLE = (_ring(*_R, 0.30, 8, 0.10) + _ring(*_F, 0.30, 8, 0.10) +
           [("seg", _R, _B, 0.10), ("seg", _R, _S, 0.10), ("seg", _B, _S, 0.10), ("seg", _S, _H, 0.10),
            ("seg", _B, _H, 0.10), ("seg", _H, _F, 0.10), ("seg", (0.24, 0.30), (0.42, 0.30), 0.10),
            ("seg", _H, (0.30, 0.30), 0.10), ("seg", (-0.34, 0.22), (-0.10, 0.22), 0.11)])
# pedestrian heads (BABW: a standing red figure, a walking green one)
PED_STAND = [("dot", (0.0, 0.62), 0.14), ("seg", (0.0, 0.44), (0.0, -0.12), 0.30),
             ("seg", (-0.08, -0.12), (-0.09, -0.80), 0.13), ("seg", (0.08, -0.12), (0.09, -0.80), 0.13),
             ("seg", (-0.21, 0.40), (-0.23, -0.10), 0.10), ("seg", (0.21, 0.40), (0.23, -0.10), 0.10)]
PED_WALK = [("dot", (0.06, 0.62), 0.14), ("seg", (0.04, 0.44), (-0.02, -0.10), 0.26),
            ("seg", (-0.02, -0.10), (-0.36, -0.80), 0.13), ("seg", (-0.02, -0.10), (0.30, -0.80), 0.13),
            ("seg", (0.02, 0.38), (-0.32, -0.02), 0.10), ("seg", (0.04, 0.38), (0.34, 0.04), 0.10)]
# Dutch public-transport signals (OV-lichten, RVV 1990 art. 71): white bars on black, a horizontal bar "stop", a
# dot "stop unless you cannot" (the amber), a vertical bar "go"
BAR_STOP = [("seg", (-0.62, 0.0), (0.62, 0.0), 0.24)]
BAR_DOT = [("dot", (0.0, 0.0), 0.24)]
BAR_GO = [("seg", (0.0, -0.62), (0.0, 0.62), 0.24)]
# the US "upraised hand" (MUTCD 4I.02, Portland orange; the walking person beside it is PED_WALK in lunar white): a palm,
# four fingers and a thumb
HAND = [("seg", (-0.02, -0.66), (-0.02, -0.06), 0.52),
        ("seg", (-0.24, -0.02), (-0.24, 0.52), 0.12), ("seg", (-0.08, 0.02), (-0.08, 0.66), 0.12),
        ("seg", (0.08, 0.02), (0.08, 0.62), 0.12), ("seg", (0.22, -0.04), (0.22, 0.44), 0.11),
        ("seg", (0.24, -0.40), (0.46, -0.04), 0.12)]
PICTOGRAMS = {"bike": BICYCLE, "ped_stand": PED_STAND, "ped_walk": PED_WALK, "bar_stop": BAR_STOP, "bar_dot": BAR_DOT,
              "bar_go": BAR_GO, "hand": HAND}
# seven-segment digits of the US countdown (MUTCD 4I.06: two digits, Portland orange, shown during the flashing hand):
# segments a (top), b, c (right, top to bottom), d (bottom), e, f (left, bottom to top), g (middle)
SEGMENTS = {"a": ((-0.5, 1.0), (0.5, 1.0)), "b": ((0.5, 1.0), (0.5, 0.0)), "c": ((0.5, 0.0), (0.5, -1.0)),
            "d": ((-0.5, -1.0), (0.5, -1.0)), "e": ((-0.5, -1.0), (-0.5, 0.0)), "f": ((-0.5, 0.0), (-0.5, 1.0)),
            "g": ((-0.5, 0.0), (0.5, 0.0))}
DIGIT_SEGMENTS = {"0": "abcdef", "1": "bc", "2": "abged", "3": "abgcd", "4": "fgbc", "5": "afgcd", "6": "afgedc",
                  "7": "abc", "8": "abcdefg", "9": "abcdfg"}
BAR_RGB = (255, 248, 230)               # the bar signals' white (every aspect)


def faces_for(mode, n_lenses):
    """The pictogram of each lens of a head (None: a plain lens): cyclist heads a bicycle in every lens, pedestrian
    heads (two lenses) a standing then a walking figure, bus heads (three lenses) the Dutch bar signal's horizontal
    bar, dot and vertical bar, car heads none."""
    if mode == "bike":
        return ["bike"] * n_lenses
    if mode == "bus" and n_lenses == 3:
        return ["bar_stop", "bar_dot", "bar_go"]
    if mode == "ped" and n_lenses == 2:
        return ["ped_stand", "ped_walk"]
    return [None] * n_lenses


def disc_rects(radius, angles=DISC_ANGLES):
    """[(half width, half height)] of the rectangles whose union is the lit disc (their corners on the circle)."""
    return [(radius * math.cos(math.radians(a)), radius * math.sin(math.radians(a))) for a in angles]


def _face(centre, yaw):
    """A function (u, v) -> world (x, y, z) on a head's face: u along the face (its local +x), v up."""
    r = math.radians(yaw)
    ux, uy = math.cos(r), math.sin(r)
    x, y, z = centre
    return lambda u, v: (x + u * ux, y + u * uy, z + v)


def _row_lines(at, cx, cz, radius, rows):
    """Lines [(a, b, thickness)] of a disc of `radius` at face position (cx, cz): `rows` horizontal lines of
    thickness 2 radius / rows, each the chord at its height less its caps (a row too short for its caps is drawn as
    one cap-sized square at the centre)."""
    t = 2.0 * radius / rows
    out = []
    for k in range(rows):
        z = -radius + (k + 0.5) * t
        zc = min(radius, abs(z) + 0.25 * t)     # the chord a quarter row outwards: corners stay near the circle
        chord = math.sqrt(max(radius * radius - zc * zc, 0.0))
        half = chord - CAP * t
        if half <= 0.0:
            if chord < 0.5 * CAP * t:
                continue                    # the chord is shorter than half a cap: nothing to light here
            half = 1e-4
        out.append((at(cx - half, cz + z), at(cx + half, cz + z), t))
    return out


def disc_lines(centre, yaw, diameter, rows=DISC_ROWS):
    """The debug lines [(a, b, thickness)] that draw a lit round lens of `diameter` (m) centred at `centre` on a
    face turned to `yaw` (the head mesh's yaw: its local +x along the face): DISC_ROWS thin horizontal lines whose
    ends (with Unreal's square caps) lie on the circle."""
    return _row_lines(_face(centre, yaw), 0.0, 0.0, diameter / 2.0, rows)


def pictogram_lines(centre, yaw, diameter, key, fill=PICTO_FILL):
    """The debug lines [(a, b, thickness)] that draw pictogram `key` lit inside a lens of `diameter` (m)."""
    s = diameter / 2.0 * fill
    at = _face(centre, yaw)
    out = []
    for prim in PICTOGRAMS[key]:
        if prim[0] == "seg":
            (x0, z0), (x1, z1), w = prim[1], prim[2], prim[3]
            # the stroke ends where the pictogram says: its square caps reach past the line's own ends
            ln = math.hypot(x1 - x0, z1 - z0)
            k = min(0.5, CAP * w / ln) if ln > 1e-9 else 0.0
            ax, az = x0 + (x1 - x0) * k, z0 + (z1 - z0) * k
            bx, bz = x1 - (x1 - x0) * k, z1 - (z1 - z0) * k
            out.append((at(ax * s, az * s), at(bx * s, bz * s), w * s))
        else:
            (cx, cz), r = prim[1], prim[2]
            out.extend(_row_lines(at, cx * s, cz * s, r * s, 3))
    return out


def lit_lines(centre, yaw, diameter, face=None):
    """The lit aspect of a lens: its pictogram's strokes, or (face None) a round disc filling LIT_FILL of it."""
    if face:
        return pictogram_lines(centre, yaw, diameter, face)
    return disc_lines(centre, yaw, diameter * LIT_FILL)


def covered(lines, centre, yaw, step=0.004, caps=True):
    """For tests and tools/signal_faces checks: the set of grid cells (u, v indices, `step` m) on the face that the
    debug lines cover, each line drawn as the quad its thickness gives (across the line, in the face's plane) plus,
    as Unreal draws them seen head-on, a square cap of its thickness at each end (caps=False: the quad only)."""
    r = math.radians(yaw)
    ux, uy = math.cos(r), math.sin(r)
    cx, cy, cz = centre

    def uv(p):
        return (p[0] - cx) * ux + (p[1] - cy) * uy, p[2] - cz
    cells = set()
    for a, b, t in lines:
        (u0, v0), (u1, v1) = uv(a), uv(b)
        du, dv = u1 - u0, v1 - v0
        L = math.hypot(du, dv) or 1e-9
        nu, nv = -dv / L, du / L
        umin = min(u0, u1) - t / 2
        umax = max(u0, u1) + t / 2
        vmin = min(v0, v1) - t / 2
        vmax = max(v0, v1) + t / 2
        i0, i1 = int(math.floor(umin / step)), int(math.ceil(umax / step))
        j0, j1 = int(math.floor(vmin / step)), int(math.ceil(vmax / step))
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                pu, pv = (i + 0.5) * step, (j + 0.5) * step
                along = ((pu - u0) * du + (pv - v0) * dv) / L
                across = (pu - u0) * nu + (pv - v0) * nv
                if 0.0 <= along <= L and abs(across) <= t / 2:
                    cells.add((i, j))
                elif caps and any(abs(pu - eu) <= CAP * t and abs(pv - ev) <= CAP * t
                                  for eu, ev in ((u0, v0), (u1, v1))):
                    cells.add((i, j))
    return cells


def countdown_lines(centre, yaw, height, seconds):
    """The debug lines [(a, b, thickness)] of a US countdown showing `seconds` (0-99; None or < 0: dark) as one or two
    seven-segment digits `height` (m) tall, centred at `centre` on a face turned to `yaw`."""
    if seconds is None or seconds < 0:
        return []
    text = str(min(99, int(math.ceil(seconds))))
    at = _face(centre, yaw)
    h = height / 2.0                    # a segment's length: half the digit's height
    w = 0.11 * height                   # stroke width
    pitch = 0.75 * height
    out = []
    for k, ch in enumerate(text):
        cx = (k - (len(text) - 1) / 2.0) * pitch
        for seg in DIGIT_SEGMENTS[ch]:
            (x0, z0), (x1, z1) = SEGMENTS[seg]
            ln = math.hypot(x1 - x0, z1 - z0) * h
            f = min(0.5, CAP * w / ln)          # the caps reach past the stroke's ends
            ax, az = x0 + (x1 - x0) * f, z0 + (z1 - z0) * f
            bx, bz = x1 - (x1 - x0) * f, z1 - (z1 - z0) * f
            out.append((at(cx + ax * h, az * h), at(cx + bx * h, bz * h), w))
    return out


def bar_lines(centre, yaw, x, z0, z1, n, lit, width=0.03):
    """The debug lines of a Japanese pedestrian head's wait or walk bars (待ち時間表示, NPA 2024 separate type): a column
    of n short bars from z0 (bottom) to z1 (top) at face position x (m from `centre`), the bottom `lit` of them lit."""
    at = _face(centre, yaw)
    if n <= 0 or lit <= 0:
        return []
    pitch = (z1 - z0) / n
    t = pitch * 0.55                        # the bar's height: the gaps between bars stay dark
    half = max(1e-4, width / 2 - CAP * t)
    return [(at(x - half, z0 + (k + 0.5) * pitch), at(x + half, z0 + (k + 0.5) * pitch), t)
            for k in range(min(n, int(lit)))]
