"""Film cameras on the host: demo-video frames at an even rate in simulation time (tools/make_videos.py).

An experiment's `film` section (config.DEFAULTS) puts one or more cameras into a trial and keeps their images on a
grid of simulation time: image k of a camera is the one rendered at trial time start_s + k / fps, whatever the
real-time factor. Each camera renders every tick (so auto exposure and motion blur behave) and an image is kept
when its own timestamp falls on the grid, so frames stay evenly spaced even when the run is slower than real time.

Camera kinds (`camera.kind`):
  attach   rigidly on an actor (`target`): mount driver | passenger | hood | chase | roof | eye, or [x, y, z(, pitch,
           yaw)] in the actor's frame (metres forward, right, up); `spring: true` uses CARLA's spring arm (smooth chase)
  follow   not attached: `offset` [forward, right, up] in the target's frame, its heading smoothed over `smooth_s` and
           its position steadied over `pos_smooth_s` (0.25 s; a spring fed the target's velocity, measured from its
           positions: no lag, no jitter), looking at the target (`look_ahead_m` in front, `look_up_m` up); the pose
           is predicted one tick ahead. Its boom collides like a game's spring arm (`collide: true`): a ray from
           above the target to the camera (World.cast_ray), now and where the boom will be 0.6 s ahead, pulls the
           camera in front of the first vehicle, building or wall on the way (smoothly when seen coming, at once
           when not) and lets it out again over `boom_release_s`; it never passes through a bus beside the target.
           Trees (the scenery's own list: trunk and crown from each mesh's size, set_trees) are kept off the boom
           too, by a smooth dolly in and down (`trees: true`; tree_dolly)
  tripod   fixed at `at` {lat, lon, height_m}, looking at `look` ({lat, lon, height_m}, or an actor name, then
           panning after it with `smooth_s`)
  orbit    round `centre` ({lat, lon} or an actor name) at `radius_m`, `height_m`, from `start_deg` (compass) at
           `deg_per_s`, looking at the centre `look_up_m` up
  path     through keyframes [{t, lat, lon, height_m, look: {lat, lon, height_m}}] (t: seconds into the clip),
           smooth (Catmull-Rom); a crane or fly-over
  drone    a pilot's camera (`target`: the pilot's role; `view` fpv | los | chase), moved with the drone (drones.py)
Targets: a participant's role, an agent's id, or `bike`, `bus`, `car`, `walker`, `type:<part of a blueprint id>`: the
nearest such moving actor to `near` ({lat, lon}) or the first participant when the camera starts (picked again if it
leaves the world); `else_target`: [names] to film instead when none is there (a model a server lacks or may not
show, liveries.py). A follow camera can keep its eyes on another actor or point (`look_at`, blended with straight
ahead by `look_weight`), as a pedestrian watching an approaching car; one behind its target (offset forward < -0.5)
keeps the target within `keep_in_view` (0.75) of half its fov while doing so (0 or false: off).

A camera on a vehicle (attach, follow) starts only once that vehicle is on its road and drives (egostart.py;
`start_moving: false`: on its road and moved once is enough):
a SUMO-driven participant waits 30 m under its spawn until its `hold` ends and SUMO has room to insert it, and that
hidden spawn is never filmed. The clip then starts later (at most `max_wait_s`, the trial runs that much longer;
film.json has the start used).

Free cameras (tripod, orbit, path, follow) join the runner's focus actors, so SUMO traffic, scenery and parked cars are
spawned around them as around a participant. `hold: {role: until_s}` keeps a host-local driver standing with the
hand brake on until that trial time (traffic fills in around it while the clip's start waits); for a SUMO-driven car
`{role: {arrive: red, after_s: 3}}` ends the hold so that it reaches its next signal 3 s after that turns red
(egostart.arrival_release). Frames go to <trial>/film/<camera>/NNNNNN.jpg with frames.csv (index, CARLA frame,
trial time) and camera.csv (the camera's pose every tick, for an offline soundscape).

Jump cuts (`segments: [[t0, t1], ...]`, trial times in order): the clip shows these spans one after the other and skips
the time between them (a car's wait at a red trimmed to its arrival, the walk and its green). start_s and duration_s
then follow from the segments (the first start; the shown seconds) and frame indices run on across the cuts; the cameras
keep rendering through the skipped time (exposure, streaming and smoothing stay settled). A clip that has to wait for
its vehicle (above) moves every segment by that delay. Orbit and path cameras keep their trial-time clock (u = t - the
first start), so the orbit jumps on at a cut by the skipped seconds.
"""
import csv
import math
import queue
import threading
from pathlib import Path

import numpy as np

from . import bikeriders

DEFAULTS = {
    "start_s": 30.0,          # trial time of the first kept frame
    "duration_s": 20.0,       # seconds kept
    "fps": 25.0,              # frames per second of simulation time (a whole number of ticks apart is best)
    "size": [1280, 720],
    "fov": 90.0,
    "settle_s": 2.0,          # cameras start this long before start_s (exposure adapts, meshes stream in)
    "jpeg_quality": 93,
    "attributes": {},         # extra sensor.camera.rgb attributes (motion_blur_intensity, exposure_compensation, ...)
    "capture": {},            # image quality (look.py, as simulation.capture): {} = 2x supersampled, clean, exposure
                              # from the sun; false: CARLA's camera defaults
    "camera": None,           # one camera, or `cameras`: [{name, kind, ...}, ...]
    "cameras": [],
    "hold": {},               # {role: until_s | {arrive: red, after_s, not_before_s}}: a host-local driver waits
    "max_wait_s": 30.0,       # a camera on a vehicle starts at most this much later while the vehicle is not on its
                              # road yet (egostart.Readiness); the trial runs as much longer
    "start_moving": True,     # ... and not before it drives (false: on its road is enough, e.g. waiting at a light)
    "segments": None,         # [[t0, t1], ...]: trial-time spans shown one after the other (jump cuts; see above)
}

MOUNTS = {   # (x forward, y right, z up, pitch, yaw) in the actor's frame
    "driver": (-0.05, -0.38, 1.22, 0.0, 0.0),
    "passenger": (-0.15, 0.36, 1.15, 0.0, 0.0),
    "hood": (1.6, 0.0, 1.6, 0.0, 0.0),
    "chase": (-6.5, 0.0, 2.8, -10.0, 0.0),
    "roof": (0.0, 0.0, 2.2, -5.0, 0.0),
    "eye": (0.22, 0.0, 0.72, -3.0, 0.0),        # a walker's eyes (station.EYE)
    "bike": (-3.2, 0.0, 1.9, -8.0, 0.0),
}
PICK = {"bike": ("gazelle", "bh.", "diamondback", "crossbike", "omafiets", "century", "bicycle", "bike"),
        "bus": ("bus", "fusorosa", "fuso.mitsubishi"), "car": (), "walker": ()}


# -- pure helpers (tests) ---------------------------------------------------------------------------------------

def spec(fc):
    """The film section merged over DEFAULTS, with `camera` folded into `cameras` (each named)."""
    out = {**DEFAULTS, **(fc or {})}
    cams = list(out.get("cameras") or [])
    if out.get("camera"):
        cams.insert(0, out["camera"])
    named = []
    for i, c in enumerate(cams):
        c = dict(c)
        c.setdefault("name", "main" if i == 0 else f"cam{i}")
        c.setdefault("kind", "attach")
        named.append(c)
    out["cameras"] = named
    if out.get("segments"):
        segs = check_segments(out["segments"])
        out["segments"] = segs
        out["start_s"] = segs[0][0]
        out["duration_s"] = round(sum(b - a for a, b in segs), 4)
        out["frames"] = sum(n for _k0, n, _t0 in segment_frames(segs, float(out["fps"])))
    else:
        out["segments"] = None
        out["frames"] = int(round(float(out["duration_s"]) * float(out["fps"])))
    return out


def check_segments(segments):
    """[(t0, t1), ...] of a clip's jump-cut segments: each at least a second long, in order, not overlapping."""
    segs = [(float(a), float(b)) for a, b in segments]
    for i, (a, b) in enumerate(segs):
        if b - a < 1.0:
            raise ValueError(f"film segment {i} ({a:g}-{b:g} s) is shorter than 1 s")
        if i and a < segs[i - 1][1]:
            raise ValueError(f"film segment {i} ({a:g}-{b:g} s) starts before segment {i - 1} ends")
    if not segs:
        raise ValueError("film segments: none given")
    return segs


def segment_frames(segments, fps):
    """[(first frame index, frames, trial time of its first frame)] per segment: indices run on across the cuts."""
    out, k0 = [], 0
    for a, b in segments:
        n = int(round((b - a) * fps))
        out.append((k0, n, a))
        k0 += n
    return out


def segment_index(t, segs, fps, step):
    """The clip frame index of an image rendered at trial time t: segs from segment_frames (one segment = no cuts),
    or None when t is in no segment or not on its grid (more than half a tick off)."""
    for k0, n, t0 in segs:
        k = int(round((t - t0) * fps))
        if 0 <= k < n and abs(t - (t0 + k / fps)) < 0.5 * step:
            return k0 + k
    return None


def frame_time(k, segs, fps):
    """The trial time of clip frame k (the inverse of segment_index)."""
    for k0, n, t0 in segs:
        if k0 <= k < k0 + n:
            return t0 + (k - k0) / fps
    k0, n, t0 = segs[-1]
    return t0 + (k - k0) / fps


def cut_frames(segs):
    """The clip frames that start a new segment (after a jump cut)."""
    return [k0 for k0, _n, _t0 in segs[1:]]


def grid_index(ts, ts0, fps, step):
    """The grid index of an image rendered at simulation time ts (grid starts at ts0, fps per second), or None when
    the image is not on the grid (more than half a tick off)."""
    k = int(round((ts - ts0) * fps))
    return k if abs(ts - (ts0 + k / fps)) < 0.5 * step else None


def look_rotation(frm, to):
    """(pitch, yaw) in degrees, CARLA's convention, for a camera at frm looking at to (x, y, z)."""
    dx, dy, dz = to[0] - frm[0], to[1] - frm[1], to[2] - frm[2]
    return math.degrees(math.atan2(dz, math.hypot(dx, dy))), math.degrees(math.atan2(dy, dx))


KEEP_IN_VIEW = 0.75      # follow cameras behind their target with look_at: the target within this share of half the fov


def keep_in_view(pos, look, target, fov_deg, share=KEEP_IN_VIEW):
    """The look point turned (yaw only) just enough that `target` stays within `share` of half the horizontal fov:
    an over-the-shoulder camera whose eyes follow a car lost the walker it follows once the car was beside her
    (eindhoven_pedestrian_ehmi, 2026-12-13: out of the picture for her last 2 s on the zebra)."""
    pitch, yaw = look_rotation(pos, look)
    _, y_t = look_rotation(pos, target)
    off = (y_t - yaw + 180.0) % 360.0 - 180.0
    lim = 0.5 * fov_deg * share
    if abs(off) <= lim:
        return look
    yaw = y_t - math.copysign(lim, off)
    d = math.dist(pos, look)
    return (pos[0] + d * math.cos(math.radians(yaw)) * math.cos(math.radians(pitch)),
            pos[1] + d * math.sin(math.radians(yaw)) * math.cos(math.radians(pitch)),
            pos[2] + d * math.sin(math.radians(pitch)))


def ease(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3.0 - 2.0 * u)


def angle_lerp(a, b, w):
    """a moved toward b by the share w, the short way round (degrees)."""
    return a + ((b - a + 180.0) % 360.0 - 180.0) * w


POS_SMOOTH_S = 0.25      # follow cameras: time constant of the steadied target position (s)
TURN_SMOOTH_S = 0.2      # ... and of the view's direction (a car passing close by swung a pedestrian's view 24 deg
                         # between two frames)
STEADY_RESET_M = 3.0     # the target jumped farther than this (a new target, a teleport): no smoothing across it


def steady_step(p, v, target, target_v, dt, tau):
    """One step of a critically damped spring (natural frequency 1/tau) pulling (p, v) toward a target moving at
    target_v: a constant-velocity target is followed without lag, jitter faster than ~1/(2 pi tau) Hz is damped.
    Semi-implicit: stable for any dt <= tau."""
    w = 1.0 / tau
    nv, np_ = [], []
    for pi, vi, ti, tvi in zip(p, v, target, target_v):
        a = w * w * (ti - pi) + 2.0 * w * (tvi - vi)
        vn = vi + a * dt
        nv.append(vn)
        np_.append(pi + vn * dt)
    return tuple(np_), tuple(nv)


def smooth_weight(dt, tau):
    return 1.0 if tau <= 0 else 1.0 - math.exp(-dt / tau)


def orbit_point(centre, radius, height, start_deg, deg_per_s, t):
    """Camera position on a circle round centre (x, y, z): compass angle start_deg + deg_per_s * t (0 = north of the
    centre, 90 = east; CARLA y points south)."""
    a = math.radians(start_deg + deg_per_s * t)
    return (centre[0] + radius * math.sin(a), centre[1] - radius * math.cos(a), centre[2] + height)


def _catmull(p0, p1, p2, p3, u):
    u2, u3 = u * u, u * u * u
    return tuple(0.5 * ((2 * b) + (-a + c) * u + (2 * a - 5 * b + 4 * c - d) * u2 + (-a + 3 * b - 3 * c + d) * u3)
                 for a, b, c, d in zip(p0, p1, p2, p3))


def path_point(keys, t):
    """keys: [(t, (x, y, z)), ...] sorted by t. A Catmull-Rom curve through them, eased in and out over the whole
    path, clamped at the ends."""
    if not keys:
        raise ValueError("a path needs keyframes")
    if len(keys) == 1 or t <= keys[0][0]:
        return tuple(keys[0][1])
    if t >= keys[-1][0]:
        return tuple(keys[-1][1])
    t0, t1 = keys[0][0], keys[-1][0]
    te = t0 + (t1 - t0) * ease((t - t0) / (t1 - t0))     # slow start and stop
    i = max(j for j in range(len(keys) - 1) if keys[j][0] <= te)
    pts = [k[1] for k in keys]
    p0, p1, p2 = pts[max(0, i - 1)], pts[i], pts[i + 1]
    p3 = pts[min(len(pts) - 1, i + 2)]
    u = (te - keys[i][0]) / max(1e-9, keys[i + 1][0] - keys[i][0])
    return _catmull(p0, p1, p2, p3, u)


BOOM_PIVOT_UP = 2.0     # the follow camera's boom starts this far above the target's origin (above its roof)
BOOM_MARGIN = 0.5       # the camera stays this far in front of what blocks the boom
BOOM_MIN = 1.5          # ... and at least this far from the pivot, where there is room for it in front of the hit
BOOM_NEAR = 0.3         # ... else this far in front of the hit (never in or behind it: a minibus beside the taxi at a
                        # red light had the camera 1.5 m out, inside its cab, 2026-12-05 main56 twin_shibuya)
# what a boom collides with (CARLA 0.9.16 CityObjectLabel names): not trees (a canopy over the street would pull it
# in all the time), poles or signs (thin, gone in a frame)
BOOM_BLOCKERS = {"Buildings", "Walls", "Car", "Bus", "Truck", "Train", "Motorcycle", "Vehicles", "Bridge",
                 "GuardRail"}


def boom_share(prev, hit_dists, full, dt, release_s):
    """A spring arm's length as a share of the full boom: in at once to BOOM_MARGIN before the nearest hit (hit
    distances from the pivot, m), out again smoothly (time constant release_s) when nothing blocks it."""
    want = 1.0
    if hit_dists:
        hit = min(hit_dists)
        want = max(min(BOOM_MIN, hit - BOOM_NEAR), hit - BOOM_MARGIN, 0.0) / full
        want = max(0.0, min(1.0, want))
    if prev is None or want < prev:
        return want
    return prev + (want - prev) * smooth_weight(dt, release_s)


BOOM_IN_S = 0.25        # a wall seen coming pulls the boom in over this time constant
BOOM_VEHICLES = {"Car", "Bus", "Truck", "Train", "Motorcycle", "Vehicles"}
BOOM_STATIC = BOOM_BLOCKERS - BOOM_VEHICLES     # what the camera must never see through: caught at once
BOOM_RAISE_M = (1.5, 3.0)   # a camera blocked only by vehicles rises this much over them, if that clears it ...
BOOM_RAISE_S = 0.4          # ... smoothly (a spring with this time constant)
BOOM_RAISE_HOLD_S = 2.5     # ... and stays up this long after the vehicles last needed it (a ray grazing a bus's
                            # windows and pillars cleared and blocked by turns: the camera rose, came down into the
                            # bus and rose again every 1.6-2.2 s, the boom cycle, 2026-12-05)


BOOM_CATCH_S = 0.08      # a wall not seen coming: the boom catches up this fast ...
BOOM_OVERSHOOT = 0.05    # ... and is never more than this share longer than what is clear now


def boom_step(k, kv, now, soon, dt, release_s, in_s=BOOM_IN_S, hard=True):
    """The boom's share and its rate this tick: a critically damped spring toward the shorter of what is clear now
    and soon (in over in_s, out over release_s; above what is clear now, toward it over BOOM_CATCH_S), at most
    BOOM_OVERSHOOT longer than what is clear now. A spring: no kinks where it starts moving (the first version
    pulled in with a first-order lag clamped to what was clear: 2-5 cm wobbles the clip QA flags). hard False (only
    vehicles block it now): caught up over in_s and not clamped, as a vehicle is no wall to see through (the camera
    jumped 0.9 m in a frame every 2 s behind the taxi waiting at Shibuya's red, 2026-12-03)."""
    if k is None:
        return now, 0.0
    if k > now + 1e-6:
        target, tau = now, (BOOM_CATCH_S if hard else in_s)
    else:
        target = min(now, soon)
        tau = in_s if target < k else release_s
    (k,), (kv,) = steady_step((k,), (kv,), (target,), (0.0,), dt, max(tau, dt))
    if hard and k > now + BOOM_OVERSHOOT:
        k, kv = now + BOOM_OVERSHOOT, min(kv, 0.0)
    return max(0.0, min(1.0, k)), kv


def boom_glide(prev, now, soon, dt, release_s, in_s=BOOM_IN_S):
    """boom_step without its rate (a first step from rest); kept for callers and tests."""
    return boom_step(prev, 0.0, now, soon, dt, release_s, in_s)[0]


def offset_point(origin, yaw_deg, fwd, right, up):
    """origin (x, y, z) moved by (forward, right, up) metres in a frame turned by yaw (CARLA: y points south, so
    right of a heading is +90 degrees of yaw)."""
    y = math.radians(yaw_deg)
    return (origin[0] + fwd * math.cos(y) - right * math.sin(y),
            origin[1] + fwd * math.sin(y) + right * math.cos(y), origin[2] + up)


# -- trees on a chase camera's boom (the scenery's trees: their trunks and crowns from the mesh sizes) -------------

TREE_MARGIN = 0.4        # m kept between the camera's line to the target and a crown or trunk ...
TREE_CAM_MARGIN = 0.7    # ... and around the camera itself (a wide lens sees leaves close by)
OVER_CAM_MARGIN = 0.3    # ... and under the crown of a tree the car drives under
BELOW_CROWN_M = 0.2      # the margin under a crown's lower edge
TREE_PIVOT_UP = 1.6      # the boom's line starts this far above the target's origin (about its roof)
DOLLY_NEAR = 0.65        # at the dolly's end the camera is this share of its distance behind the target ...
DOLLY_LOW_M = 1.8        # ... and this high above it (under the crowns of street trees, ~0.3 of their height)
DOLLY_IN_S, DOLLY_OUT_S = 0.3, 0.8    # time constants of the dolly moving in (seen coming) and back out
LOOKAHEAD_S = (0.6, 1.2)               # the boom is checked where it will be this far ahead as well
READY_LEAD_S = 10.0      # cameras on a vehicle watch it from this long before they start (egostart.Readiness)


def tree_shape(x, y, z, yaw, scale, ext, off):
    """A tree's trunk and crown from its mesh's bounding box (half extents ext, centre offset off, at scale 1) for an
    actor at (x, y, z) turned by yaw: (cx, cy, trunk_x, trunk_y, trunk_r, crown_base_z, crown_cz, crown_rv, crown_rh,
    top_z). The crown is a column over the upper 70 % of the box, as wide as the box (CARLA's broadleaf trees hang
    their foliage cards wide and low: an ellipsoid left the camera in the leaves at the crown's lower edge, twin_salamanca
    test 2026-11-29); the trunk a post at the pivot up to the crown."""
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    ox, oy = off[0] * scale, off[1] * scale
    cx, cy = x + ox * c - oy * s, y + ox * s + oy * c
    bottom = z + (off[2] - ext[2]) * scale
    h = 2.0 * ext[2] * scale
    base = bottom + 0.3 * h
    rh = 0.9 * 0.5 * (ext[0] + ext[1]) * scale
    return (cx, cy, x, y, max(0.25, 0.025 * h), base, base + 0.35 * h, 0.35 * h, rh, bottom + h)


def tree_shapes(items, meshes, info):
    """tree_shape of every scenery item of kind "tree" (items: [mesh index, x, y, z, yaw, scale, kind, ...]; meshes:
    mesh paths; info: {path: {"ext", "off"}} of data/meshes_<version>.json)."""
    out = []
    for it in items:
        if not it or len(it) < 7 or it[6] != "tree":
            continue
        m = info.get(meshes[it[0]]) if 0 <= it[0] < len(meshes) else None
        if not m:
            continue
        out.append(tree_shape(it[1], it[2], it[3], it[4], it[5], m["ext"], m["off"]))
    return out


class TreeGrid:
    """Tree shapes in 20 m cells for quick look-ups round a camera."""

    def __init__(self, shapes, cell=20.0):
        self.cell, self.cells = cell, {}
        for sh in shapes:
            r = max(sh[8], sh[4])
            for gx in range(int((sh[0] - r) // cell), int((sh[0] + r) // cell) + 1):
                for gy in range(int((sh[1] - r) // cell), int((sh[1] + r) // cell) + 1):
                    self.cells.setdefault((gx, gy), []).append(sh)
        self.n = len(shapes)

    def near(self, a, b):
        """The shapes whose cells the segment a-b (x, y, z) touches."""
        x0, x1 = sorted((a[0], b[0]))
        y0, y1 = sorted((a[1], b[1]))
        seen, out = set(), []
        for gx in range(int(x0 // self.cell), int(x1 // self.cell) + 1):
            for gy in range(int(y0 // self.cell), int(y1 // self.cell) + 1):
                for sh in self.cells.get((gx, gy), ()):
                    if id(sh) not in seen:
                        seen.add(id(sh))
                        out.append(sh)
        return out


def _in_tree(p, sh, margin):
    cx, cy, tx, ty, tr, base, cz, rv, rh, top = sh
    if base - min(margin, BELOW_CROWN_M) <= p[2] <= top + margin:     # the crown (a column grown by the margin;
        # under it only BELOW_CROWN_M: a chase camera passing just under a canopy over the street sees leaves at the
        # top of the frame, not in its lens)
        if (p[0] - cx) ** 2 + (p[1] - cy) ** 2 <= (rh + margin) ** 2:
            return True
    if p[2] <= base + margin:                       # the trunk
        return (p[0] - tx) ** 2 + (p[1] - ty) ** 2 <= (tr + margin) ** 2
    return False


def segment_hits_tree(a, b, shapes, margin=TREE_MARGIN, step_m=0.4, end_margin=TREE_CAM_MARGIN):
    """The first share u (0..1) of the way from a to b that lies in a tree (crown or trunk, grown by margin; the end
    b, the camera, by end_margin), or None when the segment is clear."""
    n = max(2, int(math.dist(a, b) / step_m) + 1)
    for k in range(n + 1):
        u = k / n
        p = (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u)
        m = end_margin if k == n else margin
        if any(_in_tree(p, sh, m) for sh in shapes):
            return u
    return None


def dolly_offset(offset, k, near=DOLLY_NEAR, low=DOLLY_LOW_M):
    """A follow camera's offset (forward, right, up) moved in and down by the dolly share k (1: as configured,
    0: `near` of the distance behind, `low` metres up)."""
    f, r, u = offset
    lo = min(u, low)
    return (f * (near + (1.0 - near) * k), r * k, lo + (u - lo) * k)


def tree_dolly(poses, offset, grid, margin=TREE_MARGIN, iters=7):
    """The largest dolly share (0..1, by bisection to 1/128) whose boom, from TREE_PIVOT_UP above the target to the
    camera, is clear of trees at every pose in poses [(x, y, z, yaw)]: (share, share clear at the first pose). 0
    when even the closest, lowest boom touches a tree (the best it can do)."""
    best, now = None, None
    for i, (x, y, z, yaw) in enumerate(poses):
        pivot = (x, y, z + TREE_PIVOT_UP)
        far = offset_point((x, y, z), yaw, *offset)
        shapes = grid.near((min(pivot[0], far[0]) - 2, min(pivot[1], far[1]) - 2, 0),
                           (max(pivot[0], far[0]) + 2, max(pivot[1], far[1]) + 2, 0))
        # a crown the car drives under: under it is fine, only the camera must not be in its leaves
        over = [sh for sh in shapes if _in_tree(pivot, sh, margin)]
        rest = [sh for sh in shapes if not _in_tree(pivot, sh, margin)]

        def clear(k):
            cam = offset_point((x, y, z), yaw, *dolly_offset(offset, k))
            return segment_hits_tree(pivot, cam, rest, margin) is None and \
                not any(_in_tree(cam, sh, OVER_CAM_MARGIN) for sh in over)
        if clear(1.0):
            got = 1.0
        elif not clear(0.0):
            got = 0.0
        else:
            lo, hi = 0.0, 1.0
            for _ in range(iters):
                mid = 0.5 * (lo + hi)
                lo, hi = (mid, hi) if clear(mid) else (lo, mid)
            got = lo
        if i == 0:
            now = got
        best = got if best is None else min(best, got)
    return best, now


DOLLY_CATCH_S = 0.12     # a tree not seen coming: the dolly catches up this fast (no jump in one frame)


def dolly_step(k, kv, want, now, dt):
    """The dolly's share and its rate this frame: a critically damped spring toward want (the smallest clear share
    now and ahead; in over DOLLY_IN_S, out over DOLLY_OUT_S) or, when above what is clear now, toward that over
    DOLLY_CATCH_S. A spring, not a first-order lag: no kink when it starts moving (the camera path stays smooth to
    the clip QA's jitter test)."""
    if k is None:
        return now, 0.0
    if k > now + 1e-6:
        target, tau = now, DOLLY_CATCH_S
    else:
        target, tau = want, (DOLLY_IN_S if want < k else DOLLY_OUT_S)
    (k,), (kv,) = steady_step((k,), (kv,), (target,), (0.0,), dt, max(tau, dt))
    return max(0.0, min(1.0, k)), kv


def check_frames(rows, fps, step, n=None, cuts=()):
    """Evenness of kept frames: rows of (index, carla_frame, trial_t). Returns a dict with the count, missing and
    duplicate indices, and the spread of the time steps and frame steps (all equal when the frames are even). cuts:
    frame indices that start a new segment (jump cuts): the step into them is not counted."""
    rows = sorted(rows)
    idx = [r[0] for r in rows]
    want = range(n if n is not None else (max(idx) + 1 if idx else 0))
    seen = set(idx)
    cuts = set(cuts)
    dts = [round(b[2] - a[2], 4) for a, b in zip(rows, rows[1:]) if b[0] == a[0] + 1 and b[0] not in cuts]
    dfs = [b[1] - a[1] for a, b in zip(rows, rows[1:]) if b[0] == a[0] + 1 and b[0] not in cuts]
    return {"frames": len(rows), "missing": [i for i in want if i not in seen],
            "duplicates": sorted({i for i in idx if idx.count(i) > 1}),
            "dt_min": min(dts) if dts else None, "dt_max": max(dts) if dts else None,
            "frame_steps": sorted(set(dfs)), "even": bool(dts) and max(dts) - min(dts) < 0.5 * step and
            abs(sum(dts) / len(dts) - 1.0 / fps) < 0.5 * step}


# -- the cameras on a running trial -----------------------------------------------------------------------------

def realism(rig, n, unlabelled_scene=False):
    """The realism guard (look.py) on a film camera: an empty world in most of its semantic samples, or a dark,
    bright, clipped or glaring frame at 10, 50 and 90 % of the clip. [] when it may be shown. unlabelled_scene: tag 0
    is coupled-carla's content (CARLA 1.0, look.py)."""
    from PIL import Image
    from . import look
    out = []
    # a semantic sample that is almost all "unlabeled" (tag 0) saw no world at all (its camera was elsewhere, as with
    # a drone camera moved by DroneWorld on 0.9.16): it says nothing about the frames and is not counted
    tags = [t for t in rig.sem_tags if float((np.asarray(t) == 0).mean()) < 0.95]
    # a drone camera's semantic samples that are all the same stayed where the drone took off (DroneWorld moves only
    # the RGB camera on 0.9.16): in a level with ground under the take-off spot (a CARLA town) they see that spot
    if getattr(rig, "kind", None) == "drone" and len(tags) > 1 and \
            all(np.array_equal(np.asarray(t), np.asarray(tags[0])) for t in tags[1:]):
        tags = []
    if tags:
        empty = [p for p in (look.semantic_problems(t, unlabelled_scene=unlabelled_scene) for t in tags) if p]
        if len(empty) > len(tags) / 2:
            out.append(f"{len(empty)} of {len(tags)} semantic samples: {empty[0][0]}")
    for k in sorted({int(n * q) for q in (0.1, 0.5, 0.9)}):
        f = rig.dir / f"{k:06d}.jpg"
        if f.exists():
            out += [f"frame {k}: {p}" for p in look.image_problems(np.asarray(Image.open(f).convert("RGB")))]
    return out


class _DroneView:
    """Stands in for drones.DroneView so DroneWorld moves this camera with the pilot every tick."""

    def __init__(self, pilot, camera):
        self.pilot, self.camera = pilot, camera


class Rig:
    def __init__(self, film, c):
        self.film, self.c, self.name = film, c, c["name"]
        self.kind = c.get("kind", "attach")
        self.camera = None
        self.target = None
        self.yaw = None
        self.look = None
        self.look_target = None
        self.boom = None             # follow: the boom's length now, as a share of the full offset (spring arm)
        self.dolly = None            # follow: the tree dolly's share now (1: the configured offset)
        self._vel = None             # follow: the target's velocity from its positions (prev xyz, prev t, v)
        self.dir = film.dir / self.name
        self.dir.mkdir(parents=True, exist_ok=True)
        self.kept = {}               # index -> (carla frame, trial time)
        self.images = None           # False: the server cannot render (-nullrhi); poses only
        self.poses = []
        self.sem, self.sem_tags = None, []      # realism guard (look.py): semantic tags along the clip

    # positions from the config
    def point(self, p, default_h=1.7):
        import carla
        f = self.film
        if isinstance(p, str):
            a = f.actor(p)
            loc = a.get_location() if a is not None else carla.Location()
            return (loc.x, loc.y, loc.z)
        x, y = f.geo.to_carla(p["lat"], p["lon"])
        from .geo import ground
        g = ground(f.cmap, x, y)
        return (x, y, g.z + float(p.get("height_m", default_h)))

    def spawn(self, bp):
        import carla
        f, c = self.film, self.c
        world = f.world
        if self.kind in ("attach", "follow") or (self.kind == "tripod" and isinstance(c.get("look"), str)):
            self.target = f.target_of(c)
            if self.target is None:
                raise RuntimeError(f"film camera {self.name}: no actor {c.get('target') or c.get('look')!r}")
        if self.kind == "attach":
            m = c.get("mount", "driver")
            x, y, z, pitch, yaw = (list(m) + [0.0, 0.0])[:5] if isinstance(m, (list, tuple)) else MOUNTS[m]
            if m in ("driver", "passenger") and self.target.type_id.startswith("vehicle."):
                from . import cockpit       # the car's measured seat (data/driver_eyes.json)
                x, y, z, pitch = cockpit.actor_eye(self.target, m, bool(c.get("lefthand", False)))
                yaw = 0.0
            kind = carla.AttachmentType.SpringArmGhost if c.get("spring") else carla.AttachmentType.Rigid
            self.camera = world.spawn_actor(bp, carla.Transform(carla.Location(x=x, y=y, z=z),
                                                                carla.Rotation(pitch=pitch, yaw=yaw)),
                                            attach_to=self.target, attachment_type=kind)
        elif self.kind == "drone":
            dw = f.drone_world
            pilot = next((p for p in (dw.pilots if dw else []) if p.role == c.get("target")), None)
            if pilot is None:
                raise RuntimeError(f"film camera {self.name}: no drone pilot {c.get('target')!r}")
            if c.get("view"):
                pilot.view = c["view"]
            self.camera = world.spawn_actor(bp, dw.camera_transform(pilot, f.step))
            if dw.view is None:
                dw.view = _DroneView(pilot, self.camera)
        else:
            self.camera = world.spawn_actor(bp, self.transform(f.t + f.step, None) or carla.Transform())
        from .compat import listen
        self.images = listen(self.camera, self._on_image, f.log, f"film {self.name}")
        try:        # a small semantic camera riding on this one, once a second: is the world around it empty?
            if not self.images:
                raise RuntimeError("no rendering")
            sbp = world.get_blueprint_library().find("sensor.camera.semantic_segmentation")
            for k, v in (("image_size_x", 320), ("image_size_y", 180), ("fov", bp.get_attribute("fov").as_float()),
                         ("sensor_tick", 1.0)):
                sbp.set_attribute(k, str(v))
            self.sem = world.spawn_actor(sbp, carla.Transform(), attach_to=self.camera)
            # only once the film runs: a sample from before (the camera just spawned, the world not drawn yet) was
            # all sky or nothing and said "empty world" (the ships clip's shore camera, 2026-12-02)
            self.sem.listen(lambda img: self.sem_tags.append(
                np.frombuffer(img.raw_data, dtype=np.uint8).reshape(img.height, img.width, 4)[:, :, 2].copy())
                if len(self.sem_tags) < 120 and self.film.ts0 is not None and img.timestamp >= self.film.ts0
                else None)
        except RuntimeError:
            self.sem = None
        if f.focus_list is not None and self.kind in ("tripod", "orbit", "path", "follow") and self.c.get("focus", True):
            f.focus_list.append(self.camera)

    def _on_image(self, image):
        f = self.film
        if f.ts0 is None:
            return
        k = segment_index(image.timestamp - f.sim0, f.segs, f.fps, f.step)
        if k is None or not 0 <= k < f.n or k in self.kept:
            return
        self.kept[k] = (image.frame, image.timestamp - f.sim0)
        f.jobs.put((self.dir / f"{k:06d}.jpg", bytes(image.raw_data), image.width, image.height))

    def _target_state(self, snap):
        a = snap.find(self.target.id) if self.target is not None else None
        if a is None:
            return None
        tf, v = a.get_transform(), a.get_velocity()
        return (tf.location.x, tf.location.y, tf.location.z), tf.rotation.yaw, (v.x, v.y, v.z)

    def transform(self, t_next, snap):
        """The camera's transform for the frame rendered at trial time t_next (None: leave it)."""
        import carla
        f, c = self.film, self.c
        u = t_next - f.start
        pos = look = None
        if self.kind == "tripod":
            pos = self.point(c["at"])
            if isinstance(c.get("look"), str):
                st = self._target_state(snap) if snap is not None else None
                if st is not None:
                    want = tuple(p + v * f.step for p, v in zip(st[0], st[2]))
                    want = (want[0], want[1], want[2] + float(c.get("look_up_m", 0.5)))
                    w = smooth_weight(f.step, float(c.get("smooth_s", 0.6)))
                    self.look = want if self.look is None else tuple(a + (b - a) * w for a, b in zip(self.look, want))
                look = self.look or pos
            else:
                look = self.point(c["look"], 0.0)
        elif self.kind == "orbit":
            centre = self.point(c["centre"], 0.0)
            pos = orbit_point(centre, float(c.get("radius_m", 40)), float(c.get("height_m", 15)),
                              float(c.get("start_deg", 0)), float(c.get("deg_per_s", 3)), u)
            look = (centre[0], centre[1], centre[2] + float(c.get("look_up_m", 1.0)))
        elif self.kind == "path":
            keys = c.get("_keys")
            if keys is None:
                keys = c["_keys"] = [(float(k["t"]), self.point(k)) for k in c["keys"]]
                c["_looks"] = [(float(k["t"]), self.point(k["look"], 0.0)) for k in c["keys"] if k.get("look")]
            pos = path_point(keys, u)
            look = path_point(c["_looks"], u) if c["_looks"] else None
            if look is None:      # along the path
                ahead = path_point(keys, u + 0.5)
                look = (2 * ahead[0] - pos[0], 2 * ahead[1] - pos[1], pos[2] - 2.0)
        elif self.kind == "follow":
            st = self._target_state(snap) if snap is not None else None
            if st is None:
                return None
            loc, yaw, vel = st
            # the target's velocity from its own positions: a car the bridge places (physics off) reports 0 while it
            # moves, and the spring below then lagged 3 m and snapped back every 0.5 s (twin_salamanca: 27 cm bounce)
            vel = self._measured_velocity(loc, vel, f.t)
            loc = tuple(p + v * f.step for p, v in zip(loc, vel))     # where it will be when this frame renders
            # a steadied head: the target's position through a critically damped spring that is fed the target's
            # velocity (no lag at a steady pace), so a walker's capsule jitter or a car's physics shudder is not
            # filmed (pedestrian clip: 12 cm jumps of the walker's root); pos_smooth_s 0 turns it off
            loc = self._steady(loc, vel, f.step, float(c.get("pos_smooth_s", POS_SMOOTH_S)))
            w = smooth_weight(f.step, float(c.get("smooth_s", 0.8)))
            self.yaw = yaw if self.yaw is None else angle_lerp(self.yaw, yaw, w)
            fwd, right, up = (list(c.get("offset", [-7.0, 0.0, 2.6])) + [0, 0])[:3]
            if c.get("trees", True) and f.trees is not None and f.trees.n and \
                    math.hypot(fwd, right) > 2.0:          # a chase camera, not a pedestrian's eyes
                fwd, right, up = dolly_offset((fwd, right, up), self._dolly(loc, vel, (fwd, right, up), f.step))
            pos = offset_point(loc, self.yaw, fwd, right, up)
            if c.get("collide", True):
                ahead = tuple(p + v * LOOKAHEAD_S[0] for p, v in zip(loc, vel))
                pos = self._boom(loc, pos, f.step, float(c.get("boom_release_s", 0.6)),
                                 ahead=(ahead, offset_point(ahead, self.yaw, fwd, right, up)))
            look = offset_point(loc, self.yaw, float(c.get("look_ahead_m", 4.0)), 0.0, float(c.get("look_up_m", 1.0)))
            if c.get("look_at") is not None:      # eyes on another actor (or a point), blended with straight ahead
                if self.look_target is None:
                    self.look_target = f.actor(c["look_at"]) if isinstance(c["look_at"], str) else None
                want = None
                if self.look_target is not None:
                    a = snap.find(self.look_target.id)
                    if a is None and self.look_target.is_alive:   # a static actor: not in the snapshot (CARLA
                        a = self.look_target                       # ue58-dev since f5fb36aed), read it directly
                    if a is not None:
                        lt = a.get_transform().location
                        want = (lt.x, lt.y, lt.z + float(c.get("look_at_up_m", 0.6)))
                elif isinstance(c["look_at"], dict):
                    want = self.point(c["look_at"], 1.0)
                if want is not None:
                    w = smooth_weight(f.step, float(c.get("look_smooth_s", 0.5)))
                    self.look = want if self.look is None else tuple(a + (b - a) * w for a, b in zip(self.look, want))
                if self.look is not None and math.dist(self.look[:2], pos[:2]) < float(c.get("look_max_m", 60.0)):
                    p_a, y_a = look_rotation(pos, look)
                    p_b, y_b = look_rotation(pos, self.look)
                    lw = float(c.get("look_weight", 1.0))
                    # nobody looks backwards over their shoulder: the eyes leave a target that passes behind
                    # (between 90 and 150 deg off straight ahead), else the short way round flips from one side
                    # to the other as it crosses behind (a car passing behind the pedestrian: 300 deg/s)
                    behind = abs((y_b - y_a + 180.0) % 360.0 - 180.0)
                    lw *= max(0.0, min(1.0, (150.0 - behind) / 60.0))
                    yaw, pitch = angle_lerp(y_a, y_b, lw), p_a + (p_b - p_a) * lw
                    d = 10.0
                    look = (pos[0] + d * math.cos(math.radians(yaw)) * math.cos(math.radians(pitch)),
                            pos[1] + d * math.sin(math.radians(yaw)) * math.cos(math.radians(pitch)),
                            pos[2] + d * math.sin(math.radians(pitch)))
                share = c.get("keep_in_view", KEEP_IN_VIEW)
                if fwd < -0.5 and share:      # over the target's shoulder: the eyes on the car must not lose her
                    look = keep_in_view(pos, look, loc, float(c.get("fov", self.film.fc["fov"])), float(share))
        else:
            return None
        pitch, yaw = look_rotation(pos, look)
        pitch += float(c.get("pitch_offset", 0.0))
        if self.kind == "follow":     # a head (or a stabilised camera) turns smoothly: the view's own angles
            tau = float(c.get("turn_smooth_s", TURN_SMOOTH_S))     # through a short low-pass (0: off)
            if getattr(self, "_view", None) is not None and tau > 0:
                w = smooth_weight(f.step, tau)
                pitch = self._view[0] + (pitch - self._view[0]) * w
                yaw = angle_lerp(self._view[1], yaw, w)
            self._view = (pitch, yaw)
        return carla.Transform(carla.Location(*pos), carla.Rotation(pitch=pitch, yaw=yaw))

    def _steady(self, loc, vel, dt, tau):
        st = getattr(self, "_spring", None)
        if tau <= 0:
            return loc
        if st is None or math.dist(st[0], loc) > STEADY_RESET_M:
            self._spring = (tuple(loc), tuple(vel))
            return loc
        p, v = steady_step(st[0], st[1], loc, vel, dt, tau)
        self._spring = (p, v)
        return p

    def _measured_velocity(self, loc, reported, t):
        """The target's velocity from its positions over the last tick, low-passed (0.1 s); the reported one on the
        first tick and after a jump (a new target, a teleport)."""
        prev = self._vel
        if prev is None or t <= prev[1] or math.dist(prev[0], loc) > STEADY_RESET_M:
            v = tuple(reported)
        else:
            dt = t - prev[1]
            raw = tuple((a - b) / dt for a, b in zip(loc, prev[0]))
            w = smooth_weight(dt, 0.1)
            v = tuple(o + (n - o) * w for o, n in zip(prev[2], raw))
        self._vel = (tuple(loc), t, v)
        return v

    def _dolly(self, loc, vel, offset, dt):
        """The tree dolly's share for this frame: the largest clear share now and 0.6 / 1.2 s ahead, approached
        smoothly (in over DOLLY_IN_S, out over DOLLY_OUT_S), never more than what is clear now."""
        yaw = self.yaw
        poses = [(loc[0], loc[1], loc[2], yaw)] + [(loc[0] + vel[0] * h, loc[1] + vel[1] * h, loc[2] + vel[2] * h, yaw)
                                                    for h in LOOKAHEAD_S]
        want, now = tree_dolly(poses, offset, self.film.trees)
        self.dolly, self._dolly_v = dolly_step(self.dolly, getattr(self, "_dolly_v", 0.0), want, now, dt)
        return self.dolly

    def _boom(self, loc, pos, dt, release_s, ahead=None):
        """The follow camera's position with its boom shortened in front of what lies between it and the target;
        ahead: (target, camera) 0.6 s ahead, so that a wall coming up pulls the boom in smoothly beforehand."""
        import carla
        if getattr(self, "_pivot_up", None) is None:    # above the target's own roof (a bus is 3-4 m tall)
            try:
                bb = self.target.bounding_box
                self._pivot_up = max(BOOM_PIVOT_UP, bb.location.z + bb.extent.z + 0.4)
            except (RuntimeError, AttributeError):
                self._pivot_up = BOOM_PIVOT_UP
        pivot = (loc[0], loc[1], loc[2] + self._pivot_up)
        full = math.dist(pivot, pos)
        if full < 0.5:
            return pos

        def hit_share(pv, cam):
            hits = self.film.world.cast_ray(carla.Location(*pv), carla.Location(*cam))
            names = {str(h.label).split(".")[-1] for h in hits}
            self._hits = [(str(h.label).split(".")[-1], round(math.dist(pv, (h.location.x, h.location.y,
                                                                            h.location.z)), 1)) for h in hits]
            blocking = [h for h in hits if str(h.label).split(".")[-1] in BOOM_BLOCKERS]
            dists = [math.dist(pv, (h.location.x, h.location.y, h.location.z)) for h in blocking]
            vehicles_only = bool(blocking) and all(str(h.label).split(".")[-1] in BOOM_VEHICLES for h in blocking)
            return boom_share(None, dists, max(0.5, math.dist(pv, cam)), dt, release_s), names, vehicles_only
        try:
            now, names, veh = hit_share(pivot, pos)
            hits_now = self._hits
            # a van, lorry or bus behind the target (a queue at a light): the camera rises over it rather than
            # pulling in to its roof (2026-11-29 test: the boom came in to 3 m behind the Shibuya taxi at a red light)
            want_up = 0.0
            if now < 0.98 and veh:
                for up in BOOM_RAISE_M:
                    if hit_share(pivot, (pos[0], pos[1], pos[2] + up))[0] >= 0.98:
                        want_up = up
                        break
            want_up = self._held_raise(want_up, now < 0.98 and veh)
            self._raise, self._raise_v = steady_step((getattr(self, "_raise", 0.0),),
                                                     (getattr(self, "_raise_v", 0.0),), (want_up,), (0.0,), dt,
                                                     BOOM_RAISE_S)
            self._raise, self._raise_v = max(0.0, self._raise[0]), self._raise_v[0]
            if self._raise > 0.01:
                pos = (pos[0], pos[1], pos[2] + self._raise)
                now, names, veh = hit_share(pivot, pos)
                hits_now = self._hits
            soon = now
            if ahead is not None:
                apv = (ahead[0][0], ahead[0][1], ahead[0][2] + self._pivot_up)
                acam = (ahead[1][0], ahead[1][1], ahead[1][2] + self._raise)
                s_ahead, _, s_veh = hit_share(apv, acam)
                # only what stands still is seen coming: a vehicle on that line now (the bus following the taxi
                # into the box) moves on with the target; the boom pulled in to 0.18 for it with a jolt QA flagged
                # (2026-12-01, twin_shibuya 44-47 s). Vehicles in the way now: the rise above
                if not s_veh:
                    soon = s_ahead
        except (RuntimeError, AttributeError):      # an older server without cast_ray: as before
            return pos
        hard = not veh or bool(names & BOOM_STATIC)
        f = self.film
        if self.boom is not None and self.boom > now + 0.02 and f.t - getattr(self, "_catch_log", -1e9) >= 0.5:
            self._catch_log = f.t       # what pulls the boom in where nothing did before (QA: camera jitter)
            f.log(f"film {self.name}: boom caught in from {self.boom:.2f} to {now:.2f} at t = {f.t:.2f} s, raised "
                  f"{self._raise:.1f} m, soon {soon:.2f}, {'hard' if hard else 'soft'}; hits {hits_now}")
        self.boom, self._boom_v = boom_step(self.boom, getattr(self, "_boom_v", 0.0), now, soon, dt, release_s,
                                            hard=hard)
        self.boom_hits = names
        k = self.boom
        if (k < 0.9 or self._raise > 0.3) and f.t - getattr(self, "_boom_log", -1e9) >= 2.0:
            self._boom_log = f.t
            f.log(f"film {self.name}: boom {k:.2f}, raised {self._raise:.1f} m at t = {f.t:.1f} s "
                  f"({', '.join(sorted(names)) or 'clear now, a wall ahead'})")
        return tuple(a + (b - a) * k for a, b in zip(pivot, pos))

    def _held_raise(self, want_up, vehicles):
        """The rise the boom aims for: want_up, or a higher one that vehicles needed within BOOM_RAISE_HOLD_S (no
        rise-fall-rise cycles while a vehicle stays close)."""
        t = self.film.t
        held = getattr(self, "_raise_hold", None)
        if want_up > 0.0:
            if held is None or want_up >= held[0] or t - held[1] > BOOM_RAISE_HOLD_S:
                self._raise_hold = (want_up, t)
            else:
                self._raise_hold = (held[0], t)       # still needed: hold the higher one
            return self._raise_hold[0]
        if held is not None and (vehicles or t - held[1] <= BOOM_RAISE_HOLD_S):
            if vehicles:                               # still blocked by vehicles (no rise clears it): keep it up
                self._raise_hold = (held[0], t)
            return held[0]
        self._raise_hold = None
        return 0.0

    def update(self, t, snap):
        import carla
        f = self.film
        if self.kind in ("follow",) and self.target is not None and snap.find(self.target.id) is None:
            alt = f.target_of(self.c)     # it left the world: pick another
            if alt is not None and alt.id != self.target.id:
                f.log(f"film {self.name}: target {self.target.id} gone, now {alt.id} {alt.type_id}")
                self.target, self.yaw, self._pivot_up = alt, None, None
                self._spring = self._view = None
        if self.kind in ("tripod", "orbit", "path", "follow"):
            tf = self.transform(t + f.step, snap)
            if tf is not None:
                f.queue(carla.command.ApplyTransform(self.camera.id, tf))
        if f.shown(t):
            a = snap.find(self.camera.id)
            if a is not None:
                tf = a.get_transform()
                self.poses.append((round(t, 4), tf.location.x, tf.location.y, tf.location.z, tf.rotation.yaw,
                                   tf.rotation.pitch))


class Film:
    """The film cameras of one trial. tick(t, snap) once per tick after the world tick; close() at the end."""

    def __init__(self, fc, world, geo, out, log, actors, step, queue_cmd, drone_world=None, focus=None,
                 server_major=0):
        self.fc = spec(fc)
        self.server_major = int(server_major)     # 1: CARLA 1.0 (the realism guard reads tag 0 as our content)
        self.world, self.geo, self.log, self.step = world, geo, log, float(step)
        self.cmap = world.get_map()
        self.actors = actors                # name -> actor (participant roles, agent ids)
        self.queue = queue_cmd
        self.drone_world = drone_world
        # the runner's focus actors (participants): SUMO traffic, scenery, parked cars and traffic lights appear near
        # them; free cameras join the list, so what they film is there even far from the participants
        self.focus_list = focus if isinstance(focus, list) else None
        self.focus = (lambda: [a.get_location() for a in self.focus_list[:1]]) if self.focus_list is not None else \
            (focus or (lambda: None))
        self.start, self.duration = float(self.fc["start_s"]), float(self.fc["duration_s"])
        self.fps, self.n = float(self.fc["fps"]), self.fc["frames"]
        self.segs = segment_frames(self.fc["segments"] or [(self.start, self.start + self.duration)], self.fps)
        self.dir = Path(out) / "film"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.rigs = [Rig(self, c) for c in self.fc["cameras"]]
        self.trees = None                   # TreeGrid of the scenery's trees (set_trees), for chase cameras
        self.parts = {}                     # role -> participant (hold): its input says when SUMO drives it
        self.delay = 0.0                    # how much later than start_s the clip starts (a vehicle not on its road)
        self._ready, self._wait_log = {}, -1e9
        self.sim0 = self.ts0 = None
        self.t = 0.0
        self.started = False
        self.jobs = queue.Queue(maxsize=256)
        self.quality = int(self.fc["jpeg_quality"])
        self.writers = [threading.Thread(target=self._write, daemon=True) for _ in range(3)]
        for w in self.writers:
            w.start()
        log(f"film: {len(self.rigs)} camera(s), {self.n} frames at {self.fps:g} fps from t = {self.start:g} s"
            + (f" in {len(self.segs)} segments ({', '.join(f'{t0:g}-{t0 + n / self.fps:g}' for _k, n, t0 in self.segs)}"
               " s, jump cuts)" if len(self.segs) > 1 else ""))

    def shown(self, t):
        """Whether trial time t is in the clip (a segment, with a tick's slack at its end)."""
        return any(t0 - 1e-6 <= t <= t0 + n / self.fps + self.step for _k, n, t0 in self.segs)

    def _move_start(self, start):
        """The clip starts at `start` instead (waiting for its vehicle): every segment moves with it."""
        d = start - self.start
        self.start = start
        self.segs = [(k0, n, t0 + d) for k0, n, t0 in self.segs]

    def set_trees(self, shapes):
        """The scenery's trees (tree_shapes) that chase cameras keep off their boom."""
        self.trees = TreeGrid(shapes)
        self.log(f"film: chase cameras keep clear of {self.trees.n} trees")

    def hold(self, parts):
        """Keep host-local drivers standing until their hold time (wraps their input)."""
        import carla
        self.parts.update({p.role: p for p in parts})
        for p in parts:
            until = (self.fc.get("hold") or {}).get(p.role)
            if until is None or p.input is None:
                continue
            if hasattr(p.input, "hold"):     # the SUMO driver: enters SUMO when the hold ends (sumodriver.py)
                p.input.hold(until)
                self.log(f"film: {p.role} waits until t = {float(until):g} s" if not isinstance(until, dict) else
                         f"film: {p.role} waits to arrive at its next signal {until.get('after_s', 3)} s after it "
                         f"turns {until.get('arrive', 'red')} (egostart.arrival_release)")
                continue
            if isinstance(until, dict):      # only the SUMO driver reads signals ahead
                self.log(f"film: {p.role} is not SUMO-driven: its hold {until} ends at not_before_s")
                until = float(until.get("not_before_s", 0.0) or 0.0)
            orig = p.input.control

            def control(actor, events=(), orig=orig, until=float(until)):
                if self.t < until:
                    return carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True)
                return orig(actor, events)
            p.input.control = control
            self.log(f"film: {p.role} waits until t = {until:g} s")

    def target_of(self, c):
        """The actor camera c films: its `target` (a tripod's `look`), else the first of `else_target` that is there."""
        for name in [c.get("target") or c.get("look"), *(c.get("else_target") or [])]:
            a = self.actor(name, near=c.get("near"))
            if a is not None:
                return a
        return None

    def actor(self, name, near=None):
        if name is None:
            return None
        a = self.actors(name) if not isinstance(name, dict) else None
        sub = name[5:] if isinstance(name, str) and name.startswith("type:") else None
        if a is not None or (name not in PICK and sub is None):
            return a
        if near:
            x, y = self.geo.to_carla(near["lat"], near["lon"])
        else:
            locs = self.focus() or []
            if not locs:
                return None
            x, y = locs[0].x, locs[0].y
        pat = "walker.pedestrian.*" if name == "walker" else "vehicle.*"
        best, bd = None, 1e18
        for a in self.world.get_actors().filter(pat):
            tid = a.type_id
            if sub is not None:
                if sub not in tid and sub not in bikeriders.stock_of(tid):      # an omafiets with another rider
                    continue
            elif name != "walker" and PICK[name] and not any(k in tid for k in PICK[name]):
                continue
            if name == "car" and any(k in tid for k in PICK["bike"] + PICK["bus"]):
                continue
            if a.attributes.get("role_name") not in (None, "", "autopilot", "sumo_driver", "crowd"):
                continue      # not a participant or agent
            loc = a.get_location()
            v = a.get_velocity()
            d = (loc.x - x) ** 2 + (loc.y - y) ** 2 + (0.0 if v.x * v.x + v.y * v.y > 1.0 else 400.0)
            if d < bd:
                best, bd = a, d
        return best

    def not_ready(self, t, snap):
        """[(camera, why)] of the cameras on a vehicle that is not on its road yet or has not moved since it got
        there (a SUMO-driven participant waiting under its spawn for its hold or for SUMO to insert it)."""
        from . import egostart
        from .geo import nearest_waypoint
        out = []
        for r in self.rigs:
            if r.kind not in ("attach", "follow"):
                continue
            name = r.c.get("target")
            a = self.target_of(r.c) if name else None
            if a is None or not a.type_id.startswith("vehicle."):
                continue
            rd = self._ready.get(r.name)
            if rd is None or rd.of != a.id:      # another choice of the camera starts its own count
                rd = self._ready[r.name] = egostart.Readiness(moving=bool(self.fc.get("start_moving", True)))
                rd.of = a.id
            p = self.parts.get(name)
            if p is not None and getattr(p.input, "ready", True) is False:
                rd.update(t, (0.0, 0.0), False, "SUMO has not inserted it yet")
                out.append((r.name, rd.why))
                continue
            sa = snap.find(a.id)
            loc = sa.get_transform().location if sa is not None else a.get_location()
            try:
                wp = nearest_waypoint(self.cmap, loc.x, loc.y)
            except RuntimeError:
                wp = None
            lane_z = wp.transform.location.z if wp is not None else None
            lat = math.hypot(wp.transform.location.x - loc.x, wp.transform.location.y - loc.y) - \
                0.5 * float(getattr(wp, "lane_width", 0.0) or 0.0) if wp is not None else None
            if a.attributes.get("number_of_wheels") == "2":
                lat = None      # a bike on its cycle path is on its way there, however far from the driving lane
            ok, why = egostart.on_road(loc.z, lane_z, max(0.0, lat) if lat is not None else None)
            if not rd.update(t, (loc.x, loc.y), ok, why):
                out.append((r.name, rd.why))
        return out

    def tick(self, t, snap):
        self.t = t
        if self.sim0 is None:
            self.sim0 = snap.timestamp.elapsed_seconds - t
            self.ts0 = self.sim0 + self.start
        settle = float(self.fc["settle_s"])
        waiting = []
        if not self.started and t >= self.start - settle - READY_LEAD_S:
            waiting = self.not_ready(t, snap)     # watched from READY_LEAD_S before: a car long on its road passes
        if not self.started and t >= self.start - settle - 1e-6:
            if waiting and self.delay < float(self.fc.get("max_wait_s", 30.0)):
                # the clip waits for its vehicle: the frame grid moves on with the clock
                self._move_start(t + self.step + settle)
                self.ts0 = self.sim0 + self.start
                self.delay = self.start - float(self.fc["start_s"])
                if t - self._wait_log >= 2.0:
                    self._wait_log = t
                    self.log(f"film: waiting for {', '.join(f'{n} ({w})' for n, w in waiting)}; the clip now "
                             f"starts at t = {self.start:.2f} s")
                return
            if waiting:
                self.log(f"film: WARNING starting after {self.delay:.1f} s although "
                         f"{', '.join(f'{n} ({w})' for n, w in waiting)}")
            elif self.delay > 0:
                self.log(f"film: the clip starts at t = {self.start:.2f} s, {self.delay:.2f} s after start_s "
                         f"(its vehicle got onto its road late)")
            self.started = True
            for r in self.rigs:
                r.spawn(self._blueprint(r.c))
                self.log(f"film: camera {r.name} ({r.kind}) at t = {t:.2f} s")
        if self.started:
            for r in self.rigs:
                r.update(t, snap)

    def _blueprint(self, c=None):
        """The camera blueprint: the film's size, fov and attributes, with a camera's own fov and attributes."""
        from . import look
        from .compat import setup_camera
        c = c or {}
        bp = self.world.get_blueprint_library().find("sensor.camera.rgb")
        # film.capture (look.py; default: simulation.capture's defaults): rendered at 2x and downscaled by the
        # writers, no motion blur or flare, bloom 0.3, a manual exposure from the sun and clouds (0.9.x)
        cap = {**look.settings(self.fc.get("capture", {})), "profile": None}   # run.py resolved it (look.film_profile)
        w, h = look.capture_size(self.fc["size"], cap)
        bp.set_attribute("image_size_x", str(int(w)))
        bp.set_attribute("image_size_y", str(int(h)))
        bp.set_attribute("fov", str(c.get("fov", self.fc["fov"])))
        if bp.has_attribute("sensor_tick"):
            bp.set_attribute("sensor_tick", "0.0")       # every tick: images are picked by their timestamp
        setup_camera(bp, 0.0, self.fc.get("camera_profile") or look.LENS_FX["Dashcam"], world=self.world, capture=cap)
        for k, v in {**(self.fc.get("attributes") or {}), **(c.get("attributes") or {})}.items():
            if bp.has_attribute(k):
                bp.set_attribute(k, str(v))
        return bp

    def _write(self):
        from PIL import Image
        while True:
            job = self.jobs.get()
            if job is None:
                return
            path, raw, w, h = job
            try:
                arr = np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 4)[:, :, 2::-1]
                from . import look
                arr = look.downscale(np.ascontiguousarray(arr), tuple(int(v) for v in self.fc["size"]))
                Image.fromarray(np.ascontiguousarray(arr)).save(path, quality=self.quality)
            except Exception as e:  # noqa: BLE001 - a lost frame shows in the check, never stops the trial
                self.log(f"film: could not write {path.name} ({e})")
            finally:
                self.jobs.task_done()

    def close(self):
        import time
        t_end = time.time() + 10.0        # images of the last ticks may still be on their way
        waiting = [r for r in self.rigs if r.camera is not None and r.images]
        while time.time() < t_end and any(len(r.kept) < self.n for r in waiting):
            time.sleep(0.2)
        for r in self.rigs:
            for cam in (r.sem, r.camera):
                if cam is not None:
                    try:
                        cam.stop()
                        cam.destroy()
                    except RuntimeError:
                        pass
        self.jobs.join()
        for _ in self.writers:
            self.jobs.put(None)
        summary = {}
        for r in self.rigs:
            with open(r.dir / "frames.csv", "w", newline="") as fh:
                w = csv.writer(fh, delimiter=";")
                w.writerow(["index", "frame", "t"])
                for k in sorted(r.kept):
                    w.writerow([k, r.kept[k][0], f"{r.kept[k][1]:.4f}"])
            with open(r.dir / "camera.csv", "w", newline="") as fh:
                w = csv.writer(fh, delimiter=";")
                w.writerow(["t", "x", "y", "z", "yaw", "pitch"])
                w.writerows(r.poses)
            chk = check_frames([(k, v[0], v[1]) for k, v in r.kept.items()], self.fps, self.step, self.n,
                               cuts=cut_frames(self.segs))
            summary[r.name] = {k: (v[:20] if isinstance(v, list) else v) for k, v in chk.items()}
            summary[r.name]["images"] = r.images is not False
            summary[r.name]["poses"] = len(r.poses)
            self.log(f"film: {r.name} kept {chk['frames']} of {self.n} frames, even {chk['even']}, "
                     f"missing {len(chk['missing'])}")
            summary[r.name]["realism"] = realism(r, self.n, unlabelled_scene=self.server_major >= 1)
            from . import look
            summary[r.name]["semantic_tags"] = look.tag_shares(r.sem_tags)      # what the guard saw
            if summary[r.name]["realism"]:
                self.log(f"film: {r.name} REJECTED by the realism guard: {'; '.join(summary[r.name]['realism'])}")
        import json
        (self.dir / "film.json").write_text(json.dumps({
            "fps": self.fps, "start_s": self.start, "frames": self.n, "step": self.step,
            "segments": [[round(t0, 4), round(t0 + n / self.fps, 4)] for _k, n, t0 in self.segs] if len(self.segs) > 1
            else None, "cameras": summary}, indent=2))
        return summary
