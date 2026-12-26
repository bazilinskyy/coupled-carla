"""What a contact between two ships does to them:

    ships:
      contact: participants       # contacts a participant's ship is in | all: also between AI ships | false: none

Two rigid bodies in the horizontal plane that touch at one point. When their waterlines (shippilot.outline) overlap, an
impulse along the contact's normal takes away the speed at which they close there, and the ships are moved apart to
where they just touch, each by her share (the lighter one more). Each ship weighs what the manoeuvring model says: her
mass and yaw inertia with the added masses of the water (shipmodel.Hull: m + m_x ahead, m + m_y sideways, I_zG +
x_G^2 m + J_z in yaw), so a ship is harder to push sideways than ahead. No new coefficient, but three choices of ours:
- no rebound (restitution 0): steel that yields does not spring back;
- no friction along the sides: they slide past each other;
- a ship aground and a replayed one (AIS) do not move: the one is held by the ground, the other does what she did.
The energy that the closing speed loses is logged (MJ). Not modelled: the damage, the hulls' give (the contact lasts one
tick), the coupling of sway and yaw through x_G, heel, the water between two hulls before they touch, and that a real
crew would stop after a collision: an AI ship goes on with her route.
"""
import math

import numpy as np

MODES = ("participants", "all")
APART_M = 1.0                   # a contact ends when the ships are this far apart
SETTLE_M = 1.0                  # ships that start inside each other are moved apart by at most this per tick


def _outward(ring):
    """The ring's edges as (points, outward unit normals), without edges of no length."""
    r = np.asarray(ring, dtype=float)
    d = np.roll(r, -1, axis=0) - r
    ln = np.hypot(d[:, 0], d[:, 1])
    area = float(np.sum(r[:, 0] * np.roll(r[:, 1], -1) - np.roll(r[:, 0], -1) * r[:, 1]))
    keep = ln > 1e-9
    n = np.column_stack([d[:, 1], -d[:, 0]])[keep] / ln[keep, None]
    return r[keep], n if area > 0 else -n


def _clip(poly, pts, normals):
    """The part of a convex polygon inside another, given by its edges' points and outward normals."""
    out = [tuple(p) for p in poly]
    for p, n in zip(pts, normals):
        side = [(q[0] - p[0]) * n[0] + (q[1] - p[1]) * n[1] for q in out]
        new = []
        for i, q in enumerate(out):
            j = i - 1
            if (side[i] <= 0) != (side[j] <= 0):
                f = side[j] / (side[j] - side[i])
                new.append((out[j][0] + f * (q[0] - out[j][0]), out[j][1] + f * (q[1] - out[j][1])))
            if side[i] <= 0:
                new.append(q)
        out = new
        if not out:
            break
    return out


def overlap(a, b):
    """(normal from a to b, depth, contact point) of two convex rings that overlap, else None."""
    pa, na = _outward(a)
    pb, nb = _outward(b)
    da = (pa * na).sum(1) - (np.asarray(b, dtype=float) @ na.T).min(0)
    db = (pb * nb).sum(1) - (np.asarray(a, dtype=float) @ nb.T).min(0)
    i, j = int(np.argmin(da)), int(np.argmin(db))
    depth = min(da[i], db[j])
    if depth <= 0.0:
        return None
    n = na[i] if da[i] <= db[j] else -nb[j]
    common = _clip(a, pb, nb)
    at = np.mean(common, axis=0) if common else (np.mean(a, axis=0) + np.mean(b, axis=0)) / 2.0
    return (float(n[0]), float(n[1])), float(depth), (float(at[0]), float(at[1]))


class Body:
    """A ship as a rigid body in the model's earth frame (north, east; heading and turning clockwise). ship: with x, y,
    psi, u, vm, r (shipmodel.Ship); fixed: she is not moved."""

    def __init__(self, ship, hull, fixed=False):
        self.ship, self.fixed = ship, fixed
        c, s = math.cos(ship.psi), math.sin(ship.psi)
        self.c, self.s = c, s
        m, scale = hull.mass, 0.5 * hull.rho * hull.lpp ** 2 * hull.draught
        self.inv = (0.0, 0.0, 0.0, 0.0) if fixed else (
            1.0 / (m + hull.mx * scale), 1.0 / (m + hull.my * scale),
            1.0 / (m * (hull.gyration * hull.lpp) ** 2 + hull.x_g ** 2 * m + hull.jz * scale * hull.lpp ** 2), 1.0 / m)

    def velocity(self, p):
        """Of the hull at a place (north, east), through the water (the current carries both ships alike)."""
        sh = self.ship
        dn, de = p[0] - sh.x, p[1] - sh.y
        return (sh.u * self.c - sh.vm * self.s - sh.r * de, sh.u * self.s + sh.vm * self.c + sh.r * dn)

    def give(self, p, n):
        """How much the hull at p gives way along n per unit of impulse there."""
        ahead, side = n[0] * self.c + n[1] * self.s, -n[0] * self.s + n[1] * self.c
        turn = (p[0] - self.ship.x) * n[1] - (p[1] - self.ship.y) * n[0]
        return ahead ** 2 * self.inv[0] + side ** 2 * self.inv[1] + turn ** 2 * self.inv[2]

    def push(self, p, n, j):
        sh = self.ship
        turn = (p[0] - sh.x) * n[1] - (p[1] - sh.y) * n[0]
        sh.u += j * (n[0] * self.c + n[1] * self.s) * self.inv[0]
        sh.vm += j * (-n[0] * self.s + n[1] * self.c) * self.inv[1]
        sh.r += j * turn * self.inv[2]


def resolve(a, b, ring_a, ring_b, free=lambda body, north, east: True):
    """The contact of two bodies whose rings (north, east) overlap: changes their speeds and places. Returns {closing_mps,
    energy_j, at}, or None when they do not overlap. free(body, north, east): whether she may be put there."""
    hit = overlap(ring_a, ring_b)
    if hit is None:
        return None
    n, depth, p = hit
    va, vb = a.velocity(p), b.velocity(p)
    closing = (va[0] - vb[0]) * n[0] + (va[1] - vb[1]) * n[1]
    give = a.give(p, n) + b.give(p, n)
    energy = 0.0
    if closing > 0.0 and give > 0.0:
        j = closing / give
        a.push(p, n, -j)
        b.push(p, n, j)
        energy = 0.5 * j * closing
    move = min(depth, SETTLE_M)
    share = [a.inv[3], b.inv[3]]
    for _ in range(2):
        total = sum(share)
        if total <= 0.0:
            break
        new = [(q.ship.x + d * n[0] * move * w / total, q.ship.y + d * n[1] * move * w / total)
               for q, d, w in ((a, -1.0, share[0]), (b, 1.0, share[1]))]
        ok = [w == 0.0 or free(q, *at) for q, at, w in zip((a, b), new, share)]
        if all(ok):
            (a.ship.x, a.ship.y), (b.ship.x, b.ship.y) = new
            break
        share = [w if good else 0.0 for w, good in zip(share, ok)]       # against the shore: the other one moves
    return {"closing_mps": max(0.0, closing), "energy_j": energy, "at": p}
