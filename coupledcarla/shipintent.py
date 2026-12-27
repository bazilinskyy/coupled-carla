"""Ships that tell each other where they are going to sail: the counterpart on the water of the cars that mind the other
lanes (ehmilink.py). Without it a ship judges another by the course and speed it has now, so in a bend she sees dangers
that are none and misses others.

    ships:
      colregs: true                          # who gives way stays with the rules (colregs.py)
      intent: {strategy: share, share: 0.5, minutes: 8}

  share   an equipped ship sends her track for the next `minutes`: along her route at her speed, or the course she has
          altered to and then back, sailed ahead in her own ship model. Equipped ships judge each other by these tracks;
          the others see courses and speeds only
  agree   the same, and when the ship that gives way has no room to do it well she asks the one that stands on, who then
          acts at once and does not wait until the last minutes (rule 17 lets her act; that she is asked is our addition)

`share` is the part of the ships that is equipped (fixed per name; `intent: true | false` on a ship of the fleet decides
for her). A replayed ship sends what she really sailed next. A participant's ship sends her automation's route; steered
by hand she sends nothing, and her radar still shows what the others send, if she is equipped.

ASSUMED: no delay, no loss, nobody sends a wrong track. Today's AIS sends no tracks; route exchange between ships has been
tried at sea, so a small share is the near future and a share of 1 the far one.
"""
import math
import zlib

import numpy as np

from . import shipmodel as sm

STRATEGIES = ("share", "agree")
DEFAULTS = {"strategy": "share", "share": 1.0, "minutes": 8.0}
STEP_S = 10.0                 # between the points of a track
NEAR_S, NEAR_SHARE = 45.0, 0.5   # on courses alone within this share of the wanted distance in less than this: a danger,
                              # whatever the tracks say (they were sailed ahead in the model, not in the water)
HOLD_S = 180.0                # how long a ship that has altered is taken to hold that course before she turns back


def settings(value):
    """`ships.intent` over DEFAULTS, or None: True, a strategy's name or a mapping."""
    if not value:
        return None
    return {**DEFAULTS, **({"strategy": value} if isinstance(value, str) else value if isinstance(value, dict) else {})}


def equipped(name, sp, own=None):
    """Whether this ship sends and receives tracks; own: her `intent` in the fleet."""
    if sp is None:
        return False
    return bool(own) if own is not None else zlib.crc32(str(name).encode()) / 2 ** 32 < float(sp["share"])


def along(start, points, speed, seconds, course=None, hold_s=HOLD_S):
    """[(north, east), ...] every STEP_S from now on: from start through points at speed (m/s), after hold_s on course
    (rad) when one is given; beyond the last point she lies still."""
    n = int(round(seconds / STEP_S)) + 1
    legs, at = [], tuple(start)
    if course is not None:
        d = speed * min(hold_s, seconds)
        legs.append((at[0] + d * math.cos(course), at[1] + d * math.sin(course)))
    legs += [tuple(p) for p in points]
    out, k, left = [at], 0, 0.0
    for _ in range(n - 1):
        left = speed * STEP_S
        while k < len(legs) and left > 0.0:
            d = math.dist(at, legs[k])
            if d > left:
                at = (at[0] + left * (legs[k][0] - at[0]) / d, at[1] + left * (legs[k][1] - at[1]) / d)
                left = 0.0
            else:
                at, left, k = legs[k], left - d, k + 1
        out.append(at)
    return np.array(out)


def of_ship(ship, seconds, voyage=None, waypoints=None):
    """The track that a ship sends, or None when nothing is known of her intentions. ship: a shipmodel.Ship or a
    ships.TrackPlayer; voyage: her shiproute.Voyage; waypoints: those of a plain autopilot."""
    fixes = getattr(ship, "fixes", None)
    if fixes is not None:                              # a replayed ship: what she sailed next
        t = ship.t + np.arange(int(round(seconds / STEP_S)) + 1) * STEP_S
        return np.column_stack([np.interp(t, [f[0] for f in fixes], [f[k] for f in fixes]) for k in (1, 2)])
    speed = ship.speed_over_ground
    if voyage is not None:
        return voyage.sail_ahead(ship, seconds)
    if waypoints is None:
        return None
    return along((ship.x, ship.y), waypoints, speed, seconds)


def straight(p, v, n):
    t = np.arange(n)[:, None] * STEP_S
    return np.asarray(p, float) + t * np.asarray(v, float)


def closest(mine, theirs):
    """(CPA in m, seconds to it) of two tracks with points every STEP_S, taken as straight between them."""
    n = min(len(mine), len(theirs))
    d = np.asarray(mine[:n]) - np.asarray(theirs[:n])
    if n == 1:
        return float(np.hypot(*d[0])), 0.0
    a, b = d[:-1], np.diff(d, axis=0)
    s2 = (b * b).sum(1)
    f = np.clip(np.divide(-(a * b).sum(1), s2, out=np.zeros(n - 1), where=s2 > 1e-9), 0.0, 1.0)
    r = np.hypot(*(a + f[:, None] * b).T)
    k = int(np.argmin(r))
    return float(r[k]), float((k + f[k]) * STEP_S)


def cpa(p, v, o, after=0.0):
    """(CPA, seconds to it) with ship o (shiproute.seen) by the track she sent, `after` seconds from now; p, v: my place
    and velocity then. Beyond the end of her track nothing is known."""
    track = o.track
    if after:
        t = np.arange(len(track)) * STEP_S
        track = np.column_stack([np.interp(t + after, t, track[:, k]) for k in (0, 1)])[:max(1, len(track) - int(
            math.ceil(after / STEP_S)))]
    return closest(straight(p, v, len(track)), track)


def says(voyage):
    """What an equipped ship says of herself, in a few words, for the others' radar."""
    way = voyage.way if voyage is not None else None
    if way is None or not (way.alter or way.factor < 1.0):
        return ""
    out = []
    if way.alter:
        out.append(f"altering to {'starboard' if way.alter > 0 else 'port'}, course {math.degrees(way.to) % 360:03.0f}")
    if way.factor < 1.0:
        out.append("stopping" if way.factor == 0.0 else "slowing down")
    return ", ".join(out) + (", needs room" if way.short else "")


def to_carla(track, every=3):
    """A track's points for the radar: [[x, y], ...] in CARLA metres, one in `every`."""
    return [[round(v, 1) for v in sm.to_carla(float(n), float(e), 0.0)[:2]] for n, e in track[::every]]


def check(value, where, error):
    """Problems in `ships.intent`."""
    if value is None or isinstance(value, bool):
        return
    if not isinstance(value, (dict, str)):
        error(where, f"{value!r} is not true, a strategy ({', '.join(STRATEGIES)}) or a mapping ({', '.join(DEFAULTS)})")
        return
    for k in sorted(set(value if isinstance(value, dict) else ()) - set(DEFAULTS)):
        error(where, f"unknown key {k!r} ({', '.join(DEFAULTS)})")
    sp = settings(value)
    if sp["strategy"] not in STRATEGIES:
        error(where, f"strategy {sp['strategy']!r} is not {' or '.join(STRATEGIES)}")

    def number(v):
        return isinstance(v, (int, float)) and not isinstance(v, bool)
    if not (number(sp["share"]) and 0.0 <= sp["share"] <= 1.0):
        error(where, "share must be between 0 and 1")
    if not (number(sp["minutes"]) and 1.0 <= sp["minutes"] <= 30.0):
        error(where, "minutes must be between 1 and 30")
