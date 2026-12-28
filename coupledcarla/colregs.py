"""Who gives way to whom when two power-driven ships meet, and how a ship that sails by herself does it: the steering
and sailing rules of the collision regulations (COLREGs, 1972) in sight of one another.

From the rules' text: overtaking is coming up from more than 22.5 deg abaft the other's beam (rule 13), and a later
change of bearing does not end it; on nearly reciprocal courses both alter to starboard (rule 14); when crossing, the
one with the other on her own starboard side keeps clear (rule 15) and does not cut across the bow; the other keeps her
course and speed (rule 17), and acts when the other's action alone is not enough, not to port.

Our own choices, as the rules give no numbers: what counts as nearly reciprocal courses (HEAD_ON_DEG) and everything in
DEFAULTS: the distance a ship wants, how early she looks, the smallest alteration (rule 8: large enough to be seen),
when the ship that stands on acts. Not covered: narrow channels (rule 9), traffic lanes (10), restricted visibility
(19), sound signals, VHF agreements, and the local rules of a port, which in a
fairway usually decide. The order between kinds of vessels (rule 18), sailing vessels among each other (12) and small
craft in a channel (9b, `narrow_channel`) only matter where small craft sail: smallcraft.conduct.
So this makes ships that react in a plausible, repeatable way, not a rule-proof pilot.

She stays on the water: every alteration is first sailed ahead with her own model (shiproute.Voyage.foresee), until the
other is passed and back to her route, and one that comes closer to the land than shore_m is not taken. Then comes
another alteration, less speed, and at last the engine stopped (ship_no_room in the log). In a channel too narrow for
the wanted CPA that is all she does: she does not move over to the starboard side of it (rule 9).
"""
import math

from . import shipintent, smallcraft
from .shipmodel import wrap

OVERTAKING_DEG = 112.5            # 22.5 deg abaft the beam
HEAD_ON_DEG = 10.0                # both see each other within this of right ahead: "nearly reciprocal" (our choice)
DEFAULTS = {
    "cpa_m": 300.0,               # the least distance wanted between the two ships' middles (at least their half
                                  # lengths and breadths together)
    "tcpa_s": 480.0,              # looks this far ahead
    "min_alter_deg": 20.0,        # the smallest alteration of course, ...
    "max_alter_deg": 70.0,        # ... and the largest, in steps of 5 deg
    "stand_on_s": 300.0,          # the ship that stands on acts when the CPA is still too small this long before it
                                  # (two equal ships crossing at 8 to 12 kn: at 180 s they still touched, in the model)
    "slow_factor": 0.5,           # when no alteration does: this share of her speed as well
    "shore_m": 20.0,              # the least water wanted between her hull and the land while she keeps clear (less
                                  # where she already was closer on her route)
    "narrow_channel": False,      # small craft and sailing vessels keep clear of ships of 20 m and more (rule 9b,
                                  # smallcraft.conduct); nothing changes among ships
}
STEP_DEG = 5.0
HOLD = 0.75                       # she keeps a course while it has this share of the water she wants (no hunting)
AGAIN_S = 10                      # when nothing gives the wanted CPA, how often she tries everything again (decisions)


def settings(value, hull=None):
    """A `colregs` setting: False / None: off; True: DEFAULTS; a mapping: over DEFAULTS. A small craft's hull has smaller
    defaults of its own."""
    if not value:
        return None
    return {**DEFAULTS, **getattr(hull, "colregs", {}), **(value if isinstance(value, dict) else {})}


def closest_approach(p, v, q, w):
    """(CPA in m, time to it in s) of two ships at p and q sailing on at v and w; the time is 0 when they already draw
    apart (the CPA is then the range now)."""
    dx, dy, du, dv = q[0] - p[0], q[1] - p[1], w[0] - v[0], w[1] - v[1]
    s2 = du * du + dv * dv
    t = max(0.0, -(dx * du + dy * dv) / s2) if s2 > 1e-9 else 0.0
    return math.hypot(dx + du * t, dy + dv * t), t


def relative_bearing(p, psi, q):
    """The bearing of q from a ship at p heading psi (rad): degrees, + to starboard, -180 .. 180."""
    return math.degrees(wrap(math.atan2(q[1] - p[1], q[0] - p[0]) - psi))


def encounter(p, psi, v, q, psi_q, w):
    """(kind, whether the ship at p gives way) for two ships that would come close: head_on | overtaking (she
    overtakes) | overtaken | crossing | stopped (the other lies still). Positions and velocities in the earth frame (north, east),
    headings in rad. Nearly opposite courses are head_on also when each has the other a little to port: by rule 15 alone
    both would stand on."""
    see, seen = relative_bearing(p, psi, q), relative_bearing(q, psi_q, p)
    if math.hypot(*w) < 0.5:                      # she lies still: whoever moves keeps clear (our choice)
        return "stopped", True
    if abs(seen) > OVERTAKING_DEG and math.hypot(*v) > math.hypot(*w):
        return "overtaking", True
    if abs(see) > OVERTAKING_DEG and math.hypot(*w) > math.hypot(*v):
        return "overtaken", False
    opposite = abs(math.degrees(wrap(psi - psi_q + math.pi))) <= HEAD_ON_DEG
    if (abs(see) <= HEAD_ON_DEG and abs(seen) <= HEAD_ON_DEG) or (opposite and see < 0.0 and seen < 0.0):
        return "head_on", True
    return "crossing", see > 0.0


RULE = {"head_on": 14, "overtaking": 13, "channel": 9, "sail": 18}      # of the one that gives way; crossing: 15


def rule(kind, gives):
    """The number of the rule that says what she has to do in this kind of encounter; None: none does (one lies still, or
    a boat under oars, whose place is our choice). The one that stands on: rule 17."""
    if kind in ("stopped", "oars", "no risk"):
        return None
    return (15 if kind == "crossing" else RULE.get(kind, 17)) if gives else 17


def meeting(me, others, only=None, cpa_m=None, tcpa_s=None):
    """What a take-over request is about: the other ship that would pass within cpa_m in less than tcpa_s, the soonest
    one (only: this one), as {ship, kind, gives_way, rule, bearing_deg (+ starboard), cpa_m, tcpa_s}; None: no such ship.
    me and others: shiproute.seen()'s objects."""
    sp, best = settings(True, me.hull), None
    for o in others:
        if only not in (None, o.name):
            continue
        cpa, tcpa = closest_approach((me.x, me.y), me.vel, (o.x, o.y), o.vel)
        if not (0.0 < tcpa < (sp["tcpa_s"] if tcpa_s is None else tcpa_s)
                and cpa < (sp["cpa_m"] if cpa_m is None else cpa_m)) or best is not None and tcpa >= best["tcpa_s"]:
            continue
        kind, gives = smallcraft.conduct(encounter((me.x, me.y), me.psi, me.vel, (o.x, o.y), o.psi, o.vel), me, o, sp)
        best = {"ship": o.name, "kind": kind, "gives_way": bool(gives), "rule": rule(kind, gives),
                "bearing_deg": round(relative_bearing((me.x, me.y), me.psi, (o.x, o.y)), 1),
                "cpa_m": round(cpa, 1), "tcpa_s": round(tcpa, 1)}
    return best


def says(m, level="rule"):
    """The lines under TAKE OVER for a meeting(): level situation: what comes from where; rule: also her duty."""
    if not m or level not in ("situation", "rule"):
        return []
    b = m["bearing_deg"]
    side = "ahead" if abs(b) <= HEAD_ON_DEG else "astern" if abs(b) > 180.0 - HEAD_ON_DEG else \
        "to starboard" if b > 0 else "to port"
    what = {"head_on": "Vessel ahead on the opposite course", "crossing": f"Vessel crossing, {side}",
            "overtaking": f"Slower vessel {side}", "overtaken": f"Vessel overtaking you, {side}",
            "stopped": f"Vessel lying still {side}", "sail": f"Sailing vessel {side}",
            "oars": f"Rowing boat {side}", "channel": f"Vessel in the channel, {side}"}[m["kind"]]
    out = [f"{what}, {m['tcpa_s'] / 60.0:.1f} min"]
    if level == "rule":
        do = "Keep your course and speed" if not m["gives_way"] else \
            {"head_on": "Alter course to starboard", "crossing": "Give way, do not cross ahead of her",
             "sail": "Give way to sail"}.get(m["kind"], "Keep clear of her")
        out.append(do + (f" (rule {m['rule']})" if m["rule"] else ""))
    return out


class GiveWay:
    """One ship's conduct. decide() is called about once a second with her intended course and the other ships and
    returns the alteration from that course (deg, + starboard; 0: none) and the share of her speed to keep."""

    def __init__(self, sp):
        self.sp = sp
        self.met = {}                 # ship -> (kind, gives way), from the first sign of risk until past and clear
        self.helps = set()            # ships that asked this one to act too (shipintent.py, agree)
        self.alter = 0.0
        self.to = 0.0                 # the course she altered to (rad); she holds it while her route's course turns
        self.factor = 1.0
        self.got = 1.0                # the share of the wanted CPA that her last choice gave
        self.since = 0                # decisions since she last tried everything
        self.short = False            # she cannot have the wanted CPA and water
        self.told = False             # ... or not on the first course tried: said in the log
        self.events = []

    def need(self, me, o):
        return max(self.sp["cpa_m"], sum(h.lpp + h.beam for h in (me.hull, o.hull)) / 2.0)

    def decide(self, me, course, others, current=(0.0, 0.0), room=None, full=None, can_head=None):
        """me and others: objects with x, y, psi, vel (over the ground), hull, name; course: the course she would steer
        without them (rad); current: the water's velocity; room(course, share, seconds): the least water beside her, as
        a share of what she wants (1 or more: enough, 0: land), if she steered that course with that share of her speed
        for so long and then went back to her route; None: no land known. full: her speed when nothing slows her (m/s),
        for a ship that has stopped. can_head(course): whether she can sail that course at all (a yacht); None: any.
        A `track` of theirs (shipintent.py: where they are going to sail; None: not sent) counts instead of their course
        and speed, and me.track, her own, instead of straight on; `asks` on one of them: she gives way, has no room and
        asks this ship to help."""
        sp, p, speed = self.sp, (me.x, me.y), math.hypot(me.vel[0] - current[0], me.vel[1] - current[1])
        # stopped: would it be clear if she went on? A small craft is back at her speed within seconds: always
        if full and (self.factor == 0.0 or smallcraft.is_craft(me.hull)):
            speed = max(speed, full)
        self.since += 1

        def over_ground(psi, share=1.0):
            return (share * speed * math.cos(psi) + current[0], share * speed * math.sin(psi) + current[1])
        ahead, seen = [], set()
        for o in others:
            q = (o.x, o.y)
            cpa, tcpa = closest_approach(p, over_ground(course), q, o.vel)
            now, tnow = closest_approach(p, me.vel, q, o.vel)
            sent, own = getattr(o, "track", None) is not None, getattr(me, "track", None)
            if sent or own is not None:           # tracks for what is coming; past and clear stays with the courses now
                mine = own if own is not None else shipintent.straight(p, over_ground(course), len(o.track))
                seen_cpa, seen_t = cpa, tcpa
                cpa, tcpa = shipintent.closest(mine, o.track if sent else shipintent.straight(q, o.vel, len(own)))
                # what she sees counts too once she has altered (the other's track may count on that) and close by
                if self.alter or seen_t < shipintent.NEAR_S and seen_cpa < shipintent.NEAR_SHARE * self.need(me, o):
                    if 0.0 < seen_t < sp["tcpa_s"] and (seen_cpa < cpa or not 0.0 < tcpa < sp["tcpa_s"]):
                        cpa, tcpa = seen_cpa, seen_t
                now, tnow = (cpa, tcpa) if tnow > 0.0 else (now, tnow)
            # back to her course only with a quarter to spare: no hunting about the limit
            risk = cpa < self.need(me, o) * (1.25 if self.alter else 1.0) and 0.0 < tcpa < sp["tcpa_s"]
            if not risk and o.name in self.met and tnow <= 0.0:
                kind, _ = self.met.pop(o.name)
                self.helps.discard(o.name)
                self.events.append(("ship_clear", f"{me.name} of {o.name} ({kind})"))
            if risk and o.name not in self.met:
                kind, gives = self.met[o.name] = smallcraft.conduct(
                    encounter(p, course, over_ground(course), q, o.psi, o.vel), me, o, sp)
                self.events.append(("ship_meets", f"{me.name} {o.name} {kind}, {'gives way' if gives else 'stands on'}"
                                                  f", CPA {cpa:.0f} m in {tcpa:.0f} s"))
            if 0.0 < tcpa < 2.0 * sp["tcpa_s"] or 0.0 < tnow:
                ahead.append(o)
            if risk:
                kind, gives = self.met[o.name]
                late = now < self.need(me, o) and 0.0 < tnow < smallcraft.patience(o, sp)
                if not gives and getattr(o, "asks", False):
                    late = True
                    if o.name not in self.helps:
                        self.helps.add(o.name)
                        self.events.append(("ship_agrees", f"{me.name} acts too, {o.name} has no room"))
                if gives or late or self.alter:       # once she alters she comes back only when that is safe
                    seen.add(kind)
        held = math.degrees(wrap(self.to - course))
        if not seen:
            if room is not None and (self.alter or self.factor < 1.0) and abs(held) <= 90.0 \
                    and room(course, 1.0, 0.0) < 1.0 <= room(self.to, self.factor, 60.0):
                self.alter = held                     # no room yet to turn back to her route: she goes on as she is
                return held, self.factor
            self.short = self.told = False
            return self._set(me, course, 0.0, 1.0)
        lead = me.hull.lpp                            # she sails about her length before the new course bites

        def least(alter, share=1.0):
            """The worst (CPA / wanted CPA) on this alteration, and for how long she would have to hold it."""
            psi, t0 = course + math.radians(alter), lead / max(speed, 0.5)
            v, a = over_ground(psi, share), (p[0] + me.vel[0] * t0, p[1] + me.vel[1] * t0)
            worst, till = 9.9, 60.0
            for o in ahead:
                if getattr(o, "track", None) is not None:
                    cpa, tcpa = shipintent.cpa(a, v, o, after=t0)
                else:
                    cpa, tcpa = closest_approach(a, v, (o.x + o.vel[0] * t0, o.y + o.vel[1] * t0), o.vel)
                if tcpa > 0.0:
                    worst, till = min(worst, cpa / self.need(me, o)), max(till, min(tcpa, sp["tcpa_s"]))
            return worst, till

        def water(alter, share, till):
            return 9.9 if room is None else room(course + math.radians(alter), share, till)
        keep = None                                   # what she does now, when that is all right
        if (self.alter or self.factor < 1.0) and abs(held) <= 90.0:
            worst, till = least(held, self.factor)
            if worst >= 0.9 * min(1.0, self.got) and water(held, self.factor, till) >= HOLD:
                keep = worst
                if not (self.short and self.since >= AGAIN_S):
                    self.alter = held                 # enough: she holds it, no hunting
                    return held, self.factor
        self.since = 0
        k0, k1 = (round(sp[x] / STEP_DEG) for x in ("min_alter_deg", "max_alter_deg"))
        # past her on either side, else never to port
        sides = (1, -1) if seen <= {"overtaking", "stopped"} | smallcraft.EITHER_SIDE else (1,)
        options = [side * STEP_DEG * k for k in range(k0, k1 + 1) for side in sides]
        if can_head is not None:
            options = [a for a in options if can_head(course + math.radians(a))]
        best, tight = (keep, held, self.factor) if keep is not None else None, None
        land = []                                     # alterations that would do, but for the land
        for share in (1.0, sp["slow_factor"], 0.0):   # at last the engine stopped, on her course or as she heads now
            stop = [0.0] + ([held] if self.alter and abs(held) <= 90.0 else [])
            for alter in options + ([0.0] if share < 1.0 else []) if share else stop:
                worst, till = least(alter, share)
                if worst < 1.0 and best is not None and worst <= best[0] + 0.1:
                    continue
                wet = water(alter, share, till)
                if wet >= 1.0:
                    if worst >= 1.0:
                        self._tell(me, seen, land, alter, share, worst)
                        return self._set(me, course, alter, share, worst)
                    best = (worst, alter, share)
                elif worst >= 1.0 and share == 1.0:
                    land.append(alter)
                if wet > 0.0 and (tight is None or wet > tight[0]):
                    tight = (wet, alter, share)
        if best is not None:
            worst, alter, share = best
        else:                                         # less water than she wants, but water; else the engine stopped
            alter, share = tight[1:] if tight else (0.0, 0.0)
            worst = least(alter, share)[0]
        self._tell(me, seen, land, alter, share, worst)
        return self._set(me, course, alter, share, worst)

    def _tell(self, me, seen, land, alter, share, worst):
        """Once per time that it begins: that she cannot do what she would, for the land or for the ships."""
        self.short = worst < 1.0
        if (self.short or land) and not self.told:
            why = f"land at {min(land, key=abs):+.0f} to {max(land, key=abs):+.0f}" if land else \
                "no alteration gives the wanted CPA on the water"
            what = "stops her engine" if share == 0.0 else f"{alter:+.0f}" + (f" at {share:g} of her speed"
                                                                              if share < 1.0 else "")
            self.events.append(("ship_no_room", f"{me.name} {why}: {what}, {min(worst, 1.0):.0%} of the wanted CPA"))
            self.told = True

    def _set(self, me, course, alter, factor, got=1.0):
        self.got = got
        turn = abs(math.degrees(wrap(course + math.radians(alter) - self.to)))
        if factor != self.factor or bool(alter) != bool(self.alter) or (alter and turn > 0.5 * STEP_DEG):
            to = math.degrees(course) + alter
            self.events.append(("ship_gives_way" if alter or factor < 1.0 else "ship_resumes",
                                f"{me.name} course {to % 360:.0f} ({alter:+.0f})"
                                + (", engine stopped" if factor == 0.0 else
                                   f", {factor:g} of her speed" if factor < 1.0 else "")))
        self.alter, self.factor, self.to = alter, factor, course + math.radians(alter)
        return alter, factor


def check(value, where, error):
    """Problems in a `colregs` setting."""
    if value is None or isinstance(value, bool):
        return
    if not isinstance(value, dict):
        error(where, f"{value!r} is not true, false or a mapping ({', '.join(DEFAULTS)})")
        return
    for k, v in value.items():
        if k not in DEFAULTS:
            error(where, f"unknown key {k!r} ({', '.join(DEFAULTS)})")
        elif k == "narrow_channel":
            if not isinstance(v, bool):
                error(where, "narrow_channel is true or false")
        elif isinstance(v, bool) or not isinstance(v, (int, float)) or v <= 0:
            error(where, f"{k} must be above 0")
    sp = settings(value) or DEFAULTS
    if all(isinstance(sp[k], (int, float)) for k in sp):
        if sp["min_alter_deg"] > sp["max_alter_deg"] or sp["max_alter_deg"] > 90:
            error(where, "min_alter_deg <= max_alter_deg <= 90")
        if sp["slow_factor"] > 1:
            error(where, "slow_factor is a share (up to 1)")
