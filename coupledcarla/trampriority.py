"""Signal priority for trams at SUMO's traffic lights (traffic.trams.priority, off by default).

    traffic:
      trams:
        priority: true            # or {extend_s: 10, ahead_m: 150, ...} (DEFAULTS)

A tram within `ahead_m` of a light, with no stop to make before it, asks for its green at the time it will be there:
- its green shows and would end before it arrives: the phase is held on, by at most `extend_s` (green extension);
- another stage has green: that green is ended sooner, so that the tram's comes in time (early green).
Only the length of a stage's green ever changes. No stage is skipped and none swapped, and the amber and all-red phases
between them run as designed, so every intermediate time stays what the junction's programme gives it. A green that is
cut keeps at least `min_green_s` in all (or the programme's own minDur) and at least `clear_s` from the moment of the
decision: the walkers who start on their light look at the time left (pedsignals.py), and with the amber and all-red
after it those who had just started still get across. After a cut a light takes no other for one of its cycles; what a
light has got ahead or behind is given back a little in every later green (`recover_share`), so that a coordinated
row of lights falls into step again.

Lights with a fixed-time programme only (SUMO type static). Actuated ones decide their greens from their own detectors:
left alone and counted in the summary. ASSUMED (our choices): every number in DEFAULTS. LEFT OUT: priority by delay
(every tram asks, a tram ahead of its timetable too), two trams asking for opposite stages (the nearer one gets it).
"""

PREFIX = "pt_tram_"
DEFAULTS = {
    "enabled": False,
    "extend_s": 10.0,       # s: a green is held on for a tram by at most this
    "ahead_m": 150.0,       # m: a tram this near a light asks
    "min_green_s": 6.0,     # s: a cut green lasts at least this in all
    "clear_s": 8.0,         # s: and at least this after the decision
    "approach_mps": 8.0,    # m/s: a standing or slow tram is taken to come on at this speed
    "margin_s": 2.0,        # s: green for this long after the tram's front should pass
    "recover_share": 0.2,   # of a later green: at most this much given back
}


def settings(v):
    """traffic.trams.priority (true, false or a mapping) -> DEFAULTS with it, enabled or not."""
    if isinstance(v, dict):
        return {**DEFAULTS, "enabled": True, **v}
    return {**DEFAULTS, "enabled": bool(v)}


def is_stage(state):
    """A stage's green: some stream has green and none amber. The others are intermediate times: never touched."""
    return any(c in "Gg" for c in state) and not any(c in "yYu" for c in state)


def shown(state, link):
    return link < len(state) and state[link] in "Gg"


def decide(phases, i, spent, left, link, eta, o, may_cut=True):
    """The new time left (s) of phase i for a tram whose front reaches the stop line of `link` in eta s; None: as it is.
    phases: [(duration, state, minimum duration or None)]; spent, left: s of the phase so far and still to go."""
    dur, state, low = phases[i]
    if shown(state, link) and is_stage(state):
        need = eta + o["margin_s"]
        if need <= left:
            return None
        longest = dur + o["extend_s"] - spent
        return need if need <= longest else None
    if not is_stage(state) or not may_cut:
        return None
    between = 0.0
    for k in range(1, len(phases)):
        d, st, _ = phases[(i + k) % len(phases)]
        if shown(st, link) and is_stage(st):
            break
        between += d
    else:
        return None                             # this programme never gives the tram green
    least = max(o["clear_s"], min(dur, max(o["min_green_s"], low or 0.0)) - spent)
    new = max(least, eta - between)
    return new if new <= left - 1.0 else None


def recover(phases, i, spent, left, behind, o):
    """The new time left of a stage's green that gives back what priority moved the programme by (behind: s late)."""
    dur, state, low = phases[i]
    if not is_stage(state) or abs(behind) < 1.0:
        return None
    step = min(abs(behind), o["recover_share"] * dur)
    if behind < 0:
        return left + step
    least = max(o["clear_s"], min(dur, max(o["min_green_s"], low or 0.0)) - spent)
    new = max(least, left - step)
    return new if new <= left - 1.0 else None


def wrap(behind, cycle):
    """Seconds late in (-cycle / 2, cycle / 2]: a whole cycle off is in step again."""
    if cycle <= 0:
        return 0.0
    b = behind % cycle
    return b - cycle if b > cycle / 2 else b


class Light:
    """One light: its programme and what priority has done to it."""

    def __init__(self, tls, phases, o):
        self.tls, self.phases, self.o = tls, phases, o
        self.cycle = sum(p[0] for p in phases)
        self.behind = 0.0
        self.cut_until = -1e9
        self.touched = None         # (phase, its start): one recovery per green
        self.held = None            # the green last held on, as `touched`
        self.extended = self.cut = 0

    def step(self, t, i, spent, left, wishes):
        """The new time left of the phase, or None. wishes: [(eta, link)] of the trams coming."""
        for eta, link in sorted(wishes):
            new = decide(self.phases, i, spent, left, link, eta, self.o, may_cut=t >= self.cut_until)
            if new is None:
                continue
            if new > left:
                key = (i, round(t - spent))     # a green held on in several small steps counts once
                self.extended += key != self.held
                self.held = key
            else:
                self.cut += 1
                self.cut_until = t + self.cycle
            self.behind = wrap(self.behind + new - left, self.cycle)
            return new
        key = (i, round(t - spent))
        if wishes or self.touched == key:
            return None
        self.touched = key
        new = recover(self.phases, i, spent, left, self.behind, self.o)
        if new is not None:
            self.behind = wrap(self.behind + new - left, self.cycle)
        return new


class TramPriority:
    """step(t, traci) once a second of SUMO's time (or oftener: it waits)."""

    def __init__(self, opts, every_s=1.0):
        self.o, self.every = opts, every_s
        self.lights, self.skipped = {}, set()
        self._next = -1e9

    def _light(self, tls, traci):
        if tls in self.skipped:
            return None
        lt = self.lights.get(tls)
        if lt is None:
            now = traci.trafficlight.getProgram(tls)
            logic = next((g for g in traci.trafficlight.getAllProgramLogics(tls) if g.programID == now), None)
            if logic is None or int(getattr(logic, "type", 0)) != 0 or len(logic.phases) < 2:
                self.skipped.add(tls)           # actuated, or switched by something else
                return None
            phases = [(float(p.duration), p.state, float(p.minDur) if 0 < p.minDur < p.duration else None)
                      for p in logic.phases]
            lt = self.lights[tls] = Light(tls, phases, self.o)
        return lt

    def wishes(self, traci, trams):
        """{light: [(eta, link)]} of the trams (ids) that come on without a stop before it."""
        out = {}
        for vid in trams:
            ahead = traci.vehicle.getNextTLS(vid)
            if not ahead:
                continue
            tls, link, dist, _ = ahead[0]
            if dist > self.o["ahead_m"]:
                continue
            wait = 0.0
            stops = traci.vehicle.getStops(vid, 1)
            if stops:
                if traci.vehicle.isStopped(vid):
                    wait = max(0.0, float(stops[0].duration))
                    if wait > 2 * self.o["clear_s"]:
                        continue                # still taking passengers on: it asks when it is about to leave
                else:
                    s = stops[0]
                    to_stop = traci.vehicle.getDrivingDistance(vid, s.lane.rsplit("_", 1)[0], s.endPos)
                    if 0.0 <= to_stop <= dist + 1.0:
                        continue                # it stops before the light
            v = max(traci.vehicle.getSpeed(vid), self.o["approach_mps"])
            out.setdefault(tls, []).append((wait + dist / v, link))
        return out

    def step(self, t, traci, trams):
        if t < self._next:
            return
        self._next = t + self.every
        asked = self.wishes(traci, trams)
        for tls in sorted(set(asked) | {k for k, lt in self.lights.items() if abs(lt.behind) >= 1.0}):
            lt = self._light(tls, traci)
            if lt is None:
                continue
            i = traci.trafficlight.getPhase(tls)
            left = traci.trafficlight.getNextSwitch(tls) - t
            spent = traci.trafficlight.getSpentDuration(tls)
            if i >= len(lt.phases) or left <= 0:
                continue
            new = lt.step(t, i, spent, left, asked.get(tls, []))
            if new is not None:
                traci.trafficlight.setPhaseDuration(tls, new)

    def summary(self):
        return {"lights": len(self.lights), "greens_held": sum(v.extended for v in self.lights.values()),
                "greens_cut": sum(v.cut for v in self.lights.values()), "lights_not_fixed_time": len(self.skipped)}
