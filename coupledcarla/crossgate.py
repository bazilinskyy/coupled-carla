"""When a pedestrian bot steps off the kerb: after the vehicle it watches shows that it yields, not at a fixed time.

Pavlo on the eindhoven_pedestrian_ehmi clip (2026-12-12): "pedestrian should start crossing road after the car shows
ehmi saying that it's stopping". The bot pedestrian used to step off at `start_s` whatever the car did (12 s, one
second before the passenger bot set I'M STOPPING at 13 s). A pedestrian bot with `bot.start` now waits at the kerb,
as a pedestrian who wants to cross: the vehicle it watches (`of`, an agent id or role name) has to show a yielding
eHMI state (`ehmi`, default yielding and go) and be visibly slowing or standing (`decelerating`), and only then,
after a reaction time, does the bot walk. Without a cue for `max_wait_s` it goes anyway (or never: null), as a
pedestrian who gives up waiting for an explicit signal and takes the next gap is not modelled.

  participants:
    - role: pedestrian
      bot:
        path: [[lat, lon], ...]
        speed: 1.4
        look: av1
        start: {of: av1, ehmi: [yielding, go], decelerating: true, reaction_s: [1.5, 0.3], max_wait_s: 40}

  of            the vehicle: an agent id (ScriptedCar) or a participant's role (default: the bot's `look`)
  ehmi          eHMI states that tell "I yield" (default [yielding, go]); [] or null: no eHMI needed (kinematics only)
  decelerating  the vehicle must also be slowing (at least DECEL_MIN m/s2 over DECEL_WINDOW_S) or nearly standing
                (below STAND_MS), as pedestrians read yielding from the car's motion too (default true)
  reaction_s    seconds from the cue to the first step: a number, or [mean, sd] drawn once per trial (normal,
                clamped to REACTION_RANGE_S). Default [1.5, 0.3] s: crossing initiation after a yielding eHMI's
                onset lies around 1-2 s in VR and field eHMI studies (crossing initiation time, CIT: e.g. Lee et al.
                2024, Transportation Research Part F; Dietrich et al.'s kinematics + eHMI studies; TU Delft's eHMI
                onset-timing experiments), which this models without claiming one study's value
  seed          the draw's seed (default: the trial's)
  min_s         never before this trial time (default 0)
  max_wait_s    go anyway after this many seconds of waiting (default null: wait until the cue)

The vehicle side (ai.ScriptedCar): a pedestrian that waits to cross (the gated bot, `waiting`) within reach ahead and
beside its lane is yielded to as at a zebra (stop a little short of it), and with `ehmi: auto` the car shows its
yielding state while it brakes for that pedestrian (and `ehmi_when_stopped`, e.g. go, once it stands). A passenger
bot with `ehmi: auto` lets the car's automation set the eHMI the same way instead of a fixed schedule.

Pure Python (no CARLA): the runner and the station feed it the vehicle's state each tick.
"""
import math
import random

CROSS_SIDE_M = 5.0   # crossing(): this far beside the line somebody still counts as crossing there
CROSS_DONE_M = 1.3   # ... and this close to its far end as having crossed: the end lies 1 m beyond the road's edge, and a
                     # walker stops up to 1 m short of it (at 0.8 the car waited for somebody who had crossed, 2026-12-27)


def crossing(pos, start, end):
    """Whether a participant at pos is waiting to cross from start to end or on the way there (all x, y in metres).
    A person's wish to cross cannot be read off like a gated bot's, so the experiment gives it (`crossing_to`): from
    the start of the trial until they reach the far side, wherever they stand near that line."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    n = math.hypot(dx, dy)
    if n < 0.1:
        return False
    px, py = pos[0] - start[0], pos[1] - start[1]
    along, side = (px * dx + py * dy) / n, abs(px * dy - py * dx) / n
    return -CROSS_SIDE_M <= along < n - CROSS_DONE_M and side <= CROSS_SIDE_M

DECEL_MIN = 0.4           # m/s2: slower than this over the window does not count as slowing (speed noise, coasting)
DECEL_WINDOW_S = 0.5      # the window the deceleration is measured over
STAND_MS = 0.5            # m/s: a vehicle this slow counts as standing (yielding by its motion)
REACTION_RANGE_S = (0.8, 2.5)
DEFAULT_REACTION = (1.5, 0.3)
DEFAULT_STATES = ("yielding", "go")


def spec_of(bot):
    """The `start` spec of a pedestrian bot as a dict (None: the bot starts at start_s as before)."""
    s = (bot or {}).get("start")
    if s in (None, False):
        return None
    if s is True:
        s = {}
    if not isinstance(s, dict):
        raise ValueError("bot start needs a mapping (or true)")
    out = dict(s)
    out.setdefault("of", (bot or {}).get("look"))
    return out


def draw_reaction(value, seed=None):
    """reaction_s as seconds: a number, or [mean, sd] drawn (normal, clamped to REACTION_RANGE_S)."""
    if value is None:
        value = DEFAULT_REACTION
    if isinstance(value, (int, float)):
        return float(value)
    mean, sd = float(value[0]), float(value[1]) if len(value) > 1 else 0.0
    r = random.Random(seed).gauss(mean, sd) if sd > 0 else mean
    return min(REACTION_RANGE_S[1], max(REACTION_RANGE_S[0], r))


class CrossingGate:
    """Opens once the watched vehicle's eHMI and motion say it yields, plus the reaction time.

    update(t, ehmi_state, speed) each tick (speed in m/s of the watched vehicle; None when it is not known yet)
    returns True from the tick the pedestrian may go. `cue_t`, `open_t`, `reason` say when and why (for the log)."""

    def __init__(self, spec, seed=None):
        spec = dict(spec or {})
        self.of = spec.get("of")
        states = spec.get("ehmi", list(DEFAULT_STATES))
        self.states = set(states or ())
        self.need_decel = bool(spec.get("decelerating", True))
        self.reaction = draw_reaction(spec.get("reaction_s"), spec.get("seed", seed))
        self.min_s = float(spec.get("min_s", 0.0) or 0.0)
        mw = spec.get("max_wait_s")
        self.max_wait = None if mw is None else float(mw)
        self.cue_t = self.open_t = None
        self.reason = None
        self._hist = []           # [(t, speed)] for the deceleration
        self.events = []          # (name, detail) for the trial log, drained by the runner

    @property
    def open(self):
        return self.open_t is not None

    @property
    def waiting(self):
        """The pedestrian stands at the kerb wanting to cross (cars that yield to waiting pedestrians see it)."""
        return self.open_t is None

    def slowing(self, t, speed):
        """Whether the vehicle is slowing by at least DECEL_MIN over DECEL_WINDOW_S, or standing."""
        if speed is None:
            return False
        self._hist.append((t, speed))
        while len(self._hist) > 2 and self._hist[1][0] <= t - DECEL_WINDOW_S:
            self._hist.pop(0)
        if speed < STAND_MS:
            return True
        t0, v0 = self._hist[0]
        if t - t0 < DECEL_WINDOW_S * 0.8:
            return False
        return (v0 - speed) / (t - t0) >= DECEL_MIN

    def update(self, t, ehmi_state=None, speed=None):
        if self.open_t is not None:
            return True
        slow = self.slowing(t, speed)
        cue = (not self.states or ehmi_state in self.states) and (slow or not self.need_decel) and \
            (bool(self.states) or self.need_decel)
        if cue and self.cue_t is None:
            self.cue_t = t
            self.events.append(("crossing_cue", f"{self.of} ehmi {ehmi_state} speed "
                                                f"{(speed if speed is not None else float('nan')):.2f} m/s"))
        elif not cue and self.cue_t is not None and t - self.cue_t < self.reaction:
            self.cue_t = None             # the cue went away before the pedestrian acted on it
            self.events.append(("crossing_cue_lost", f"{self.of} ehmi {ehmi_state}"))
        go = self.cue_t is not None and t - self.cue_t >= self.reaction
        why = f"cue at {self.cue_t:.2f} s + reaction {self.reaction:.2f} s" if go else None
        if not go and self.max_wait is not None and t >= self.max_wait:
            go, why = True, f"no cue within {self.max_wait:.0f} s"
        if go and t >= self.min_s:
            self.open_t, self.reason = t, why
            self.events.append(("crossing_start", why))
            return True
        return False


def vehicle_speed(actor):
    """A CARLA actor's horizontal speed in m/s (None when it is gone)."""
    try:
        v = actor.get_velocity()
    except RuntimeError:
        return None
    return math.hypot(v.x, v.y)
