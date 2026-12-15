"""Getting a participant's SUMO-driven car onto the road, and knowing when it is there (sumodriver.py, film.py).

The SUMO driver keeps a car that waits for a `hold` 30 m under its spawn, out of SUMO, and adds it to SUMO when the
hold ends. SUMO inserts a vehicle only where its body fits: a bike or a queued car on the insertion spot keeps it
pending, for good if that vehicle stands still (2026-11-29, twin_eindhoven takes 1-2: a SUMO bike stood on the ego's
insertion point from 19.4 s and the car stayed 29 m under the road for the whole clip; twin_shibuya in a SUMO-only
check: pending 34 s behind a queue). So the driver first clears the spot of SUMO's own vehicles (never another
participant's car), then retries with a longer cleared stretch, then lets SUMO pick a free place on the lane, then
any lane of the edge (escalate()).

A film camera on such a car starts only once the car is on its road (not under it) and has moved (ready()), so
the hidden spawn is never filmed (twin_tue_campus showed the car underground for the first 0.8 s).

A hold can also be timed to the car's next signal (`{arrive: red, after_s}`): drive_time, red_onsets and
arrival_release give the release that brings it there that long after its light turns red.

Pure functions, unit-tested without SUMO or CARLA.
"""
import math

HIDDEN_BELOW_M = 5.0      # a car this far under its lane's surface is hidden (the hold puts it 30 m down)
OFF_ROAD_M = 4.0          # ... or this far beside the nearest driving lane's centre: off the road
GAP_BEHIND_M = 3.0        # the stretch cleared behind the car's rear ...
GAP_AHEAD_M = 8.0         # ... and ahead of its front (SUMO's insertion also wants a safe gap to the leader)
# (seconds pending, what to do): clear the spot again over twice the stretch, then let SUMO choose a free position on
# the lane, then any free lane of the edge
ESCALATION = ((1.0, "clear_wide"), (3.0, "free_pos"), (6.0, "free_lane"))
ARRIVE_LOOKAHEAD_S = 900.0   # red_onsets reads a programme this far ahead


def spot_blockers(vehicles, depart_pos, ego_length, behind=GAP_BEHIND_M, ahead=GAP_AHEAD_M, keep=()):
    """The ids of the vehicles on the departure lane whose bodies overlap the insertion stretch.

    vehicles: [(id, lane position of the front bumper, length)] (SUMO's convention: a vehicle occupies
    [pos - length, pos]); depart_pos: the ego's front bumper at insertion. The stretch is
    [depart_pos - ego_length - behind, depart_pos + ahead]. keep: ids never removed (other participants)."""
    lo, hi = depart_pos - ego_length - behind, depart_pos + ahead
    out = []
    for vid, pos, length in vehicles:
        if vid in keep:
            continue
        if pos >= lo and pos - length <= hi:
            out.append(vid)
    return out


def escalate(pending_s, done):
    """The next step for a car SUMO has kept pending for pending_s seconds: one of ESCALATION's names not yet in
    `done`, or None."""
    for after, step in ESCALATION:
        if pending_s >= after and step not in done:
            return step
    return None


def on_road(actor_z, lane_z, lateral_m, below_m=HIDDEN_BELOW_M, off_m=OFF_ROAD_M):
    """(on the road, why not): a car is hidden when it lies more than below_m under the nearest lane's surface,
    and off the road when its centre is more than off_m from that lane's centre."""
    if lane_z is None:
        return False, "no lane near"
    if actor_z < lane_z - below_m:
        return False, f"{lane_z - actor_z:.1f} m under the road"
    if lateral_m is not None and lateral_m > off_m:
        return False, f"{lateral_m:.1f} m beside the lane"
    return True, ""


class Readiness:
    """Whether a car is ready to be filmed: on the road for ready_s, moved move_m since it got there and, with
    moving (the default), driving now (over MOVING_MPS in the last 0.5 s): a chase clip starts when its car pulls
    away, not while it waits at a red light (2026-11-29: twin_eindhoven's car stood at a light for its whole window).
    Without moving: or on the road for wait_ok_s (a clip about a car queued at a light). update() once per tick.
    Driving means over MOVING_MPS in the last 0.5 s *and* move_m away from where it was MOVING_SPAN_S before: a
    physics jolt of a standing car (twin_shibuya 2026-12-05: the taxi waiting at the red dropped 0.7 m and rocked
    for 0.5 s before the bridge put it back, 0.75 m in 0.5 s) read as pulling away and started the clip 24 s early,
    on the red."""

    MOVING_MPS = 1.0
    MOVING_SPAN_S = 1.0

    def __init__(self, ready_s=1.0, move_m=1.0, wait_ok_s=8.0, moving=True):
        self.ready_s, self.move_m, self.wait_ok_s, self.moving = ready_s, move_m, wait_ok_s, moving
        self.since = None
        self.start_xy = None
        self.moved = 0.0
        self.track = []
        self.why = "not seen yet"

    def speed(self, span=0.5):
        """m/s over the last ~span s of the track."""
        if len(self.track) < 2:
            return 0.0
        t1, x1, y1 = self.track[-1]
        t0, x0, y0 = next(((t, x, y) for t, x, y in self.track if t >= t1 - span), self.track[0])
        return ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5 / (t1 - t0) if t1 > t0 else 0.0

    def away(self, span):
        """How far the car is from where it was span s ago (0 when the track is shorter)."""
        if not self.track or self.track[-1][0] - self.track[0][0] < span - 1e-6:
            return 0.0
        t1, x1, y1 = self.track[-1]
        t0, x0, y0 = next((p for p in reversed(self.track) if p[0] <= t1 - span + 1e-6), self.track[0])
        return ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5

    def update(self, t, xy, ok, why=""):
        if not ok:
            self.since, self.start_xy, self.moved, self.why, self.track = None, None, 0.0, why, []
            return False
        if self.since is None:
            self.since, self.start_xy = t, xy
        self.track = [p for p in self.track if p[0] >= t - self.MOVING_SPAN_S - 0.5] + [(t, xy[0], xy[1])]
        self.moved = max(self.moved, ((xy[0] - self.start_xy[0]) ** 2 + (xy[1] - self.start_xy[1]) ** 2) ** 0.5)
        on_for = t - self.since
        if self.moving:
            v = self.speed()
            if on_for >= self.ready_s and self.moved >= self.move_m and v >= self.MOVING_MPS and \
                    self.away(self.MOVING_SPAN_S) >= self.move_m:
                self.why = ""
                return True
            self.why = f"on the road {on_for:.1f} s, moved {self.moved:.1f} m, {v:.1f} m/s now"
            return False
        if on_for >= self.wait_ok_s or (on_for >= self.ready_s and self.moved >= self.move_m):
            self.why = ""
            return True
        self.why = f"on the road {on_for:.1f} s, moved {self.moved:.1f} m"
        return False


def drive_time(d, vmax, accel, decel):
    """Seconds to drive d metres from standstill and stop at the end: accelerating at accel up to vmax, then braking
    at decel (a triangle when d is too short to reach vmax)."""
    if d <= 0.0:
        return 0.0
    d_acc, d_dec = vmax * vmax / (2.0 * accel), vmax * vmax / (2.0 * decel)
    if d >= d_acc + d_dec:
        return vmax / accel + (d - d_acc - d_dec) / vmax + vmax / decel
    vp = math.sqrt(2.0 * d * accel * decel / (accel + decel))
    return vp / accel + vp / decel


def red_onsets(phases, phase, next_switch, now, links, horizon=ARRIVE_LOOKAHEAD_S):
    """Times (from now to now + horizon) at which every one of `links` (link indices of one signal) turns red, from
    a fixed-time programme: phases [(duration, state)], the phase running now and the time it ends (next_switch)."""
    if not phases or not links:
        return []

    def red(state):
        return all(i < len(state) and state[i] in "rR" for i in links)

    out = []
    i, t = phase % len(phases), float(next_switch)
    was = red(phases[i][1])
    while t <= now + horizon:
        i = (i + 1) % len(phases)
        r = red(phases[i][1])
        if r and not was:
            out.append(t)
        was = r
        t += max(0.1, float(phases[i][0]))
        if len(out) > 200:
            break
    return out


def arrival_release(onsets, travel_s, after_s, earliest):
    """(release time, red onset) for a car that needs travel_s to its signal and should get there after_s after the
    light turns red: the first onset whose release is not before `earliest`; None without one."""
    for t_red in onsets:
        rel = t_red + after_s - travel_s
        if rel >= earliest:
            return rel, t_red
    return None


STOP_LINE_M = 8.0        # a car this close to its red light's stop line, first in its lane (SUMO's stop at a
                         # scramble's red stood 5.8 m before the light's position) ...
CREEP_MPS = 0.3          # ... and slower than this has stopped there (SUMO's car-following rolls on at ~0.1 m/s for a
                         # few seconds, 0.4 m on Shibuya's line, 2026-12-12: a creep a driver would not do)


def stop_hold(state, dist, speed, held, leader=False):
    """'hold' (stand still: speed 0), 'release' (back to the car-following) or None (no change) for a car whose next
    light shows SUMO link `state` dist metres ahead at `speed` (leader: another vehicle stands between it and the
    light): held from its stop at a red (or amber, red-amber) light, first in its lane, until the light changes to
    anything else. A car in a queue closes up as usual."""
    stop = state is not None and state in "rRyYu"
    if held:
        return None if stop else "release"
    if stop and not leader and dist is not None and dist <= STOP_LINE_M and speed < CREEP_MPS:
        return "hold"
    return None
