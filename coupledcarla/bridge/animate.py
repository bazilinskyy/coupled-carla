"""coupled-carla: SUMO vehicles near a camera move in CARLA as real vehicles, so their wheels roll and steer, cyclists
pedal and motorbike riders ride.

The bridge used to place every SUMO vehicle with ApplyTransform and physics off. CARLA 0.9.16 then reports 0 m/s for
it, its wheels never turn, and a bike's pedals (and with them the rider's legs: the rider follows the pedals) only
move when the bike's own physics drives it with throttle (measured: physics off, the pedal bone stays at its angle;
physics on with a target velocity alone, it stays too; with throttle as well, it turns). So near a participant
(simulation.animate_radius_m) a SUMO vehicle has physics on and follows its SUMO pose by velocity: each tick a
target velocity (SUMO's speed along its heading plus the position error over FOLLOW_S), a target yaw rate (the
heading error over FOLLOW_S plus SUMO's own turn rate), and a control with a little throttle while it moves (the
bike's pedalling animation) and the steering angle of its turn (the front wheels). Off by more than TELEPORT_M or
TELEPORT_DEG (a bump, a collision, a SUMO jump) it is put back with a transform. Farther away it is placed as before.
On lin4080 the follow tracked within 0.1 m at 5 m/s (bike, car, bus).

Pure functions here; the bridge (synchronization.py) turns them into carla commands.
"""
import math

FOLLOW_S = 0.3        # time constant of the position and heading correction (s)
MAX_CORRECTION = 3.0  # m/s at most added to SUMO's velocity for the position error
TELEPORT_M = 1.2      # farther off than this: put back with a transform
TELEPORT_DEG = 25.0
CLIMB_M = 0.5         # higher than this above CARLA's road under its SUMO pose (up a kerb, a bank, a parked car) ...
CLIMB_ROLL_DEG = 15.0 # ... or rolled more than this (no road is banked so): placed and slid back (follow's "climbing";
#                       kigali_hills 2026-12-13: a car turning at 16 km/h climbed the bank beside a steep junction,
#                       rose 1.2 m and rolled 37 deg before the 3 m / 40 deg limits put it back, 1.5 m bob, in view)
THROTTLE = 0.3        # while moving: the bike's pedalling (and a car's drive wheels)
MAX_STEER_DEG = 60.0  # steer 1.0 as a front-wheel angle (CARLA cars: 60-70 deg)
UNSTABLE_TELEPORTS = 2        # this many put-backs within UNSTABLE_TICKS: placed with physics off instead ...
UNSTABLE_TICKS = 150
UNSTABLE_PAUSE_TICKS = 500    # ... for this many ticks (10 s at 50 Hz)
STILL_MPS = 0.05             # a followed vehicle slower than this ...
STILL_TICKS = 25             # ... for this many ticks stands placed, with physics off (no crowd pushes it)
FIRST_LIFT_M = 0.15           # a vehicle getting physics where CARLA has not shown it on its pose: set this high ...
SETTLE_LIFT_M = 0.02          # ... one placed on its pose until now (on the road already): this high (no visible drop)
SHOWN_TICKS = 3               # placed within this many ticks: on its pose
HANDOVER_SHOWN_M = 1.2        # ... and shown at most this far off its target: physics starts from the pose shown
FLIP_DEG = 60.0               # a SUMO heading that jumps more than this in one tick is a flip, not a turn


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def follow(target, current, speed, yaw_rate_deg, wheelbase, vz=0.0, dz=None, tilt=None):
    """Commands to follow a SUMO pose with physics on.

    target, current: (x, y, yaw_deg) in CARLA coordinates (the SUMO pose as CARLA's, the actor's now); speed (m/s)
    and yaw_rate_deg (deg/s) from SUMO; wheelbase (m) for the steering angle; vz: the actor's vertical speed now
    (gravity keeps it on the road); dz: SUMO's height less the actor's (given only where the net's heights match
    CARLA's roads, levels.py), tilt: the actor's (pitch, roll). Off by more than levels.LEVEL_M in height (on
    another level of a stacked road, or knocked up onto something) or tipped beyond levels.MAX_TILT_DEG it is put
    back too; higher than CLIMB_M above the road or rolled beyond CLIMB_ROLL_DEG it is "climbing" (the bridge places it
    and slides it back). Returns {"teleport": bool, "why": reason or None, "velocity": (vx, vy, vz), "angular_z": deg/s,
    "throttle", "steer", "brake"}.
    """
    from coupledcarla import levels  # pylint: disable=import-outside-toplevel
    ex, ey = target[0] - current[0], target[1] - current[1]
    err = math.hypot(ex, ey)
    eyaw = wrap_deg(target[2] - current[2])
    why = "position" if err > TELEPORT_M else "heading" if abs(eyaw) > TELEPORT_DEG else \
        "level" if (dz is not None and abs(dz) > levels.LEVEL_M) else \
        "tipped" if (tilt is not None and levels.tipped(*tilt)) else \
        "climbing" if ((dz is not None and dz < -CLIMB_M) or
                       (tilt is not None and levels.tipped(0.0, tilt[1], CLIMB_ROLL_DEG))) else None
    teleport = why is not None
    yaw = math.radians(target[2])
    k = min(1.0, MAX_CORRECTION / (err / FOLLOW_S)) if err > 1e-6 else 0.0
    vx = speed * math.cos(yaw) + ex / FOLLOW_S * k
    vy = speed * math.sin(yaw) + ey / FOLLOW_S * k
    if teleport:
        eyaw = 0.0
    wz = yaw_rate_deg + eyaw / FOLLOW_S
    moving = speed > 0.3
    if moving and abs(yaw_rate_deg) > 0.05:
        delta = math.degrees(math.atan(wheelbase * math.radians(yaw_rate_deg) / speed))
    else:
        delta = 0.0
    steer = max(-1.0, min(1.0, delta / MAX_STEER_DEG))
    return {"teleport": teleport, "why": why, "velocity": (vx, vy, vz), "angular_z": wz,
            "throttle": THROTTLE if moving else 0.0, "steer": steer, "brake": 0.0 if moving else 1.0}


def steady_yaw(prev, yaw, speed):
    """The heading to show: SUMO's, unless it jumped by more than FLIP_DEG since the last tick while moving (SUMO
    turns a vehicle round on some short junction lanes for a second: a bus pointed backwards at 30 km/h)."""
    if prev is not None and speed > 0.5 and abs(wrap_deg(yaw - prev)) > FLIP_DEG:
        return prev
    return yaw


def wheelbase(length):
    """A vehicle's wheelbase from its length (cars about 0.6 of it; a bike 1.1 m of 1.8 m)."""
    return max(0.9, 0.6 * length)


def yaw_rate(prev_yaw, yaw, dt):
    """deg/s between two SUMO headings (CARLA degrees) dt seconds apart."""
    return wrap_deg(yaw - prev_yaw) / dt if dt > 0 else 0.0


def velocity(speed, yaw_deg):
    """(vx, vy) in CARLA coordinates of a vehicle driving at speed along yaw_deg."""
    r = math.radians(yaw_deg)
    return speed * math.cos(r), speed * math.sin(r)


# -- smoothed paths ---------------------------------------------------------------------------------------------------
# SUMO moves a vehicle's front bumper along its lane's centre line, internal (junction) lanes included, and turns its
# body to the chord of its front and back positions. Where that line has a kink (netconvert's junction shapes: a lane
# that crosses two lanes inside a 6 m junction turned SUMO's heading 77 -> 27 -> 74 deg, so the participant's car on
# the SUMO driver swerved at 12 m/s, Eindhoven rush hour) a CARLA car that copies the pose jerks sideways. A
# PathSmoother drives a kinematic bicycle (reference: the rear axle) after SUMO's pose instead: it steers at the
# point SUMO's rear axle has reached (pure pursuit), trailing it by LAG_S of travel, with its curvature limited to a
# lateral acceleration a human driver accepts (A_LAT) and changed no faster than a hand turns the wheel (K_RATE), so a
# kink becomes a curve a few metres long. Farther off SUMO's path the limits open up (to A_LAT_HARD at HARD_M off);
# beyond SNAP_M (a SUMO teleport, a reroute) it starts again at SUMO's pose.

A_LAT = 3.5          # m/s^2: comfortable lateral acceleration (urban drivers mostly stay under 3-4: Xu et al. 2015)
A_LAT_HARD = 8.0     # m/s^2 allowed when far off SUMO's path (traffic stays close to its SUMO pose: other
                     # vehicles keep their gaps to that)
HARD_M = 1.0         # lateral offset from SUMO's path at which the hard limit applies (linear from 0.4 m)
K_MAX = 0.22         # 1/m: the tightest turn (radius 4.5 m)
K_RATE = 1.0         # 1/m per s: how fast the curvature changes (about 20 deg/s at the front wheels)
LAG_S = 0.0          # the smoothed car trails SUMO's by this much travel time
LONG_S = 0.6         # time constant of the along-path correction
SPEED_UP = 4.0       # m/s^2: the shown speed changes at most this fast up ...
SPEED_DOWN = 9.0     # ... and down (an emergency stop)
SNAP_M = 3.0         # farther off than this: start again at SUMO's pose
BIKE_M = 2.3         # bodies up to this long are bicycles: they turn tighter (radius 1.7 m) and steer faster than a car
BIKE_K_MAX, BIKE_K_RATE = 0.6, 4.0
EASE_STEP_M = 0.3    # SUMO's vehicle jumped when its front moved this much more than twice its speed in one step
EASE_MAX_M = 5.0     # farther than this from it: a jump, as before
EASE_S = 0.8         # a restart while SUMO's own vehicle moved on without a jump glides over within about this time
TURNED_DEG = 60.0    # or heading this far from SUMO's
SLOW_MPS = 2.5       # traffic slower than this glides onto SUMO's pose as it is ...
BLEND_S = 0.3        # ... with this time constant, along its heading; sideways at most
GLIDE_LAT_MPS = 0.4  # this fast (a participant's car: 0.15)
GLIDE_YAW_ACC = 1.0  # rad/s^2: how fast a participant's car's yaw rate changes while gliding
SLIDE_S = 0.5        # a sideways glide carried on past SLOW_MPS dies away over about this long
# a participant's car on the SUMO driver (the camera's subject): gentler, and may fall further behind SUMO's path
PARTICIPANT = {"a_lat": 3.0, "a_lat_hard": 3.5, "hard_m": 3.0, "snap_m": 8.0, "k_rate": 0.08, "lag_s": 0.3,
               "participant_mode": True, "long_s": 1.0, "glide_lat": 0.15, "rail": True, "preview_s": 0.6,
               "keep_m": 0.6}
RAIL_PREVIEW_S = 0.6    # the rail's curvature is looked up this far ahead of the rear axle
RAIL_M = 3.0            # its offset and heading error die away over about this distance
RAIL_WINDOW_M = 1.0     # curvature over this much of the path
RAIL_KEEP_M = 40.0      # path kept behind SUMO's body
RAIL_FB_RATE = 0.15     # 1/m per s: the correction changes the curvature at most this fast
RAIL_NEAR_M = 2.5       # farther from the path than this: steer at SUMO's path ahead as before (pure pursuit)
# The participant's body keeps within keep_m (sideways, any corner) of the SUMO body it trails: SUMO's own pose,
# nearest of its last KEEP_BACK_M of path. SUMO puts its body inside the lanes; the smoothed car, with its curvature
# changing at a hand's pace, swung 0.7 m wide out of a junction lane tighter than it can turn (twin_shibuya
# :1493_0_0, a 101 deg left turn bending at 3.6 m, CARLA's lane as tight) and, steering back, 0.6 m over the kerb
# on the other side (2026-12-05). Held at that edge instead, it follows the turn as SUMO's body does.
KEEP_BACK_M = 15.0      # SUMO poses kept behind its body for keep_m
KEEP_TURNED_DEG = 45.0  # a SUMO pose turned further than this from the smoothed body (its angle flipping at walking
                        # pace) is not held to
KEEP_LAT_ACC = 3.5       # m/s^2: the hold turns the body no faster than this lateral acceleration allows (with
                         # its own turn) ...
KEEP_SLIDE_MPS = 0.2     # ... and moves it sideways at most this fast: where SUMO's path is no path a car drives
                         # (a lane that jumps sideways at speed) the smoothing wins, as before
REAR_AXLE = 0.3      # rear axle behind the centre as a share of the length (cars, bikes); buses REAR_AXLE_LONG
REAR_AXLE_LONG = 0.25


def rear_offset(length):
    return (REAR_AXLE_LONG if length > 7.0 else REAR_AXLE) * length


# -- bodies inside SUMO's footprint -----------------------------------------------------------------------------------
# SUMO's sublane model keeps vehicles apart as rectangles along their lanes, but the heading it reports adds the
# angle of the lateral speed: a car edging into the next lane at walking pace (lcMaxSpeedLatStanding 0.3 m/s at
# 0.1 m/s forward) moved 3.25 m sideways in 1.3 m of travel and SUMO kept it 21-32 deg off its lane after the change;
# the body dragged behind its front (Trailer) turned as far. SUMO's rectangle was in the new lane, so SUMO let a car
# pass in the old one, through the body CARLA showed sticking a metre into it (twin_shibuya, 2026-12-05: a Tesla
# through a Mini and a Sprinter). Slower than SLOW_MPS, off junctions, a body turns at most lane_yaw_cap() off its
# lane path's heading about its front bumper (SUMO's exact point), so its rear corner sticks out of SUMO's rectangle
# by at most FOOTPRINT_EXT_M; faster, SUMO's lane-change angle is small (atan(v_lat / v)) and left alone.
FOOTPRINT_EXT_M = 0.4      # a lane-centred neighbour (3.25 m lanes, 2.1 m cars) still has 0.75 m, the QA asks 0.3
FOOTPRINT_MAX_DEG = 90.0   # further off than this it is not a lane change (reversing, SUMO's heading flipped)
PATH_BEND_DEG = 15.0       # the lane path under the body turns more than this (a body still in a turn): no cap


def lane_yaw_cap(length, width, ext=FOOTPRINT_EXT_M):
    """deg: how far a body (length, width m) may turn about the middle of its front off a rectangle of its size
    before its rear corner sticks out of the rectangle's side by more than ext: L sin(d) + w/2 cos(d) <= w/2 + ext."""
    hw = 0.5 * width
    r = math.hypot(length, hw)
    return math.degrees(math.asin(min(1.0, (hw + ext) / r)) - math.atan2(hw, length))


def capped_yaw(yaw, lane, cap):
    """yaw turned back to at most cap deg off lane (all CARLA deg); as it is when within cap, or when more than
    FOOTPRINT_MAX_DEG off."""
    off = wrap_deg(yaw - lane)
    if abs(off) <= cap or abs(off) >= FOOTPRINT_MAX_DEG:
        return yaw
    return lane + math.copysign(cap, off)


def in_footprint(target, lane, length, width):
    """A body (centre x, y, yaw) turned about its front bumper to at most lane_yaw_cap() off its lane path's heading
    `lane` (None: unchanged)."""
    if lane is None:
        return target
    yaw = capped_yaw(target[2], lane, lane_yaw_cap(length, width))
    if yaw == target[2]:
        return target
    h0, h = math.radians(target[2]), math.radians(yaw)
    fx, fy = target[0] + 0.5 * length * math.cos(h0), target[1] + 0.5 * length * math.sin(h0)
    return fx - 0.5 * length * math.cos(h), fy - 0.5 * length * math.sin(h), yaw


class PathSmoother:
    """One vehicle's smoothed pose. step((x, y, yaw) of SUMO's body centre in CARLA coordinates, speed, length, dt)
    -> (x, y, yaw, yaw rate deg/s, speed) of the body centre to show. snaps counts the restarts."""

    def __init__(self, a_lat=A_LAT, a_lat_hard=A_LAT_HARD, lag_s=LAG_S, k_rate=K_RATE, hard_m=HARD_M,
                 snap_m=SNAP_M, participant_mode=False, long_s=LONG_S, glide_lat=GLIDE_LAT_MPS, rail=False,
                 preview_s=RAIL_PREVIEW_S, rail_m=RAIL_M, fb_rate=None, keep_m=None):
        self.a_lat, self.a_lat_hard, self.lag_s, self.k_rate = a_lat, a_lat_hard, lag_s, k_rate
        self.keep_m = keep_m
        self._bodies = []            # keep_m: SUMO's body poses [(x, y, heading rad, metres)], newest last
        self.glide_lat = glide_lat
        self.long_s = long_s
        self.rail, self.preview_s, self.rail_m = rail, preview_s, rail_m
        self.fb_rate = RAIL_FB_RATE if fb_rate is None else fb_rate
        self._fpath = []             # rail: SUMO's front bumper's track [(x, y, metres)], newest last ...
        self._rpath = []             # ... and the middle of the chord body along it [(x, y, metres)]
        self._rj = 0                 # where on _rpath the rear axle was last
        self._kff = 0.0              # the rail's curvature at the steering rate
        self.hard_m, self.snap_m, self.participant_mode = hard_m, snap_m, participant_mode
        self.x = self.y = self.h = None      # rear axle position, heading (rad)
        self.k = self.wz = 0.0
        self.vs = None
        self._last_yaw = None
        self._anchor = self._travel = None
        self._prev_front = None      # SUMO's front bumper at the last step
        self._prev_target = None     # the rear axle to follow at the last step
        self._slide = 0.0            # m/s sideways (to the left of the body) at the last glide step
        self.trailer = None
        self.snaps = 0
        self.eased = 0               # restarts that glided over (EASE_S) instead of jumping
        self._ease = None            # the glide: [dx, dy, dyaw deg, seconds left] of the shown body from the smoothed
        self.max_off = 0.0

    @classmethod
    def participant(cls):
        return cls(**PARTICIPANT)

    def reset(self, rx, ry, h):
        self.x, self.y, self.h, self.k, self.wz = rx, ry, h, 0.0, 0.0
        self._slide = 0.0
        self.vs = None

    def step(self, target, speed, length, dt, aim=None, align=None, lane=None, width=2.0):
        """aim: a point on SUMO's path ahead of its front bumper (path_ahead()), to steer at; default the front
        bumper itself (a shorter look-ahead: kinks are smoothed over the body's length only). align: a standing
        vehicle's lane yaw (Trailer.step). lane: the CARLA yaw of its lane path under the body, off junctions
        (LaneShapes.body_yaw): slower than SLOW_MPS the body keeps within lane_yaw_cap() of it (in_footprint);
        width: the body's (m)."""
        got = self._step(target, speed, length, dt, aim, align, lane, width)
        if self._ease is None:
            return got
        # a restart that glides over: the offset the shown body had from the restarted one dies away smoothly
        dx, dy, dyaw, left = self._ease
        left -= dt
        self._ease = [dx, dy, dyaw, left] if left > 0 else None
        u = max(0.0, left / EASE_S)
        w = u * u * (3.0 - 2.0 * u)
        return got[0] + dx * w, got[1] + dy * w, wrap_deg(got[2] + dyaw * w), got[3], got[4]

    def _step(self, target, speed, length, dt, aim, align, lane, width):
        ro = rear_offset(length)
        bike = length <= BIKE_M and not self.participant_mode
        k_max, k_rate = (BIKE_K_MAX, BIKE_K_RATE) if bike else (K_MAX, self.k_rate)
        if speed >= SLOW_MPS:
            lane = None
        if length > TRAILER_ONLY_M and not self.participant_mode:
            # a bus or truck is shown as SUMO places it: the pursuit below swung a 10 m bus's body off its path, and
            # a trailer-style body turned round where SUMO's heading pointed backwards (Eindhoven rush hour, trial
            # of 2026-11-16 18:48: 8-10 m jumps); left for later
            self.vs = max(0.0, speed)
            # ... unless SUMO's heading points against the way its front moves (a bus driving east for seconds
            # with SUMO's angle west, then flipping): then it is turned round behind its front
            h0 = math.radians(target[2])
            front = (target[0] + 0.5 * length * math.cos(h0), target[1] + 0.5 * length * math.sin(h0))
            if self._anchor is None or math.dist(self._anchor, front) > 3.0:
                self._anchor = front
            elif math.dist(self._anchor, front) > TRAVEL_M:
                self._travel = math.degrees(math.atan2(front[1] - self._anchor[1], front[0] - self._anchor[0]))
                self._anchor = front
            if self._travel is not None and speed > 0.5 and abs(wrap_deg(target[2] - self._travel)) > 120.0:
                h = math.radians(self._travel)
                target = (front[0] - 0.5 * length * math.cos(h), front[1] - 0.5 * length * math.sin(h), self._travel)
            target = in_footprint(target, lane, length, width)
            yr = wrap_deg(target[2] - self._last_yaw) / dt if self._last_yaw is not None and dt > 0 else 0.0
            self._last_yaw = target[2]
            return target[0], target[1], target[2], yr, self.vs
        # SUMO's front bumper is exact; its heading (a chord to its back) flips and jumps: take the body that the
        # front drags behind it (Trailer) as the pose to follow
        h0 = math.radians(target[2])
        front = (target[0] + 0.5 * length * math.cos(h0), target[1] + 0.5 * length * math.sin(h0))
        prev_front, self._prev_front = self._prev_front, front
        if self.keep_m is not None:
            self._note_body(target[0], target[1], h0)
        if self.trailer is None:
            self.trailer = Trailer()
        if self.rail:
            self._track(front, length)
        target = self.trailer.step(front, target[2], length, speed, align=align, dt=dt, lane=lane, width=width)
        ht = math.radians(target[2])
        ct, st = math.cos(ht), math.sin(ht)
        tx, ty = target[0] - ro * ct, target[1] - ro * st            # the rear axle to follow
        fx, fy = aim if aim is not None else (target[0] + 0.5 * length * ct, target[1] + 0.5 * length * st)
        if self.x is None:
            self.reset(tx, ty, ht)
        prev_target, self._prev_target = self._prev_target, (tx, ty)
        v = max(0.0, speed)
        lag = self.lag_s * v
        ex, ey = tx - self.x, ty - self.y
        off = abs(-ex * st + ey * ct)          # off SUMO's path, across SUMO's heading
        behind = ex * ct + ey * st - lag       # along it, beyond the lag
        turned = abs(wrap_deg(math.degrees(ht - self.h)))
        if v < SLOW_MPS and max(off, abs(behind)) < self.snap_m and turned < 120.0:
            # walking pace: glide onto SUMO's own pose (nothing to smooth at this speed; no jump when slowing down)
            # along its own heading only, and sideways no faster than glide_lat: pulled straight onto SUMO's pose,
            # a car stopping hard mid-turn 1 m off SUMO's path slid sideways at 9 km/h (5.3 m/s^2, the twin_shibuya
            # taxi, 2026-12-03); one left off the path a little stands there, as drivers do
            w = min(1.0, dt / BLEND_S)
            ch, sh = math.cos(self.h), math.sin(self.h)
            e_long, e_lat = ex * ch + ey * sh, -ex * sh + ey * ch
            cap = self.glide_lat * dt * (min(1.0, v) if self.participant_mode else 1.0)   # the subject stands still
            if not self.participant_mode and prev_target is not None:
                # traffic keeps up with SUMO's own sideways move (a lane change at walking pace, up to 1 m/s with
                # the body kept along its lane: in_footprint): held to glide_lat, a Mini trailed 1.2 m into the
                # lane it had left and a Tesla passed it at 0.05 m (twin_shibuya, 2026-12-05)
                mx, my = tx - prev_target[0], ty - prev_target[1]
                cap += abs(-mx * sh + my * ch)
            step_long, step_lat = e_long * w, max(-cap, min(cap, e_lat * w))
            self.x += step_long * ch - step_lat * sh
            self.y += step_long * sh + step_lat * ch
            self._slide = step_lat / dt if dt > 0 else 0.0
            err = math.radians(wrap_deg(math.degrees(ht - self.h)))
            if self.participant_mode:      # the subject turns as a car does: its yaw rate goes on from the turn it
                lim = v * K_MAX            # was in and changes gradually (no turning on the spot)
                want = max(-lim, min(lim, err / BLEND_S))
                self.wz += max(-GLIDE_YAW_ACC * dt, min(GLIDE_YAW_ACC * dt, want - self.wz))
                dh = self.wz * dt
                self.k = max(-K_MAX, min(K_MAX, self.wz / max(v, 0.5)))
            else:
                dh = err * w
                self.k = 0.0
            self.h += dh
            self.vs = v
            dh += self._keep(ro, length, width, v, dh / dt if dt > 0 else 0.0, dt)
            cx, cy = self.x + ro * math.cos(self.h), self.y + ro * math.sin(self.h)
            return cx, cy, wrap_deg(math.degrees(self.h)), math.degrees(dh / dt) if dt > 0 else 0.0, v
        if max(off, behind, -behind - lag - 1.0) > self.snap_m or turned > TURNED_DEG:
            self.snaps += 1
            self.why = "off" if off > self.snap_m else "behind" if behind > self.snap_m else \
                "ahead" if -behind - lag - 1.0 > self.snap_m else "turned"
            moved = math.dist(prev_front, front) if prev_front is not None else math.inf
            if self.why != "behind" and moved < EASE_STEP_M + 2.0 * v * dt:      # (behind: a lane whose shape is
                # longer than its SUMO length runs away from the reported speed; gliding would only trail it farther)
                # SUMO's vehicle did not jump, so ours must not either (Delft, 2026-12-23: bikes left a hairpin of
                # 0.2 m long edges 3.8 m wide of SUMO's path and hopped back in one tick)
                was = self._ease or (0.0, 0.0, 0.0, 0.0)
                u = max(0.0, was[3] / EASE_S)
                w = u * u * (3.0 - 2.0 * u)
                dx = self.x + ro * math.cos(self.h) - tx - ro * ct + was[0] * w
                dy = self.y + ro * math.sin(self.h) - ty - ro * st + was[1] * w
                self._ease = [dx, dy, wrap_deg(math.degrees(self.h) - target[2] + was[2] * w), EASE_S] \
                    if math.hypot(dx, dy) <= EASE_MAX_M else None
                self.eased += self._ease is not None
            else:
                self._ease = None
            self.reset(tx, ty, ht)
            ex = ey = off = 0.0
        self.max_off = max(self.max_off, off)
        ch, sh = math.cos(self.h), math.sin(self.h)
        e_long = ex * ch + ey * sh
        vs = v + max(-3.0, min(4.0, behind / self.long_s))      # keep `lag` behind SUMO's rear axle (along its path)
        if v < 0.05 and abs(e_long) < 0.05:
            vs = 0.0
        vs = max(0.0, vs)
        if self.vs is not None:        # no speed steps: a car accelerates and brakes, it does not jump
            vs = max(self.vs - SPEED_DOWN * dt, min(self.vs + SPEED_UP * dt, vs))
        self.vs = vs
        hard = max(0.0, min(1.0, (off - 0.4) / max(1e-6, self.hard_m - 0.4)))
        a_lat = self.a_lat + (self.a_lat_hard - self.a_lat) * hard
        k_lim = min(k_max, a_lat / max(vs, 0.5) ** 2)
        px, py = fx - self.x, fy - self.y      # pure pursuit at SUMO's front bumper (look-ahead: lag + wheelbase-ish)
        d2 = px * px + py * py
        p_lat, p_long = -px * sh + py * ch, px * ch + py * sh
        rail = self._rail_k(vs) if self.rail else None
        rate = k_rate * (1.0 + 2.0 * hard) * dt
        if rail is not None:
            # the path's curvature at the steering rate; the small correction towards the path on top of it
            k_ff, k_fb = rail
            self._kff += max(-rate, min(rate, k_ff - self._kff))
            k_cmd = max(-k_lim, min(k_lim, self._kff + k_fb))
            fb_rate = self.fb_rate * dt
            self.k += max(-fb_rate, min(fb_rate, k_cmd - self.k))
        else:
            if d2 > 1.0 and p_long > 0.0:
                k_cmd = 2.0 * p_lat / d2
            else:
                k_cmd = math.radians(wrap_deg(math.degrees(ht - self.h))) / max(1.0, lag + 1.0)
            k_cmd = max(-k_lim, min(k_lim, k_cmd))
            self.k += max(-rate, min(rate, k_cmd - self.k))
            self._kff = self.k
        self.k = max(-k_lim, min(k_lim, self.k))
        wz = vs * self.k                       # rad/s
        self.wz = wz
        self.h += wz * dt
        self.x += vs * math.cos(self.h) * dt
        self.y += vs * math.sin(self.h) * dt
        if self._slide:
            # out of the glide while sliding sideways (a lane change at walking pace, speeding up past SLOW_MPS):
            # the slide dies away over SLIDE_S instead of stopping in one tick (a Kia's 0.7 m/s: 4.8 m/s^2)
            self._slide *= max(0.0, 1.0 - dt / SLIDE_S)
            if abs(self._slide) < 0.01:
                self._slide = 0.0
            self.x -= self._slide * math.sin(self.h) * dt
            self.y += self._slide * math.cos(self.h) * dt
        held = self._keep(ro, length, width, vs, wz, dt)
        if held and dt > 0:
            wz += held / dt
        cx, cy = self.x + ro * math.cos(self.h), self.y + ro * math.sin(self.h)
        return cx, cy, wrap_deg(math.degrees(self.h)), math.degrees(wz), vs

    # -- keep_m: the participant's body stays near SUMO's -------------------------------------------------------------

    def _note_body(self, x, y, h):
        """Notes SUMO's body pose (centre, heading rad); a jump (a teleport, a lane change in one SUMO step) starts
        the list again."""
        bs = self._bodies
        if bs:
            lx, ly, lh, ls = bs[-1]
            mx, my = x - lx, y - ly
            d = math.hypot(mx, my)
            if d > TRAILER_JUMP_M or abs(-mx * math.sin(lh) + my * math.cos(lh)) > TRAILER_HOP_M:
                bs.clear()
            elif d < 1e-3 and abs(wrap_deg(math.degrees(h - lh))) < 0.05:
                return
        bs.append((x, y, h, bs[-1][3] + math.hypot(x - bs[-1][0], y - bs[-1][1]) if bs else 0.0))
        while len(bs) > 2 and bs[-1][3] - bs[1][3] > KEEP_BACK_M:
            bs.pop(0)

    def _keep(self, ro, length, width, v=0.0, wz=0.0, dt=0.0):
        """Holds the smoothed body (rear axle state) within keep_m sideways of the nearest SUMO body: the offset
        and the heading difference are scaled down together until its outermost corner is keep_m outside SUMO's
        body, within KEEP_LAT_ACC (v m/s, its own yaw rate wz rad/s) and KEEP_SLIDE_MPS over dt. Returns the heading
        change (rad) it made."""
        if self.keep_m is None or not self._bodies or self.x is None:
            return 0.0
        h = self.h
        cx, cy = self.x + ro * math.cos(h), self.y + ro * math.sin(h)
        rx, ry, rh, _ = min(self._bodies, key=lambda b: (b[0] - cx) ** 2 + (b[1] - cy) ** 2)
        d = math.atan2(math.sin(h - rh), math.cos(h - rh))
        if abs(math.degrees(d)) > KEEP_TURNED_DEG:
            return 0.0
        c, sn = math.cos(rh), math.sin(rh)
        u, w = (cx - rx) * c + (cy - ry) * sn, -(cx - rx) * sn + (cy - ry) * c
        hw, hl = 0.5 * width, 0.5 * length
        lim = hw + self.keep_m
        if abs(w) + hl * abs(math.sin(d)) + hw * math.cos(d) <= lim + 1e-9:
            return 0.0
        f = 1.0
        for _ in range(4):          # the corner's reach: |w| + hl |sin d| + hw cos d, with d and w scaled by f
            d2 = math.asin(max(-1.0, min(1.0, f * math.sin(d))))
            f = max(0.0, min(1.0, (lim - hw * math.cos(d2)) / max(1e-9, abs(w) + hl * abs(math.sin(d)))))
        d2 = math.asin(max(-1.0, min(1.0, f * math.sin(d))))
        w2 = f * w
        if dt > 0:
            # only as much of the hold as a car can do: g of the way there (the bound's own path is not checked)
            rate = KEEP_LAT_ACC / max(v, 1.0)
            room = max(0.0, rate - wz) if d2 > d else max(0.0, rate + wz)
            g = min(1.0, room * dt / max(1e-9, abs(d2 - d)), KEEP_SLIDE_MPS * dt / max(1e-9, abs(w2 - w)))
            d2, w2 = d + g * (d2 - d), w + g * (w2 - w)
        self.h = rh + d2
        ncx, ncy = rx + u * c - w2 * sn, ry + u * sn + w2 * c
        self.x, self.y = ncx - ro * math.cos(self.h), ncy - ro * math.sin(self.h)
        return math.atan2(math.sin(self.h - h), math.cos(self.h - h))

    # -- rail: the participant drives along the path SUMO's body took -----------------------------------------------
    # Steered by pure pursuit at a point on SUMO's path 7-9 m ahead of its rear axle, with a slow steering rate, the
    # participant turned 15-20 deg later than SUMO into a 100 deg left turn of radius 7 m, and its rear cut the
    # corner over the kerb (twin_shibuya taxi, 2026-12-05): the point ahead averages a short sharp turn into a wide
    # one. Instead its rear axle drives along the path the middle of SUMO's body took (the middle of the chord from
    # SUMO's front bumper, which is exact, back to where the front was a body length before: SUMO's own body without
    # the jumps of its angle). On a curve that middle keeps the body's inner side where SUMO's is, and it moves
    # along the body's axis, as a rear axle does (a chord's other points slide sideways). The rear axle trails it
    # lag_s behind with the path's own curvature, looked up preview_s ahead (a turn's steering starts before it, as
    # a driver's does, at the slow steering rate), plus a correction of offset and heading over about rail_m.

    def _track(self, front, length):
        """Notes SUMO's front bumper and the middle of the chord body (rail)."""
        fp, rp = self._fpath, self._rpath
        if fp:
            mx, my = front[0] - fp[-1][0], front[1] - fp[-1][1]
            jump = math.hypot(mx, my)
            h = _path_heading(fp, fp[-1][2], 0.5) if len(fp) > 1 else None
            if jump > TRAILER_JUMP_M or (h is not None and abs(-mx * math.sin(h) + my * math.cos(h)) > TRAILER_HOP_M):
                fp.clear()          # a teleport, or a lane change in one SUMO step: the path starts again
                rp.clear()
                self._rj = 0
            elif jump < 1e-3:
                return
        fp.append((front[0], front[1], fp[-1][2] + math.dist(fp[-1][:2], front) if fp else 0.0))
        while len(fp) > 2 and fp[-1][2] - fp[1][2] > 2.0 * length:
            fp.pop(0)
        if fp[-1][2] - fp[0][2] < length:
            return
        back = _track_point(fp, fp[-1][2] - length)
        mid = (0.5 * (front[0] + back[0]), 0.5 * (front[1] + back[1]))
        if rp and math.dist(rp[-1][:2], mid) < 0.05:
            return
        rp.append((mid[0], mid[1], rp[-1][2] + math.dist(rp[-1][:2], mid) if rp else 0.0))
        while len(rp) > 2 and rp[-1][2] - rp[1][2] > RAIL_KEEP_M:
            rp.pop(0)
            self._rj = max(0, self._rj - 1)

    def _rail_k(self, vs):
        """(the rail path's curvature preview_s ahead, the correction towards it) in 1/m, or None while there is no
        path to follow near the rear axle."""
        rp = self._rpath
        if len(rp) < 3 or rp[-1][2] - rp[0][2] < 1.0:
            return None
        best = None
        for j in range(max(0, self._rj - 5), len(rp) - 1):
            (x0, y0, s0), (x1, y1, s1) = rp[j], rp[j + 1]
            sx, sy = x1 - x0, y1 - y0
            n2 = sx * sx + sy * sy
            u = 0.0 if n2 < 1e-12 else max(0.0, min(1.0, ((self.x - x0) * sx + (self.y - y0) * sy) / n2))
            px, py = x0 + u * sx, y0 + u * sy
            dd = (self.x - px) ** 2 + (self.y - py) ** 2
            if best is None or dd < best[0]:
                best = (dd, j, px, py, s0 + u * (s1 - s0))
        dd, self._rj, px, py, sp = best
        if dd > RAIL_NEAR_M ** 2:
            return None
        ch, sh = math.cos(self.h), math.sin(self.h)
        e_lat = -(px - self.x) * sh + (py - self.y) * ch            # the path to the left of the rear axle: +
        e_h = math.radians(wrap_deg(math.degrees(_path_heading(rp, sp) - self.h)))
        w = RAIL_WINDOW_M
        s_ff = min(sp + vs * self.preview_s, rp[-1][2] - 0.5 * w)
        a, b = max(rp[0][2] + 0.25, s_ff - 0.5 * w), min(rp[-1][2] - 0.25, s_ff + 0.5 * w)
        k_ff = math.radians(wrap_deg(math.degrees(_path_heading(rp, b) - _path_heading(rp, a)))) / (b - a) \
            if b - a > 0.2 else 0.0
        om = 1.0 / self.rail_m
        return k_ff, om * om * e_lat + 2.0 * om * math.sin(e_h)


def _path_heading(track, s, span=0.25):
    """The heading (rad) of a track [(x, y, metres)] at arc position s: its chord over [s - span, s + span]."""
    p, q = _track_point(track, s - span), _track_point(track, s + span)
    return math.atan2(q[1] - p[1], q[0] - p[0])


def _track_point(track, s):
    """The point at arc position s of a track [(x, y, metres)]."""
    if s <= track[0][2]:
        return track[0][:2]
    for (x0, y0, s0), (x1, y1, s1) in zip(track, track[1:]):
        if s1 >= s:
            u = (s - s0) / (s1 - s0) if s1 > s0 else 1.0
            return x0 + u * (x1 - x0), y0 + u * (y1 - y0)
    return track[-1][:2]


LOOK_S = 0.6          # path_ahead: aim this much travel time ahead of the front bumper ...
LOOK_MIN = 3.0        # ... and at least this far (m)


def look_ahead(speed):
    return max(LOOK_MIN, LOOK_S * speed)


def path_point(shapes, pos, dist, lat=0.0):
    """The point `dist` metres beyond lane position `pos` of shapes[0], going on along shapes[1:] (the lanes the
    vehicle drives next), shifted `lat` metres to the left (SUMO's lateral lane position); SUMO coordinates.
    None without shapes. Beyond the last shape: straight on along its last segment."""
    if not shapes or not shapes[0] or len(shapes[0]) < 2:
        return None
    want = pos + dist
    acc = 0.0
    last = None
    for k, shape in enumerate(shapes):
        for (x0, y0), (x1, y1) in zip(shape, shape[1:]):
            seg = math.hypot(x1 - x0, y1 - y0)
            if seg < 1e-6:
                continue
            last = (x0, y0, x1, y1, seg)
            if acc + seg >= want:
                u = (want - acc) / seg
                return _shift(x0 + u * (x1 - x0), y0 + u * (y1 - y0), (x1 - x0) / seg, (y1 - y0) / seg, lat)
            acc += seg
        if k == 0 and pos > acc:      # SUMO's lengths and the shape's differ a little
            want = acc + dist
    if last is None:
        return None
    x0, y0, x1, y1, seg = last
    ux, uy = (x1 - x0) / seg, (y1 - y0) / seg
    return _shift(x1 + ux * (want - acc), y1 + uy * (want - acc), ux, uy, lat)


def _shift(x, y, ux, uy, lat):
    return x - uy * lat, y + ux * lat


class Trailer:
    """A vehicle body dragged by its front bumper along SUMO's path: SUMO's front position is exact (it lies on the
    lane's centre line), the rear axle follows it like a trailer's hitch (it moves toward the front, keeping its
    distance), and the heading is the line from the rear axle to the front. SUMO's own heading (the chord of its
    front and back positions) jumps where its back position passes onto another lane (a bus's centre, half a length
    behind the front, moved 0.9 m sideways in one tick) and can point backwards for seconds (a bus driving east at
    11 km/h with SUMO's angle west, Eindhoven rush hour); this body turns only as fast as the front's path bends,
    a long vehicle's rear cuts inside a turn as a real one does, and the way the front moves (not SUMO's angle)
    decides which way the body points. step(front (x, y), sumo_yaw, length, speed) -> (centre x, y, yaw)."""

    def __init__(self):
        self.rx = self.ry = None
        self.anchor = None          # where the front was when the direction of travel was last measured
        self.prev = None            # the front at the last step

    def _start(self, fx, fy, yaw_deg, d):
        h = math.radians(yaw_deg)
        self.rx, self.ry = fx - d * math.cos(h), fy - d * math.sin(h)

    def step(self, front, sumo_yaw, length, speed=10.0, align=None, dt=0.0, lane=None, width=2.0):
        """speed: SUMO's (m/s); slower than TRAILER_TRUST_MPS SUMO's heading is not trusted (a bus leaving a stop
        turned 169 -> 20 deg within 0.1 s at 0.4 m/s). align: the yaw of a standing vehicle's lane, to turn its body
        onto about the front at STANDING_ALIGN_DEG_S (dt s per step): a car that changed lanes while slowing to a
        stop stood with its rear in the lane it left, where SUMO lets cars pass (2026-12-03, Shibuya scramble: a
        Sprinter 23 deg off its lane, a Kia drove up beside it through its tail). lane: the yaw of its lane path
        under the body (None: on a junction, or not slow): the body turns at most lane_yaw_cap(length, width) off it
        about the front (in_footprint), its rear edging over with it."""
        d = 0.5 * length + rear_offset(length)       # front bumper to rear axle
        fx, fy = front
        travel = None                                 # the direction the front moves in (deg), when measurable
        if self.anchor is None or math.dist(self.anchor, front) > 3.0:
            self.anchor = front
        elif math.dist(self.anchor, front) > TRAVEL_M:
            travel = math.degrees(math.atan2(fy - self.anchor[1], fx - self.anchor[0]))
            self.anchor = front
            if speed <= TRAVEL_MIN_MPS:
                # crawling, SUMO's front drifts without travelling: just onto a junction lane at 0.1 m/s it moved
                # 0.6 m backwards against its heading in 0.5 s (lane position +0.05 m), and the body was turned round
                # to that "travel", 150-170 deg in one tick (Hoek van Holland replay, 2026-12-05: a car and three
                # bikes; tools/pose_jump.py). SUMO never reverses: its own speed says whether the front travels
                travel = None
        if self.rx is not None:
            dx, dy = fx - self.rx, fy - self.ry
            n = math.hypot(dx, dy)
            body = math.degrees(math.atan2(dy, dx))
            if abs(n - d) > TRAILER_JUMP_M or n < 1e-6:     # a teleport or a reset: start again
                self.rx = None
            elif travel is not None and abs(wrap_deg(body - travel)) > 135.0:
                self._start(fx, fy, travel, d)              # pointing backwards: turn it round to where it goes
            elif speed > TRAILER_TRUST_MPS and abs(wrap_deg(body - sumo_yaw)) > TRAILER_TURNED_DEG and \
                    (travel is None or abs(wrap_deg(sumo_yaw - travel)) < 90.0):
                self.rx = None          # dragged round while standing (SUMO shuffled the front sideways)
            elif self.prev is not None and abs(wrap_deg(body - sumo_yaw)) < 90.0:
                b = math.radians(body)
                px, py = fx - self.prev[0], fy - self.prev[1]
                if abs(-px * math.sin(b) + py * math.cos(b)) > TRAILER_HOP_M:
                    # SUMO changed lanes in one step (the front hopped sideways): the body dragged after it stood
                    # 33 deg off its lane between the two lanes, across the next car, as long as it waited (a van
                    # crawling at 0.75 m/s, Shibuya scramble clip 2026-12-01): the body starts again on the new lane
                    self.rx = None
        self.prev = front
        if self.rx is None:
            self._start(fx, fy, sumo_yaw if travel is None or abs(wrap_deg(sumo_yaw - travel)) < 90.0 else travel, d)
        elif align is not None and speed < 0.1 and dt > 0.0:
            body = math.degrees(math.atan2(fy - self.ry, fx - self.rx))
            turn = STANDING_ALIGN_DEG_S * dt
            self._start(fx, fy, body + max(-turn, min(turn, wrap_deg(align - body))), d)
        dx, dy = fx - self.rx, fy - self.ry
        n = math.hypot(dx, dy)
        ux, uy = dx / n, dy / n
        yaw = math.degrees(math.atan2(uy, ux))
        capped = yaw if lane is None else capped_yaw(yaw, lane, lane_yaw_cap(length, width))
        if capped != yaw:
            yaw = capped
            ux, uy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        self.rx, self.ry = fx - d * ux, fy - d * uy
        return fx - 0.5 * length * ux, fy - 0.5 * length * uy, yaw


TRAVEL_M = 0.5         # the front's direction of travel is measured over this much movement ...
TRAVEL_MIN_MPS = 0.5   # ... while SUMO's speed is above this (as for long vehicles: PathSmoother.step)
TRAILER_TURNED_DEG = 45.0
TRAILER_ONLY_M = 7.0      # longer vehicles keep SUMO's pose (PathSmoother)
TRAILER_TRUST_MPS = 2.0
TRAILER_JUMP_M = 2.0   # the front moved this much farther than the body's length allows: start again
TRAILER_HOP_M = 1.0    # the front moved this far sideways in one step (a lane change in SUMO): start again
STANDING_ALIGN_DEG_S = 4.0   # a standing body turns onto its lane this fast (Trailer.step align): the rear edges over
# as fast as SUMO edges a standing car sideways (drivers.CAR lcMaxSpeedLatStanding 0.3 m/s over a 4.5 m body)


class LaneShapes:
    """Lane shapes of a SUMO net (internal lanes too) and where each internal lane leads, read once from the net
    file; ahead(vehicle, lane, next_links) -> the shapes of the lane and the next two it will drive on."""

    def __init__(self, net_file):
        import xml.etree.ElementTree as ET
        self.shapes, self.after = {}, {}
        # a left-hand net (lefthand="true": Shibuya): SUMO's lateral lane position is positive to the RIGHT there
        # (checked with netgenerate --lefthand, SUMO 1.20: 0.6 m off the centre to the right reads +0.6), so the
        # look-ahead shifted by it went to the wrong side: a car changing lanes ran 2 m off SUMO's path and swerved
        # back at 9 m/s^2 when its lane id switched (twin_shibuya, 2026-12-04). lat_left() turns it round.
        self.lefthand = False
        for ev, el in ET.iterparse(net_file, events=("start", "end")):
            if ev == "start":
                if el.tag == "net":
                    self.lefthand = (el.get("lefthand") or "").lower() in ("true", "1")
                continue
            if el.tag == "lane":
                pts = []
                for q in (el.get("shape") or "").split():
                    v = q.split(",")
                    pts.append((float(v[0]), float(v[1])))
                self.shapes[el.get("id")] = pts
            elif el.tag == "connection" and (el.get("from") or "").startswith(":"):
                self.after[f'{el.get("from")}_{el.get("fromLane")}'] = \
                    el.get("via") or f'{el.get("to")}_{el.get("toLane")}'
            elif el.tag == "edge":
                el.clear()
        self.cache = {}         # vehicle -> (lane, [lane ids ahead])
        self.behind = {}        # vehicle -> (lane, the lane it came onto it from, or None)

    def body_yaw(self, vid, lane, pos, length, want=True):
        """CARLA yaw of the vehicle's lane path under its body (the chord from `length` m behind lane position `pos`
        to it, back onto the lane it came from when that joins this one's start), or None on a junction (internal
        lane) or without a shape. SUMO's rectangle for the vehicle lies along this chord. want=False: only notes
        the lane (call it every tick: the lane it came from is known then)."""
        if not lane or lane.startswith(":"):
            if lane:
                self.behind[vid] = (lane, None)
            return None
        shape = self.shapes.get(lane)
        if not shape or len(shape) < 2:
            return None
        b = self.behind.get(vid)
        if b is None or b[0] != lane:
            prev = b[0] if b is not None else None
            ps = self.shapes.get(prev) if prev else None
            # the lane before only when its end is this lane's start (a lane change keeps the old upstream lane out)
            self.behind[vid] = b = (lane, prev if ps and math.dist(ps[-1], shape[0]) < 1.0 else None)
        if not want:
            return None
        front = _along(shape, pos)
        back_pos = pos - length
        if back_pos >= 0.0 or b[1] is None:
            back = _along(shape, max(0.0, back_pos))
            back_yaw = lane_yaw(shape, max(0.0, back_pos))
        else:
            ps = self.shapes[b[1]]
            back = _along(ps, max(0.0, _length(ps) + back_pos))
            back_yaw = lane_yaw(ps, max(0.0, _length(ps) + back_pos))
        front_yaw = lane_yaw(shape, pos)
        if back_yaw is not None and front_yaw is not None and abs(wrap_deg(front_yaw - back_yaw)) > PATH_BEND_DEG:
            return None      # the body still in a turn (out of a junction, a U-turn): the dragged body's own
        dx, dy = front[0] - back[0], front[1] - back[1]
        if math.hypot(dx, dy) < 0.5:          # at the very start of a lane with none behind: the lane's heading
            return lane_yaw(shape, pos)
        return -math.degrees(math.atan2(dy, dx))

    def lat_left(self, lat):
        """SUMO's lateral lane position as metres to the left (path_point), whatever side the net drives on."""
        return -lat if self.lefthand else lat

    def ahead(self, vid, lane, next_links):
        """[shape, ...] from `lane` on. next_links() -> traci.vehicle.getNextLinks(vid), called only when the
        vehicle has come onto a new normal lane."""
        c = self.cache.get(vid)
        if c is None or c[0] != lane:
            ids = [lane]
            cur = lane
            for _ in range(3):
                if cur.startswith(":"):
                    nxt = self.after.get(cur)
                else:
                    try:
                        links = next_links()
                    except Exception:  # noqa: BLE001 - traci errors: no look-ahead this time
                        links = ()
                    nxt = None
                    if links and cur == lane:
                        nxt = links[0][4] or links[0][0]       # the internal lane it takes, else the lane
                if not nxt or nxt not in self.shapes:
                    break
                ids.append(nxt)
                cur = nxt
            c = self.cache[vid] = (lane, ids)
        return [self.shapes[i] for i in c[1] if i in self.shapes]

    def forget(self, vid):
        self.cache.pop(vid, None)
        self.behind.pop(vid, None)


def _length(shape):
    return sum(math.dist(a, b) for a, b in zip(shape, shape[1:]))


def _along(shape, pos):
    """The point pos m along a shape (its end beyond it)."""
    run = 0.0
    for (x0, y0), (x1, y1) in zip(shape, shape[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg > 1e-9 and run + seg >= pos:
            u = (pos - run) / seg
            return x0 + u * (x1 - x0), y0 + u * (y1 - y0)
        run += seg
    return shape[-1]



def lane_yaw(shape, pos):
    """CARLA yaw (deg) of a SUMO lane shape [(x, y), ...] at lane position pos (m along it), or None. SUMO's y points
    north, CARLA's south: yaw = -atan2(dy, dx)."""
    if not shape or len(shape) < 2:
        return None
    run = 0.0
    for (x0, y0), (x1, y1) in zip(shape, shape[1:]):
        seg = math.hypot(x1 - x0, y1 - y0)
        if seg < 1e-6:
            continue
        if run + seg >= pos:
            return -math.degrees(math.atan2(y1 - y0, x1 - x0))
        run += seg
    (x0, y0), (x1, y1) = shape[-2], shape[-1]
    return -math.degrees(math.atan2(y1 - y0, x1 - x0)) if math.hypot(x1 - x0, y1 - y0) > 1e-6 else None


STANDING_YAW_DEG = 3.0     # a standing SUMO vehicle further off its lane's heading than this is shown along it ...
STANDING_YAW_MAX = 60.0    # ... unless further off than this (turning on the spot, a U-turn: SUMO's own then)


def standing_lane_yaw(yaw, lane, tangent, chord=None):
    """The heading to show a standing SUMO vehicle along its lane, or None to keep SUMO's (yaw): the chord of its lane
    path under its body (LaneShapes.body_yaw) where known, else the lane's heading at its front (tangent), when SUMO's
    is between STANDING_YAW_DEG and STANDING_YAW_MAX off it. Never on a junction lane: no lane change happens there,
    and SUMO's heading is already its body's chord; the heading at the front turned a bus standing on a curved
    junction lane 23 deg about its front bumper each time it stopped, its rear sweeping the waiting crowd (2026-12-05,
    Shibuya: 13 walkers tipped over)."""
    if not lane or lane.startswith(":"):
        return None
    ly = chord if chord is not None else tangent
    if ly is None:
        return None
    return ly if STANDING_YAW_DEG < abs(wrap_deg(ly - yaw)) < STANDING_YAW_MAX else None


GLIDE_ACC = 2.5     # m/s^2: a vehicle off its pose is brought back no harder than this (Glide) ...
GLIDE_YAW = 60.0    # deg/s^2: ... and turned no harder
GLIDE_MIN_S, GLIDE_MAX_S = 0.12, 1.0     # its time constant (s) for the smallest and the largest way back
GLIDE_REL_MPS = 3.0      # it keeps at most this much of its speed against its pose's
GLIDE_DONE_M, GLIDE_DONE_DEG = 0.001, 0.05  # there: put on its pose (1 cm in one tick is 25 m/s^2)
GLIDE_DEG = 4.0     # its pitch and roll turn at most this much per tick
GLIDE_DZ_FAR_M = 0.3   # (a shown pose within this height of physics' start hands over from there; PLACED_ROAD_DZ_M)
GLIDE_DZ_M = 0.01   # ... and rises or sinks at most this much per tick (0.5 m/s): a car that settled on its wheels with
#                     physics stood 5-7 cm off SUMO's height and dropped onto it in one tick, in view (twin_tue_campus)


PLACED_GRADE = 0.15  # a placed vehicle's height follows its target at most GLIDE_DZ_M + this x its ground move a tick
#                     (placed_z): SUMO's net heights step at junctions (Eindhoven centre :351_2_0 0.47 m above the lane
#                     before it), and a placed car switching to CARLA's road height stepped 6 cm, in view (2026-12-12)


PLACED_ROAD_DZ_M = GLIDE_DZ_FAR_M   # a placed vehicle takes CARLA's road height only this close to SUMO's (a few cm
#                     off: the 6 cm hop); further off, the lane found is another road's (a cycle path between two levels
#                     3.2 m apart: bikes jumped between them every 3 s, eindhoven_rush_hour 2026-12-13) and SUMO's stays


HEIGHT_FAR_M = 2.0   # a shown height more than this off its target (another level, a new spawn spot) is taken at once;
#                     nearer, it is caught up over at least CATCH_TICKS (height_step): 0.3-0.7 m snaps showed as jumps
#                     (tokyo_shibuya 2026-12-13: a scooter rose 0.34 m in one tick where SUMO's lane height stepped)
CATCH_TICKS = 25


def height_step(dz, move, step_dz=GLIDE_DZ_M, grade=PLACED_GRADE):
    """The most a shown height may change this tick towards a target dz away, the ground moved `move` m: step_dz +
    grade x move (a slope), or a CATCH_TICKS share of a larger gap; the whole gap beyond HEIGHT_FAR_M."""
    if abs(dz) > HEIGHT_FAR_M:
        return abs(dz)
    return max(step_dz + grade * move, abs(dz) / CATCH_TICKS)


def placed_z(prev, target, step_dz=GLIDE_DZ_M, grade=PLACED_GRADE):
    """The height to show a placed vehicle at this tick: target (x, y, z) reached from the last shown prev (x, y, z)
    at most height_step a tick; a jump of more than HEIGHT_FAR_M (another level, a new spawn spot) is taken at once.
    prev None: the target's."""
    if prev is None:
        return target[2]
    dz = target[2] - prev[2]
    lim = height_step(dz, math.hypot(target[0] - prev[0], target[1] - prev[1]), step_dz, grade)
    return prev[2] + max(-lim, min(lim, dz))


def velocity_of(snap):
    """(vx, vy, yaw rate in deg/s) of an actor's snapshot, or None when it has none."""
    try:
        v, w = snap.get_velocity(), snap.get_angular_velocity()
        return float(v.x), float(v.y), float(w.z)
    except (AttributeError, RuntimeError, TypeError):
        return None


class Glide:
    """A shown pose (x, y, z, yaw) brought back onto a moving target pose, one step() a tick. How far it is off dies away
    like a well-damped spring, no faster than GLIDE_ACC (GLIDE_YAW of heading): slid back 0.2 m a tick, a truck that a
    house corner had held back shot sideways at 10 m/s, in view (twin_salamanca 2026-12-24). The height moves at most
    step_dz + grade x the ground moved this tick (a vertical snap shows as a bounce; without the grade a car gliding up
    a 14 % street fell behind its rising target and caught up 0.2 m at a time, every 0.5 s: kigali_hills 2026-12-13)."""

    def __init__(self, shown, target, dt=0.02, vel=None):
        """vel: (vx, vy, yaw rate) of the shown vehicle: it leaves its pose at that speed, whatever its target's is
        (without it a car at 9 km/h came to 2 km/h and 1.2 m/s sideways in one tick: eindhoven_rush_hour 2026-12-25)."""
        self.dt, self.pose, self.pose_left = dt, tuple(shown), None
        self.off = [shown[0] - target[0], shown[1] - target[1], wrap_deg(shown[3] - target[3])]
        self.rate, self.vel, self.first = [0.0, 0.0, 0.0], vel, (target[0], target[1], target[3])
        self.tau = max(GLIDE_MIN_S, min(GLIDE_MAX_S, max(math.sqrt(math.hypot(*self.off[:2]) / GLIDE_ACC),
                                                         math.sqrt(abs(self.off[2]) / GLIDE_YAW))))

    def step(self, target, step_dz=GLIDE_DZ_M, grade=PLACED_GRADE):
        """(the pose to show this tick, arrived)."""
        if self.vel is not None and self.first is not None:
            now = (target[0], target[1], target[3])
            if self.pose_left is None:       # its first tick is still on the target it began with: on at its own speed
                self.pose_left = now
                x, y, yaw = (a + v * self.dt for a, v in zip((self.pose[0], self.pose[1], self.pose[3]), self.vel))
                self.off = [x - now[0], y - now[1], wrap_deg(yaw - now[2])]
                self.pose = (x, y, self.pose[2], yaw)
                return self.pose, False
            go = [now[0] - self.pose_left[0], now[1] - self.pose_left[1], wrap_deg(now[2] - self.pose_left[2])]
            self.rate = [v - g / self.dt for v, g in zip(self.vel, go)]
            q = min(1.0, GLIDE_REL_MPS / max(1e-9, math.hypot(*self.rate[:2])))      # (it would carry far past)
            self.rate = [r * q for r in self.rate]
            self.tau = max(self.tau, min(GLIDE_MAX_S, max(2.0 * math.hypot(*self.rate[:2]) / GLIDE_ACC,
                                                          2.0 * abs(self.rate[2]) / GLIDE_YAW)))
            self.first = None
        k, h = math.exp(-self.dt / self.tau), self.dt
        for i in range(3):
            u = self.rate[i] + self.off[i] / self.tau
            self.off[i], self.rate[i] = k * (self.off[i] + u * h), k * (self.rate[i] - u * h / self.tau)
        x, y = target[0] + self.off[0], target[1] + self.off[1]
        dz = target[2] - self.pose[2]
        vz = height_step(dz, math.hypot(x - self.pose[0], y - self.pose[1]), step_dz, grade)
        if math.hypot(*self.off[:2]) <= GLIDE_DONE_M and abs(self.off[2]) <= GLIDE_DONE_DEG and abs(dz) <= vz:
            self.pose = tuple(target)
            return self.pose, True
        self.pose = (x, y, self.pose[2] + max(-vz, min(vz, dz)), target[3] + self.off[2])
        return self.pose, False
