"""Busy and scramble crossings: crowds that wait at the kerb, cross in waves on their signal and leave again.

The crowd of crowdpeds.py walks the kerbs and crosses one walker at a time, so even Shibuya's scramble crossing showed
a handful of people (16 walkers in the 2026-11-28 twin drive). Here every signalised junction near the participants
is a crossing site with a crowd of its own, sized from published counts or from CROWD's pedestrians per minute and
the places around it, and a scramble junction (pedsignals.py gives it the all-pedestrian phase) is crossed in every
direction at once, both diagonals included.

  where         a site's kerb ends are the junction ends of crowdpeds' kerbs within REACH_M of the junction;
                consecutive ends (around the centre) of different roads are one block corner. Legs: a scramble site
                joins every pair of corners (the closest pair of their kerb ends: side crossings and diagonals), a
                busy site crosses each approach road (its two kerb ends).
  the signal    a leg may be started while every vehicle stream that crosses it is red and stays red longer than
                the flashing and clearance (pedsignals.PedSignals.red_remaining reads the programme ahead), and at
                least lead_s after the cars stopped: walk (a car still driving across the leg, clearing the box, goes first:
                _gap). Flashing: nobody starts (Japan's rule for a flashing
                pedestrian green; a few late arrivals run for it), those on the road hurry. Clearance: everybody off.
                Timing: a junction with a declared programme (signalprogrammes.py: Shibuya's measured 37 s walk,
                10 s flashing, 4 s all red, 140 s cycle) runs that and its walkers read it (_declared_timing); an
                undeclared scramble falls back to walk 35 s + flashing 7 s (a green of "about 40-50 s", LIVE JAPAN),
                lead 2 s and clearance 3 s of all-red, a 120 s cycle (Wikipedia: "every 2 minutes").
  how many      crossers per cycle: a published count where data/busy_crossings.json has the crossing (Shibuya: 1,000
                to 2,000 per green, up to 3,000), else CROSSERS_PER_LEG x legs x CROWD's density factor of the place
                x the places around the junction against the map's other junctions (stations count 10, shops 2,
                crowdpeds.attraction's weights); the site keeps about that many walkers alive (one walker crosses
                about once a cycle), capped by site_max and the trial's max_walkers.
  waiting       walkers arrive along the pavements, take the free spot nearest their leg's kerb end (rows of
                SPACING_M along the kerb, ROWS deep: the crowd builds from the crossing outward) and face their leg.
  the wave      on walk each starts after a reaction time (lognormal, median by kind) plus ROW_DELAY_S per row
                behind the kerb and START_WAVE_S per metre along it: the front goes first, the start ripples back.
  crossing      along its leg in a band: most on the keep side of the leg's middle (keep_lane; Yamori 1998's bands,
                Moussaid 2009's side preference), drifting into it gently (LANE_DRIFT); the shared avoidance
                (walkerspace.avoid over both crowds) keeps personal space, anticipates and passes on the keep side;
                the pace falls with the density of strangers around (weidmann: Weidmann 1993); a painted diagonal
                (an OSM crossing way along it: mark_legs) is walked more than an unpainted one; groups walk side by
                side.
  stragglers    a walker on the road whose distance left will not fit in the red left speeds up to it, up to a run
                (2.6 m/s; older people 1.4 m/s).
  kinds         commuters, groups of friends (Moussaid 2010's sizes at moderate density), tourists (some stop
                mid-crossing to take a photo: CROWD's share of people who stopped mid-crossing at a marking in the
                country, crowd-jaywalking's crossing_movement table, given to the tourists), families with a child,
                older people (HCM: 0.9 against 1.2 m/s), people with a phone, cyclists walking their bike and delivery
                riders (a CARLA bicycle beside them, no physics), umbrellas in rain (no umbrella mesh: they keep more
                space and walk a little slower).
  on red        CROWD measures no red-light crossing. A walker that arrives on red starts across a side leg anyway
                with the place's CROWD share of crossings without a crosswalk or pedestrian light (Japan 0.45 %),
                after 4-12 s and only when no car is within the HCM critical gap.
  cars          wait at their red during the scramble phase and, when their green comes, yield to walkers still on
                the road (yielding.py; turning cars brake for them).

Everything up to CrossingCrowd is plain Python (tests/test_scramble.py runs the model kinematically). Logged per
trial: crossings.csv (one row per crossing) and crossing_phases.csv (one row per walk phase and site: queue at its
start, crossers, crossers in view, crossing times, stragglers, red-light crossers); tools/crossing_report.py sums them.

traffic.walkers.crossings: see DEFAULTS and config.py.
"""
import json
import math
import random
from pathlib import Path

from .walkerspace import THINGS, WALL_DEEP_M, WALL_M, people

DATA = Path(__file__).resolve().parent / "data"

DEFAULTS = {
    "enabled": True,          # busy and scramble crossings (needs the crowd: traffic.walkers behaviour auto)
    "scramble": True,         # scramble junctions from OSM (crossing:scramble=yes) and all-red programmes
    "busy": True,             # crowds at the other signalised junctions near the participants
    "busy_lights": "auto",    # one controller per junction where SUMO's per-signal lights give walkers no time
    "fetch": True,            # ask Overpass for a twin's crossings once (real/osm_crossings.json)
    "lead_s": 2.0, "walk_s": 35.0, "flash_s": 7.0, "clear_s": 3.0, "cycle_s": 120.0,
    "coordinate": True,       # the lights around a scramble junction in step with it (pedsignals.coordinate)
    "max_walkers": 420,       # all crossing crowds together (server cost: tools/crossing_report.py, README)
    "site_max": 360,          # one scramble site
    "busy_site_max": 24,      # one busy junction
    "busy_sites": 10,         # busy junctions with a crowd, nearest the participants and their routes first
    "reach_m": 150.0,         # busy junctions this close to a participant or its route
    "rows": 4,                # rows of waiting walkers behind the kerb
    "tourist_share": "auto",  # auto: 0.15 at a scramble crossing, 0.03 elsewhere
    "older_share": 0.10, "bike_share": 0.02, "delivery_share": 0.012,
    "seed": 5,
}
REACH_M = 40.0               # kerb ends this close to a junction's centre belong to it
CORNER_MAX_M = 35.0          # two kerb ends of one block corner are at most this far apart
STREET_M = 5.0               # a carriageway this wide between two kerb ends parts them into two corners
MAX_LEG_M = 70.0
PROGRESS = 0.55              # steering keeps at least this share of the walking speed towards the goal
AVOID_PROGRESS = 0.3         # ... among other walkers (walkerspace.avoid): a dense crowd still moves, but gives way
SPACING_M = 0.95             # between waiting walkers (about 1.1 per m2, a dense waiting crowd); CARLA's walkers
                             # collide with each other's skeletal meshes, and closer crowds cost the server dearly
                             # (Shibuya twin, -nullrhi, 420 walkers at 0.75 m: 750 ms per tick; README)
LAND_S = 15.0                # a friend still on the road when the leader has crossed goes on to that kerb for this long
LAND_IN_M = 0.5              # and this far onto the pavement
LAND_FAR_M = 3.5             # ... its kerb end lying on the road itself (an old town's crossing): up to this far past it
APART_M = 6.0                # a friend held this far from its waiting leader tries again after HELD_S
AISLE_ROW = 0.9              # rows nearer than this share of a row to the aisle behind the crowd hold no waiting spot
AISLE_SLOPE = 0.6            # the aisle moves over by at most this share of a row from one station to the next
RESPOT, RESPOT_M = 2, 5.0    # one kept from its waiting spot takes a free one this near, this many times a wait
AISLE_OUT_M = 1.5            # past the last waiting spot the aisle is back on the arm within about this
ARM_MIN_M = 3.0              # a kerb end whose pavement a wall shuts nearer than this is left out (make_site)
ARM_M = 18.0                 # waiting spots along this much kerb from each kerb end
ROW_DELAY_S = 0.45           # start-up delay per row behind the kerb
START_WAVE_S = 0.04          # and per metre along it
CROSSERS_PER_LEG = 6.0       # crossers per cycle and leg at the world's CROWD density and a typical junction
LEG_WIDTH = {"side": 5.0, "diagonal": 7.0, "busy": 4.0}
MARK_NEAR_M, MARK_DEG = 6.0, 25.0     # an OSM crossing way this near a leg's line and this parallel paints it
SNAP_END_M = 22.0            # a painted way this parallel whose ends lie this near the leg's two kerb ends is its band
SNAP_LENGTH = (0.6, 1.6)     # ... and whose length is within these shares of the leg's
DIAGONAL_W = 0.8             # walkers pick a diagonal this often against a side crossing
UNMARKED_DIAGONAL_W = 0.45   # ... an unpainted diagonal where the other is painted
WRONG_SIDE_SHARE = 0.12      # walkers who start on the other half of the leg (not the keep side)
WEIDMANN_RHO_MAX, WEIDMANN_GAMMA = 5.4, 1.913      # Weidmann (1993): jam density (1/m2), the curve's shape
DENSITY_R_M = 1.5            # local density: walkers within this radius (a disc of 7.1 m2)
ARRIVE_NEAR_M = 3.0          # a crosser this close to its leg's end, no closer for TOSLOT_STALL_S, has arrived
TAKEN_M, TAKEN_NEAR_M = 0.55, 1.3   # a waiting spot with someone else within TAKEN_M is taken: who is within
                             # TAKEN_NEAR_M of it waits there instead of pressing into them (_taken)
BAND_SLACK_M = 0.5           # a crosser this far beyond its band's edge heads straight back onto it (_cross)
HELD_S = 3.0                 # ... and a walker on its way out of a corner (or in) held up by its crowd waits this long
APPROACH_JOIN_M = 12.0       # an approaching walker this near its kerb end, kept back by the crowd, joins it there
TOSLOT_STALL_S = 4.0         # a walker no closer to its waiting spot for this long waits where it is
OFF_STALL_S = 2.0            # ... and one on the road no closer to the pavement for this long waits a while
PACE_N = 8                   # with this many crossers on the road, a walker judges whether it can make it ...
PACE_MIN = 0.4               # ... at their median share of their own pace (at least this)
LANE_AIM_M = 3.0             # a crosser aims this far ahead along its lane line ...
LANE_DRIFT = 5.0             # ... plus this much per metre off it (at most ~11 deg off the lane line)
APPROACH_M = (15.0, 70.0)    # walkers come from this far along a pavement (at most its kerb's length)
LEAVE_M = (25.0, 70.0)       # and those who leave walk this far away after crossing
LEAVE_SHARE = 0.35           # of the walkers arriving at a corner, these leave the junction; the others go on across
                             # another leg of that corner at the next walk (a walker vanishes and reappears only out
                             # of everyone's sight: with a camera at the crossing nobody would come back otherwise)
VIEW_M, VIEW_DEG = 90.0, 50.0
TURN_DEG, TURN_SPEED = 25.0, 0.08        # a standing walker more than this off its facing creeps round
TURN_MAX_S = 2.0             # ... for at most this long (a walker that does not come round stops pushing on)
UPRIGHT_DEG = 8.0            # a walker tipped further than this (pitch or roll) is stood up again (crowdpeds.upright)
APPROACH_KERB_M = 2.0        # a walker this close to the kerb end it walks to (to cross from it) passes the road wall
SIDE_STREET_M = 10.0         # a stretch of a walker's planned way that crosses at most this much carriageway ...
SIDE_NEAR_M = 20.0           # ... within this of one of its site's kerb ends crosses a side street: it passes the wall
SIDE_MIN_M = 2.0             # ... when it crosses at least this much (from pavement to pavement), or runs over the road
                             # by points on it (_paved), not where a straight stretch clips the carriageway's edge
PAVE_FROM_M = 4.0            # a walk at a corner longer than this, along the carriageway's edge, goes by points every
PAVE_SHIFT_M = 1.5           # metre, each moved off it when that takes at most this (CrossingModel._paved)
ROAD_EDGE_M = 0.4            # ... or at least this far off CARLA's carriageway where a building stands closer
ARM_LANE_M = 1.0             # pavement paths keep this far off the lanes SUMO drives (fix_arm; a truck checks its half
                             # width + 0.9 m: yielding.CORRIDOR_M)
SPOT_ROAD_M = 1.2            # waiting spots keep this far off every lane and junction area (CARLA's kill distance
                             # from a passing car's side is about 0.85 m from a walker's centre)
SLOT_PROP_M = 0.45          # waiting spots keep this far (centre) off a pole, sign, bollard or bench (geo.prop_near):
                             # a walker's body is about 0.3 m round, and one queued against a pole never got away
SLOT_FALL_M = 0.2            # ... and off a step down this high (a kerb is 0.15 m at most) ...
SLOT_DROP_M = 0.5            # ... and this far off the edge of a fall in the ground (geo.drop_near)
SLOT_GAP = 0.85              # waiting spots of different kerb ends (a corner's two arms) keep this far apart
LANDING_M = 2.5              # waiting spots this near the end of a band that crossers are still walking towards are
                             # not handed out: new waiters packed in front of the zebra kept the last crossers of
                             # the diagonal on the road 4-11 s into the cars' green, in front of the taxi (crowd78
                             # twin_shibuya 2026-12-15: 32 walkers within 3 m of the north-east corner's band end)
STEP_ASIDE = 0.8             # m/s: a walker in front of a standing vehicle steps out of its path this fast
FRONT_CLEAR_M = 0.7          # ... and crosses in front of it only this far ahead of its bumper (steer_many)
BLOCKED_MPS = 0.35           # m/s: a walker told to walk but moving slower than this is blocked (keepout)
BLOCKED_S = 2.0              # s: ... for this long
STEP_OUT_TRY_S = 3.0         # s: a walker not getting out of a keepout one way tries the other (step_out_of_the_way)
STEP_AHEAD_M = 1.0           # a step aside must leave this far clear of every vehicle
TOWARDS_M = 1.5              # ... and not head towards a vehicle's disc closer than its radius + this
TOWARDS_COS = 0.3            # (cosine of the angle between the step and the way to the disc)
STANDING = 0.3               # m/s: a vehicle slower than this stands (its front disc: walkers step aside there)
MOVING_MPS = 0.5             # a vehicle this fast still drives: a walk's first walkers wait for it (_gap)
CAR_CLEAR_M = 0.8            # nobody appears (teleport, re-plan) closer than this to a vehicle's box
CAR_KEEP_M = 0.9             # a walker keeps this far off a vehicle's side: CARLA 1.0 kills a walker (it falls and
                             # stays down) when a vehicle moving 0.5 m/s or more comes within its capsule + 50 cm
                             # (WalkerBase.cpp CheckVehicleImpact; 7 walkers beside creeping cars, 2026-11-29)
FIX_KEEP_M = 0.3             # ... and this far off a pole, sign or bollard (fixture_discs): they go round it, close
PROP_POINT_M = 0.3          # a point of a way this close to a piece of the scenery cannot be reached: left out
PROP_WAY_M = 3.0             # the scenery's pieces this close to a crossing crowd's ways are known to it (props_along)
FIX_BODY_M = 0.25            # ... from the walker's centre: a body more (spots beside a leader: _off_fixtures)
# Level of detail: a walking walker costs the server ~0.11 ms a tick (CARLA 1.0 character movement: 400 walking 45 ms,
# lin5080 -nullrhi, 2026-12-03), one with physics off moved by a transform at each crowd step (every 4th tick) ~0.03
# ms. Walkers nobody sees and farther than LOD_M from every viewer for LOD_HOLD_S are moved that way (they slide, not
# animate: unseen); in sight or nearer they walk again at once. 1/4 walking and 3/4 moved: 24 instead of 45 ms.
GROUND_JUMP_M = 3.0          # a spawn's lane height this far from the sites' own: another road's (over or under it)
LOD_M = 60.0
LOD_HOLD_S = 1.0
FLOOR_UP_M, FLOOR_DOWN_M = 2.0, 3.0  # leaving the LOD a walker is stood on the ground found this far above and below it
FLOOR_TOL_M = 0.1            # ... when it is more than this off it
LOD_FLOOR_S = 0.5            # a walker moved in the LOD finds the surface under it this often (unseen, so a height
                             # change does not show; leaving the LOD it is then on it already)
WAKE_CLEAR_M = 0.7           # a walker leaving the LOD gets physics only this clear of every other walker (centres)
                             # and clear of vehicles' boxes: moved without physics it had drifted into its queue, and
                             # physics switched on inside a neighbour threw it up and out at 15-23 km/h (twin_shibuya
                             # 2026-12-13: 10502 launched by itself, knocked 10495 into a standing car); until then it
                             # stays moved without physics where it is shown ...
WAKE_WAIT_S = 2.0            # ... for at most this long, then slid to the nearest clear spot within WAKE_NUDGE_M
WAKE_NUDGE_M = 0.35          # (none there: it waits on, still without physics) ...
WAKE_MIN_M = 0.5             # after WAKE_WAIT_S it needs only this (bodies this far apart do not interpenetrate): in a
                             # dense crowd 0.7 m never came, and walkers with physics walked into the one waiting
                             # without it (crowd78 twin_shibuya 2026-12-15: 10966 into 11243, 0.38 m apart, 5.6 s)
WAKE_SLIDE_MPS = 0.8         # ... at this pace: put there in one tick, 30 walkers queued at the corners jumped 0.35 m
                             # in view as the clip began (crowd78 twin_shibuya_scramble, 2026-12-15)
REPLACE_CLEAR_M = 3.0        # a killed walker starts again no nearer than this to a vehicle's box
KILL_MPS = 0.5               # CARLA 1.0 kills a walker (WalkerBase.CheckVehicleImpact: it stops for good and its controls
KILL_REACH_M = 0.95          # are still answered Success) when a vehicle moving this fast passes its body this near its
                             # centre: capsule ~0.35 m + VehicleSensorMargin 0.5 m, + 0.1 for our box against the mesh.
                             # Undetected, a walker killed by a car turning past the kerb at 65 s stood in its queue
                             # spot through the whole walk (twin_shibuya 2026-12-17, walker 10950, five runs)
BACK_M = 1.2                 # a standing walker (queueing, waiting at a corner) a moving vehicle's box will pass this
BACK_AHEAD_S = (0.0, 0.5, 1.0)   # near (now or this far ahead on its heading) steps away from it (step_back): the
BACK_MPS = 1.0               # turning car that killed walker 10950 passed its queue spot 0.9 m off at 65 s
BACK_ROOM_M, BACK_SIDE_M = 0.8, 0.5   # ... if nobody stands that close behind it on its way back (_room_behind)
DEAD_STILL_S = 1.0           # a suspect in view (kill_suspects) is dead once it stays this long without moving while told
DEAD_STILL_MPS = 0.02        # to walk with physics on (CARLA's velocity under this); moving faster than DEAD_MOVE_MPS it
DEAD_MOVE_MPS = 0.1          # was not killed
PIN_S, PIN_M = 4.0, 0.05     # a walker told to walk (PIN_MPS or faster) that moves less than PIN_M in PIN_S is wedged
PIN_MPS = 0.5                # in the map (crossers never give way: _give_way): physics off, it slides PIN_BACK_M back
PIN_BACK_M = 0.6             # the way it came at WAKE_SLIDE_MPS and gets physics back there (_wake_spot). twin_shibuya
                             # crowd78 2026-12-15: 10964 pushed at 3-9 km/h against something at the west crosswalk's
                             # end for 38 s in view, within 1 cm, while the crowd walked past it
LIP_S, LIP_SHARE = 0.6, 0.5      # one that gets under this share of its way in this time, nobody LIP_ROOM_M ahead, is
LIP_ROOM_M = 0.8             # looked at for a kerb face standing past its pavement (geo.lip_between): it steps over
LIP_LOOKS = 2                # one held this many looks in a row with nothing to see in its way: as at a lip
LIP_KERB_M = 0.3             # (the two grounds no farther apart than this)
LIP_STEP_M = 0.6             # it, this far on, as it would slide back. Shibuya's north-west corner, 2026-12-24
TURN_DPS = 180.0             # a walker moved without physics turns at most this fast (deg/s) and keeps its heading
TURN_MIN_M = 0.01            # ... when it moves less than this in a tick

STALL_S, STALL_NEAR_M = 3.0, 4.0     # a path point no closer for this long within this distance counts as reached
# a walker told to walk (HELD_MPS or faster) that CARLA holds where it is (no farther than HELD_MOVE_M for HELD_BLOCK_S:
# a body, a post, a facade the crowd does not know) tries other ways, DETOUR_DEG off its own, DETOUR_S each, as the
# kerb crowd does (crowdpeds.CrowdSim._feel); after all of them it gives way (_give_way). 2026-12-13 twin_shibuya:
# a walker walked 23 s into something at a corner, and at the scramble's corners walkers walked on the spot 6-13 s
HELD_MPS, HELD_MOVE_M, HELD_BLOCK_S = 0.3, 0.3, 1.2
HELD_SLIDE_M = 0.6           # sideways it must get this far to count as getting on
DETOUR_S = 1.2
# held with someone standing PAUSE_NEAR_M or less in its way: it stands behind them while they stand, PAUSE_S at most,
# before it tries a way round, every other time; not on the crossing, where the others would walk into it (twin_shibuya 2026-12-25: at the front of the waiting crowd as the walk began, one walked on the
# spot for 5.4 s between three standing walkers, turning to and fro)
PAUSE_S, PAUSE_NEAR_M, PAUSE_COS = 2.0, 0.9, 0.5
LOOK_S, LOOKS = 0.6, 20      # a way round found by looking (geo.free_turn) goes on this long after each new look
DETOUR_DEG = (70.0, -70.0, 110.0, -110.0, 160.0)     # to the right first (to the left in a keep-left country)
START_GAP_M = 0.9            # a walker starts (or reappears) at least this far from every other walker
REJOIN_M = 12.0              # a group member this far from its leader's side (left behind: the leader was moved
                             # while it walked without physics) rejoins it at once where nobody sees either spot
REJOIN_CLEAR_M = 0.7         # ... put down this far from every other walker: its spot, else round it
REJOIN_GROUP_M = 0.5          # ... and this far from its own group
REJOIN_RINGS_M = (0.7, 1.2)
DEAD_RETIP_S = 3.0           # a walker that tips over again this soon after being stood up, twice, is dead: replaced
BIKE_SIDE_M, WALKER_HALF_M = 0.55, 0.92   # a pushed bicycle's offset to the walker's right; walker origin height   # "in view": within this distance and half-angle of a viewer's heading

# kinds: share is of walking units (groups and families are one unit); speed x the place's median; reaction time
# median (s) at the start of the walk; run: top speed when the light runs out
KINDS = {
    "commuter": {"speed": 1.08, "react": 0.7, "run": 2.6},
    "group": {"speed": 1.0, "react": 1.0, "run": 2.2},
    "tourist": {"speed": 0.92, "react": 1.2, "run": 2.2},
    "family": {"speed": 0.85, "react": 1.3, "run": 1.6},
    "older": {"speed": 0.75, "react": 1.4, "run": 1.4},     # HCM: 0.9 m/s for older pedestrians against 1.2 m/s
    "phone": {"speed": 0.847, "react": 1.8, "run": 2.2},    # Thompson et al. 2013 (livingcity RATES phone_speed)
    "bike": {"speed": 0.95, "react": 1.0, "run": 2.0},
    "delivery": {"speed": 1.12, "react": 0.6, "run": 2.4},
}


def settings(tc):
    """traffic.walkers.crossings over DEFAULTS."""
    wc = ((tc or {}).get("traffic") or {}).get("walkers") or {}
    sc = {**DEFAULTS, **(wc.get("crossings") or {})}
    sc["enabled"] = sc["enabled"] not in (False, "off", "false", None)
    sc["coordinate"] = sc["coordinate"] not in (False, "off", "false", None)
    for k in ("lead_s", "walk_s", "flash_s", "clear_s", "cycle_s", "reach_m"):
        sc[k] = float(sc[k])
    return sc


def _log(msg):
    print(f"[crossings] {msg}", flush=True)


# --- data -----------------------------------------------------------------------------------------------------------

def movement(iso3):
    """CROWD's crossing movement at a marking for the country (crowd-jaywalking): {stopped_pct, with_others_pct,
    from}; the 16 countries' mean elsewhere."""
    d = json.loads((DATA / "crowd_crossing_movement.json").read_text(encoding="utf-8"))
    c = d["countries"].get(iso3 or "")
    if c:
        return {"stopped_pct": c["stopped_pct"], "with_others_pct": c["with_others_pct"], "from": c["name"]}
    return {"stopped_pct": d["world"]["stopped_pct"], "with_others_pct": d["world"]["with_others_pct"],
            "from": "16 countries"}


def published(lat, lon):
    """The published counts of a famous crossing within its r m of (lat, lon), or None."""
    d = json.loads((DATA / "busy_crossings.json").read_text(encoding="utf-8"))
    for c in d["crossings"]:
        x = math.radians(lon - c["lon"]) * math.cos(math.radians(lat)) * 6371000.0
        y = math.radians(lat - c["lat"]) * 6371000.0
        if math.hypot(x, y) <= c["r"]:
            return c
    return None


# --- geometry -------------------------------------------------------------------------------------------------------

class KerbEnd:
    """The junction end of one side of a road's kerb (CARLA x, y): p the point, arm the kerb going away from the
    junction ([(x, y)], from p), back the unit vector away from the road (into the pavement)."""
    __slots__ = ("seg", "side", "p", "arm", "back", "corner", "k", "across", "aisle")

    def __init__(self, seg, side, p, arm, back):
        self.seg, self.side, self.p, self.arm, self.back = seg, side, p, arm, back
        self.corner, self.k = None, None
        self.aisle = None            # the way along the arm behind the waiting rows (Site.build_slots); None: the arm
        self.across = []             # the kerb ends facing it over a street that has no kerbs of its own (corners_of)


class Leg:
    __slots__ = ("a", "b", "kind", "width", "length", "k", "marked", "line")

    def __init__(self, a, b, kind, width):
        self.a, self.b, self.kind, self.width = a, b, kind, width
        self.length = math.hypot(b.p[0] - a.p[0], b.p[1] - a.p[1])
        self.k = None
        self.marked = None           # painted (OSM crossing way along it), False: not, None: unknown (mark_legs)
        self.line = None             # (start at a's corner, end at b's corner) of its painted band (the OSM way's
                                     # ends, mark_legs), else None: from a's kerb end to b's

    def ends(self):
        """The walked line: the painted band's (line) or the kerb ends'."""
        return self.line if self.line is not None else (self.a.p, self.b.p)


def mark_legs(legs, ways, near_m=MARK_NEAR_M, max_deg=MARK_DEG, snap_m=SNAP_END_M):
    """Marks each leg painted when an OSM crossing way (ways [([(x, y)], painted)], CARLA x, y) runs along it: its
    middle within near_m of the leg's line and its direction within max_deg; unpainted when only unpainted ways do,
    else unknown (None). A painted way within max_deg, of about the leg's length (SNAP_LENGTH), whose ends lie within
    snap_m of the leg's two kerb ends is the leg's band (each way one leg's, the nearest pairs first): its walkers
    walk from the way's end at one corner to its end at the other (Leg.line). The line between the closest kerb ends
    of two corners is not where the zebra is: Shibuya's crowd crossed 2-5 m beside its side bands and 16 m beside its
    painted diagonal (2026-12-12). Returns how many legs got a painted way."""
    cands = []
    for li, lg in enumerate(legs):
        lg.line = None
        lg.length = math.hypot(lg.b.p[0] - lg.a.p[0], lg.b.p[1] - lg.a.p[1])
        ax, ay = lg.a.p
        bx, by = lg.b.p
        L = lg.length or 1.0
        ux, uy = (bx - ax) / L, (by - ay) / L
        best = None
        for wi, (pts, painted) in enumerate(ways):
            (x0, y0), (x1, y1) = pts[0], pts[-1]
            wl = math.hypot(x1 - x0, y1 - y0)
            if wl < 2.0:
                continue
            ang = math.degrees(math.acos(min(1.0, abs((x1 - x0) * ux + (y1 - y0) * uy) / wl)))
            if ang > max_deg:
                continue
            mx, my = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            s_ = (mx - ax) * ux + (my - ay) * uy
            off = abs(-(mx - ax) * uy + (my - ay) * ux)
            if off <= near_m and -near_m <= s_ <= L + near_m:
                best = True if painted else (best or False)
            if painted and SNAP_LENGTH[0] <= wl / L <= SNAP_LENGTH[1]:
                da = (math.hypot(x0 - ax, y0 - ay), math.hypot(x1 - bx, y1 - by))
                db = (math.hypot(x1 - ax, y1 - ay), math.hypot(x0 - bx, y0 - by))
                line, d = (((x0, y0), (x1, y1)), da) if sum(da) <= sum(db) else (((x1, y1), (x0, y0)), db)
                if max(d) <= snap_m:
                    cands.append((sum(d), li, wi, line))
        lg.marked = best
    used_l, used_w = set(), set()
    for _d, li, wi, line in sorted(cands):
        if li in used_l or wi in used_w:
            continue
        used_l.add(li)
        used_w.add(wi)
        lg = legs[li]
        lg.line, lg.marked = line, True
        lg.length = math.hypot(line[1][0] - line[0][0], line[1][1] - line[0][1])
    return sum(bool(lg.marked) for lg in legs)


def leg_weight(lg, legs):
    """How often walkers pick a leg against a side crossing (1): a diagonal DIAGONAL_W, an unpainted diagonal of a
    junction whose other diagonal is painted UNMARKED_DIAGONAL_W (Shibuya: one painted diagonal, OSM and JAF; people
    still cross the other way on the all-pedestrian phase, fewer)."""
    if lg.kind != "diagonal":
        return 1.0
    if lg.marked is False or (lg.marked is None and any(o.kind == "diagonal" and o.marked for o in legs)):
        return UNMARKED_DIAGONAL_W
    return DIAGONAL_W


def band_widths(legs, pub):
    """A famous crossing's measured zebra widths (busy_crossings.json "band_m", e.g. Shibuya's from the GSI aerial
    photo) on its painted legs: side crossings, and a diagonal that is painted (OSM, mark_legs) or of a junction where
    no diagonal is known to be unpainted; the crowd spreads over that width (keep_lane). An unpainted diagonal keeps
    LEG_WIDTH. Returns how many legs changed."""
    band = (pub or {}).get("band_m") or {}
    n = 0
    for lg in legs:
        w = band.get(lg.kind)
        if w is None or (lg.kind == "diagonal" and leg_weight(lg, legs) == UNMARKED_DIAGONAL_W):
            continue
        lg.width = float(w)
        n += 1
    return n


def keep_lane(half, keep_left, rng, wrong=WRONG_SIDE_SHARE):
    """A walker's lateral place in a leg (m, + to the left of its walking direction): on the keep side of the leg's
    middle (left in left-hand countries) for all but `wrong` of them, so walkers coming the other way are mostly in
    the other half and lanes form at once (bands on wide crosswalks: Yamori 1998; side preference: Moussaid et al.
    2009), scattered over that half."""
    side = 1.0 if keep_left else -1.0
    if rng.random() < wrong:
        side = -side
    off = abs(rng.gauss(0.5 * half, 0.28 * half))
    return side * max(0.05 * half, min(0.95 * half, off))


def weidmann(density, rho_max=WEIDMANN_RHO_MAX, gamma=WEIDMANN_GAMMA):
    """The share of the free walking speed at a local density (persons per m2): Weidmann (1993)'s fundamental
    diagram v / v0 = 1 - exp(-gamma (1/rho - 1/rho_max)), 1 when nearly empty, 0 at rho_max."""
    if density <= 0.05:
        return 1.0
    if density >= rho_max:
        return 0.0
    return max(0.0, 1.0 - math.exp(-gamma * (1.0 / density - 1.0 / rho_max)))


class Site:
    """A crossing site: kind "scramble" or "busy", centre (CARLA x, y), kerb ends, corners (lists of ends), legs,
    waiting spots, the lights (tls ids) of a scramble site and its walkers' target count."""

    def __init__(self, kind, centre, ends, corners, legs, name=""):
        self.kind, self.centre, self.ends, self.corners, self.legs, self.name = kind, centre, ends, corners, legs, name
        for k, e in enumerate(ends):
            e.k = k
        for k, lg in enumerate(legs):
            lg.k = k
        self.tls, self.ctl, self.target, self.per_cycle, self.per_cycle_from = [], [], 0, 0.0, ""
        self.timing = None         # a declared programme's walk, flashing and clearance (signalprogrammes.ped_timing)
        self.slots = []            # [(x, y, end k, row, along)]
        self.order = {}            # end k -> slot indices of its corner, best first for a walker crossing from it
        self.legs_from = {}        # corner -> legs starting there (both directions: (leg, from_a))
        self.shut = 0              # kerb ends left out: a wall along the kerb (make_site)
        self.arm_fix = None        # (x, y) -> where a pavement point really lies, off the carriageway (make_site)

    def order_slots(self):
        """Each kerb end's waiting spots of its corner, best first: nearest it, kerb-side rows first; for a leg on
        its painted band (Leg.line), keyed (end, leg), nearest the band's end there: its walkers wait in front of
        the zebra."""
        by_corner = {}
        for i, sl in enumerate(self.slots):
            by_corner.setdefault(self.ends[sl[2]].corner, []).append(i)

        def near(idx, x, y):
            return sorted(idx, key=lambda i: math.hypot(self.slots[i][0] - x, self.slots[i][1] - y) +
                          0.6 * self.slots[i][3])
        self.order = {}
        for e in self.ends:
            self.order[e.k] = near(by_corner.get(e.corner, []), *e.p)
        for lg in self.legs:
            if lg.line is not None:
                for e, (x, y) in ((lg.a, lg.line[0]), (lg.b, lg.line[1])):
                    self.order[(e.k, lg.k)] = near(by_corner.get(e.corner, []), x, y)

    def build_slots(self, rows, spacing=SPACING_M, arm_m=ARM_M, ok=None, walled=None):
        """Waiting spots along each kerb end's arm, rows deep behind the kerb, kerb-side rows first: only where
        ok(x, y) (CARLA x, y: on the pavement, not on a lane nor in or against a building: the rows behind the kerb
        ran into the facades of Shibuya's narrow pavements, 2026-11-29), and at least SLOT_GAP from the spots of
        the other ends (a corner's two arms meet at the corner), and none behind a wall (walled(a, b)) seen from
        the kerb.
        The row nearest the houses stays free: the aisle of those who come and go (KerbEnd.aisle, way_along). They
        walked along the kerb, through the front row: at Shibuya's corners walkers leaving stood 20-40 % of their
        time in the waiting crowd, one of them the whole red against another (2026-12-24)."""
        self.slots = []
        cand = []
        known = {}

        def free(x, y):
            k = (round(x, 3), round(y, 3))
            if k not in known:
                known[k] = ok is None or bool(ok(x, y))
            return known[k]
        for e in self.ends:
            pts = along_polyline(e.arm, spacing, arm_m)
            behind = []                      # each station's last free row of its first run of them, or None: one row
            for s, (x, y, hx, hy) in enumerate(pts):
                bx, by = e.back
                deep = rows
                while walled is not None and deep > 1 and \
                        walled((x, y), (x + bx * (deep - 1) * spacing, y + by * (deep - 1) * spacing)):
                    deep -= 1
                if walled is None or deep == rows and not walled((x, y), (x + bx * rows * spacing,
                                                                          y + by * rows * spacing)):
                    deep += 1                # (a row more than wait: the aisle behind them on a wide pavement)
                run = [r for r in range(deep) if free(x + bx * r * spacing, y + by * r * spacing)]
                run = [r for k, r in enumerate(run) if r - run[0] == k]
                behind.append(run[-1] if len(run) >= 2 else None)
            goes_on = polyline_length(e.arm) > spacing * (len(pts) - 1) + 2 * AISLE_OUT_M
            aisle = aisle_rows(behind, goes_on)
            if aisle is not None and walled is not None:       # and never through a fence or a facade across it
                at = [(x + bx * a * spacing, y + by * a * spacing) for (x, y, _h, _k), a in zip(pts, aisle)]
                shut = {j for i in range(len(at) - 1) if (aisle[i] or aisle[i + 1]) and walled(at[i], at[i + 1])
                        for j in (i, i + 1)}
                if shut:
                    aisle = aisle_rows([0 if i in shut else b for i, b in enumerate(behind)], goes_on, shut)
            for s, (x, y, hx, hy) in enumerate(pts):
                for r in range(rows):
                    if aisle is None or r < aisle[s] - AISLE_ROW:
                        cand.append((x + bx * r * spacing, y + by * r * spacing, e.k, r, s * spacing))
            e.aisle = None
            if aisle is not None:
                done = spacing * (len(pts) - 1)
                e.aisle = [(x + bx * a * spacing, y + by * a * spacing) for (x, y, _h, _k), a in zip(pts, aisle)]
                e.aisle += [q for q, d in zip(e.arm, lengths(e.arm)) if d > done + AISLE_OUT_M]
        cand.sort(key=lambda c: (c[3], c[4]))           # the kerb row first, then outward along the arm
        cell = {}
        for c in cand:
            if not free(c[0], c[1]):
                continue
            gx, gy = int(c[0] // 2.0), int(c[1] // 2.0)
            if any(o[2] != c[2] and (o[0] - c[0]) ** 2 + (o[1] - c[1]) ** 2 < SLOT_GAP ** 2
                   for dx in (-1, 0, 1) for dy in (-1, 0, 1) for o in cell.get((gx + dx, gy + dy), ())):
                continue
            cell.setdefault((gx, gy), []).append(c)
            self.slots.append(c)
        self.order_slots()
        self.legs_from = {}
        for lg in self.legs:
            self.legs_from.setdefault(lg.a.corner, []).append((lg, True))
            self.legs_from.setdefault(lg.b.corner, []).append((lg, False))


def aisle_rows(behind, goes_on=False, shut=()):
    """The aisle's row at each station of an arm (a fraction between two): the middle one of the last free rows of
    the stations round it (behind: None where a pole or a gate leaves one row or none), eased. None: the pavement is
    too narrow for people waiting and a way behind them along most of it. It moves over by at most AISLE_SLOPE of a
    row per station, and comes back to the kerb row at the end where the pavement goes on (goes_on) and at the
    stations of shut: a step of 3 m sideways there was where those coming and those leaving stood against each other
    (Shibuya, 2026-12-24)."""
    known = [b for b in behind if b is not None]
    if len(known) < 2 or 2 * len(known) < len(behind):
        return None
    out = []
    for i in range(len(behind)):
        r = 2
        near = []
        while not near:
            near = sorted(b for b in behind[max(0, i - r):i + r + 1] if b is not None)
            r += 1
        out.append(float(near[(len(near) - 1) // 2]))
    out = [sum(out[max(0, i - 1):i + 2]) / len(out[max(0, i - 1):i + 2]) for i in range(len(out))]
    for i in shut:
        out[i] = 0.0
    if goes_on:
        out[-1] = 0.0
    for i in range(1, len(out)):
        out[i] = min(out[i], out[i - 1] + AISLE_SLOPE)
    for i in range(len(out) - 2, -1, -1):
        out[i] = min(out[i], out[i + 1] + AISLE_SLOPE)
    return out


def lengths(pts):
    """The distance along the polyline at each of its points."""
    out = [0.0]
    for a, b in zip(pts, pts[1:]):
        out.append(out[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    return out[:len(pts)]


def way_along(e, dist):
    """The way along kerb end e's pavement up to dist m, behind those who wait there (KerbEnd.aisle, else the arm)."""
    pts = e.aisle or e.arm
    return path_upto(pts, min(polyline_length(pts), dist))


def along_polyline(pts, step, max_m):
    """[(x, y, hx, hy)] every `step` m along pts up to max_m (h: the unit heading there)."""
    out, s, carry = [], 0.0, 0.0
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        seg = math.hypot(bx - ax, by - ay)
        if seg < 1e-6:
            continue
        hx, hy = (bx - ax) / seg, (by - ay) / seg
        d = carry
        while d <= seg and s + d <= max_m + 1e-9:
            out.append((ax + hx * d, ay + hy * d, hx, hy))
            d += step
        s += seg
        carry = d - seg
        if s >= max_m:
            break
    return out


def point_along(pts, dist):
    """The point dist m along the polyline (its end beyond)."""
    left = dist
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        seg = math.hypot(bx - ax, by - ay)
        if left <= seg and seg > 0:
            return ax + (bx - ax) * left / seg, ay + (by - ay) * left / seg
        left -= seg
    return pts[-1]


def path_upto(pts, dist):
    """The polyline from its start to dist m along it."""
    out, left = [pts[0]], dist
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if left <= seg:
            out.append(point_along([a, b], left))
            return out
        out.append(b)
        left -= seg
    return out


def kerb_ends(segments, centre, reach=REACH_M, carla=True):
    """KerbEnds of crowdpeds Segments (geo.net x, y; carla: CARLA = (x, -y)) at their junction end nearest the centre
    (CARLA x, y), when within reach of it."""
    cx, cy = centre
    out = []
    for si, s in enumerate(segments):
        best = None
        for end, idx in ((0, 0), (1, s.n - 1)):
            if not s.junction[end]:
                continue
            mx, my = s.mid(idx)
            if carla:
                my = -my
            d = math.hypot(mx - cx, my - cy)
            if d <= reach and (best is None or d < best[0]):
                best = (d, idx)
        if best is None:
            continue
        idx = best[1]
        sides = [[(x, -y) if carla else (x, y) for x, y in side] for side in s.sides]
        for side in (0, 1):
            if not getattr(s, "walkable", (True, True))[side]:     # no pavement there (crowdpeds.clean_kerbs)
                continue
            pts = sides[side] if idx == 0 else sides[side][::-1]
            ox, oy = (sides[1 - side][0] if idx == 0 else sides[1 - side][-1])
            px, py = pts[0]
            bx, by = px - ox, py - oy
            n = math.hypot(bx, by) or 1.0
            out.append(KerbEnd(si, side, (px, py), pts, (bx / n, by / n)))
    return out


def fix_arm(arm, fix, step=1.0):
    """The pavement polyline arm (from its kerb end) resampled every step m with each point but the kerb end moved
    by fix (off the lanes SUMO drives: at Shibuya an OSM pavement ran 1.2 m off the middle of a turning lane, and the
    walkers leaving that corner walked to and fro in front of a truck for 25 s, 2026-12-03)."""
    if not arm:
        return arm
    pts = [tuple(arm[0][:2])]
    for (ax, ay), (bx, by) in zip([tuple(p[:2]) for p in arm], [tuple(p[:2]) for p in arm[1:]]):
        L = math.hypot(bx - ax, by - ay)
        n = max(1, int(math.ceil(L / step)))
        pts += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(1, n + 1)]
    return [pts[0]] + [fix(x, y) for x, y in pts[1:]]


def cut_arm(arm, walled, piece=4):
    """The pavement polyline arm (points about a metre apart: fix_arm) up to the first wall across it (walled(a, b):
    whether a walker cannot get from CARLA a to b), looked for over `piece` points at a time."""
    if walled is None or len(arm) < 2:
        return arm
    for i in range(0, len(arm) - 1, piece):
        j = min(len(arm) - 1, i + piece)
        if walled(arm[i], arm[j]):
            k = next((k for k in range(i, j) if walled(arm[k], arm[k + 1])), None)
            if k is not None:                       # (else the bend between them is open)
                return arm[:k + 1]
    return arm


def street_between(a, b, fix, wide=STREET_M, step=0.5):
    """Whether a street of at least `wide` m lies between CARLA a and b (two kerb ends): the straight line walked in
    steps, each point moved onto the pavement by fix (Site.arm_fix), jumps from one kerb to the other. A line that
    only cuts a kerb's bend moves along it instead."""
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(1, int(math.ceil(L / step)))
    last = None
    for k in range(n + 1):
        q = fix(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n)
        if last is not None and math.hypot(q[0] - last[0], q[1] - last[1]) >= wide + step:
            return True
        last = q
    return False


def corners_of(ends, centre, fix=None):
    """Groups the kerb ends into block corners: consecutive ends around the centre that belong to different roads
    and are within CORNER_MAX_M, with no street between them (street_between, by fix); sets each end's corner index;
    returns [[ends]]. Shibuya's south street has no kerbs of its own in the OSM net, so the corners on its two sides,
    22 m apart, counted as one: people walked over it during the cars' green to leave or to queue on its other side,
    the crowd stood packed at its edge and a bus waited for them in the box through the whole walk (2026-12-24
    twin_shibuya_scramble)."""
    if not ends:
        return []
    cx, cy = centre
    order = sorted(ends, key=lambda e: math.atan2(e.p[1] - cy, e.p[0] - cx))
    parent = {id(e): id(e) for e in ends}

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    m = len(order)
    for k in range(m if m > 2 else m - 1):
        a, b = order[k], order[(k + 1) % m]
        if a.seg != b.seg and math.hypot(a.p[0] - b.p[0], a.p[1] - b.p[1]) <= CORNER_MAX_M:
            if fix is not None and street_between(a.p, b.p, fix):
                a.across.append(b)
                b.across.append(a)
                continue
            parent[find(id(a))] = find(id(b))
    groups = {}
    for e in order:
        groups.setdefault(find(id(e)), []).append(e)
    out = list(groups.values())
    for k, g in enumerate(out):
        for e in g:
            e.corner = k
    return out


def legs_of(ends, corners, kind):
    """A scramble site's legs: every pair of corners by their closest pair of kerb ends (a side crossing when both
    ends are the two kerbs of one road, or face each other over a street without kerbs of its own:
    KerbEnd.across, corners_of; else a diagonal); a busy site's: each road's two kerb ends."""
    legs = []
    if kind == "scramble":
        for i in range(len(corners)):
            for j in range(i + 1, len(corners)):
                a, b = min(((a, b) for a in corners[i] for b in corners[j]),
                           key=lambda ab: math.hypot(ab[0].p[0] - ab[1].p[0], ab[0].p[1] - ab[1].p[1]))
                d = math.hypot(a.p[0] - b.p[0], a.p[1] - b.p[1])
                if 3.0 <= d <= MAX_LEG_M:
                    k = "side" if a.seg == b.seg or b in a.across else "diagonal"
                    legs.append(Leg(a, b, k, LEG_WIDTH[k]))
    else:
        by_seg = {}
        for e in ends:
            by_seg.setdefault(e.seg, {})[e.side] = e
        for sides in by_seg.values():
            if 0 in sides and 1 in sides and sides[0].corner != sides[1].corner:
                legs.append(Leg(sides[0], sides[1], "busy", LEG_WIDTH["busy"]))
    return legs


def make_site(kind, segments, centre, name="", reach=REACH_M, rows=4, carla=True, ok=None, arm_fix=None, walled=None):
    """A Site from crowdpeds kerb segments, or None when it has no leg. ok(x, y): where a walker may wait;
    arm_fix(x, y) -> (x, y): where a pavement point beyond the kerb end really lies (off the driving lanes);
    walled(a, b): whether CARLA's level has a wall between two points. The pavements end at the first wall across
    them, and a kerb end walled in at once (under ARM_MIN_M: the far side of Town10's south street has a wall along the
    kerb, a building stands over a pavement in Lyon) is no place to cross to (2026-12-24)."""
    ends = kerb_ends(segments, centre, reach, carla)
    if arm_fix is not None:
        for e in ends:
            e.arm = fix_arm(e.arm, arm_fix)
    shut = 0
    if walled is not None:
        keep = []
        for e in ends:
            arm = cut_arm(e.arm, walled)
            if len(arm) < len(e.arm) and polyline_length(arm) < ARM_MIN_M:
                shut += 1
                continue
            e.arm = arm
            keep.append(e)
        ends = keep
    corners = corners_of(ends, centre, arm_fix)
    legs = legs_of(ends, corners, kind)
    if not legs:
        return None
    used = {id(lg.a) for lg in legs} | {id(lg.b) for lg in legs}
    ends = [e for e in ends if id(e) in used]
    keep = sorted({e.corner for e in ends})
    remap = {c: k for k, c in enumerate(keep)}
    corners = [[e for e in corners[c] if id(e) in used] for c in keep]
    for e in ends:
        e.corner = remap[e.corner]
    site = Site(kind, centre, ends, corners, legs, name)
    site.arm_fix, site.shut = arm_fix, shut
    site.build_slots(rows, ok=ok, walled=walled)
    return site


# --- how many -------------------------------------------------------------------------------------------------------

def per_cycle(site, params, weight_ratio=1.0, pub=None, night_factor=1.0):
    """(crossers per signal cycle, where from)."""
    if pub:
        return float(pub["per_cycle"]) * night_factor, f"published ({pub['name']})"
    dens = float(params.get("density_factor", 1.0))
    n = CROSSERS_PER_LEG * len(site.legs) * dens * max(0.5, min(8.0, weight_ratio)) * night_factor
    return n, f"{CROSSERS_PER_LEG:g} per leg x {len(site.legs)} legs x CROWD density {dens:.2f} x places {weight_ratio:.2f}"


def population(n_per_cycle, cycle_s, cap):
    """Walkers a site keeps alive for n crossers a cycle: one walker crosses about once a cycle (arrive, wait about
    half the red, cross, leave: about a cycle at 1.3 m/s), so the same number, capped."""
    return int(max(0, min(cap, round(n_per_cycle * 0.9))))


def place_weight(xy, pois, sigma=80.0):
    """Places' weight around a point (CARLA x, y): sum of w exp(-d^2 / 2 sigma^2) over pois [(x, y, w)]."""
    k2 = 2 * sigma * sigma
    return sum(w * math.exp(-((px - xy[0]) ** 2 + (py - xy[1]) ** 2) / k2) for px, py, w in pois
               if abs(px - xy[0]) < 4 * sigma and abs(py - xy[1]) < 4 * sigma)


# --- who --------------------------------------------------------------------------------------------------------------

def _lognormal(rng, median, sigma=0.45):
    return median * math.exp(rng.gauss(0.0, sigma))


def draw_units(n, rng, sc, kind, params, move, rain_mm_h=0.0, has_child=True, has_bike=True):
    """Walkers for a site, grouped into units: [[{kind, speed, run, react, photo, umbrella, child, leader}]]
    totalling n. Groups after Moussaid 2010 at moderate density (livingcity.group_sizes)."""
    from .livingcity import group_sizes, group_speed_factor, RATES
    tour = sc["tourist_share"]
    tour = (0.15 if kind == "scramble" else 0.03) if tour == "auto" else float(tour)
    stop_share = move["stopped_pct"] / 100.0
    p_photo = min(0.8, stop_share / tour) if tour > 0 else 0.0
    child_share = RATES["child_share"][0]
    phone_share = RATES["phone_share"][0]
    umbrella = min(0.9, 0.5 + 0.1 * rain_mm_h) if rain_mm_h >= 0.5 else 0.0
    med, sd = float(params.get("speed_median", 1.3)), float(params.get("speed_sd", 0.18))
    sizes = group_sizes(n, 2.0, rng)
    out = []
    for k in sizes:
        base = min(1.9, max(0.75, rng.gauss(med, sd)))
        if k == 1:
            r = rng.random()
            shares = [("older", sc["older_share"]), ("tourist", tour), ("phone", phone_share),
                      ("bike", sc["bike_share"] if has_bike else 0.0),
                      ("delivery", sc["delivery_share"] if has_bike else 0.0)]
            kd, acc = "commuter", 0.0
            for name, sh in shares:
                acc += sh
                if r < acc:
                    kd = name
                    break
            unit = [{"kind": kd}]
        else:
            fam = has_child and rng.random() < min(0.6, child_share * 3)
            older = not fam and rng.random() < sc["older_share"]          # an older couple or friends
            tourists = not fam and not older and rng.random() < tour
            kd = "family" if fam else ("older" if older else "tourist" if tourists else "group")
            unit = [{"kind": kd} for _ in range(k)]
            if fam:
                for m in unit[1:max(2, k - 1)]:
                    m["child"] = True
        f = group_speed_factor(len(unit), 2.0) if len(unit) > 1 else 1.0
        for i, m in enumerate(unit):
            spec = KINDS[m["kind"]]
            m["speed"] = round(base * spec["speed"] * f, 3)
            m["run"] = spec["run"] if not m.get("child") else 1.8
            m["react"] = spec["react"]
            m["photo"] = m["kind"] == "tourist" and i == 0 and rng.random() < p_photo
            m["umbrella"] = rng.random() < umbrella
            m["leader"] = i == 0
        out.append(unit)
    return out


# --- the signal -------------------------------------------------------------------------------------------------------

def _declared_timing(signals, tls_ids):
    """The pedestrian timing of the first of these lights whose programme declares one (signalprogrammes), or None."""
    from .signalprogrammes import ped_timing
    for t in tls_ids or ():
        try:
            tm = ped_timing(signals.logic_of(t)[0]) if signals is not None and signals.logic_of else None
        except Exception:  # noqa: BLE001
            tm = None
        if tm:
            return tm
    return None


def stage(red, remaining, red_for, timing):
    """"walk" (may start), "flash" (nobody starts), "clear" (all off the road) or "dont" for a leg whose vehicle
    streams are red (red), stay red `remaining` s more and have been red for `red_for` s."""
    if not red:
        return "dont"
    left = remaining - timing["clear_s"]
    if left <= 0:
        return "clear"
    if left <= timing["flash_s"]:
        return "flash"
    if red_for < timing["lead_s"]:
        return "dont"
    return "walk"


# --- steering ---------------------------------------------------------------------------------------------------------

def steer(px, py, gx, gy, v0, neighbours, keep_left=False, spacing=SPACING_M, a=0.9, b=0.3):
    """(unit direction, speed) towards (gx, gy) at v0 among neighbours [(x, y, vx, vy)] (CARLA x, y): repelled by
    those closer than about `spacing` (exponential, weaker behind), slowed behind a slower walker ahead,
    side-stepping to the keep side (left when keep_left) from one coming the other way."""
    dx, dy = gx - px, gy - py
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return (1.0, 0.0), 0.0
    ex, ey = dx / d, dy / d
    fx, fy = ex * v0, ey * v0
    slow = v0
    # CARLA's x, y are left-handed (y to the right of x): left of (ex, ey) is (ey, -ex)
    lx, ly = (ey, -ex) if keep_left else (-ey, ex)
    for qx, qy, ux, uy in neighbours:
        rx, ry = px - qx, py - qy
        r = math.hypot(rx, ry)
        if r < 1e-3 or r > 2.5:
            continue
        ahead = -(rx * ex + ry * ey) / r                  # > 0: the other is in front
        w = 1.0 if ahead > -0.2 else 0.35
        mag = a * math.exp((spacing - r) / b) * w
        fx += mag * rx / r
        fy += mag * ry / r
        if ahead > 0.8 and r < spacing + 0.9:
            along = ux * ex + uy * ey
            if along > 0.15:
                slow = min(slow, max(0.25, along))       # follow a slower walker
            elif along < -0.15:                           # someone coming the other way: step to the keep side
                fx += lx * 0.7
                fy += ly * 0.7
    fwd = fx * ex + fy * ey                # people squeeze on through a crowd: some progress towards the goal stays
    if fwd < PROGRESS * v0:
        fx += ex * (PROGRESS * v0 - fwd)
        fy += ey * (PROGRESS * v0 - fwd)
    n = math.hypot(fx, fy)
    if n < 1e-6:
        return (ex, ey), 0.0
    return (fx / n, fy / n), min(n, slow, v0 * 1.3)


def steer_many(reqs, others, keep_left=False, a=0.9, b=0.3, obstacles=(), road=None, exempt=(), walls=None,
               sides=None):
    """steer() for many walkers at once (numpy): reqs [((x, y), (gx, gy), v0, spacing[, group[, leads]])] (leads: it
    leads its group, whose bodies then never stop it dead: walkerspace.avoid's member_block), others [(x, y, vx,
    vy[, group, radius])] (the
    walker itself among them: skipped at distance 0); obstacles [(x, y, radius[, hx, hy, standing, ...])]: car_discs
    (a walker keeps CAR_KEEP_M off their edge; (hx, hy) is the heading of a standing vehicle's front disc, else (0, 0)).
    A walker at a disc's edge waits (a moving car kills it), goes round a standing vehicle along its side, and in
    front of a standing vehicle: that vehicle waits for it
    (yielding.SumoYield), so it steps aside out of the vehicle's path at STEP_ASIDE speed (2026-12-01: a bus stood in
    Shibuya's box for 200 s with the crowd frozen at its front bumper). road (walkerspace.RoadWall): the walkers not
    exempt (on a crossing) keep off the carriageway, even its edge beside a vehicle (obstacles). The standing things
    among the others (walkerspace.THINGS) are walked round (round_things: off road and walls, the buildings); sides:
    per walker the side it went round last, updated. Returns [((dx, dy), speed)]."""
    try:
        import numpy as np
    except ImportError:          # the same, one by one
        return [steer(p[0], p[1], g[0], g[1], v, [o for o in others if (o[0], o[1]) != tuple(p)], keep_left, sp, a, b)
                for p, g, v, sp, *_ in reqs]
    P = np.array([r[0] for r in reqs], float)
    G = np.array([r[1] for r in reqs], float)
    v0 = np.array([r[2] for r in reqs], float)
    sp = np.array([r[3] for r in reqs], float)
    O = np.array([tuple(o[:4]) for o in others], float).reshape(-1, 4)
    E = G - P
    dn = np.hypot(E[:, 0], E[:, 1])
    still = dn < 1e-6
    E = E / np.where(still, 1.0, dn)[:, None]
    # walkers among walkers: walkerspace.avoid (personal space, anticipation, keep side, following; the same step
    # as the kerb crowd's, over both crowds), the spacing as personal space beyond the bodies
    from .walkerspace import avoid, round_things
    gids = [int(r[4]) if len(r) > 4 else -1 for r in reqs]
    O6 = np.zeros((len(O), 6))
    O6[:, :4] = O[:, :4]
    O6[:, 4] = -1
    O6[:, 5] = 0.25
    for j, o in enumerate(others):
        if len(o) > 4:
            O6[j, 4] = o[4]
        if len(o) > 5:
            O6[j, 5] = o[5]
    things = [(o[0], o[1], o[5]) for o in others if len(o) > 5 and int(o[4]) in THINGS]
    if things:
        try:
            from .crowdpeds import CrowdSim
            limits = [(w.distance, m, f) for w, m, f in (
                (road, CrowdSim.KERB_WALL_M, [bool(e) for e in exempt] + [False] * (len(P) - len(exempt))),
                (walls, CrowdSim.FACADE_M, None)) if w is not None]
            rnd = round_things([(P[i, 0], P[i, 1], E[i, 0], E[i, 1], dn[i], sides[i] if sides else 0)
                                for i in range(len(P))], things, limits, keep_left)
            E = np.where(still[:, None], E, np.array([r[:2] for r in rnd], float).reshape(-1, 2))
            if sides is not None:
                sides[:] = [r[2] for r in rnd]
        except Exception:  # noqa: BLE001 - a refinement: never stop the crowd for it
            pass
    held = []
    res = avoid([(P[i, 0], P[i, 1], E[i, 0], E[i, 1], v0[i], gids[i], 0.25, max(0.1, sp[i] - 0.5))
                 for i in range(len(P))], O6.tolist(), keep_left=keep_left, progress=AVOID_PROGRESS,
                blocked_out=held, member_touch=True,
                member_block=[not (len(r) > 5 and r[5]) for r in reqs])
    held = np.array(held, bool).reshape(-1)
    F = np.array([[d[0] * v, d[1] * v] for d, v in res], float).reshape(-1, 2)
    slow = np.array([v for _d, v in res], float)
    slow = np.where(still, 0.0, np.maximum(slow, 0.0))
    aside = np.zeros((len(P), 2))          # the step-aside direction of a walker in front of a standing vehicle
    if len(obstacles):
        B = np.array([tuple(o) + (0.0,) * (11 - len(o)) for o in obstacles], float).reshape(-1, 11)
        dx = P[:, 0:1] - B[None, :, 0]
        dy = P[:, 1:2] - B[None, :, 1]
        d = np.hypot(dx, dy)
        gap = d - B[None, :, 2]
        k, m = np.nonzero(gap < CAR_KEEP_M + 1.7)
        if len(k):
            dd = np.maximum(d[k, m], 1e-3)
            mag = 2.0 * a * np.exp((CAR_KEEP_M - gap[k, m]) / b)
            F[:, 0] += np.bincount(k, mag * dx[k, m] / dd, minlength=len(P))
            F[:, 1] += np.bincount(k, mag * dy[k, m] / dd, minlength=len(P))
            touch = gap[k, m] < CAR_KEEP_M + 0.1
            hx, hy = B[m, 3], B[m, 4]
            front = touch & (hx * dx[k, m] + hy * dy[k, m] > 0.0)       # in front of a standing vehicle's front disc
            parked = B[m, 5] > 0.0
            rh = np.stack([dx[k, m] / dd, dy[k, m] / dd], axis=1)       # from the disc's centre to the walker
            towards = rh[:, 0] * E[k, 0] + rh[:, 1] * E[k, 1] < 0.3
            # at a moving car's side: wait, do not push in; at a standing one's: round it, along its side towards the
            # end nearer the goal (a crowd walking at a truck that stood in Shibuya's box during the walk waited at
            # it, pushed and walked into it, 2026-12-03); in front of one: the step aside below
            np.minimum.at(slow, k[touch & ~front & ~parked], 0.0)
            rnd = touch & ~front & parked & towards
            if rnd.any():
                kr, mr = k[rnd], m[rnd]
                ax, ay, hl = B[mr, 6], B[mr, 7], B[mr, 9]
                cx, cy = B[mr, 0] - ax * B[mr, 8], B[mr, 1] - ay * B[mr, 8]          # the vehicle's centre
                reach = hl + CAR_KEEP_M + 0.6
                ways = []
                for sg in (1.0, -1.0):          # past either end: the shorter way to the goal
                    ex_, ey_ = cx + sg * ax * reach, cy + sg * ay * reach
                    ways.append(np.hypot(ex_ - P[kr, 0], ey_ - P[kr, 1]) + np.hypot(G[kr, 0] - ex_, G[kr, 1] - ey_))
                sgn = np.where(ways[0] <= ways[1], 1.0, -1.0)
                # behind a vehicle that waits to drive on (it stood a while for the walkers in its path): a bus left
                # standing on Shibuya's east crossing, the crowd went round its front as often as its rear, its path
                # never cleared, and it stood there through two walks (2026-12-04, pt32_0)
                sgn = np.where(B[mr, 10] > 0.0, -1.0, sgn)
                out = 0.2 + 0.8 * np.clip((CAR_KEEP_M - gap[k, m][rnd]) / 0.3, 0.0, 1.0)
                # a round fixture (no axis: fixture_discs): round it sideways, on the side the walker is on; along
                # a pole's "length" it walked straight into it
                tx, ty = -rh[rnd, 1], rh[rnd, 0]
                ts = np.where(tx * E[kr, 0] + ty * E[kr, 1] < 0.0, -1.0, 1.0)
                pole = (ax == 0.0) & (ay == 0.0)
                ax, ay = np.where(pole, tx * ts, ax), np.where(pole, ty * ts, ay)
                sgn = np.where(pole, 1.0, sgn)
                np.add.at(aside, kr, np.stack([ax * sgn + rh[rnd, 0] * out, ay * sgn + rh[rnd, 1] * out], axis=1))
            if front.any():
                kf, mf = k[front], m[front]
                lat = -hy[front] * dx[kf, mf] + hx[front] * dy[kf, mf]  # its offset to the left of the heading
                side = np.where(lat >= 0.0, 1.0, -1.0)
                goal = -hy[front] * E[kf, 0] + hx[front] * E[kf, 1]     # unless its goal lies clearly the other way
                side = np.where(np.abs(goal) > 0.5, np.sign(goal), side)
                # across the front only once clear of the bumper (the front disc's far edge): a disc leaves the
                # body's corners out, and walkers who set off across from beside a corner walked through the front
                # of a standing truck (2026-12-02, Shibuya: 6 walkers through CARLA 1.0's 8 m Carlacola); until
                # then forward and out, away from the body
                ahead = hx[front] * dx[kf, mf] + hy[front] * dy[kf, mf]
                inward = side * lat < 0.0
                early = inward & (ahead < B[mf, 2] + FRONT_CLEAR_M)
                side = np.where(early, np.where(lat >= 0.0, 1.0, -1.0), side)
                fwd = np.where(early, 1.0, 0.3)
                aside[kf, 0] = -hy[front] * side + fwd * hx[front]
                aside[kf, 1] = hx[front] * side + fwd * hy[front]
    fwd = F[:, 0] * E[:, 0] + F[:, 1] * E[:, 1]
    F += E * np.maximum(0.0, AVOID_PROGRESS * v0 - fwd)[:, None] * ((slow > 0) & ~held)[:, None]
    n = np.hypot(F[:, 0], F[:, 1])
    ok = (n > 1e-6) & ~still
    dirs = np.where(ok[:, None], F / np.where(ok, n, 1.0)[:, None], E)
    speed = np.where(ok, np.minimum(np.minimum(n, slow), v0 * 1.3), 0.0)
    na = np.hypot(aside[:, 0], aside[:, 1])
    step = (na > 1e-6) & (slow > 0)
    if step.any():
        dirs[step] = aside[step] / na[step, None]
        speed[step] = np.minimum(np.minimum(STEP_ASIDE, v0[step]), slow[step])
    out = [((float(dx), float(dy)), float(s)) for (dx, dy), s in zip(dirs, speed)]
    if road is not None:
        out = road.wall(out, P, exempt, others=people(others), cars=[o[:3] for o in obstacles])
    return out


def keep_out_step(p, zones, margin=0.3):
    """(dx, dy): the way out of the nearest zone p stands in, or None. zones [(points [(s, x, y)], half width[, half
    width off the carriageway, on_road])]: the paths ahead of vehicles that have stood a while for the walkers in them
    (yielding.SumoYield.keepout); a walker within half width (off the carriageway by on_road: the narrower one) +
    margin of a path's point steps away from the path, square to it."""
    best = None
    for z in zones or ():
        pts, half = z[0], z[1]
        if len(z) > 3 and z[3] is not None:
            try:
                if not z[3](p[0], p[1]):
                    half = z[2]
            except Exception:  # noqa: BLE001 - no answer: on the carriageway
                pass
        for j, (_s, x, y) in enumerate(pts):
            d = math.hypot(p[0] - x, p[1] - y)
            if d <= half + margin and (best is None or d < best[0]):
                a = pts[max(0, j - 1)]
                b = pts[min(len(pts) - 1, j + 1)]
                best = (d, x, y, b[1] - a[1], b[2] - a[2])
    if best is None:
        return None
    d, x, y, tx, ty = best
    tn = math.hypot(tx, ty)
    if tn < 1e-9:
        return ((p[0] - x) / d, (p[1] - y) / d) if d > 1e-6 else (1.0, 0.0)
    tx, ty = tx / tn, ty / tn
    nx, ny = -ty, tx                                # square to the path, to the walker's side of it
    if (p[0] - x) * nx + (p[1] - y) * ny < 0.0:
        nx, ny = -nx, -ny
    return nx, ny


def step_clear(p, way, discs):
    """A step aside from p along the unit vector way keeps clear of every vehicle disc (car_discs): no point of it
    (to STEP_AHEAD_M) within a disc's radius + 0.3 m, and it does not head towards a disc within its radius +
    TOWARDS_M (cosine over TOWARDS_COS): a vehicle's discs leave its box's corners uncovered, and a walker beside a
    truck's front corner stepped across the bumper, inside the box (2026-12-02, Shibuya: 2 walkers through car
    23403 in the scramble clip)."""
    for d in discs:
        dx, dy = d[0] - p[0], d[1] - p[1]
        dist = math.hypot(dx, dy)
        if dist < d[2] + TOWARDS_M and (dist < 1e-6 or (dx * way[0] + dy * way[1]) / dist > TOWARDS_COS):
            return False
        for k in (0.25, 0.5, 0.75, 1.0):
            tx, ty = p[0] + way[0] * STEP_AHEAD_M * k, p[1] + way[1] * STEP_AHEAD_M * k
            if (tx - d[0]) ** 2 + (ty - d[1]) ** 2 < (d[2] + 0.3) ** 2:
                return False
    return True


def step_out_of_the_way(cmds, pos, peds, zones, t=0.0, blocked=None, discs=(), tries=None):
    """cmds with the walkers in the zones (keep_out_step) stepping out of them: those standing, and those told to
    walk but not getting anywhere for BLOCKED_S (slower than BLOCKED_MPS: a crosser steering round a car's discs
    stood against it while the car waited for it; 2026-12-02, Shibuya: 4 cars in the box through a whole walk,
    walkers stuck on the east crossing 30-50 s). blocked {i: since} is kept by the caller. A step that would lead
    into or towards a vehicle's disc (discs, car_discs; step_clear) is not taken: the steering's way round stays (5
    walkers passed through a standing truck when every slow crosser in the walk was sent aside, 2026-12-02). One that
    does not get out (slower than BLOCKED_MPS) for STEP_OUT_TRY_S tries the other side, then its own way for as long,
    then again; tries {i: since} is kept by the caller (crowd78 twin_shibuya 2026-12-17: three walkers stepping out
    of a car's path at the west crossing's landing pushed into the crowd for 7-15 s)."""
    out = dict(cmds)
    blocked = {} if blocked is None else blocked
    tries = {} if tries is None else tries
    for i, c in cmds.items():
        slow = c[0] == "walk" and c[2] > 0.2 and math.hypot(*peds[i].vel) <= BLOCKED_MPS
        if slow:
            since = blocked.setdefault(i, t)
        else:
            blocked.pop(i, None)
        walking = c[0] == "walk" and c[2] > 0.2 and not (slow and t - since >= BLOCKED_S)
        if c[0] == "teleport" or walking or pos.get(i) is None:
            continue                    # (None: not readable this step, or not placed yet)
        way = keep_out_step(pos[i], zones)
        if way is None:
            tries.pop(i, None)
            continue
        if math.hypot(*peds[i].vel) > BLOCKED_MPS:      # getting out (or on its way): the tries start afresh
            tries[i] = t
        stage = int((t - tries.setdefault(i, t)) // STEP_OUT_TRY_S) % 3
        if stage == 2:                                  # neither side: its own way a while
            continue
        if stage == 1:
            way = (-way[0], -way[1])
        if not step_clear(pos[i], way, discs):
            continue
        out[i] = ("walk", way, STEP_ASIDE)
    for i in [i for i in tries if i not in cmds]:
        del tries[i]
    return out


def fixture_discs(fx):
    """geo.fixtures [(x, y, radius)] as steer_many obstacles: standing discs walkers go round (CAR_KEEP_M is a
    vehicle's keep distance: the radius takes off the difference, so they pass FIX_KEEP_M off the fixture). No axis
    (0, 0): round, walkers step round it sideways (steer_many), not along a body's length."""
    return [(x, y, r + FIX_KEEP_M - CAR_KEEP_M, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, r, 0.0) for x, y, r in fx]


def box_gap(px, py, x, y, yaw, hl, hw):
    """Distance from (px, py) to a vehicle's box (centre x, y, heading yaw in degrees, half length and width); 0 inside."""
    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    dx, dy = px - x, py - y
    return math.hypot(max(abs(dx * c + dy * s_) - hl, 0.0), max(abs(-dx * s_ + dy * c) - hw, 0.0))


def box_away(px, py, x, y, yaw, hl, hw):
    """(gap, (ux, uy)): the distance from (px, py) to a vehicle's box and the unit direction from the box's nearest
    point to it (from the centre when inside)."""
    c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    dx, dy = px - x, py - y
    u, w = dx * c + dy * s_, -dx * s_ + dy * c
    cu, cw = max(-hl, min(hl, u)), max(-hw, min(hw, w))
    ex, ey = u - cu, w - cw
    gap = math.hypot(ex, ey)
    if gap < 1e-6:
        ex, ey = (u, w) if math.hypot(u, w) > 1e-6 else (0.0, 1.0)
    n = math.hypot(ex, ey)
    lx, ly = ex / n, ey / n
    return gap, (lx * c - ly * s_, lx * s_ + ly * c)


def step_back(cmds, pos, peds, poses, reach=BACK_M, ahead=BACK_AHEAD_S, speed=BACK_MPS, min_mps=KILL_MPS):
    """A walker standing off the crossing (cmd "stand"; not crossing its leg) that a vehicle moving min_mps or faster
    will pass within reach of with its box (now or `ahead` s on along its heading) steps away from it at speed this
    step: people at a corner step back from a car turning close by; CARLA 1.0 kills a walker one passes within
    capsule + 50 cm (KILL_REACH_M). Returns cmds (changed in place)."""
    moving = [v for v in (poses or {}).values() if abs(v[3]) >= min_mps]
    if not moving:
        return cmds
    for i, c in cmds.items():
        if c[0] != "stand" or peds[i].state in ("cross", "photo") or pos.get(i) is None:
            continue
        px, py = pos[i]
        best = None
        for x, y, yaw, sp, hl, hw in moving:
            if abs(px - x) > hl + reach + abs(sp) * ahead[-1] or abs(py - y) > hl + reach + abs(sp) * ahead[-1]:
                continue
            cy_, sy_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            for a in ahead:
                g, u = box_away(px, py, x + cy_ * sp * a, y + sy_ * sp * a, yaw, hl, hw)
                if g < reach and (best is None or g < best[0]):
                    best = (g, u)
        if best is not None and _room_behind(i, pos, best[1]):
            cmds[i] = ("walk", best[1], speed)
    return cmds


def _room_behind(i, pos, u, room=None, side=None):
    """Nobody stands within BACK_ROOM_M of walker i in direction u and within BACK_SIDE_M of that line: it can step
    back there without walking into them (the step is not steered round others; c92 2026-12-17: walkers stepping
    back into the crowd waiting behind them walked through it, 7 overlaps in two runs)."""
    room = BACK_ROOM_M if room is None else room
    side = BACK_SIDE_M if side is None else side
    px, py = pos[i]
    for j, q in pos.items():
        if j == i or q is None:
            continue
        dx, dy = q[0] - px, q[1] - py
        a = dx * u[0] + dy * u[1]
        if 0.0 < a < room and abs(dx * u[1] - dy * u[0]) < side:
            return False
    return True


def kill_suspects(pos, poses, dt, reach=KILL_REACH_M, min_mps=KILL_MPS):
    """{walker i: (vehicle id, gap m, speed)} for the walkers at pos {i: (x, y) or None} that a vehicle of poses (the
    bridge's {id: (x, y, yaw, speed, half length, half width)}) moving at min_mps or faster passes within reach of
    with its box, now or over the next 1.25 dt (CARLA's own check looks ahead along the vehicle's path)."""
    cell = 4.0
    grid = {}
    for i, p in pos.items():
        if p is not None:
            grid.setdefault((int(p[0] // cell), int(p[1] // cell)), []).append(i)
    out = {}
    for vid, (x, y, yaw, sp, hl, hw) in (poses or {}).items():
        if abs(sp) < min_mps:
            continue
        ahead = sp * 1.25 * max(dt, 1e-3)
        c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        at = [(x + c * ahead * k / 2.0, y + s_ * ahead * k / 2.0) for k in range(3)]
        r = hl + reach + abs(ahead)
        for gx in range(int((x - r) // cell), int((x + r) // cell) + 1):
            for gy in range(int((y - r) // cell), int((y + r) // cell) + 1):
                for i in grid.get((gx, gy), ()):
                    px, py = pos[i]
                    d = min(box_gap(px, py, ax, ay, yaw, hl, hw) for ax, ay in at)
                    if d <= reach and (i not in out or d < out[i][1]):
                        out[i] = (vid, d, abs(sp))
    return out


def car_discs(poses, centres, reach=90.0, waiting=()):
    """Vehicles near the sites as discs [(x, y, radius, hx, hy)] for the steering: a row of discs of the vehicle's half
    width along its length; (hx, hy) the heading on a standing vehicle's front disc (steer_many: walkers there step
    aside), else (0, 0); then 1 for a standing vehicle (walkers go round it) with its heading (ax, ay), the disc's
    place along it from its centre and its half length, else 0; then 1 for a vehicle in waiting (ids that have stood
    a while for walkers in their path, yielding.SumoYield.waiting: walkers go round its rear). poses: the bridge's
    {id: (x, y, yaw deg, speed, half length, half width)}."""
    out = []
    waiting = set(waiting or ())
    for vid, (x, y, yaw, sp, hl, hw) in (poses or {}).items():
        if not any(abs(x - cx) < reach and abs(y - cy) < reach for cx, cy in centres):
            continue
        c, s_ = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        n = max(1, int(math.ceil((hl - hw) / max(0.3, hw))) + 1) if hl > hw else 1
        for k in range(n):
            f = (-(hl - hw) + 2 * (hl - hw) * k / (n - 1)) if n > 1 else 0.0
            h = (c, s_) if k == n - 1 and abs(sp) < STANDING else (0.0, 0.0)
            out.append((x + c * f, y + s_ * f, hw) + h +
                       ((1.0, c, s_, f, hl, 1.0 if vid in waiting else 0.0) if abs(sp) < STANDING else (0.0,)))
    return out


class Grid:
    """Neighbours within 2.5 m: cell lists of (x, y, vx, vy)."""

    def __init__(self, items, cell=2.5):
        self.cell, self.cells = cell, {}
        for it in items:
            self.cells.setdefault((int(it[0] // cell), int(it[1] // cell)), []).append(it)

    def near(self, x, y):
        gx, gy = int(x // self.cell), int(y // self.cell)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                yield from self.cells.get((gx + dx, gy + dy), ())


# --- the walkers' model (no CARLA) --------------------------------------------------------------------------------------

class Ped:
    __slots__ = ("i", "round", "site", "unit", "lead", "off", "kind", "v0", "vmax", "react", "photo", "umbrella",
                 "child", "bike", "pos", "vel", "state", "end", "slot", "leg", "from_a", "lane", "start_at", "kerb_t",
                 "path", "path_i", "photo_until", "photo_done", "red", "red_at", "arrived_t", "face", "ran",
                 "started_in", "hidden_tries", "queued_t", "tag", "loiter", "wait_new", "retry_t", "prog", "slot_prog",
                 "held_until", "_offroad", "_off_wait", "_sidex", "stuck", "det", "det_ok", "det_ang", "looks", "aim", "wave",
                 "land", "respot", "pause", "paused")

    def __init__(self, i, site, unit, m):
        self.i, self.site, self.unit = i, site, unit
        self.lead, self.off = None, (0.0, 0.0)
        self.kind, self.v0, self.vmax, self.react = m["kind"], m["speed"], m["run"], m["react"]
        self.photo, self.umbrella, self.child = m.get("photo", False), m.get("umbrella", False), m.get("child", False)
        self.bike = m["kind"] in ("bike", "delivery")
        self.pos, self.vel, self.state = (0.0, 0.0), (0.0, 0.0), "approach"
        self.end = self.slot = self.leg = None
        self.from_a, self.lane, self.start_at, self.kerb_t = True, 0.0, None, None
        self.path, self.path_i = [], 0
        self.photo_until = None
        self.photo_done, self.red, self.red_at, self.arrived_t = False, False, None, None
        self.face, self.ran, self.started_in, self.hidden_tries, self.queued_t = None, False, None, 0, None
        self.tag, self.loiter, self.wait_new, self.retry_t = "", False, False, 0.0
        self.wave = False            # waiting at the kerb when its walk began: starts with the wave (_can_make)
        self.slot_prog, self.respot = None, 0
        self.held_until = None       # a walker on its way out or in, held up by a crowd: waits till then (_leader)
        self.prog = None             # (best distance to its next path point, since when, which point): _stalled
        self._offroad = None         # (where, its way off the carriageway or None): CrossingModel._off_road
        self._off_wait = None        # held from the pavement by the waiting crowd: stands till then (_step_off_road)
        self._sidex = None           # (path, point index, whether that stretch crosses a side street): _side_street
        self.land = None             # (x, y, until, ux, uy): still on the road as its leader reached the far kerb: goes on there
        self.pause, self.paused = -1.0, False    # stands behind those standing in its way until then (_held); did so last
        self.stuck = None            # (x, y, t): where and since when told to walk without getting on (_held)
        self.det = None              # (DETOUR_DEG index, until, how many tried): the other way it tries now (_held)
        self.det_ok = None           # the DETOUR_DEG index that last got it on
        self.det_ang = None          # ... or the turn found by looking (CrossingModel.look: geo.free_turn), deg
        self.looks = 0               # ... how many times running (LOOKS at most)
        self.aim = None              # (dx, dy) to its target, whatever detour it tries (_detour)


class CrossingModel:
    """The walkers of the crossing sites as plain positions. step(t, positions, signal, vehicles, hidden, viewers)
    returns commands {i: ("walk", (dx, dy), speed) | ("stand", face yaw or None) | ("teleport", x, y, yaw)}.
    signal(site, leg) -> (red, remaining s); vehicles() -> [(x, y, vx, vy)]; hidden(x, y) -> bool (may a walker
    appear or vanish there unseen); viewers [(x, y, yaw)]. A scramble site has one signal for all its legs, a busy
    site one per leg; a walk phase is counted per signal (crossing_phases.csv)."""

    def __init__(self, sites, units_by_site, timing, params, seed=5, keep_left=False, log=_log):
        self.sites, self.timing, self.params, self.keep_left, self.log = sites, timing, params, keep_left, log
        self.rng = random.Random(seed)
        self.peds, self.events = [], []
        self.owner = [dict() for _ in sites]           # site k -> {slot index: ped i}
        self.red_since = {}                             # signal key -> time its streams turned red
        self.phase = {}                                 # signal key -> the walk phase record running
        self.phases, self.crossings = [], []            # finished records (crossing_phases.csv, crossings.csv)
        self.jay = float(params.get("jaywalk_share", 0.0) or 0.0)
        self.t = 0.0
        self.obstacles = []          # [(x, y, radius, hx, hy)]: vehicles near the sites this step (car_discs)
        self.look = None             # (ped) -> the turn (deg) that is free where it is held, or None (CrossingCrowd)
        self.fixtures = []           # poles, signs, bollards near the sites as standing discs (fixture_discs)
        self._vlist = None
        self._hidden = None
        self.extra_others = ()       # the kerb crowd's walkers [(x, y, vx, vy, group, radius)] (crowdpeds.CrowdSim)
        self.road = None             # walkerspace.RoadWall: CARLA's carriageway, a wall for those not crossing
        self.walls = None            # walkerspace.RoadWall: the buildings (crowdpeds.building_walls), as the kerb crowd's
        self._pgrid = None           # (props, their grid): _props_near
        self.props = ()              # [(x, y, r)] the scenery's furniture, posts and trunks along the ways (make)
        self.pace = {}               # site -> the crowd on the road's median share of its own pace (_can_make)
        for k, (site, units) in enumerate(zip(sites, units_by_site)):
            for u, unit in enumerate(units):
                lead = None
                for j, m in enumerate(unit):
                    p = Ped(len(self.peds), k, (k, u), m)
                    if lead is None:
                        lead = p
                    else:       # side by side: right +-0.7 m, a third and fourth half a step behind
                        p.lead = lead
                        p.off = ((0.7 if j % 2 else -0.7) * ((j + 1) // 2), 0.35 * ((j - 1) // 2))
                    self.peds.append(p)
        self.members = {}
        for p in self.peds:
            if p.lead is not None:
                self.members.setdefault(p.lead.i, []).append(p)
        self._init_positions()

    # -- helpers
    def key(self, k, lg):
        return (k,) if self.sites[k].kind == "scramble" else (k, lg.k)

    def group(self, p):
        return [p] + self.members.get(p.i, [])

    def _leg_ends(self, p):
        """(start, end) of p's crossing line with its lane offset, on its painted band (Leg.ends)."""
        a, b = p.leg.ends()
        if not p.from_a:
            a, b = b, a
        ux, uy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(ux, uy) or 1.0
        nx, ny = uy / L, -ux / L                          # left of the direction of walking (CARLA x, y)
        return (a[0] + nx * p.lane, a[1] + ny * p.lane), (b[0] + nx * p.lane, b[1] + ny * p.lane)

    def _leg_yaw(self, p):
        a, b = self._leg_ends(p)
        return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))

    def _slot_xy(self, p):
        sl = self.sites[p.site].slots[p.slot]
        return sl[0], sl[1]

    def _free_slot(self, p):
        if p.slot is not None:
            self.owner[p.site].pop(p.slot, None)
            p.slot = None

    def _landings(self, k):
        """[(x, y)]: the ends of site k's bands that crossers are walking towards now (LANDING_M), once per step."""
        memo = self.__dict__.setdefault("_landing_memo", {})
        hit = memo.get(k)
        if hit is not None and hit[0] == self.t:
            return hit[1]
        pts = set()
        for q in self.peds:
            if q.site == k and q.state in ("cross", "photo") and q.leg is not None:
                a, b = q.leg.ends()
                pts.add(b if q.from_a else a)
        out = sorted(pts)
        memo[k] = (self.t, out)
        return out

    def _take_slot(self, p, near=None):
        """The free waiting spot of p's corner best for its leg (near a point: the nearest one to it), none within
        LANDING_M of a band end crossers are walking towards (while there is another)."""
        site = self.sites[p.site]
        own = self.owner[p.site]
        self._free_slot(p)
        order = site.order.get((p.end.k, p.leg.k)) if p.leg is not None else None
        order = order if order is not None else site.order.get(p.end.k, ())
        lands = self._landings(p.site)
        if lands:
            def clear(i):
                x, y = site.slots[i][0], site.slots[i][1]
                return all((x - a) ** 2 + (y - b) ** 2 >= LANDING_M * LANDING_M for a, b in lands)
            kept = [i for i in order if i not in own and clear(i)]
            order = kept or order
        if near is None:
            for i in order:
                if i not in own:
                    own[i], p.slot = p.i, i
                    return True
            return False
        free = [i for i in order if i not in own]
        if not free:
            return False
        i = min(free, key=lambda i: (site.slots[i][0] - near[0]) ** 2 + (site.slots[i][1] - near[1]) ** 2)
        own[i], p.slot = p.i, i
        return True

    def _choose_leg(self, p, corner):
        site = self.sites[p.site]
        opts = site.legs_from.get(corner) or []
        if not opts:
            return False
        w = [leg_weight(lg, site.legs) for lg, _ in opts]
        lg, from_a = self.rng.choices(opts, weights=w)[0]
        p.leg, p.from_a = lg, from_a
        p.end = lg.a if from_a else lg.b
        p.lane = keep_lane(lg.width / 2.0, self.keep_left, self.rng)
        for q in self.members.get(p.i, []):
            q.leg, q.from_a, q.end, q.lane = p.leg, p.from_a, p.end, p.lane
        return True

    def _reset(self, p):
        p.red, p.ran, p.photo_done, p.kerb_t, p.start_at, p.started_in = False, False, False, None, None, None
        p.red_at, p.face, p.photo_until = None, None, None
        p.respot = 0

    def _new_approach(self, p, progress=0.0, corner=None):
        """p (and its group) comes along a pavement towards a corner of its site, progress (0-1) of the way there."""
        site = self.sites[p.site]
        cw = [(c, len(site.legs_from.get(c, ()))) for c in range(len(site.corners)) if site.legs_from.get(c)]
        if not cw:
            return
        if corner is None:
            corner = self.rng.choices([c for c, _ in cw], weights=[w for _, w in cw])[0]
        self._choose_leg(p, corner)
        e = self.rng.choice(site.corners[corner])
        arm = polyline_length(e.arm)
        for tries in range(8):
            # an arm shorter than APPROACH_M put every walker that came along it on its far end, on top of one another
            # (2026-12-12 twin_shibuya: 3-4 walkers stacked on one spot for 100 s): somewhere along it, never on
            # another walker
            d0 = min(arm * self.rng.uniform(0.55, 1.0), self.rng.uniform(*APPROACH_M))
            path = way_along(e, d0)[::-1]                     # from d0 along the pavement to the kerb end
            if e.aisle:
                path.append(tuple(e.arm[0][:2]))
            p.path = path_from(path, progress * polyline_length(path))
            if self._free_start(p.path[0], p):
                break
            progress = min(0.9, progress + self.rng.uniform(0.05, 0.25))
        p.path_i, p.pos, p.state = 1, p.path[0], "approach"
        self._reset(p)
        self._free_slot(p)
        for q in self.members.get(p.i, []):
            self._free_slot(q)
            self._reset(q)
            q.state, q.pos = "approach", self._behind(p, q)
        self.outdoors(self.group(p))

    def _new_leave(self, p, progress=0.0):
        site = self.sites[p.site]
        e = self.rng.choice(site.ends)
        self._choose_leg(p, e.corner)
        path = way_along(e, self.rng.uniform(*LEAVE_M))
        p.path = path_from(path, progress * polyline_length(path))
        p.path_i, p.pos, p.state, p.loiter = 1, p.path[0], "leave", e.corner
        self._reset(p)
        for q in self.members.get(p.i, []):
            q.state, q.pos = "leave", self._behind(p, q)
        self.outdoors(self.group(p))

    def outdoors(self, peds=None):
        """Walkers just placed (all without peds) in a building's footprint or against it: moved SPAWN_WALL_M off it,
        else to their leader's or their path's first place outdoors (CrowdSim._out_of_wall is the kerb crowd's)."""
        if self.walls is None:
            return
        from .crowdpeds import CrowdSim
        for p in self.peds if peds is None else peds:
            if p.pos is None or p.state == "gone":
                continue
            try:
                m = CrowdSim.SPAWN_WALL_M
                if float(self.walls.distance([p.pos])[0, 0]) >= m - 0.05:
                    continue
                o = tuple(float(v) for v in self.walls.off(p.pos[0], p.pos[1], m))
                more = [p.lead.pos] if p.lead is not None and p.lead.pos is not None else list(p.path or [])[1:]
                cands = [o] + [(x + 0.7 * math.cos(k * math.pi / 4), y + 0.7 * math.sin(k * math.pi / 4))
                               for x, y in more[:6] for k in range(8)]
                for c, d in zip(cands, self.walls.distance(cands)[:, 0]):
                    if d >= m - 0.1 and (c is not o or math.hypot(o[0] - p.pos[0], o[1] - p.pos[1])
                                         <= CrowdSim.SPAWN_WALL_FAR_M):
                        p.pos = c
                        break
            except Exception:  # noqa: BLE001 - a refinement: where it was
                return

    def _behind(self, p, q):
        """Where group member q stands beside its leader p when placed: along its path's first stretch (else along
        x)."""
        hx, hy = 1.0, 0.0
        if len(p.path) > 1:
            dx, dy = p.path[1][0] - p.path[0][0], p.path[1][1] - p.path[0][1]
            n = math.hypot(dx, dy)
            if n > 1e-3:
                hx, hy = dx / n, dy / n
        right, back = q.off
        return p.pos[0] - hx * back - hy * right, p.pos[1] - hy * back + hx * right

    def _init_positions(self):
        """At the start some walkers already wait at the kerbs, some come along the pavements, some leave."""
        rng = self.rng
        for p in self.peds:
            if p.lead is not None:
                continue
            site = self.sites[p.site]
            r = rng.random()
            if r < 0.55:
                corners = [c for c in range(len(site.corners)) if site.legs_from.get(c)]
                if corners and self._choose_leg(p, rng.choice(corners)) and self._take_slot(p):
                    p.pos, p.state, p.queued_t = self._slot_xy(p), "queue", 0.0
                    p.face = self._leg_yaw(p)
                    for q in self.members.get(p.i, []):
                        q.state, q.face = "queue", p.face
                        q.pos = self._slot_xy(q) if self._take_slot(q, near=p.pos) else self._behind(p, q)
                    continue
            if r > 0.85:
                self._new_leave(p, progress=rng.random())
            else:
                self._new_approach(p, progress=rng.random())

    # -- the signal per leg
    def tim(self, k):
        """The timing of site k: its declared programme's (signalprogrammes) or traffic.walkers.crossings'."""
        site = self.sites[k] if 0 <= k < len(self.sites) else None
        tm = getattr(site, "timing", None)
        return {**self.timing, **tm} if tm else self.timing

    def signal_of(self, k, lg, signal, t):
        """(stage, remaining red s) of a leg (see stage()): signal(site, leg) -> (red, remaining[, phase name]); a
        declared pedestrian phase (walk, walk-flash, walk-clear) is the stage itself, as the heads show it."""
        from .signalprogrammes import PED_PHASES
        key = self.key(k, lg)
        got = signal(self.sites[k], lg)
        red, remaining = got[0], got[1]
        name = got[2] if len(got) > 2 else ""
        if red is None:              # no light controls this leg: gap acceptance (crowdpeds.gap_ok), any time
            return "gap", 0.0
        if not red:
            self.red_since.pop(key, None)
            return "dont", 0.0
        since = self.red_since.setdefault(key, t)
        if name in PED_PHASES:
            return PED_PHASES[name], remaining
        if getattr(self.sites[k], "timing", None):     # a declared programme: no walk outside its pedestrian phases
            return "dont", remaining
        return stage(red, remaining, t - since, self.tim(k)), remaining

    # -- one step
    def step(self, t, positions, signal, vehicles=None, hidden=None, viewers=None, dt=0.08):
        self.t = t
        self._vehicles, self._vlist = vehicles, None
        self._hidden = hidden
        for i, xy in positions.items():
            if xy is None or (abs(xy[0]) < 1e-3 and abs(xy[1]) < 1e-3):
                # CARLA reads a walker whose transform has not taken yet at exactly the world origin (yielding.
                # unplaced); taken as its place, it "crossed" from there and never arrived (2026-12-05, Shibuya, the
                # first walk of the declared programme: 5-17 walkers crossing_stuck at 0.0, 0.0 on one side leg)
                continue
            p = self.peds[i]
            p.vel = ((xy[0] - p.pos[0]) / dt, (xy[1] - p.pos[1]) / dt)
            if math.hypot(*p.vel) > 6.0:           # teleported
                p.vel = (0.0, 0.0)
            p.pos = xy
        stages = {}
        for k, site in enumerate(self.sites):
            legs = site.legs[:1] if site.kind == "scramble" else site.legs
            for lg in legs:
                st = self.signal_of(k, lg, signal, t)
                if site.kind == "scramble":
                    stages.update({(k, x.k): st for x in site.legs})
                else:
                    stages[(k, lg.k)] = st
                self._phase_edge(self.key(k, lg), st[0] == "walk", t)
        for k in range(len(self.sites)):                    # how fast the crowd on the road gets on (_can_make)
            r = sorted(self._progress(q) for q in self.peds if q.site == k and q.state == "cross" and q.lead is None)
            self.pace[k] = max(PACE_MIN, r[len(r) // 2]) if len(r) >= PACE_N else 1.0
        grid = None                                         # steering: _steer_all
        self._dgrid = Grid([(q.pos[0], q.pos[1], self._gid(q), q.i) for q in self.peds if q.state != "gone"] +
                           [(o[0], o[1], -2, -1) for o in self.extra_others or () if int(o[4]) not in THINGS],
                           cell=DENSITY_R_M)
        cmds = {}
        for p in self.peds:
            if p.lead is None:
                cmds[p.i] = self._leader(p, t, stages[(p.site, p.leg.k)] if p.leg is not None else ("dont", 0.0),
                                         grid, vehicles, hidden)
        for p in self.peds:                                 # after the leaders: they follow this step's leader
            if p.lead is not None:
                cmds[p.i] = self._follower(p, grid)
        self._steer_all(cmds)
        for i, c in cmds.items():
            p = self.peds[i]
            if c[0] == "walk" and t < p.pause:
                if self._behind_standing(p, c):
                    cmds[i] = ("stand", None)
                else:
                    p.pause = -1.0
        self._held(cmds, t)
        self._view_count(viewers)
        return cmds

    def _steer_all(self, cmds):
        """Turns the ("go", target, speed, spacing) commands into walks, steered among all walkers on the street."""
        go = [(i, c) for i, c in cmds.items() if c[0] == "go"]
        if not go:
            return
        others = [(p.pos[0], p.pos[1], p.vel[0], p.vel[1], self._gid(p), 0.25)
                  for p in self.peds if p.state != "gone"] + list(self.extra_others or ())
        have = {(o[0], o[1]) for o in others if int(o[4]) in THINGS}
        others += [(x, y, 0.0, 0.0, THINGS[-1], r) for x, y, r in self._props_near([self.peds[i].pos for i, _c in go])
                   if (x, y) not in have]
        # who stands on the crossing for a photo, and the friends with them: walked round like a post, not slowed down
        # behind like a walker (twin_shibuya_scramble 2026-12-25: a crosser pressed 3 s against two of them)
        others += [(p.pos[0], p.pos[1], 0.0, 0.0, THINGS[-1], 0.25) for p in self.peds
                   if p.state != "gone" and (p.state == "photo" or (p.lead is not None and p.lead.state == "photo"))
                   and math.hypot(*p.vel) < 0.2]
        sides = [getattr(self.peds[i], "round", 0) for i, _c in go]
        out = steer_many([(self.peds[i].pos, self._detour(self.peds[i], c[1]), c[2], c[3], self._gid(self.peds[i]),
                           self.peds[i].lead is None and bool(self.members.get(i)))
                          for i, c in go], others,
                         self.keep_left, obstacles=list(self.obstacles) + list(self.fixtures), road=self.road,
                         exempt=[self._on_crossing(self.peds[i]) for i, _c in go], walls=self.walls, sides=sides)
        for (i, _c), sd in zip(go, sides):
            self.peds[i].round = sd
        out = self._off_walls(go, out, others)
        for (i, _c), res in zip(go, out):
            cmds[i] = ("walk", res[0], res[1])

    def _props_near(self, pts, reach=PROP_WAY_M + 1.0):
        """The scenery's pieces (props) with their centre within reach of one of pts."""
        if not self.props:
            return []
        if self._pgrid is None or self._pgrid[0] is not self.props:
            g = {}
            for q in self.props:
                g.setdefault((int(q[0] // reach), int(q[1] // reach)), []).append(tuple(q[:3]))
            self._pgrid = (self.props, g)
        g = self._pgrid[1]
        cells = {(int(x // reach) + i, int(y // reach) + j) for x, y in pts for i in (-1, 0, 1) for j in (-1, 0, 1)}
        return [q for c in sorted(cells) for q in g.get(c, ())]

    def _in_prop(self, xy):
        """Whether a walker cannot stand at xy for a piece of the scenery."""
        return any(math.hypot(x - xy[0], y - xy[1]) < r + PROP_POINT_M for x, y, r in self._props_near([xy]))

    def _behind_prop(self, p):
        """Whether p's next point lies in a piece of the scenery: on to the one after it. Not its waiting spot, the
        last of "toslot": left out from afar, p would wait where it is."""
        return not (p.state == "toslot" and p.path_i >= len(p.path) - 1) and self._in_prop(p.path[p.path_i])

    def _off_walls(self, go, out, others):
        """The walks out of _steer_all's go kept off the buildings, as the kerb crowd's (CrowdSim._off_facade and
        _steer): drawn off a facade closer than FACADE_M, never turned into one. This crowd knew only the
        carriageway: walkers leaving a corner along a kerb line 0.2 m off the houses pressed into them
        (twin_salamanca 2026-12-23, 3 s in view at one corner with every seed). One in a footprint (an arcade) or in
        its last 3 m to a point at a building walks as it was."""
        if self.walls is None or not go:
            return out
        from .crowdpeds import CrowdSim
        from .walkerspace import off_facade
        try:
            pos = [self.peds[i].pos for i, _c in go]
            dist, dt = self.walls.distance(pos), self.walls.distance([c[1] for _i, c in go])
            free = [bool(d[0] <= 1e-9 or (e[0] < CrowdSim.DOOR_M and
                                          math.hypot(c[1][0] - p[0], c[1][1] - p[1]) < 3.0))
                    for d, e, p, (_i, c) in zip(dist, dt, pos, go)]
            road = self.road.distance(pos)[:, 0] if self.road is not None else None
            skip = [f or self._on_crossing(self.peds[i]) for f, (i, _c) in zip(free, go)]
            out = off_facade(out, dist, road, skip, CrowdSim.FACADE_M, CrowdSim.FACADE_OUT)
            return self.walls.wall(out, pos, free, margin=CrowdSim.FACADE_M, others=people(others))
        except Exception:  # noqa: BLE001 - a refinement: never stop the crowd for it
            return out

    def _detour(self, p, target):
        """target turned by p's detour (_held) while it lasts, 2 m ahead that way; else target."""
        d = p.det
        ex, ey = target[0] - p.pos[0], target[1] - p.pos[1]
        p.aim = (ex, ey)
        if d is not None and self.t >= d[1] > self.t - 0.5 and p.det_ang is not None and p.looks < LOOKS:
            # a way round found by looking has run out: it looks again before it turns back into what held it
            ang = self.look(p, p.det_ang) if self.look is not None else None
            if ang:
                p.det_ang, p.looks, d = ang, p.looks + 1, (d[0], self.t + LOOK_S, d[2])
                p.det = d
        if d is None or self.t >= d[1]:
            return target
        n = math.hypot(ex, ey)
        if n < 1e-6:
            return target
        a = math.radians(p.det_ang if p.det_ang is not None else
                         DETOUR_DEG[d[0]] * (-1.0 if self.keep_left else 1.0))
        c, s = math.cos(a), math.sin(a)
        return p.pos[0] + (ex * c - ey * s) / n * 2.0, p.pos[1] + (ex * s + ey * c) / n * 2.0

    def _behind_standing(self, p, c):
        """Whether someone stands within PAUSE_NEAR_M in the way of p, told c and not on the crossing yet."""
        if p.state in ("cross", "photo") and p.kerb_t is not None:
            return False
        ux, uy = p.aim if p.aim is not None and math.hypot(*p.aim) > 1e-6 else c[1]
        n = math.hypot(ux, uy) or 1.0
        for q in self.peds:
            if q is p or q.state == "gone" or math.hypot(*q.vel) > HELD_MPS:
                continue
            dx, dy = q.pos[0] - p.pos[0], q.pos[1] - p.pos[1]
            d = math.hypot(dx, dy)
            if 1e-6 < d <= PAUSE_NEAR_M and (dx * ux + dy * uy) >= PAUSE_COS * d * n:
                return True
        return False

    def _held(self, cmds, t):
        """Walkers told to walk that do not get on (CARLA holds them: HELD_BLOCK_S): the next detour (_detour), and
        after every one of them _give_way. Standing on purpose (or walking slower than HELD_MPS) clears it."""
        for i, c in cmds.items():
            p = self.peds[i]
            if c[0] != "walk" or c[2] < HELD_MPS:
                p.stuck = None
                continue
            # on its way, not only moved: one pressed against a planter crept 0.6 m sideways along it for 3 s before it
            # looked for a way round (Town10, 2026-12-25)
            mx, my = (p.pos[0] - p.stuck[0], p.pos[1] - p.stuck[1]) if p.stuck is not None else (0.0, 0.0)
            on = mx * c[1][0] + my * c[1][1]
            if p.stuck is None or on > HELD_MOVE_M or math.hypot(mx, my) > HELD_SLIDE_M:
                if p.stuck is not None and p.det is not None and t < p.det[1] + 0.5:
                    p.det_ok = p.det[0]                 # got on that way: tried first next time
                p.stuck = (p.pos[0], p.pos[1], t)
                continue
            if t - p.stuck[2] < HELD_BLOCK_S:
                continue
            p.stuck = (p.pos[0], p.pos[1], t)
            p.paused = not p.paused and self._behind_standing(p, c)
            if p.paused:
                p.pause = t + PAUSE_S
                continue
            if p.det is None or t >= p.det[1] + DETOUR_S:          # held again after a while: a new round
                idx, tried = (p.det_ok if p.det_ok is not None else 0), 0
            else:
                idx, tried = (p.det[0] + 1) % len(DETOUR_DEG), p.det[2] + 1
            if tried >= len(DETOUR_DEG):
                p.det = None
                self._give_way(p, t)
                continue
            p.det = (idx, t + DETOUR_S, tried)
            # the way it sees first; held on that one too (by what no ray shows), a fixed angle
            p.looks, p.det_ang = 0, (self.look(p) or None) if self.look is not None and tried % 2 == 0 else None

    def _give_way(self, p, t):
        """p tried every detour and is still held: one going to its waiting spot takes the nearest other free spot
        (none: waits where it is, its spot freed); one on its way in or out gives that path point up; a group
        member waits HELD_S. A crosser on the road goes on trying."""
        if p.state in ("cross", "photo"):
            return
        where = f"{p.pos[0]:.1f}, {p.pos[1]:.1f}"
        to_spot = p.state in ("toslot", "queue") or (p.lead is not None and p.lead.state in ("toslot", "queue"))
        if to_spot and self._other_slot(p):
            what = "takes another waiting spot"
            if p.lead is None:
                p.state, p.path, p.path_i, p.prog, p.slot_prog = "toslot", [self._slot_xy(p)], 0, None, None
        elif to_spot:
            self._free_slot(p)
            what = "waits where it is"
            if p.lead is None:
                p.state, p.queued_t = "queue", t
            else:
                p.held_until = t + HELD_S
        elif p.lead is None and p.state in ("approach", "leave") and p.path_i < len(p.path):
            p.path_i, p.prog, p.held_until = p.path_i + 1, None, t + 1.0
            what = "gives that path point up"
        else:
            p.held_until = t + HELD_S
            what = f"waits {HELD_S:.0f} s"
        self.events.append(("crossing_held", f"walker {p.i} ({p.state}) held at {where} after every way round: {what}"))

    def _respot(self, p):
        """p, kept from its waiting spot, takes a free one within RESPOT_M (at most RESPOT times a wait). Those who
        stayed where they gave up stood in the way behind the crowd for the whole red (Shibuya, 2026-12-24)."""
        if p.respot >= RESPOT or not self._other_slot(p, RESPOT_M):
            return False
        p.respot, p.slot_prog = p.respot + 1, None
        return True

    def _other_slot(self, p, within=None):
        """p takes the free waiting spot of its corner nearest to where it stands, not the one it has (within: at most
        this far, and nobody standing on it). False: none."""
        if p.leg is None or p.end is None:
            return False
        site, own = self.sites[p.site], self.owner[p.site]
        order = site.order.get((p.end.k, p.leg.k))
        order = order if order is not None else site.order.get(p.end.k, ())
        free = [i for i in order if i not in own and i != p.slot]
        if within is not None:
            g = getattr(self, "_dgrid", None)
            near = [i for i in free if math.hypot(site.slots[i][0] - p.pos[0], site.slots[i][1] - p.pos[1]) <= within]
            free = [i for i in near if g is None or not any(
                q[3] != p.i and math.hypot(q[0] - site.slots[i][0], q[1] - site.slots[i][1]) <= TAKEN_M
                for q in g.near(site.slots[i][0], site.slots[i][1]))]
        if not free:
            return False
        i = min(free, key=lambda i: (site.slots[i][0] - p.pos[0]) ** 2 + (site.slots[i][1] - p.pos[1]) ** 2)
        self._free_slot(p)
        own[i], p.slot = p.i, i
        return True

    def _off_road(self, p, margin=WALL_M, deep=0.0):
        """Where p must step to first when it stands on, or within margin m of, CARLA's carriageway (SPOT_ROAD_M off
        it, the nearest way), else None. A walker to its spot held by the corner's crowd waited where it stood, and
        one did on the road beside the corner (2026-12-13 twin_shibuya: at 16.3, 8.0 for the whole last cut, in front
        of the taxi on its green). Remembered per walker while it stays within 0.1 m."""
        if self.road is None:
            return None
        key = (round(p.pos[0], 1), round(p.pos[1], 1), margin, deep)
        memo = getattr(p, "_offroad", None)
        if memo is not None and memo[0] == key:
            return memo[1]
        try:
            off = self.road.off(p.pos[0], p.pos[1], SPOT_ROAD_M) if self.road.on(p.pos[0], p.pos[1], margin) else None
            if off is not None and deep > 0.0 and \
                    math.hypot(off[0] - p.pos[0], off[1] - p.pos[1]) - SPOT_ROAD_M < deep:
                off = None                  # at the kerb's edge, not out on the road
        except Exception:  # noqa: BLE001 - no answer: as it was
            off = None
        p._offroad = (key, off)
        return off

    def _on_crossing(self, p):
        """Whether p is exempt from the road wall: crossing its leg (from its spot onto the band, across it), in its
        last APPROACH_KERB_M to the kerb end it starts across from, or on its way over a side street at its corner
        (_side_street; a group member with its leader). Everyone else (to a spot, queueing, leaving) keeps off the
        carriageway, and one on it walks off it first."""
        if p.state in ("cross", "photo"):
            return True
        if p.state == "approach" and p.end is not None and p.path_i >= len(p.path) - 1 and \
                math.hypot(p.end.p[0] - p.pos[0], p.end.p[1] - p.pos[1]) < APPROACH_KERB_M:
            return True
        return p.state in ("approach", "leave", "toslot") and self._side_street(p if p.lead is None else p.lead)

    def _side_street(self, p):
        """Whether p's way to its next path point crosses a side street at its corner (the stretch from its last
        point, or from where it set out to this one, crosses at most SIDE_STREET_M of carriageway within SIDE_NEAR_M
        of one of its site's kerb ends): it crosses, as people do there (and a car turning in gives way), instead
        of standing at the kerb for good (2026-12-13 twin_shibuya: walkers leaving a corner over the 6.5 m street
        between its kerb ends stood at its edge, pressed into the crowd waiting there, for 23-30 s)."""
        if self.road is None or p.path_i >= len(p.path):
            return False
        key = (id(p.path), p.path_i)
        memo = p._sidex
        if memo is not None and memo[0] == key:
            return memo[1]
        b = p.path[p.path_i]
        a = p.path[p.path_i - 1] if p.path_i > 0 else p.pos
        side = False
        try:
            mid = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
            if any(math.hypot(e.p[0] - mid[0], e.p[1] - mid[1]) < SIDE_NEAR_M for e in self.sites[p.site].ends):
                c = self.road.crossed(a, b)
                side = 0.0 < c <= SIDE_STREET_M and (c >= SIDE_MIN_M or self.road.on(b[0], b[1]) or
                                                      (p.path_i > 0 and self.road.on(a[0], a[1])))
        except Exception:  # noqa: BLE001 - no answer: held by the wall as before
            side = False
        p._sidex = (key, side)
        return side

    def _gid(self, p):
        """p's group id among all walkers (the kerb crowd's ids are below 100000), -1 alone."""
        if p.lead is not None:
            return 100000 + p.lead.i
        return 100000 + p.i if self.members.get(p.i) else -1

    def _phase_edge(self, key, walking, t):
        rec = self.phase.get(key)
        k = key[0]
        site = self.sites[k]
        if walking and rec is None:
            queued = [p for p in self.peds if p.site == k and p.state in ("queue", "toslot") and
                      (len(key) == 1 or p.leg.k == key[1])]
            by_corner = {}
            for p in queued:
                by_corner[p.end.corner] = by_corner.get(p.end.corner, 0) + 1
            self.phase[key] = {"site": k, "kind": site.kind, "name": site.name + ("" if len(key) == 1 else
                                                                                   f" leg {key[1]}"),
                               "t_start": t, "queued": len(queued), "queue_by_corner": by_corner, "crossers": 0,
                               "diagonal": 0, "in_view_max": 0, "in_view_sum": 0, "in_view_n": 0,
                               "late_runners": 0, "red": 0}
            for p in queued:                               # the wave: the front first, the start ripples back
                p.wait_new, p.wave = False, True
                if p.lead is not None:
                    continue
                sl = site.slots[p.slot] if p.slot is not None else (0, 0, 0, ROWS_BEHIND, ARM_M)
                p.start_at = t + _lognormal(self.rng, p.react) + ROW_DELAY_S * sl[3] + START_WAVE_S * sl[4]
        elif not walking and rec is not None:
            rec["t_end"] = t
            rec["crossing_s"] = sorted(c["s"] for c in self.crossings if c["site"] == k and
                                       c["t_start"] >= rec["t_start"] - 0.01 and not c["red"] and
                                       (len(key) == 1 or c["leg_k"] == key[1]))
            self.phases.append(rec)
            del self.phase[key]

    def _gap(self, p, moving=False):
        """No vehicle reaches p's crossing line within the HCM critical gap (crowdpeds.gap_ok); vehicles read once
        a step. moving: only vehicles that move count, for the start of a walk: a walker waits for the last car still
        crossing its leg (one that cleared the box after its amber) and goes round a standing one, as on its green
        at crowdpeds' crossings (2026-12-12 twin_shibuya_scramble: the first walkers of the wave stepped out 0.6 s in
        front of a car leaving the box at 15 km/h)."""
        if self._vehicles is None:
            return True
        if self._vlist is None:
            self._vlist = self._vehicles()
        from .crowdpeds import critical_gap, gap_ok
        vl = [v for v in self._vlist if math.hypot(v[2], v[3]) >= MOVING_MPS] if moving else self._vlist
        if not vl:
            return True
        a, b = self._leg_ends(p)
        return gap_ok(a, b, vl, critical_gap(p.leg.length, p.v0), marked=True)

    def _progress(self, q):
        """q's speed along its leg as a share of its own pace (0..1)."""
        a, b = self._leg_ends(q)
        L = math.hypot(b[0] - a[0], b[1] - a[1]) or 1.0
        along = (q.vel[0] * (b[0] - a[0]) + q.vel[1] * (b[1] - a[1])) / L
        return max(0.0, min(1.0, along / max(0.3, q.v0)))

    def _can_make(self, p, remaining):
        """Whether p, starting now, gets across before the cars' green at a brisk pace (1.2 x its own, at most its
        run): who cannot does not start (the slowest of a group sets its pace). Who came later judges by the pace
        the crowd on the road moves now (a dense box is slower); who waited at the kerb when the walk began starts
        with the wave at its own pace: the wave just setting off reads as a slow crowd (2026-12-18 twin_shibuya: a
        pair at the back of the W corner's 38 m diagonal read the crowd at half its pace, never started, and stood
        through every walk while the crossers squeezed past it, four of them stuck there)."""
        a, b = self._leg_ends(p)
        dist = math.hypot(b[0] - p.pos[0], b[1] - p.pos[1])
        v = min(min(q.vmax for q in self.group(p)), 1.2 * min(q.v0 for q in self.group(p)))
        if not (p.lead or p).wave:
            v *= self.pace.get(p.site, 1.0)
        return dist / max(0.3, v) <= remaining - 1.5

    def _cross_start(self, p, t, why="walk"):
        group = self.group(p)
        for q in group:
            self._free_slot(q)
            q.state, q.start_at, q.kerb_t, q.started_in, q.face = "cross", None, None, why, None
            q.wave = False
        rec = self.phase.get(self.key(p.site, p.leg))
        if why == "red":
            self.events.append(("crossing_red", f"walker {p.i} ({p.kind}) starts across a {p.leg.kind} leg on red "
                                                f"at site {p.site}"))
            for r in self.phase.values():
                if r["site"] == p.site:
                    r["red"] += len(group)
        elif rec is not None:
            rec["crossers"] += len(group)
            rec["diagonal"] += len(group) * (p.leg.kind == "diagonal")
            rec["late_runners"] += len(group) * (why == "late")

    def _leader(self, p, t, st, grid, vehicles, hidden):
        stg, remaining = st
        if p.state == "toslot" and (self._blocked_on_the_way(p, t) or
                                    (p.slot is not None and self._taken(p, self._slot_xy(p)))) or \
                p.state == "approach" and p.end is not None and p.leg is not None and \
                math.hypot(p.end.p[0] - p.pos[0], p.end.p[1] - p.pos[1]) < APPROACH_JOIN_M and \
                self._blocked_on_the_way(p, t):
            # (approach: kept from the corner by its waiting crowd, it joins the crowd's back; 2026-12-12: a walker
            # pushed 16 s at Shibuya's corner crowd on its way in)
            off = self._off_road(p)
            if off is not None:                     # never on the carriageway: back onto the pavement first
                p.path, p.path_i, p.slot_prog = [off] + list(p.path[p.path_i:]), 0, None
                return self._go(p, off, p.v0, grid)
            if self._respot(p):                     # a free spot beside it, out of the others' way
                p.state, p.path, p.path_i, p.prog = "toslot", [self._slot_xy(p)], 0, None
                return self._go(p, p.path[0], p.v0 * 0.8, grid)
            p.state, p.queued_t = "queue", t        # the waiting crowd stands between it and its spot: waits here
            return ("stand", p.face)
        if p.state in ("approach", "leave"):
            if p.held_until is not None:
                if t < p.held_until:
                    return ("stand", None)
                p.held_until, p.slot_prog = None, None             # and tries again
            elif self._blocked_on_the_way(p, t):
                # no closer to its next point for TOSLOT_STALL_S (out through a corner's waiting crowd, or in): it
                # waits HELD_S and tries again, instead of pushing (2026-12-12 Shibuya: walkers leaving a corner
                # pushed 7-9 s into the crowd waiting there for the walk)
                p.held_until = t + HELD_S
                return ("stand", None)
        if p.state in ("approach", "leave", "toslot"):
            while p.path_i < len(p.path) and (math.hypot(p.path[p.path_i][0] - p.pos[0],
                                                         p.path[p.path_i][1] - p.pos[1]) < 0.8 or self._stalled(p, t)
                                              or self._behind_prop(p)):
                p.path_i += 1
                p.prog = None
            if p.path_i >= len(p.path):
                return self._path_done(p, t, st, hidden)
            return self._go(p, p.path[p.path_i], p.v0 * (0.8 if p.state == "toslot" else 1.0), grid)
        if p.state == "queue":
            if stg == "walk" and not p.wait_new:
                if p.start_at is None:                     # its leg's walk began after it arrived
                    p.start_at = t + _lognormal(self.rng, p.react) * 0.5
                if t >= p.start_at and self._can_make(p, remaining) and self._gap(p, moving=True):
                    self._cross_start(p, t)
                    return self._cross(p, t, st, grid)
            elif stg == "gap":
                if p.start_at is None:
                    p.start_at = t + _lognormal(self.rng, p.react)
                if t >= p.start_at and self._gap(p):
                    self._cross_start(p, t, "gap")
                    return self._cross(p, t, st, grid)
            elif stg == "dont" and p.red and p.leg.kind != "diagonal" and t >= (p.red_at or 0.0):
                if self._gap(p):
                    p.red = False
                    self._cross_start(p, t, "red")
                    return self._cross(p, t, st, grid)
            else:
                p.start_at, p.wave = None, False
            return self._step_off_road(p, t, grid) or ("stand", p.face)
        if p.state in ("cross", "photo"):
            return self._cross(p, t, st, grid)
        return ("stand", None)

    def _stalled(self, p, t):
        """No closer to its next path point for STALL_S within STALL_NEAR_M of it (someone stands on it, a post, a
        facade): the point counts as reached (walkerspace; 2026-12-12 twin_shibuya: walkers pushed into a shop
        front at a pavement's end for the whole trial)."""
        if p.path_i >= len(p.path):
            return False
        tx, ty = p.path[p.path_i]
        d = math.hypot(tx - p.pos[0], ty - p.pos[1])
        if p.prog is None or p.prog[2] != p.path_i or d < p.prog[0] - 0.3:
            p.prog = (d, t, p.path_i)
            return False
        return d < STALL_NEAR_M and t - p.prog[1] > STALL_S

    def _lane_through_vehicle(self, p):
        """p's line across its leg passes within its body + CAR_KEEP_M of a standing vehicle's disc (a car stopped at
        the edge of a wide band): p takes the nearest lane of the leg's width that clears every one, it and its group
        (2026-12-12 twin_shibuya: two walkers on the outer edge of the 7 m east band walked into the taxi standing at
        its stop line and stood pressed against it for 34 s). True when it moved."""
        discs = [o for o in self.obstacles if len(o) > 5 and o[5] == 1.0]          # standing vehicles' discs
        if not discs:
            return False
        a0, b0 = p.leg.ends()
        if not p.from_a:
            a0, b0 = b0, a0
        L = math.hypot(b0[0] - a0[0], b0[1] - a0[1]) or 1.0
        ux, uy = (b0[0] - a0[0]) / L, (b0[1] - a0[1]) / L
        nx, ny = uy, -ux
        keep = CAR_KEEP_M + 0.25

        def clear(lane):
            ax, ay = a0[0] + nx * lane, a0[1] + ny * lane
            for o in discs:
                s_ = max(0.0, min(L, (o[0] - ax) * ux + (o[1] - ay) * uy))
                if math.hypot(o[0] - ax - ux * s_, o[1] - ay - uy * s_) < o[2] + keep:
                    return False
            return True
        if clear(p.lane):
            return False
        half = 0.95 * p.leg.width / 2.0
        steps = [k * 0.25 for k in range(1, int(2 * half / 0.25) + 2)]
        for d in steps:
            for lane in (p.lane - d, p.lane + d):
                if abs(lane) <= half and clear(lane):
                    p.lane = lane
                    for q in self.members.get(p.i, []):
                        q.lane = lane
                    return True
        return False

    def _taken(self, p, tgt):
        """Someone else stands on p's waiting spot tgt and p is within TAKEN_NEAR_M of it: p waits where it is
        (2026-12-12 twin_shibuya: a follower walked into a stranger on its spot at 0.3 m/s and stood 0.33 m from
        them, centre to centre, for 7 s)."""
        if math.hypot(tgt[0] - p.pos[0], tgt[1] - p.pos[1]) > TAKEN_NEAR_M:
            return False
        g = getattr(self, "_dgrid", None)
        if g is None:
            return False
        r2 = TAKEN_M * TAKEN_M
        return any(q[3] != p.i and (q[0] - tgt[0]) ** 2 + (q[1] - tgt[1]) ** 2 <= r2 for q in g.near(*tgt))

    def _step_off_road(self, p, t, grid):
        """A queueing walker standing on the carriageway (pushed out, thrown by physics) walks off it first; while
        the crowd waiting there stands between it and the pavement (no closer for OFF_STALL_S) it stands at the
        kerb's edge with them for HELD_S and tries again (crowd79 twin_shibuya 2026-12-17: a walker pushed 10 s
        into the crowd waiting at the north-west corner for the walk). None: not on the road."""
        off = self._off_road(p, 0.0, WALL_DEEP_M)
        if off is None:
            p._off_wait = None
            return None
        w = p._off_wait
        if w is not None:
            if t < w:
                return ("stand", p.face)
            p._off_wait, p.slot_prog = None, None
        elif self._blocked_on_the_way(p, t, off, OFF_STALL_S):
            p._off_wait = t + HELD_S
            return ("stand", p.face)
        return self._go(p, off, p.v0 * 0.8, grid)

    def _blocked_on_the_way(self, p, t, target=None, stall=TOSLOT_STALL_S):
        """On its way to a waiting spot (target, else its path's point), no closer to it for TOSLOT_STALL_S however
        far it is (2026-12-12 twin_shibuya: a walker pushed 31 s at a corner's dense waiting crowd towards a spot
        inside it)."""
        if target is None and not p.path:
            return False
        tx, ty = target if target is not None else p.path[min(p.path_i, len(p.path) - 1)]
        d = math.hypot(tx - p.pos[0], ty - p.pos[1])
        best = p.slot_prog
        if best is None or best[0] != (tx, ty) or d < best[1] - 0.3:
            p.slot_prog = ((tx, ty), d, t)
            return False
        return t - best[2] > stall

    def _free_start(self, xy, me):
        """Whether no other walker stands within START_GAP_M of xy (a start, a re-plan: never on top of another)."""
        for q in self.peds:
            if q is not me and q.state != "gone" and q.lead is not me and \
                    (q.pos[0] - xy[0]) ** 2 + (q.pos[1] - xy[1]) ** 2 < START_GAP_M ** 2:
                return False
        for o in self.extra_others or ():
            if (o[0] - xy[0]) ** 2 + (o[1] - xy[1]) ** 2 < START_GAP_M ** 2:
                return False
        return True

    def _path_done(self, p, t, st, hidden):
        stg, remaining = st
        if p.state == "approach":              # at the kerb end: cross now if the walk shows, else take a spot
            a, b = self._leg_ends(p)
            need = math.hypot(b[0] - p.pos[0], b[1] - p.pos[1]) / p.vmax
            walk_left = remaining - self.tim(p.site)["clear_s"] - self.tim(p.site)["flash_s"]
            if stg == "walk" and walk_left > 2.0 and self._can_make(p, remaining) and self._gap(p, moving=True):
                self._cross_start(p, t)
                return self._cross(p, t, st, None)
            if stg == "flash" and p.kind not in ("older", "family") and self.rng.random() < 0.2 and \
                    need / 0.8 < remaining - 1.0 and self._gap(p, moving=True):
                self._cross_start(p, t, "late")
                return self._cross(p, t, st, None)
            p.face = self._leg_yaw(p)
            if stg != "walk" and self.jay > 0 and self.rng.random() < self.jay:
                p.red, p.red_at = True, t + self.rng.uniform(4.0, 12.0)
            if self._take_slot(p):
                p.state, p.path, p.path_i = "toslot", self._paved(p, [self._slot_xy(p)]), 0
                for q in self.members.get(p.i, []):
                    self._take_slot(q, near=self._slot_xy(p))
                return ("stand", p.face)
            off = self._off_road(p)
            if off is not None:                     # never on the carriageway: back onto the pavement first
                p.path, p.path_i = [off], 0
                return self._go(p, off, p.v0, None)
            p.state, p.queued_t = "queue", t        # no spot left: waits where it is
            return ("stand", p.face)
        if p.state == "toslot":
            p.state, p.queued_t = "queue", t
            return ("stand", p.face)
        # left: back into the crowd's supply, vanishing and reappearing only where nobody sees it; else it turns
        # and walks back to the corner it came from (a pavement has people going both ways)
        if hidden is None or hidden(*p.pos):
            for _ in range(3):
                old, path = p.pos, p.path
                self._new_approach(p)
                if hidden is None or all(hidden(*q.pos) for q in self.group(p)):     # its friends start beside it
                    nxt = p.path[min(1, len(p.path) - 1)]
                    yaw = math.degrees(math.atan2(nxt[1] - p.pos[1], nxt[0] - p.pos[0]))
                    return ("teleport", p.pos[0], p.pos[1], yaw)
                p.pos, p.path = old, path
        corner = p.loiter if isinstance(p.loiter, int) and not isinstance(p.loiter, bool) else p.end.corner
        back = list(reversed(p.path))
        self._choose_leg(p, corner)
        self._reset(p)
        p.path, p.path_i, p.state = back, 1, "approach"
        for q in self.members.get(p.i, []):
            self._reset(q)
            q.state = "approach"
        return self._go(p, back[min(1, len(back) - 1)], p.v0, None)

    def _cross(self, p, t, st, grid):
        stg, remaining = st
        a, b = self._leg_ends(p)
        ux, uy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(ux, uy) or 1.0
        ux, uy = ux / L, uy / L
        s = (p.pos[0] - a[0]) * ux + (p.pos[1] - a[1]) * uy
        if s >= 0.0 and p.kerb_t is None:
            p.kerb_t = t
        if s >= L - 0.6 or math.hypot(b[0] - p.pos[0], b[1] - p.pos[1]) < 0.8:
            return self._arrive(p, t)
        if s >= L - ARRIVE_NEAR_M and self._blocked_on_the_way(p, t, b):
            return self._arrive(p, t)                # the far kerb's crowd stands on its end point: across anyway
        if p.lead is None and s < 1.0 and self._lane_through_vehicle(p):
            a, b = self._leg_ends(p)                 # its line ran through a car standing at the band's edge
        if p.lead is None and self._blocked_on_the_way(p, t, b):
            # no closer to its far kerb for TOSLOT_STALL_S (a corner's crowd in the way): it tries another line
            # through it (keep_lane: on its band's side, mostly) (2026-12-12 twin_shibuya: a diagonal crosser pushed 35 s
            # into the crowd at its corner on one line)
            # (on its keep side always: a held crowd that redrew its lines over the whole band lost its lanes, the
            # counterflow mixing again once peds77's walkers stopped pushing into those standing in front)
            p.lane = math.copysign(abs(keep_lane(p.leg.width / 2.0, self.keep_left, self.rng)),
                                   1.0 if self.keep_left else -1.0)
            for q in self.members.get(p.i, []):
                q.lane = p.lane
            a, b = self._leg_ends(p)
        if p.kerb_t is not None and t - p.kerb_t > 3.0 * L / max(0.5, p.v0) + 15.0:
            self.events.append(("crossing_stuck", f"walker {p.i} on a {p.leg.kind} leg for {t - p.kerb_t:.0f} s at "
                                                  f"{p.pos[0]:.1f}, {p.pos[1]:.1f}"))
            p.ran = True
            return self._arrive(p, t, stuck=True)
        v = p.v0
        if p.state == "photo":
            if t < p.photo_until and stg == "walk":
                return ("stand", p.face)
            p.state, p.face = "cross", None
        walk_left = remaining - self.tim(p.site)["clear_s"] - self.tim(p.site)["flash_s"]
        if p.photo and not p.photo_done and stg == "walk" and 0.35 * L <= s <= 0.65 * L and walk_left > 12.0:
            p.photo_done = True
            p.state, p.photo_until = "photo", t + self.rng.uniform(2.5, 6.0)
            p.face = math.degrees(math.atan2(-uy, -ux)) + self.rng.uniform(-60.0, 60.0)
            self.events.append(("crossing_photo", f"walker {p.i} stops {p.photo_until - t:.1f} s mid-crossing for "
                                                  f"a photo"))
            return ("stand", p.face)
        left_m = max(0.0, L - s)
        if stg == "gap":
            pass
        elif stg in ("walk", "flash", "clear"):        # the distance left must fit in the red left
            need = left_m / max(0.5, remaining - 0.3)
            pace = self.pace.get(p.site, 1.0)          # the crowd gets on at this share of what it is told
            if need > v * pace * 0.95:
                v = min(p.vmax, max(v, need * 1.1 / max(PACE_MIN, pace)))
                p.ran = p.ran or v > 1.25 * p.v0
        elif p.started_in != "red":                   # caught by the cars' green: hurry off
            v = min(p.vmax, 1.4 * p.v0)
            p.ran = True
        else:
            v = min(p.vmax, 1.15 * p.v0)              # crossing on red: briskly
        # a dense crowd walks slower, hurrying or not (Weidmann 1993's speed-density relation)
        v *= weidmann(self.density(p))
        # towards its lane line, gently: the farther off it the farther ahead it aims (a walker from the end of the
        # waiting crowd drifts into its band over the crossing instead of cutting across the others at the kerb)
        sd = (p.pos[0] - a[0]) * uy - (p.pos[1] - a[1]) * ux       # left of its lane line (_leg_ends' normal)
        off = abs(sd)
        if abs(sd + p.lane) > p.leg.width / 2.0 + BAND_SLACK_M:
            # pushed off its band (the crowd's counterflow): straight back onto it, not on a long slant past its edge
            # (2026-12-13 twin_shibuya: crossers pushed 6 m east of Shibuya's east band aimed at its far end along a
            # line through the taxi standing at the stop line beside the band, walked into its side and fell)
            off = 0.0
        ahead = min(L, max(0.0, s) + LANE_AIM_M + LANE_DRIFT * off)
        return self._go(p, (a[0] + ux * ahead, a[1] + uy * ahead), v, grid)

    def _arrive(self, p, t, stuck=False):
        k0 = p.kerb_t if p.kerb_t is not None else t
        self.crossings.append({"site": p.site, "kind": self.sites[p.site].kind, "leg": p.leg.kind, "leg_k": p.leg.k,
                               "walker": p.i, "who": p.kind, "t_start": round(k0, 2), "t_end": round(t, 2),
                               "s": round(t - k0, 2), "length_m": round(p.leg.length, 1), "ran": p.ran,
                               "red": p.started_in == "red", "late": p.started_in == "late", "photo": p.photo_done,
                               "group": len(self.group(p)), "stuck": stuck})
        for q in self.members.get(p.i, []):            # its friends still on the road finish crossing first
            if q.state == "cross" and q.leg is p.leg:
                (ax, ay), (bx, by) = self._leg_ends(q)     # (kept: its leg becomes its leader's next one)
                n = math.hypot(bx - ax, by - ay) or 1.0
                q.land = (bx, by, t + LAND_S, (bx - ax) / n, (by - ay) / n)
        dest = p.leg.b if p.from_a else p.leg.a
        site = self.sites[p.site]
        if self.rng.random() >= LEAVE_SHARE and self._chain(p, dest, t):
            return ("stand", p.face)
        e = self.rng.choice(site.corners[dest.corner])
        p.path = self._paved(p, way_along(e, self.rng.uniform(*LEAVE_M)))
        p.path_i, p.state, p.loiter = 0, "leave", dest.corner
        for q in self.members.get(p.i, []):
            q.state = "leave"
        return self._go(p, p.path[0], p.v0, None)

    def _paved(self, p, pts):
        """pts, preceded by the way to their first point along the pavement when the straight line there (over
        PAVE_FROM_M) runs along the carriageway's edge: that line every metre (a walker pushed aside by a corner's
        crowd steers back to it, instead of aiming at a point 20 m off), each point moved off the carriageway
        (Site.arm_fix) when that takes at most PAVE_SHIFT_M (else the line crosses a road there, and does so
        straight); pts unchanged when the line keeps off it (every metre everywhere: the corner crowds' close
        pairs rose by a sixth in the kinematic runs, walkers holding to their lines through them). A corner's two
        kerb ends can lie 22 m apart along its kerb (2026-12-13 twin_shibuya: walkers who had crossed to one walked
        to the other, to leave by its pavement or to queue for the next leg there, 1-2.5 m out on CARLA's road
        round the waiting crowd, in front of the taxi released on its green)."""
        if not pts:
            return pts
        a, b = tuple(p.pos[:2]), tuple(pts[0][:2])
        if math.hypot(b[0] - a[0], b[1] - a[1]) < PAVE_FROM_M:
            return pts
        fix = self.sites[p.site].arm_fix
        if fix is None:
            return pts
        line = fix_arm([a, b], lambda x, y: (x, y))[1:-1]
        out, moved = [], False
        for x, y in line:
            q = fix(x, y)
            d = math.hypot(q[0] - x, q[1] - y)
            moved |= 1e-6 < d <= PAVE_SHIFT_M
            out.append(q if d <= PAVE_SHIFT_M else (x, y))
        return out + list(pts) if moved else pts

    def _chain(self, p, dest, t):
        """p goes on across another leg of the corner it reached, at the next walk: to a waiting spot there."""
        site = self.sites[p.site]
        crossed = p.leg
        opts = [(lg, fa) for lg, fa in site.legs_from.get(dest.corner, ()) if lg is not crossed]
        if not opts:
            return False
        lg, from_a = self.rng.choices(opts, weights=[leg_weight(o, site.legs) for o, _ in opts])[0]
        p.leg, p.from_a = lg, from_a
        p.end = lg.a if from_a else lg.b
        p.lane = keep_lane(lg.width / 2.0, self.keep_left, self.rng)
        for q in self.members.get(p.i, []):
            q.leg, q.from_a, q.end, q.lane = p.leg, p.from_a, p.end, p.lane
        if not self._take_slot(p):
            return False
        self._reset(p)
        p.state, p.path, p.path_i, p.wait_new = "toslot", self._paved(p, [self._slot_xy(p)]), 0, True
        p.face = self._leg_yaw(p)
        for q in self.members.get(p.i, []):
            self._reset(q)
            self._take_slot(q, near=self._slot_xy(p))
        return True

    def density(self, p):
        """Other walkers per m2 within DENSITY_R_M of p (p and its own group not counted), this step."""
        g = getattr(self, "_dgrid", None)
        if g is None:
            return 0.0
        r2 = DENSITY_R_M * DENSITY_R_M
        gid = self._gid(p)
        # strangers only: a group walking abreast is not a crowd (its members alone gave ~0.4 per m2 and slowed it)
        n = sum(1 for q in g.near(*p.pos) if q[3] != p.i and (gid < 0 or q[2] != gid)
                and (q[0] - p.pos[0]) ** 2 + (q[1] - p.pos[1]) ** 2 <= r2)
        return n / (math.pi * r2)

    def _go(self, p, target, v, grid):
        """A walk towards target at v: steered with everyone else's in one go at the end of step()."""
        return ("go", (float(target[0]), float(target[1])), float(v), 1.25 if p.umbrella else SPACING_M)

    def _land_xy(self, p):
        """Where p, still on the road, steps onto the far kerb: its landing, or beside it when someone stands there (its
        leader waiting for the next walk did, and it stood in the road behind them)."""
        x, y, _until, ux, uy = p.land
        # onto the pavement, not only past the crossing's end: at a Town10 corner that end lies 0.5 m short of the kerb,
        # and a friend stood turning on it in the road until the 15 s were up (2026-12-25)
        deep = LAND_IN_M
        while self.road is not None and deep < LAND_FAR_M and self.road.on(x + ux * deep, y + uy * deep, LAND_IN_M / 2):
            deep += 0.5
        if deep >= LAND_FAR_M:
            deep = LAND_IN_M
        side = 1.0 if (x - p.pos[0]) * uy - (y - p.pos[1]) * ux < 0 else -1.0       # its own side of them first
        for off in (0.0, 1.0, -1.0, 2.0, -2.0, 3.0, -3.0):
            q = x + uy * off * side + ux * deep, y - ux * off * side + uy * deep
            if not self._taken(p, q) and not self._taken(p, (q[0] - ux * deep, q[1] - uy * deep)):
                return q
        return x + ux * deep, y + uy * deep

    def _follower(self, p, grid):
        L = p.lead
        if p.held_until is not None:                # held where it stood after every way round (_give_way)
            if self.t < p.held_until:
                return ("stand", None)
            p.held_until = None
        if p.land is not None:
            # its leader has crossed: over the rest of the road to the same kerb, not off it the nearest way, which
            # was often back (2026-12-24 Shibuya: a friend 5 m short of the kerb went back and stood 110 s across the
            # street from her leader; three others circled on the road, a bus standing for them)
            if self.t < p.land[2] and self.road is not None and self.road.on(p.pos[0], p.pos[1], 0.0):
                p.state = "cross"
                return self._go(p, self._land_xy(p), min(p.vmax, max(L.v0, 1.1 * p.v0)), grid)
            p.land = None
        if L.state in ("queue", "toslot"):          # waits beside its leader: its own spot, else next to it
            p.state = "queue"
            off = self._step_off_road(p, self.t, grid)
            if off is not None:                     # never along the carriageway to it: onto the pavement first
                return off if off[0] == "go" else ("stand", L.face)
            tgt = self._slot_xy(p) if p.slot is not None else self._offset_xy(p, L)
            if self.road is not None and p.slot is None:
                try:                                # beside a leader at the kerb's edge: not out on the road
                    if self.road.on(tgt[0], tgt[1], WALL_M):
                        tgt = self.road.off(tgt[0], tgt[1], SPOT_ROAD_M)
                except Exception:  # noqa: BLE001 - as it was
                    pass
            tgt = self._off_fixtures(tgt)
            if math.hypot(tgt[0] - p.pos[0], tgt[1] - p.pos[1]) < 0.5 or self._taken(p, tgt) or \
                    self._blocked_on_the_way(p, self.t, tgt):
                if math.hypot(tgt[0] - p.pos[0], tgt[1] - p.pos[1]) >= 0.5 and self._respot(p):
                    return self._go(p, self._slot_xy(p), p.v0 * 0.8, grid)
                if math.hypot(L.pos[0] - p.pos[0], L.pos[1] - p.pos[1]) > APART_M:     # far from its leader: tries
                    p.held_until, p.slot_prog = self.t + HELD_S, None                 # again, not for the whole red
                return ("stand", L.face)              # there, or kept from its spot by the crowd: waits here
            return self._go(p, tgt, p.v0 * 0.8, grid)
        if L.state == "photo":
            p.state = "cross"
            return ("stand", L.face)
        if L.state == "gone":
            p.state = "gone"
            return ("stand", None)
        p.state = L.state
        tx, ty = self._offset_xy(p, L)
        d = math.hypot(tx - p.pos[0], ty - p.pos[1])
        hidden = self._hidden
        if d > REJOIN_M and hidden is not None and hidden(*p.pos) and hidden(tx, ty):
            # left far behind (Shibuya 2026-12-05: two friends walked 60 m straight down the road and through the
            # scramble after their leader, the taxi drove through one): beside it again, unseen, on a free place
            # near its side (2026-12-18 c93: one put on a walker queueing there stood inside it for 4.2 s)
            # (the free place unseen too: one 1.2 m beside its unseen leader stood in the picture, twin_shibuya
            # 2026-12-24, 82 m in one tick)
            spot = self._free_spot(p, tx, ty)
            if spot is not None and hidden(*spot):
                hx, hy = self._heading(L)
                return ("teleport", spot[0], spot[1], math.degrees(math.atan2(hy, hx)))
        if d > 3.5:                                    # fallen behind: on the leader's trail
            hx, hy = self._heading(L)
            tx, ty = L.pos[0] - hx, L.pos[1] - hy
            d = math.hypot(tx - p.pos[0], ty - p.pos[1])
        lv = math.hypot(*L.vel)
        if lv < 0.2 and (d < 0.3 or self._blocked_on_the_way(p, self.t, (tx, ty))):
            # beside its standing leader, or kept from that spot (someone stands there, a post) for TOSLOT_STALL_S:
            # it stands where it is (2026-12-13 twin_shibuya: a friend of a leader held at a corner pushed 20 s at
            # 0.6 m/s into the walker standing on its spot)
            return ("stand", None)
        return self._go(p, (tx, ty), min(max(L.vmax, p.vmax), lv + 0.8 * d), grid)

    def _heading(self, L):
        hx, hy = L.vel
        n = math.hypot(hx, hy)
        if n < 0.2:
            yaw = math.radians(L.face if L.face is not None else 0.0)
            return math.cos(yaw), math.sin(yaw)
        return hx / n, hy / n

    def _free_spot(self, p, x, y):
        """(x, y), else the nearest place round it (REJOIN_RINGS_M, 8 ways) at least REJOIN_CLEAR_M from every other
        walker (REJOIN_GROUP_M from its own group) and clear of the fixtures (_off_fixtures); None when there is none:
        p is not put down there."""
        L = p.lead
        others = [(q.pos, REJOIN_GROUP_M if L is not None and (q is L or q.lead is L) else REJOIN_CLEAR_M)
                  for q in self.peds if q is not p and q.state != "gone" and q.pos is not None]
        cands = [(x, y)] + [(x + r * math.cos(k * math.pi / 4.0), y + r * math.sin(k * math.pi / 4.0))
                            for r in REJOIN_RINGS_M for k in range(8)]
        indoors = [False] * len(cands)
        if self.walls is not None:
            try:
                indoors = [bool(d <= 0.2) for d in self.walls.distance(cands)[:, 0]]
            except Exception:  # noqa: BLE001 - a refinement: any spot
                pass
        for (cx, cy), house in zip(cands, indoors):
            if house:
                continue
            fx, fy = self._off_fixtures((cx, cy))
            if math.hypot(fx - cx, fy - cy) > 1e-6:
                continue
            if all((o[0] - cx) ** 2 + (o[1] - cy) ** 2 >= r * r for o, r in others):
                return cx, cy
        return None

    def _off_fixtures(self, tgt):
        """A spot beside a leader closer to a pole, sign or bollard than walkers keep from one (its fixture disc:
        FIX_KEEP_M beyond its edge, plus a body): moved straight out from it to that distance, where the walker can
        stand (2026-12-17 twin_shibuya: a friend whose spot beside its waiting leader fell on the SE corner's pole
        crept round the pole at 0.1-0.4 m/s for 9 s and never got there)."""
        x, y = float(tgt[0]), float(tgt[1])
        for o in [*self.fixtures, *fixture_discs(self._props_near([tgt]))]:
            fx, fy, r = o[0], o[1], o[9]
            need = r + FIX_KEEP_M + FIX_BODY_M
            dx, dy = x - fx, y - fy
            d = math.hypot(dx, dy)
            if d < need:
                ux, uy = (dx / d, dy / d) if d > 1e-6 else (1.0, 0.0)
                x, y = fx + ux * need, fy + uy * need
        return x, y

    def _offset_xy(self, p, L):
        hx, hy = self._heading(L)
        right, back = p.off
        # CARLA's y points right of x: right of heading (hx, hy) is (-hy, hx)
        return L.pos[0] - hx * back - hy * right, L.pos[1] - hy * back + hx * right

    def _view_count(self, viewers):
        if not viewers:
            return
        for rec in self.phase.values():
            best = 0
            for vx, vy, yaw in viewers:
                c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
                n = 0
                for p in self.peds:
                    if p.site != rec["site"] or p.state not in ("cross", "photo"):
                        continue
                    dx, dy = p.pos[0] - vx, p.pos[1] - vy
                    d = math.hypot(dx, dy)
                    if 0.5 < d <= VIEW_M and (dx * c + dy * s) / d >= math.cos(math.radians(VIEW_DEG)):
                        n += 1
                best = max(best, n)
            rec["in_view_max"] = max(rec["in_view_max"], best)
            rec["in_view_sum"] += best
            rec["in_view_n"] += 1

    def on_road(self):
        return [p.i for p in self.peds if p.state in ("cross", "photo")]

    def queues(self):
        """{site: walkers waiting now}."""
        out = {}
        for p in self.peds:
            if p.state in ("queue", "toslot"):
                out[p.site] = out.get(p.site, 0) + 1
        return out


ROWS_BEHIND = 3
NEAR_BPS = 3        # a walker's blueprint differs from the last NEAR_BPS given at its corner (and its group's)


def path_from(pts, dist):
    """The polyline from dist m along pts to its end."""
    out, left = [], dist
    for k, (a, b) in enumerate(zip(pts, pts[1:])):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if left <= seg:
            out = [point_along([a, b], left)] + list(pts[k + 1:])
            return out
        left -= seg
    return [pts[-1]] if pts else []


def polyline_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def phase_row(rec):
    """A crossing_phases.csv row from a finished walk-phase record."""
    cs = rec.get("crossing_s") or []

    def q(f):
        return round(cs[min(len(cs) - 1, int(f * len(cs)))], 1) if cs else ""
    return {"site": rec["site"], "kind": rec["kind"], "name": rec["name"], "t_start": round(rec["t_start"], 1),
            "t_end": round(rec.get("t_end", rec["t_start"]), 1), "queued_at_start": rec["queued"],
            "queue_by_corner": json.dumps(rec["queue_by_corner"]), "crossers": rec["crossers"],
            "diagonal": rec["diagonal"], "in_view_max": rec["in_view_max"],
            "in_view_mean": round(rec["in_view_sum"] / rec["in_view_n"], 1) if rec["in_view_n"] else "",
            "late_runners": rec["late_runners"], "red_crossers": rec.get("red", 0), "crossing_s_p10": q(0.1), "crossing_s_median": q(0.5),
            "crossing_s_p90": q(0.9), "arrived": len(cs)}


# --- the CARLA side ---------------------------------------------------------------------------------------------------

def turn_towards(yaw0, sx, sy, dt):
    """The heading (deg) of a walker moved by (sx, sy) in dt s without physics: towards its step at TURN_DPS at most
    from yaw0; yaw0 when it moves less than TURN_MIN_M (a heading from a step of millimetres is noise)."""
    if math.hypot(sx, sy) < TURN_MIN_M:
        return yaw0 if yaw0 is not None else 0.0
    want = math.degrees(math.atan2(sy, sx))
    if yaw0 is None:
        return want
    d = (want - yaw0 + 180.0) % 360.0 - 180.0
    lim = TURN_DPS * max(dt, 1e-3)
    return yaw0 + max(-lim, min(lim, d))


class CrossingCrowd:
    """Spawns the model's walkers (and the bicycles pushed beside them) and moves them with WalkerControl through
    the trial's batch. crowdpeds.CrowdSim owns it (sim.crossings) and steps it with its own walkers."""

    def __init__(self, world, model, signals, log=_log, seed=5):
        import carla
        self.carla, self.world, self.model, self.signals, self.log = carla, world, model, signals, log
        self.rng = random.Random(seed)
        self.actors = [None] * len(model.peds)
        self.bikes = {}
        self.not_vehicles = set()        # bicycle actor ids: not traffic
        self.send = None                 # (actor, WalkerControl) -> None
        self.queue = None                # a carla.command -> None (the tick's batch)
        self.viewers = None              # () -> [actors]: participants and cameras
        self.hidden = None               # (x, y, occluder) -> bool (living city; run.py), else livingcity.unseen
        self.keepout = None              # () -> [(path points, half width, ...)] (yielding.SumoYield.keepout; run.py)
        self.waiting = None              # () -> CARLA ids of vehicles waiting for walkers (yielding.SumoYield.waiting)
        self._views, self._views_t, self.t_now = [], None, 0.0
        self.vehicles = None             # () -> [(x, y, vx, vy)]
        self.poses = None                # the bridge's SUMO vehicle poses {id: (x, y, yaw, speed, hl, hw)}
        self.events = []
        self._last_t, self._csv, self._ph, self._st = None, None, None, None
        self._face = {}
        self._turn = {}                  # walker -> (facing it turns to, time it began)
        self._blocked = {}               # walker -> time it began to be blocked (step_out_of_the_way)
        self._z = {}                     # walker -> its height when last upright
        self._upr = {}                   # walker -> (time last stood up, times it tipped again soon after)
        self.uprighted = self.replaced = 0
        self._ground = None
        self.lod = True                  # far, unseen walkers moved without physics (LOD_M)
        self._lod = {}                   # walker -> its height above the ground while moved without physics
        self._lod_since = {}             # walker -> time it was first far and unseen
        self.dead_ids = set()            # actor ids whose controls came back "dead" (CrowdSim passes the bridge's)
        self._suspect = {}               # walker -> (time a vehicle passed within KILL_REACH_M, vehicle, gap, speed)
        self._still = {}                 # suspect -> time it began to stand still told to walk with physics on

    def start(self, on_spawn=None):
        carla = self.carla
        from .geo import nearest_waypoint
        lib = self.world.get_blueprint_library()
        walkers = sorted(lib.filter("walker.pedestrian.*"), key=lambda b: b.id)

        def age(b):
            return b.get_attribute("age").as_str() if b.has_attribute("age") else "adult"
        from .walkerlooks import allowed
        walkers = allowed(walkers)
        adults = [b for b in walkers if age(b) == "adult"] or walkers
        kids = [b for b in walkers if age(b) == "child"] or adults
        old = [b for b in walkers if age(b) in ("elderly", "old")] or adults
        bikes = [b for b in lib.filter("vehicle.*") if b.has_attribute("base_type") and
                 b.get_attribute("base_type").as_str().lower() == "bicycle"]
        cmap = self.world.get_map()
        zcache = {}

        def lane_z(x, y, hint=None):
            wp = nearest_waypoint(cmap, x, y, carla.LaneType.Any, z=hint, carla=carla)
            return wp.transform.location.z if wp is not None else None
        # the sites' height: the median of their kerb ends' lanes. The nearest lane asked at z = 0 can be one far
        # under a raised map (2026-12-13 twin_shibuya, 15 m up: three walkers spawned at a lane 22 m under the east
        # crossing, walked under the map for 88 s and fell through it)
        refs = []                           # [(centre x, y, height)] per site (a hilly map's sites differ)
        for st in self.model.sites:
            zs = sorted(z for z in (lane_z(*e.p) for e in st.ends) if z is not None)
            if zs:
                refs.append((st.centre[0], st.centre[1], zs[len(zs) // 2]))

        def ground(x, y):
            key = (int(x // 4), int(y // 4))
            if key not in zcache:
                z = lane_z(x, y)
                ref = min(refs, key=lambda r: (r[0] - x) ** 2 + (r[1] - y) ** 2)[2] if refs else None
                if ref is not None and (z is None or abs(z - ref) > GROUND_JUMP_M):
                    z2 = lane_z(x, y, ref)          # asked at the sites' height
                    z = z2 if z2 is not None and abs(z2 - ref) <= GROUND_JUMP_M else ref
                zcache[key] = z if z is not None else 0.0
            return zcache[key]
        self._ground, self._lib = ground, lib
        self._find_fixtures(refs)
        n, ids = 0, []
        looks = None
        try:          # who they are: the place's street mix (walkerlooks.py); tourists from its visitors' mix
            from . import walkerlooks
            looks = walkerlooks.for_library(lib)
        except Exception:  # noqa: BLE001 - a uniform pick then
            looks = None
        group_of = {}
        near = {}            # (site, corner) -> the blueprints last given there: no identical clones side by side
        unit_bps = {}        # leader -> its group's blueprints

        def avoid_for(p):
            lead = p.lead or p
            key = (p.site, p.end.corner if p.end is not None else -1)
            got = set(unit_bps.get(lead.i, ())) | set(near.get(key, [])[-NEAR_BPS:])
            if looks is not None:
                got |= {looks.mesh_of(b) for b in got} - {None}
            return got, key

        def took(p, bid, key):
            unit_bps.setdefault((p.lead or p).i, []).append(bid)
            near.setdefault(key, []).append(bid)
        for p in self.model.peds:
            bp = None
            avoid, key = avoid_for(p)
            if looks is not None:
                lead = p.lead or p
                if lead.i not in group_of:
                    group_of[lead.i] = looks.draw_group(lead.kind == "tourist" or
                                                        self.rng.random() < float(looks.street.get("visitor_share")
                                                                                  or 0.0), self.rng)
                same = self.rng.random() < float(looks.cfg.get("family_same_group", 0.9)) or p.lead is None
                grp = group_of[lead.i] if same else looks.draw_group(lead.kind == "tourist", self.rng)
                bid = looks.choose(grp, child=p.child, rng=self.rng, avoid=avoid) or \
                    looks.choose(grp, rng=self.rng, avoid=avoid)
                if bid:
                    looks.picked.append(bid)
                    looks.drawn.append(grp)
                    try:
                        bp = lib.find(bid)
                    except (RuntimeError, IndexError):
                        bp = None
            if bp is None:
                pool = kids if p.child else old if p.kind == "older" else adults
                bp = self.rng.choice([b for b in pool if b.id not in avoid] or pool)
            took(p, bp.id, key)
            if bp.has_attribute("is_invincible"):
                bp.set_attribute("is_invincible", "false")
            bp.set_attribute("role_name", "crossing")
            x, y = p.pos
            actor = None
            if not self._ground_under(x, y, ground(x, y)):
                self.events.append(("crossing_unspawned", f"walker {p.i}: no ground at {x:.1f}, {y:.1f}"))
                p.state = "gone"
                continue
            for j in range(4):
                jx, jy = (0.0, 0.0) if j == 0 else (self.rng.uniform(-0.4, 0.4), self.rng.uniform(-0.4, 0.4))
                yaw = p.face if p.face is not None else 0.0
                actor = self.world.try_spawn_actor(bp, carla.Transform(carla.Location(x=x + jx, y=y + jy,
                                                                                     z=ground(x, y) + 1.0),
                                                                      carla.Rotation(yaw=yaw)))
                if actor is not None:
                    break
            self.actors[p.i] = actor
            if actor is None:
                continue
            n += 1
            if p.bike and bikes:
                b = self.rng.choice(bikes)
                if b.has_attribute("role_name"):
                    b.set_attribute("role_name", "pushed_bike")
                # spawned clear above the walker, then beside it every tick (tick()): attached, it stayed where it
                # was spawned; spawned beside the walker, it collided with it and was refused
                bike = self.world.try_spawn_actor(b, carla.Transform(carla.Location(
                    x=x, y=y, z=ground(x, y) + 40.0 + 3.0 * len(self.bikes)), carla.Rotation(yaw=p.face or 0.0)))
                if bike is not None:
                    try:
                        bike.set_simulate_physics(False)
                        # no collision: a bicycle moved beside its walker every tick swept into the people around
                        # it and knocked them over (lin5080 test 2026-11-29: 7 of 26 in a waiting crowd)
                        bike.set_collisions(False)
                    except (RuntimeError, AttributeError):
                        pass
                    self.bikes[p.i] = bike
                    self.not_vehicles.add(bike.id)
                    ids.append(bike.id)
        if on_spawn is not None and ids:
            on_spawn(ids)
        self.log(f"crossings: {n} of {len(self.model.peds)} walkers spawned at {len(self.model.sites)} sites"
                 + (f", {len(self.bikes)} with a bicycle" if self.bikes else ""))
        return n

    @property
    def walkers(self):
        return [a for a in self.actors if a is not None]

    def tick(self):
        """Every tick: each pushed bicycle beside its walker, wheels on the ground (CARLA 1.0 left a vehicle
        attached to a walker where it was spawned, 2026-11-28). The walker's origin is its capsule's centre."""
        carla = self.carla
        for i, bike in self.bikes.items():
            a = self.actors[i]
            try:
                tf = a.get_transform()
            except RuntimeError:
                continue
            if abs(tf.location.x) < 1e-3 and abs(tf.location.y) < 1e-3 and abs(tf.location.z) < 1e-3:
                continue          # spawned this tick: not placed yet (reads the origin)
            yaw = math.radians(tf.rotation.yaw)
            fx, fy = math.cos(yaw), math.sin(yaw)
            rx, ry = -fy, fx                               # right of the heading in CARLA's x, y
            loc = carla.Location(x=tf.location.x + 0.3 * fx + BIKE_SIDE_M * rx,
                                 y=tf.location.y + 0.3 * fy + BIKE_SIDE_M * ry, z=tf.location.z - WALKER_HALF_M)
            self._transform(bike, carla.Transform(loc, carla.Rotation(yaw=tf.rotation.yaw)))

    def on_road(self):
        return [self.actors[i] for i in self.model.on_road() if self.actors[i] is not None]

    def _signal(self, site, lg):
        if self.signals is None:
            return False, 0.0
        if site.kind == "scramble" and site.ctl:
            red, rem, name = self.signals.red_remaining(site.ctl)
            if name == "box-clear":    # all red, but the box is still emptying of cars (pedsignals.box_clear_s)
                return False, 0.0
            return red, rem, name
        ctl = self.signals.controlling((lg.a.p[0], lg.a.p[1]), (lg.b.p[0], lg.b.p[1]))
        if not ctl:
            return None, 0.0           # no light on this leg: gap acceptance
        red, rem, name = self.signals.red_remaining(ctl)
        return red, rem, name

    def step(self, t):
        carla = self.carla
        send = self.send or (lambda actor, ctl: actor.apply_control(ctl))
        dt = 0.08 if self._last_t is None else max(1e-3, t - self._last_t)
        self._last_t = self.t_now = t
        pos = {}
        from .crowdpeds import upright
        for i, a in enumerate(self.actors):
            if a is None:
                continue
            try:
                tf = a.get_transform()
                loc = tf.location
                if abs(loc.x) < 1e-3 and abs(loc.y) < 1e-3 and abs(loc.z) < 1e-3:
                    pos[i] = None        # spawned this tick: not placed yet (reads the origin)
                    continue
                pos[i] = (loc.x, loc.y)
                if a.id in self.dead_ids:    # killed by a vehicle: its death animation lies on the road: replaced
                    self._replace(i)         # (once nobody sees it: until then it takes no control anyway)
                    pos.pop(i, None)
                    continue
                fix = upright(tf, self._z, i)
                if fix is not None:          # tipped over (pushed in the crowd): stood up again at once
                    last, n_re = self._upr.get(i, (None, 0))
                    n_re = n_re + 1 if last is not None and t - last < DEAD_RETIP_S else 0
                    self._upr[i] = (t, n_re)
                    if n_re >= 2:            # it does not stay up: killed by a vehicle (CARLA 1.0): replaced
                        self._upr[i] = (t, 2)
                        self._replace(i)     # (once nobody sees it)
                        pos.pop(i, None)
                        continue
                    self._transform(a, carla.Transform(carla.Location(x=fix[0], y=fix[1], z=fix[2]),
                                                       carla.Rotation(yaw=fix[3])))
                    self.uprighted += 1
            except RuntimeError:
                pos[i] = None
        views = []
        if self.viewers is not None:
            try:
                for v in self.viewers() or []:
                    tf = v.get_transform()
                    views.append((tf.location.x, tf.location.y, tf.rotation.yaw))
            except RuntimeError:
                pass
        from .crowdpeds import blocked
        poses = self.poses

        def hidden(x, y):        # a walker appears or vanishes only unseen, and never in or against a vehicle
            return self._unseen(x, y)
        self._kills(pos, t, dt)
        self.model.obstacles = car_discs(self.poses, [s.centre for s in self.model.sites],
                                         waiting=self.waiting() if self.waiting is not None else ())
        self.model.look = self._look
        cmds = self.model.step(t, pos, self._signal, self.vehicles, hidden, views[:1], dt)
        zones = self.keepout() if self.keepout is not None else None
        if zones:      # a vehicle has stood a while for the walkers in its path: those who wait there step out
            cmds = step_out_of_the_way(cmds, pos, self.model.peds, zones, t, self._blocked, self.model.obstacles or (),
                                       self.__dict__.setdefault("_step_tries", {}))
        cmds = step_back(cmds, pos, self.model.peds, self.poses)
        self._pos_now = pos
        for i, c in cmds.items():
            a = self.actors[i]
            if a is None:
                continue
            try:
                self._unpin(i, a, c, pos.get(i), t)
                if self._far(i, a, c, pos.get(i), views, t, dt):
                    continue
                if c[0] == "walk":
                    (dx, dy), sp = c[1], c[2]
                    send(a, carla.WalkerControl(direction=carla.Vector3D(dx, dy, 0.0), speed=float(sp)))
                elif c[0] == "stand":
                    # turning to face its leg: a creep in that direction turns the walker (its movement orients
                    # it); a teleport to turn it cost the server ~10 ms per walker per tick in a trial (2026-11-28)
                    face, turn = c[1], False
                    if face is not None:
                        yaw = a.get_transform().rotation.yaw
                        turn = abs((float(face) - yaw + 180.0) % 360.0 - 180.0) > TURN_DEG
                        began = self._turn.get(i)
                        if not turn or began is None or abs(began[0] - float(face)) > 1.0:
                            self._turn[i] = (float(face), t)
                        elif t - began[1] > TURN_MAX_S:      # it does not come round: no more pushing on
                            turn = False
                    if turn:
                        f = math.radians(float(face))
                        send(a, carla.WalkerControl(direction=carla.Vector3D(math.cos(f), math.sin(f), 0.0),
                                                    speed=TURN_SPEED))
                    else:
                        send(a, carla.WalkerControl(speed=0.0))
                elif c[0] == "teleport":
                    self._teleport(i, a, c, pos)
            except RuntimeError:
                pass
        self.last_cmds = {}          # actor id -> commanded speed (the trial's walker_intents.csv, crowdpeds)
        for i, c in cmds.items():
            a = self.actors[i]
            if a is not None:
                self.last_cmds[a.id] = float(c[2]) if c[0] == "walk" else 0.0
        self.events.extend(self.model.events)
        self.model.events.clear()
        self._write()

    def _find_fixtures(self, refs):
        """The poles, signs and bollards round each site (geo.fixtures over its waiting spots and kerb ends, at the
        site's height) for the model's steering."""
        from .geo import DROP_STEP_M, drops, fixtures
        if not hasattr(self.world, "cast_ray"):
            self.model.fixtures = []            # the scenery's pieces: the model's props (_steer_all)
            return
        found, rims = [], []
        for st in self.model.sites:
            pts = [e.p for e in st.ends] + [(sl[0], sl[1]) for sl in st.slots]
            if not pts or not refs:
                continue
            z = min(refs, key=lambda r: (r[0] - st.centre[0]) ** 2 + (r[1] - st.centre[1]) ** 2)[2]
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            found += fixtures(self.world, min(xs) - 3.0, min(ys) - 3.0, max(xs) + 3.0, max(ys) + 3.0, z)
            # the low side of every fall in the ground near its spots and kerb ends: kept off like a fixture
            # (2026-12-17 twin_shibuya: walkers queueing along the S corner's pavement edge were pushed over it,
            # 0.48 m down into a sunken patch, and could not climb back)
            rims += [(x, y, DROP_STEP_M * 0.6) for x, y in drops(self.world, pts, z)]
        # not the scenery's own pieces: known with their size as the model's props, and walked round as such (_steer_all)
        found = [f for f in found if all(math.hypot(q[0] - f[0], q[1] - f[1]) > q[2] + f[2] + 0.1
                                         for q in self.model.props)]
        self.model.fixtures = fixture_discs(found + rims)
        self.log(f"crossings: {len(found)} poles, signs and other fixtures and {len(rims)} points at the edge of a fall "
                 f"in the ground round the sites: walkers go round them")

    def _kills(self, pos, t, dt):
        """Walkers CARLA killed, found from its own rule (kill_suspects): CARLA 1.0 answers a dead walker's controls
        Success, so the bridge's dead_actors never saw them. A suspect without physics (LOD) or out of sight is dead
        (one replaced by mistake starts again unseen); one in view only once it stands still for DEAD_STILL_S told
        to walk with physics on; moving it was missed. The dead join dead_ids: replaced once nobody sees them."""
        for i, (vid, d, sp) in kill_suspects(pos, self.poses, dt).items():
            if i not in self._suspect:
                self._suspect[i] = (t, vid, d, sp)
        for i in list(self._suspect):
            a, p = self.actors[i], pos.get(i)
            if a is None or p is None or a.id in self.dead_ids:
                self._suspect.pop(i, None)
                self._still.pop(i, None)
                continue
            t0, vid, d, sp = self._suspect[i]
            dead = i in self._lod or self._unseen(*p)
            if not dead:
                try:
                    v = a.get_velocity()
                    moving = math.hypot(v.x, v.y)
                except (RuntimeError, AttributeError):
                    continue
                if moving > DEAD_MOVE_MPS:
                    self._suspect.pop(i, None)
                    self._still.pop(i, None)
                    continue
                if moving < DEAD_STILL_MPS and getattr(self, "last_cmds", {}).get(a.id, 0.0) >= PIN_MPS:
                    dead = t - self._still.setdefault(i, t) >= DEAD_STILL_S
                else:
                    self._still.pop(i, None)
            if dead:
                self._suspect.pop(i, None)
                self._still.pop(i, None)
                self.dead_ids.add(a.id)
                self.events.append(("crossing_killed", f"walker {i} at {p[0]:.1f}, {p[1]:.1f}: vehicle {vid} passed "
                                                       f"{d:.2f} m from it at {sp:.1f} m/s at {t0:.1f} s"))

    def _teleport(self, i, a, c, pos):
        """Walker i to (c[1], c[2]) facing c[3], its group with it (to the places the model gave them). pos (this
        step's positions) follows, so that a member moved without physics this step (_far) is moved on from its new
        place: from its old one it was put back at once and walked 60 m after its leader, straight down the road and
        through Shibuya's scramble (2026-12-05)."""
        carla = self.carla
        loc = a.get_location()
        if self._lod.get(i) is not None:     # physics off (LOD_M): nothing brings it down to the ground
            loc.z = self._ground(c[1], c[2]) + self._lod[i]
        else:
            loc.z = self._height(c[1], c[2], loc.z, i)
        self._transform(a, carla.Transform(carla.Location(x=c[1], y=c[2], z=loc.z), carla.Rotation(yaw=float(c[3]))))
        self.model.peds[i].pos = pos[i] = (c[1], c[2])
        for q in self.model.peds:      # its group comes with it
            if q.lead is self.model.peds[i] and self.actors[q.i] is not None:
                self._transform(self.actors[q.i], carla.Transform(
                    carla.Location(x=q.pos[0], y=q.pos[1], z=loc.z), carla.Rotation(yaw=float(c[3]))))
                pos[q.i] = q.pos

    def _height(self, x, y, z, i=None):
        """z for a walker's origin moved to (x, y): z itself when within GROUND_JUMP_M of the site's ground there
        (ground() + WALKER_HALF_M), else that ground's. An actor not yet placed reads the world's origin, z = 0:
        three walkers moved at z = 0 under Shibuya's twin, 15 m up, fell through the map (2026-12-13)."""
        g = self._ground(x, y) if getattr(self, "_ground", None) is not None else None
        if g is None or abs(z - (g + WALKER_HALF_M)) <= GROUND_JUMP_M:
            return z
        if i is not None:
            self.events.append(("crossing_height", f"walker {i} at {x:.1f}, {y:.1f}: z {z:.1f} -> {g + 1.0:.1f}"))
        return g + 1.0

    def _far(self, i, a, c, p, views, t, dt):
        """Level of detail (LOD_M): True when walker i is far and unseen and was moved here without physics (its
        command done); False when it walks as usual (physics back on if it was off)."""
        carla = self.carla
        if c[0] not in ("walk", "stand"):       # a teleport (only unseen) keeps its physics as it is
            return False
        far = False
        if self.lod and views and p is not None:
            near = min((p[0] - v[0]) ** 2 + (p[1] - v[1]) ** 2 for v in views) < LOD_M * LOD_M
            far = not near and self._unseen(*p)
        if not far:
            self._lod_since.pop(i, None)
            if i in self._lod:
                spot = self._wake_spot(i, p, t) if p is not None else None
                if p is not None and spot is not None and spot != p:
                    d, step = math.hypot(spot[0] - p[0], spot[1] - p[1]), WAKE_SLIDE_MPS * max(dt, 1e-3)
                    if d > step:                 # on its way there, still without physics
                        self.__dict__.setdefault("_wake_aim", {})[i] = spot
                        x, y = p[0] + (spot[0] - p[0]) * step / d, p[1] + (spot[1] - p[1]) * step / d
                        tf = a.get_transform()
                        self._transform(a, carla.Transform(carla.Location(x=x, y=y, z=tf.location.z), tf.rotation))
                        if self._pos_now is not None:
                            self._pos_now[i] = (x, y)
                        return True
                if p is None or spot is not None:
                    del self._lod[i]
                    self.__dict__.setdefault("_wake", {}).pop(i, None)
                    self.__dict__.setdefault("_wake_aim", {}).pop(i, None)
                    self.__dict__.setdefault("_unpinning", set()).discard(i)
                    # moved without physics at the nearest lane's height it can lie off the pavement (twin_shibuya
                    # 2026-12-05: 0.6 m under it, among walkers waiting at a corner): stood on the surface under it
                    # first, or physics pushed it out of the ground in view (0.38 m sideways, then 0.6 m up)
                    fix = self._on_floor(a, spot)
                    if fix is None and spot is not None and spot != p:
                        tf = a.get_transform()
                        fix = carla.Transform(carla.Location(x=spot[0], y=spot[1], z=tf.location.z), tf.rotation)
                    if fix is not None:
                        self._transform(a, fix)
                        if self._pos_now is not None:
                            self._pos_now[i] = (fix.location.x, fix.location.y)
                    # from rest: no velocity left over from before it was moved without physics
                    (self.send or (lambda actor, ctl: actor.apply_control(ctl)))(a, carla.WalkerControl(speed=0.0))
                    self._command(carla.command.SetSimulatePhysics(a.id, True), lambda: a.set_simulate_physics(True))
                    return False
                # not clear yet: moved on without physics from where it is shown (below), as in the LOD
            else:
                return False
        else:
            self.__dict__.setdefault("_wake", {}).pop(i, None)
            self.__dict__.setdefault("_wake_aim", {}).pop(i, None)
        if far and i not in self._lod:
            since = self._lod_since.setdefault(i, t)
            if t - since < LOD_HOLD_S:
                return False
            z = self._height(p[0], p[1], a.get_location().z, i)
            self._lod[i] = z - self._ground(*p) if self._ground is not None else None
            (self.send or (lambda actor, ctl: actor.apply_control(ctl)))(a, carla.WalkerControl(speed=0.0))
            self._command(carla.command.SetSimulatePhysics(a.id, False), lambda: a.set_simulate_physics(False))
        if c[0] != "walk" and far:
            return True
        (dx, dy), sp = (c[1], float(c[2])) if c[0] == "walk" else ((0.0, 0.0), 0.0)
        sx, sy = dx * sp * dt, dy * sp * dt
        if not far:
            # in view and waiting for room to get physics back (_wake_spot): it does not walk into the walkers too
            # near it and steps away from them; two walkers waiting for each other 0.45 m apart walked through each
            # other on the spot for 4 s, turning back and forth (crowd78 twin_shibuya_scramble 2026-12-15)
            sx, sy = self._part(i, p, sx, sy, dt)
        x, y = p[0] + sx, p[1] + sy
        poses = getattr(self, "poses", None)
        if poses:
            from .crowdpeds import blocked
            if blocked(x, y, poses, margin=0.3):
                # moved without physics nothing stops it: two walkers walked into a van standing at Shibuya's west
                # crossing and stood inside it for 40-80 s (2026-12-13); it waits as it would against the van
                return True
        z_off = self._lod[i]
        z = self._ground(x, y) + z_off if z_off is not None else a.get_location().z
        floor_t = self.__dict__.setdefault("_lod_floor_t", {})
        if t - floor_t.get(i, -1e9) >= LOD_FLOOR_S:
            # the nearest lane's height (ground) is not the pavement's: walked on at a constant offset from it, a
            # walker sank 0.6 m under Shibuya's pavement (2026-12-05); kept on the surface while nobody sees it
            floor_t[i] = t
            f = self._floor(x, y, z)
            if f is not None:
                z = f + WALKER_HALF_M + 0.02
                if self._ground is not None:
                    self._lod[i] = z - self._ground(x, y)
        try:
            yaw0 = a.get_transform().rotation.yaw
        except (AttributeError, RuntimeError):
            yaw0 = None
        self._transform(a, carla.Transform(carla.Location(x=x, y=y, z=z),
                                           carla.Rotation(yaw=turn_towards(yaw0, sx, sy, dt))))
        if self._pos_now is not None:
            self._pos_now[i] = (x, y)
        return True

    def _part(self, i, p, sx, sy, dt):
        """Walker i's step (sx, sy) without physics, waiting in view at p for room: no part of it towards a walker
        within WAKE_MIN_M (touching), plus a step away from those within WAKE_CLEAR_M (WAKE_SLIDE_MPS at most, less
        as they get clear). Cut within WAKE_CLEAR_M, a walker in a queue moving off at a corner stood still, told
        to walk, for 9 s (crowd78 twin_shibuya 2026-12-16, 11088)."""
        vx = vy = 0.0
        for j, q in (self._pos_now or {}).items():
            if j == i or q is None:
                continue
            ox, oy = p[0] - q[0], p[1] - q[1]
            d = math.hypot(ox, oy)
            if d >= WAKE_CLEAR_M:
                continue
            if d < 1e-6:                                  # on the same spot: apart by index
                ox, oy, d = math.cos(i), math.sin(i), 1.0
            ux, uy = ox / d, oy / d                       # away from it
            towards = -(sx * ux + sy * uy)
            if towards > 0 and d < WAKE_MIN_M:
                sx, sy = sx + towards * ux, sy + towards * uy
            vx, vy = vx + ux * (WAKE_CLEAR_M - d), vy + uy * (WAKE_CLEAR_M - d)
        n = math.hypot(vx, vy)
        if n > 1e-6:
            step = min(WAKE_SLIDE_MPS * dt, n)
            sx, sy = sx + vx / n * step, sy + vy / n * step
        return sx, sy

    def _unpin(self, i, a, c, p, t):
        """Walker i, told to walk (c) and at p: wedged when it has moved under PIN_M in PIN_S; then moved without
        physics (as in the LOD) to slide PIN_BACK_M back the way it came and get physics back there (_far)."""
        pins = self.__dict__.setdefault("_pins", {})
        if p is None or c[0] != "walk" or float(c[2]) < PIN_MPS or i in self._lod:
            pins.pop(i, None)
            self.__dict__.setdefault("_lips", {}).pop(i, None)
            return False
        if self._lip(i, a, c, p, t):
            self._slide(i, a, self._lip_to[i], p, t)
            self.stepped = getattr(self, "stepped", 0) + 1
            self.events.append(("crossing_lip", f"walker {i} steps over a kerb's edge at {p[0]:.1f}, {p[1]:.1f}"))
            return True
        ref = pins.get(i)
        if ref is None or math.hypot(p[0] - ref[0], p[1] - ref[1]) > PIN_M:
            pins[i] = (p[0], p[1], t)
            return False
        if t - ref[2] < PIN_S:
            return False
        if not self._slide(i, a, (p[0] - c[1][0] * PIN_BACK_M, p[1] - c[1][1] * PIN_BACK_M), p, t):
            return False
        self.unpinned = getattr(self, "unpinned", 0) + 1
        self.events.append(("crossing_unpinned", f"walker {i} wedged at {p[0]:.1f}, {p[1]:.1f} for {PIN_S:.0f} s: "
                                                 f"slides {PIN_BACK_M:.1f} m back"))
        return True

    def _slide(self, i, a, to, p, t):
        """Walker i at p slides to `to` without physics and gets it back there (_far, _wake_spot)."""
        carla = self.carla
        try:
            z = a.get_location().z
        except RuntimeError:
            return False
        for d in ("_pins", "_lips"):
            self.__dict__.setdefault(d, {}).pop(i, None)
        self._lod[i] = z - self._ground(*p) if self._ground is not None else None
        self.__dict__.setdefault("_wake_aim", {})[i] = to
        self.__dict__.setdefault("_wake", {})[i] = t - WAKE_WAIT_S
        self.__dict__.setdefault("_unpinning", set()).add(i)
        (self.send or (lambda actor, ctl: actor.apply_control(ctl)))(a, carla.WalkerControl(speed=0.0))
        self._command(carla.command.SetSimulatePhysics(a.id, False), lambda: a.set_simulate_physics(False))
        return True

    def _look(self, p, side=0.0):
        """The smallest turn off its way that is free where walker p is held (geo.free_turn; side: the turn it is on
        now, whose side comes first), or None."""
        world, a = getattr(self, "world", None), self.actors[p.i]
        if world is None or a is None or p.aim is None or p.i in self._lod or not hasattr(world, "cast_ray"):
            return None
        try:
            z = self._floor(p.pos[0], p.pos[1], a.get_location().z)
        except RuntimeError:
            return None
        from .geo import bends_right, free_turn
        if z is None:
            return None
        right = bends_right(p.pos, *p.aim, p.path[p.path_i:]) if p.lead is None and p.path else None
        return free_turn(world, p.pos[0], p.pos[1], *p.aim, z, not self.model.keep_left if right is None else right,
                         side)

    def _lip(self, i, a, c, p, t):
        """Whether walker i, told to walk (c), is held by a kerb's lip alone, standing or sliding along it: under
        LIP_SHARE of its way in LIP_S, nobody within LIP_ROOM_M ahead, and geo.lip_between says so; or, held LIP_LOOKS
        times in a row at a kerb, by something without a picture (geo.nothing_between). Looked at once per LIP_S. Its way:
        that of its commands since, not the last one's: weaving through Shibuya's crossing crowd, walkers on the flat
        road took such steps, legs still (2026-12-25)."""
        lips = self.__dict__.setdefault("_lips", {})
        (dx, dy), ref = c[1], lips.get(i)
        p_ = self.model.peds[i] if getattr(self, "model", None) is not None else None
        if ref is None:
            lips[i] = (p[0], p[1], t, 0, 0.0, 0.0, t)
            return False
        step = float(c[2]) * (t - ref[6])
        wx, wy = ref[4] + dx * step, ref[5] + dy * step
        if t - ref[2] < LIP_S:
            lips[i] = ref[:4] + (wx, wy, t)
            return False
        lips[i] = (p[0], p[1], t, 0, 0.0, 0.0, t)
        way = math.hypot(wx, wy)
        if way < LIP_SHARE * float(c[2]) * (t - ref[2]) or \
                (p[0] - ref[0]) * wx + (p[1] - ref[1]) * wy > LIP_SHARE * way * way:
            return False
        world = getattr(self, "world", None)
        if world is None or not hasattr(world, "cast_ray"):
            return False
        for j, q in (self._pos_now or {}).items():
            if j != i and q is not None and math.hypot(q[0] - p[0], q[1] - p[1]) < LIP_ROOM_M and \
                    (q[0] - p[0]) * dx + (q[1] - p[1]) * dy > 0.0:
                return False
        from .geo import STEP_UP_M, lip_between, nothing_between
        if p_ is not None and p_.aim is not None and p_.det is not None and t < p_.det[1]:
            # on a detour (_held): the edge it steps over is the one on its own way (Town10 2026-12-25: a walker on a
            # detour stepped 0.6 m along the kerb five times, and stayed on the road)
            n = math.hypot(*p_.aim)
            if n > 1e-6:
                dx, dy = p_.aim[0] / n, p_.aim[1] / n
        try:
            z = a.get_location().z
        except RuntimeError:
            return False
        from .geo import step_to
        za = self._floor(p[0], p[1], z)
        to, zb = step_to(world, p[0], p[1], dx, dy, za, LIP_STEP_M) if za is not None else (p, None)
        self.__dict__.setdefault("_lip_to", {})[i] = to
        if za is None or zb is None or abs(za - zb) > LIP_KERB_M:
            return False
        lips[i] = (p[0], p[1], t, ref[3] + 1, 0.0, 0.0, t)
        return lip_between(world, p, to, za, zb) or \
            ref[3] + 1 >= LIP_LOOKS and abs(za - zb) > STEP_UP_M and nothing_between(world, p, to, za, zb)

    _pos_now = None       # this crowd step's walker positions {i: (x, y)} (step), for _wake_spot

    def _wake_spot(self, i, p, t):
        """Where walker i, leaving the LOD at p, may get physics now: p when no other walker is within WAKE_CLEAR_M
        and no vehicle's box is near; after WAKE_WAIT_S of waiting, with WAKE_MIN_M, p or the nearest such spot within
        WAKE_NUDGE_M; else None (it waits on without physics)."""
        others = [q for j, q in (self._pos_now or {}).items() if j != i and q is not None]
        poses = getattr(self, "poses", None)

        def clear(x, y, r=WAKE_CLEAR_M):
            if any((x - q[0]) ** 2 + (y - q[1]) ** 2 < r * r for q in others):
                return False
            if poses:
                from .crowdpeds import blocked
                if blocked(x, y, poses, margin=0.3):
                    return False
            return True
        aim = self.__dict__.setdefault("_wake_aim", {}).get(i)       # the spot it slides to (_far), while still clear
        if i in self.__dict__.setdefault("_unpinning", set()):        # wedged (_unpin): its spot back first
            if aim is not None and clear(*aim, WAKE_MIN_M):
                return aim
            self._unpinning.discard(i)
        if clear(*p):
            return p
        if aim is not None and clear(*aim, WAKE_MIN_M):
            return aim
        waiting = self.__dict__.setdefault("_wake", {})
        since = waiting.setdefault(i, t)
        if t - since < WAKE_WAIT_S:
            return None
        if clear(*p, WAKE_MIN_M):
            return p
        for r in (WAKE_NUDGE_M / 2, WAKE_NUDGE_M):
            for k in range(8):
                x, y = p[0] + r * math.cos(k * math.pi / 4), p[1] + r * math.sin(k * math.pi / 4)
                if clear(x, y, WAKE_MIN_M):
                    return (x, y)
        return None

    def _ground_under(self, x, y, z):
        """Whether a surface lies within GROUND_JUMP_M of lane height z at (x, y) (_floor from 2 m above it): a
        walker spawned with none falls through the map. True without a world to ask."""
        if getattr(self, "world", None) is None:
            return True
        f = self._floor(x, y, z + 2.0)
        return f is None and not hasattr(self.world, "cast_ray") or f is not None and abs(f - z) <= GROUND_JUMP_M

    def _floor(self, x, y, z):
        """The height of the surface under a walker whose centre is at (x, y, z): a vertical ray, geo.pick_ground
        near its feet; None without a world or ground."""
        if getattr(self, "world", None) is None:
            return None
        from .geo import hit_label, pick_ground
        carla = self.carla
        try:
            hits = self.world.cast_ray(carla.Location(x=x, y=y, z=z + FLOOR_UP_M),
                                       carla.Location(x=x, y=y, z=z - FLOOR_DOWN_M))
        except (AttributeError, RuntimeError):
            return None
        return pick_ground([(h.location.z, hit_label(h)) for h in hits or ()], z - WALKER_HALF_M)

    def _on_floor(self, a, p):
        """The walker's transform with its feet on the surface under it (_floor), or None when that is within
        FLOOR_TOL_M of where it is or no ground is found."""
        if p is None or getattr(self, "world", None) is None:
            return None
        try:
            tf = a.get_transform()
        except (AttributeError, RuntimeError):
            return None
        z = tf.location.z
        floor = self._floor(p[0], p[1], z)
        if floor is None or abs(floor + WALKER_HALF_M - z) < FLOOR_TOL_M:
            return None
        return self.carla.Transform(self.carla.Location(x=p[0], y=p[1], z=floor + WALKER_HALF_M + 0.02), tf.rotation)

    def _command(self, cmd, direct):
        if self.queue is not None:
            self.queue(cmd)
        else:
            direct()

    def _unseen(self, x, y):
        """Nobody sees (x, y) and no vehicle stands there: the living city's hidden, or without the living city the
        same rule for self.viewers (livingcity.unseen). Before 2026-12-01 nothing set hidden here and every spot
        counted as unseen: four walkers jumped 10 m in the scramble clip's picture."""
        from .crowdpeds import blocked
        if self.poses and blocked(x, y, self.poses, margin=CAR_CLEAR_M):
            return False
        if self.hidden is not None:
            return bool(self.hidden(x, y, None))
        if self.viewers is None:
            return True
        from .livingcity import unseen, viewer_transforms
        if self._views_t != self.t_now:
            self._views, self._views_t = viewer_transforms(self.viewers()), self.t_now
        return unseen(self._views, x, y)

    def _no_car(self, xy):
        """No vehicle within REPLACE_CLEAR_M of xy: a walker killed by a turning bus came back beside its friend, 1.2 m
        from the same bus, was killed again and stood dead among the crossing crowd (Shibuya, 2026-12-24)."""
        from .crowdpeds import blocked
        return not (self.poses and blocked(xy[0], xy[1], self.poses, margin=REPLACE_CLEAR_M))

    def _replace(self, i):
        """A dead walker (killed by a vehicle: it lies on the road and takes no control) goes; the same walker of the
        model starts again along a pavement towards its site. Only out of every viewer's sight, the film cameras'
        pictures included (a replacement in view is a pop): until then it stays (False)."""
        carla = self.carla
        a = self.actors[i]
        p = self.model.peds[i]
        try:
            loc = a.get_location()
            here = (loc.x, loc.y)
        except RuntimeError:
            here = p.pos
        if not self._unseen(*here):
            return False
        old_pos, old_path, old_state = p.pos, p.path, p.state
        if p.lead is None:
            ok = False
            for _ in range(5):
                self.model._new_approach(p)
                if self._unseen(p.pos[0], p.pos[1]) and self._no_car(p.pos):
                    ok = True
                    break
            if not ok:              # nowhere unseen to start again now: later
                p.pos, p.path, p.state = old_pos, old_path, old_state
                return False
        else:
            p.pos = self.model._offset_xy(p, p.lead)
            if not self._unseen(p.pos[0], p.pos[1]) or not self._no_car(p.pos):
                p.pos = old_pos
                return False
        bp_id = getattr(a, "type_id", None)
        try:
            a.destroy()
        except RuntimeError:
            pass
        self.actors[i] = None
        self._lod.pop(i, None)
        self._lod_since.pop(i, None)
        self.replaced += 1
        self.events.append(("crossing_dead", f"walker {i} killed by a vehicle at {here[0]:.1f}, {here[1]:.1f}: "
                                             f"replaced"))
        if bp_id is None or self._lib is None:
            p.state = "gone"
            return True
        try:
            bp = self._lib.find(bp_id)
            if bp.has_attribute("is_invincible"):
                bp.set_attribute("is_invincible", "false")
            bp.set_attribute("role_name", "crossing")
            z = (self._ground(*p.pos) if self._ground is not None else 0.0) + 1.0
            self.actors[i] = self.world.try_spawn_actor(bp, carla.Transform(carla.Location(x=p.pos[0], y=p.pos[1],
                                                                                           z=z)))
        except (RuntimeError, IndexError):
            self.actors[i] = None
        if self.actors[i] is None:
            p.state = "gone"
        self._z.pop(i, None)
        self._upr.pop(i, None)
        return True

    def _transform(self, actor, tf):
        if self.queue is not None:
            self.queue(self.carla.command.ApplyTransform(actor.id, tf))
        else:
            actor.set_transform(tf)

    # -- logs
    def open_log(self, out):
        import csv
        self._csv = open(Path(out) / "crossings.csv", "w", newline="")
        self._cw = csv.DictWriter(self._csv, fieldnames=["site", "kind", "leg", "leg_k", "walker", "who", "t_start", "t_end",
                                                         "s", "length_m", "ran", "red", "late", "photo", "group",
                                                         "stuck"])
        self._cw.writeheader()
        self._ph = open(Path(out) / "crossing_phases.csv", "w", newline="")
        self._pw = csv.DictWriter(self._ph, fieldnames=list(phase_row({
            "site": 0, "kind": "", "name": "", "t_start": 0, "queued": 0, "queue_by_corner": {}, "crossers": 0,
            "diagonal": 0, "in_view_max": 0, "in_view_sum": 0, "in_view_n": 0, "late_runners": 0,
            "red": 0})))
        self._pw.writeheader()
        self._nc = self._np = 0
        # what each walker is doing, once a second (clip QA's walker_stuck says who; this says why)
        self._st = open(Path(out) / "walker_states.csv", "w", encoding="utf-8")
        self._st.write("t;actor_id;state;leg;lead;to_end_m;cmd\n")
        self._st_t = -1e9

    def _write(self):
        if self._csv is None:
            return
        for rec in self.model.crossings[self._nc:]:
            self._cw.writerow(rec)
        self._nc = len(self.model.crossings)
        for rec in self.model.phases[self._np:]:
            self._pw.writerow(phase_row(rec))
        self._np = len(self.model.phases)
        self._csv.flush()
        self._ph.flush()
        t = getattr(self.model, "t", None)
        if self._st is not None and t is not None and t - self._st_t >= 1.0:
            self._st_t = t
            for p, a in zip(self.model.peds, self.actors):
                if a is None or p.state == "gone":
                    continue
                e = (p.leg.b.p if p.from_a else p.leg.a.p) if p.leg is not None else None     # its far kerb
                d = math.hypot(e[0] - p.pos[0], e[1] - p.pos[1]) if e is not None else -1.0
                self._st.write(f"{t:.1f};{a.id};{p.state};{p.leg.kind if p.leg is not None else ''};"
                               f"{int(p.lead is not None)};{d:.1f};{self.last_cmds.get(a.id, 0.0):.2f}\n")
            self._st.flush()

    def close(self):
        for f in (self._csv, self._ph, self._st):
            if f is not None:
                f.close()
        self._csv = self._ph = self._st = None


# --- set-up for a trial ----------------------------------------------------------------------------------------------

def find_sites(tc, mdir, geo, signals, segments, centres_xy, params, pois=(), log=_log, fetch=True, spot_ok=None,
               arm_fix=None, walled=None):
    """The trial's crossing sites (CARLA x, y): scramble junctions (OSM, or a light with an all-pedestrian phase),
    then busy signalised junctions near the participants and their routes (centres_xy), with their crowd sizes."""
    sc = settings(tc)
    from . import pedsignals
    bbox = tc["map"]["bbox"]
    sites = []
    by_tls = {}
    for tls, k, (x, y), _d in (signals.links if signals is not None else []):
        by_tls.setdefault(tls, []).append((x, y))
    centre_of = {t: (sum(p[0] for p in v) / len(v), sum(p[1] for p in v) / len(v)) for t, v in by_tls.items()}
    scr, has_scramble = [], set()
    if signals is not None and signals.logic_of is not None:
        for t in centre_of:                     # lights with an all-pedestrian phase (pedsignals.py's or their own)
            try:
                phases = signals.logic_of(t)[0]
            except Exception:  # noqa: BLE001
                continue
            if any(len(ph) > 2 and ph[2] == "scramble" or (ph[0] >= 15.0 and all(ch in "rR" for ch in ph[1]))
                   for ph in phases):
                has_scramble.add(t)
    if sc["scramble"]:
        for x, y, la, lo, n in pedsignals.scramble_centres(mdir, bbox, lambda la, lo: _geo_xy(geo, la, lo),
                                                           fetch=fetch and sc["fetch"], log=log):
            scr.append(((x, y), (la, lo)))
        for t in sorted(has_scramble):          # a light with an all-pedestrian phase and no OSM tag near
            c = centre_of[t]
            if all(math.hypot(c[0] - s[0][0], c[1] - s[0][1]) > 60 for s in scr):
                scr.append((c, None))
    used = set()
    ways = None
    for (cx, cy), ll in scr:
        site = make_site("scramble", segments, (cx, cy), name="scramble", rows=int(sc["rows"]), ok=spot_ok,
                         arm_fix=arm_fix, walled=walled)
        if site is None:
            log(f"crossings: scramble junction at {cx:.0f}, {cy:.0f} has no kerbs around it")
            continue
        if ways is None:            # OSM's crossing ways (cached with the scramble tags): which legs are painted
            try:
                ways = [([_geo_xy(geo, la, lo) for la, lo in pts], mk) for pts, mk in
                        pedsignals.osm_crossings(mdir, bbox, fetch=False, log=log).get("ways", [])]
            except Exception as err:  # noqa: BLE001 - no OSM: every leg unknown, walked as before
                log(f"crossings: no OSM crossing ways ({type(err).__name__}: {err})")
                ways = []
        if ways:
            mark_legs(site.legs, ways)
            site.order_slots()
        near = sorted(t for t, c in centre_of.items() if math.hypot(c[0] - cx, c[1] - cy) <= 60.0)
        # its lights: those with the all-pedestrian phase (another junction's light nearby never goes all red)
        site.tls = [t for t in near if t in has_scramble] or near
        site.ctl = signals.tls_links(site.tls) if signals is not None else []
        site.timing = _declared_timing(signals, site.tls)
        site.latlon = ll
        used.update(site.tls)
        sites.append(site)
    if sc["busy"] and signals is not None:
        cands = []
        for t, (x, y) in centre_of.items():
            if t in used:
                continue
            d = min((math.hypot(x - a, y - b) for a, b in centres_xy), default=0.0)
            if d <= sc["reach_m"]:
                cands.append((d, t, (x, y)))
        cands.sort()
        taken = []
        for d, t, (x, y) in cands:
            if len(taken) >= int(sc["busy_sites"]):
                break
            if any(math.hypot(x - s.centre[0], y - s.centre[1]) < 25.0 for s in sites):
                continue
            site = make_site("busy", segments, (x, y), name=f"busy {t}", reach=30.0, rows=min(3, int(sc["rows"])),
                             ok=spot_ok, arm_fix=arm_fix, walled=walled)
            if site is None:
                continue
            site.tls = [t]
            site.timing = _declared_timing(signals, site.tls)
            site.latlon = None
            sites.append(site)
            taken.append(t)
    # crowd sizes
    weights = [place_weight(s.centre, pois) for s in sites]
    ref = sorted(w for w, s in zip(weights, sites) if s.kind == "busy") or weights
    med = ref[len(ref) // 2] if ref else 0.0
    left = int(sc["max_walkers"])
    nf = float(params.get("night_factor", 1.0))
    for s, w in zip(sites, weights):
        pub = None
        if s.kind == "scramble":      # a famous crossing's counts: only for that crossing, not its neighbours
            pub = published(*s.latlon) if getattr(s, "latlon", None) else published(*_latlon(geo, *s.centre))
            band_widths(s.legs, pub)
        ratio = (w / med) if med > 0 else 1.0
        s.per_cycle, s.per_cycle_from = per_cycle(s, params, ratio, pub, nf)
        cap = int(sc["site_max"] if s.kind == "scramble" else sc["busy_site_max"])
        s.target = min(left, population(s.per_cycle, sc["cycle_s"], cap))
        left -= s.target
    return sites


def _geo_xy(geo, lat, lon):
    x, y = geo.net.convertLonLat2XY(lon, lat)
    return x, -y


def _latlon(geo, x, y):
    lon, lat = geo.net.convertXY2LonLat(x, -y)
    return lat, lon


def carriageway(mdir):
    """A walkerspace.RoadWall of CARLA's own carriageway lanes (map.xodr: odroutline.CARRIAGEWAY), or None without a
    readable map.xodr: road(x, y, margin) whether OpenDRIVE x, y (CARLA x, -y) lies on, or within margin m of, one of
    them; road.wall() keeps the walkers off a crossing off them. SUMO's lanes leave
    out parts of CARLA's roads (junction areas, crosswalk ends, a road netconvert cut back): two of Shibuya's
    waiting spots at the west crosswalk lay 1.5-2 m out on CARLA's road there, and the walkers queued at them stood
    on it through the whole clip, in front of the buses leaving the scramble (2026-12-05)."""
    xodr = Path(mdir) / "map.xodr"
    if not xodr.exists():
        return None
    try:
        import shapely
        from shapely.geometry import Polygon
        from . import odroutline
        from .walkerspace import RoadWall
        polys, _ = odroutline.outlines(str(xodr), odroutline.CARRIAGEWAY)
        shapes = [shapely.make_valid(Polygon([q[:2] for q in p])) for p in polys if len(p) >= 3]
        return RoadWall(shapes, flip=True) if shapes else None
    except Exception:  # noqa: BLE001 - no OpenDRIVE test: SUMO's and the OSM net's lanes only
        return None


def props_along(sites, props, reach=PROP_WAY_M):
    """Those of the scenery's props [(x, y, r)] (crowdpeds.scenery_props) within reach of a waiting spot or of the
    pavement walked to and from the sites' kerb ends."""
    if not props:
        return []
    pts = [(sl[0], sl[1]) for st in sites for sl in st.slots]
    for st in sites:
        for e in st.ends:
            pts += [e.p] + along_polyline(e.arm, 1.0, LEAVE_M[1])
    near = Grid([(q[0], q[1]) for q in pts], cell=reach)
    return [q for q in props if any(math.hypot(a[0] - q[0], a[1] - q[1]) <= reach for a in near.near(q[0], q[1]))]


def make(sim, tc, mdir, geo, signals, centres_xy, log=_log):
    """The CrossingCrowd for a CrowdSim (None without sites or with crossings off)."""
    sc = settings(tc)
    if not sc["enabled"]:
        return None
    from .crowdpeds import (DEFAULTS, KERB_FACADE_M, LaneIndex, building_walls, cycle_of, kerb_segments, scenery_props,
                            walls_of, water_of)
    walls, water = walls_of(mdir), water_of(mdir)
    facades = getattr(sim, "walls", None) or building_walls(mdir)
    wc = {**DEFAULTS, **((tc.get("traffic") or {}).get("walkers") or {})}
    segs = kerb_segments(geo.net, walls=walls, water=water,
                         cycle=cycle_of(mdir, geo.net, log) if wc.get("off_cycle_paths", True) else None)
    lanes = LaneIndex(geo.net)
    drive = None      # the lanes SUMO's vehicles drive (map.net.xml, junction paths too): a twin's geo.net is OSM's
    try:              # net, not its OpenDRIVE; at Shibuya a bus line's path across the junction ran through a corner's
        import sumolib    # waiting crowd (2026-12-01)
        dnet = sumolib.net.readNet(str(Path(mdir) / "map.net.xml"), withInternal=True)
        drive = (LaneIndex(dnet, areas=False), dnet.getLocationOffset())
    except Exception:  # noqa: BLE001 - no driving net to read: geo.net's lanes only
        drive = None

    road = getattr(sim, "road", None) or carriageway(mdir)

    world, props = getattr(sim, "world", None), {"map": None, "dropped": 0}

    def clear_of_props(x, y):   # no pole, sign, bollard or bench within SLOT_PROP_M in CARLA's level (geo.prop_near)
        if world is None or not hasattr(world, "cast_ray"):    # and no fall in the ground within SLOT_DROP_M
            return True
        from .geo import drop_near, level_ground, prop_near
        try:
            if props["map"] is None:
                props["map"] = world.get_map()
            z = level_ground(world, props["map"], x, y)[0]
            near = prop_near(world, x, y, z, SLOT_PROP_M)
            fall = not near and drop_near(world, x, y, z, SLOT_DROP_M, drop=SLOT_FALL_M)
        except (AttributeError, RuntimeError):
            return True
        props["dropped"] += bool(near)
        props["falls"] = props.get("falls", 0) + bool(fall)
        return not near and not fall

    def spot_ok(x, y):          # CARLA x, y -> net x, -y: not on a lane, not in or against a building, not in water,
        if lanes.on_lane(x, -y, SPOT_ROAD_M) or (walls is not None and walls(x, -y)) or (    # not against a pole
                water is not None and water(x, -y)):
            return False
        if road is not None and road(x, -y, SPOT_ROAD_M):
            return False
        if drive is not None and drive[0].on_lane(x + drive[1][0], drive[1][1] - y, SPOT_ROAD_M):
            return False
        return clear_of_props(x, y)

    heights = {}

    def walled(a, b):           # a facade, fence or wall between two pavement points in CARLA's level (geo.walled)
        if world is None or not hasattr(world, "cast_ray"):
            return False
        from .geo import level_ground, walled as wall_there
        try:
            if props["map"] is None:
                props["map"] = world.get_map()
            z = []
            for p in (a, b):
                key = (round(p[0], 1), round(p[1], 1))
                if key not in heights:
                    heights[key] = level_ground(world, props["map"], p[0], p[1])[0]
                z.append(heights[key])
            return wall_there(world, a, b, z[0], z[1])
        except (AttributeError, RuntimeError):
            return False

    def arm_fix(x, y):          # a pavement point off the lanes (off_lanes) and off the facades, as the kerb crowd's
        nx, ny = off_lanes(x, y)    # (crowdpeds.kerbs_off_facades): to the middle of a narrow pavement at most
        if facades is None:
            return nx, ny
        d, ux, uy = facades.distance([(nx, ny)])[0]
        room = KERB_FACADE_M if road is None else (float(road.distance([(nx, ny)])[0, 0]) + d) / 2
        gap = min(KERB_FACADE_M, room) - d
        if d <= 1e-9 or gap <= 0.03:
            return nx, ny
        qx, qy = float(nx + ux * gap), float(ny + uy * gap)
        return (qx, qy) if facades.distance([(qx, qy)])[0, 0] > d + 0.02 else (nx, ny)

    def off_lanes(x, y):        # a pavement point inside a lane SUMO drives or on CARLA's carriageway (map.xodr):
        nx, ny = x, y           # moved off it, unless into a building
        if drive is not None:
            nx, ny = drive[0].push_off(x + drive[1][0], drive[1][1] - y, ARM_LANE_M)
            nx, ny = nx - drive[1][0], drive[1][1] - ny
            if (nx, ny) != (x, y) and walls is not None and walls(nx, -ny):
                nx, ny = x, y
        if road is not None:    # (2026-12-13 twin_shibuya: walkers leaving a corner walked 14 m along the kerb line
            for m in (ARM_LANE_M, ROAD_EDGE_M):    # on CARLA's road, SUMO having no lane there, in front of the taxi)
                rx, ry = road.push(nx, -ny, m)
                if (rx, -ry) == (nx, ny) or walls is None or not walls(rx, ry):
                    return rx, -ry
        return nx, ny
    pois = []
    ext = getattr(sim, "extend", None) or {}
    for x, y, w in ext.get("pois") or []:
        pois.append((x, -y, w))
    sites = find_sites(tc, mdir, geo, signals, segs, centres_xy, sim.params, pois, log, spot_ok=spot_ok,
                       arm_fix=arm_fix, walled=walled)
    shut = sum(s.shut for s in sites)
    if shut:
        log(f"crossings: {shut} kerb ends left out: a wall in CARLA's level shuts their pavement within {ARM_MIN_M:g} m")
    if props["dropped"]:
        log(f"crossings: {props['dropped']} waiting spots left out: a pole, sign or other fixture within "
            f"{SLOT_PROP_M:.2f} m")
    if props.get("falls"):
        log(f"crossings: {props['falls']} waiting spots left out: a fall in the ground of {SLOT_FALL_M:g} m or more within {SLOT_DROP_M:.2f} m")
    sites = [s for s in sites if s.target > 0]
    if not sites:
        log("crossings: no busy or scramble crossing near the participants")
        return None
    rng = random.Random(int(sc["seed"]))
    move = movement(sim.params.get("country"))
    try:
        rain = (sim.world.get_weather().precipitation or 0.0) / 20.0
    except (RuntimeError, AttributeError):
        rain = 0.0
    lib = sim.world.get_blueprint_library()
    has_bike = any(b.has_attribute("base_type") and b.get_attribute("base_type").as_str().lower() == "bicycle"
                   for b in lib.filter("vehicle.*"))
    units = [draw_units(s.target, rng, sc, s.kind, sim.params, move, rain, has_bike=has_bike) for s in sites]
    lefthand = bool((tc.get("map") or {}).get("lefthand"))
    model = CrossingModel(sites, units, sc, sim.params, int(sc["seed"]), keep_left=lefthand, log=log)
    model.road, model.walls = road, facades
    model.outdoors()
    try:
        model.props = props_along(sites, scenery_props(mdir))
    except Exception as err:  # noqa: BLE001 - a refinement: the crowd without it rather than none
        log(f"crossings: no scenery props ({type(err).__name__}: {err})")
    for s in sites:
        log(f"crossings: {s.kind} site at {s.centre[0]:.0f}, {s.centre[1]:.0f}: {len(s.corners)} corners, "
            f"{len(s.legs)} legs ({sum(lg.kind == 'diagonal' for lg in s.legs)} diagonal, "
            f"{sum(bool(lg.marked) for lg in s.legs)} painted in OSM), {len(s.slots)} waiting "
            f"spots, {s.per_cycle:.0f} crossers per cycle ({s.per_cycle_from}) -> {s.target} walkers"
            + (f", lights {', '.join(s.tls)}" if s.kind == "scramble" else ""))
        if s.kind == "scramble":                     # where its legs run (CARLA x, y), to check them against the paint
            for lg in s.legs:
                (x0, y0), (x1, y1) = lg.ends()
                log(f"crossings:   leg {lg.k} {lg.kind} kerbs {lg.a.p[0]:.1f},{lg.a.p[1]:.1f} -> {lg.b.p[0]:.1f},"
                    f"{lg.b.p[1]:.1f}, walked {x0:.1f},{y0:.1f} -> {x1:.1f},{y1:.1f} ({lg.length:.1f} m, "
                    f"{lg.width:.1f} m wide), painted {lg.marked}{', on its band' if lg.line else ''}")
    log(f"crossings: kinds {_kind_counts(model)}; photo stops from CROWD's stopped mid-crossing "
        f"{move['stopped_pct']:.2f} % ({move['from']}); red-light share {model.jay:.4f}; rain {rain:.1f} mm/h")
    return CrossingCrowd(sim.world, model, signals, log, int(sc["seed"]))


def _kind_counts(model):
    out = {}
    for p in model.peds:
        k = p.kind + ("+child" if p.child else "") + ("+umbrella" if p.umbrella else "")
        out[k] = out.get(k, 0) + 1
    return dict(sorted(out.items(), key=lambda kv: -kv[1]))
