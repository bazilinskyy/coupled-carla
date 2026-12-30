#!/usr/bin/env python

# Copyright (c) 2020 Computer Vision Center (CVC) at the Universitat Autonoma de
# Barcelona (UAB).
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
""" This module is responsible for the management of the carla simulation. """

# ==================================================================================================
# -- imports ---------------------------------------------------------------------------------------
# ==================================================================================================

import logging
import math
import time

import carla  # pylint: disable=import-error

from ...compat import fine_timer
from .constants import INVALID_ACTOR_ID, SPAWN_OFFSET_Z

SEAT_M = 1.0           # coupled-carla: surface_lift asks CARLA again when the vehicle moved this far
SEAT_MPS = (2.5, 8.0)  # ... of a vehicle never driven with physics: from below the first speed on, until the second
ROAD_RECHECK_M = 0.3   # coupled-carla: road_z asks CARLA again when SUMO's height moved this much since its check


def _lifted(transform, dz=0.15):
    """coupled-carla: a transform a little above the road, so a vehicle with physics on lands on its wheels."""
    return carla.Transform(transform.location + carla.Location(z=dz), transform.rotation)


# ==================================================================================================
# -- carla simulation ------------------------------------------------------------------------------
# ==================================================================================================


class CarlaSimulation(object):
    """
    CarlaSimulation is responsible for the management of the carla simulation.
    """
    def __init__(self, host, port, step_length):
        fine_timer()             # coupled-carla: Windows: world.tick() at more than 64 ticks/s
        self.client = carla.Client(host, port)
        self.client.set_timeout(120.0)  # coupled-carla: 2 s is too short; the first ticks may wait ~40 s while the server builds the pedestrian navmesh of a generated world

        self.world = self.client.get_world()
        self.blueprint_library = self.world.get_blueprint_library()
        self.step_length = step_length

        # The following sets contain updated information for the current frame.
        self._active_actors = set()
        # coupled-carla: batched updates and caches, see synchronize_vehicle() and tick()
        self._pending, self._lights, self._kinds, self._tl_states = [], {}, {}, {}
        self.dead_actors = set()     # coupled-carla: walkers whose control came back "dead" (tick())
        self.frame_lights = {}   # coupled-carla: light state of each CARLA-driven vehicle at this frame (logger)
        self._side_tls = {}      # coupled-carla: the light actors on the side connection (use_side)
        self.spawned_actors = set()
        self.destroyed_actors = set()
        self._n_scanned, self._since_scan = None, 0      # coupled-carla: _same_actors
        self.snapshot = None     # coupled-carla: the world snapshot after the last tick (poses of physics actors)
        self._physics = set()    # coupled-carla: SUMO vehicles moved with physics on (bridge/animate.py)
        self._teleports, self._unstable = {}, {}     # coupled-carla: recent follow teleports; placed-until frame
        self._glide = {}         # coupled-carla: vehicles sliding back onto their pose: {id: (x, y, z, yaw) shown}
        self._still = {}         # coupled-carla: animated vehicles standing since frame (placed after STILL_TICKS)
        self._snapped_still = set()      # coupled-carla: ... and placed so
        self._shown = {}                 # coupled-carla: vehicle -> last frame it was placed on its pose (physics off)
        self.check_level = False   # coupled-carla: SUMO's heights match CARLA's roads: keep cars on their level (levels.py)
        self.level_teleports = 0   # coupled-carla: put back for being off their level or tipped (levels.py)
        self._road_z = {}          # coupled-carla: vehicle -> (frame, CARLA road height above its SUMO pose)
        self._placed = {}          # coupled-carla: vehicle -> (x, y, z) it was last placed at (place_vehicle)

        # Set traffic lights.
        self._tls = {}  # {landmark_id: traffic_ligth_actor}

        tmp_map = self.world.get_map()
        for landmark in tmp_map.get_all_landmarks_of_type('1000001'):
            if landmark.id != '':
                traffic_ligth = self.world.get_traffic_light(landmark)
                if traffic_ligth is not None:
                    self._tls[landmark.id] = traffic_ligth
        # coupled-carla: in a world generated from OpenDRIVE (generate_opendrive_world) get_traffic_light()
        # finds none of the lights, so they were never driven by SUMO and stayed red. Each light actor knows
        # its OpenDRIVE signal id, which is the landmark id SUMO uses.
        for actor in self.world.get_actors().filter('traffic.traffic_light'):
            opendrive_id = actor.get_opendrive_id()
            if opendrive_id and opendrive_id not in self._tls:
                self._tls[opendrive_id] = actor

    def get_actor(self, actor_id):
        """
        Accessor for carla actor.
        """
        return self.world.get_actor(actor_id)

    # This is a workaround to fix synchronization issues when other carla clients remove an actor in
    # carla without waiting for tick (e.g., running sumo co-simulation and manual control at the
    # same time)
    def get_actor_light_state(self, actor_id):
        """
        Accessor for carla actor light state.

        If the actor is not alive, returns None.
        """
        try:
            actor = self.get_actor(actor_id)
            return actor.get_light_state()
        except RuntimeError:
            return None

    def current_lights(self, actor_id):
        """
        coupled-carla: the light state of a SUMO-driven vehicle, as the bridge last set it; asked from the server
        only the first time (nothing else changes those lights).
        """
        lights = self._lights.get(actor_id)
        if lights is None:
            lights = self.get_actor_light_state(actor_id)
            if lights is None:
                return carla.VehicleLightState.NONE
            self._lights[actor_id] = lights
        return lights

    def queue(self, command):
        """
        coupled-carla: a carla.command sent with this tick's batch, just before the world ticks. On CARLA 1.0 two
        fire-and-forget calls in a row stall the next blocking one by ~40 ms (its rpclib lost TCP_NODELAY, so
        Nagle's algorithm waits for a delayed ACK); one batch per tick never does.
        """
        self._pending.append(command)

    def use_side(self, side_world):
        """
        coupled-carla: send traffic-light states over a second connection (see coupledcarla.side), where several
        in a row cannot stall the ticks. Fetches the light actors there once, now.
        """
        ids = [tl.id for tl in self._tls.values()]
        by_id = {a.id: a for a in side_world.get_actors(ids)} if ids else {}
        self._side_tls = {lid: by_id[tl.id] for lid, tl in self._tls.items() if tl.id in by_id}

    @property
    def traffic_light_ids(self):
        return set(self._tls.keys())

    def get_traffic_light_state(self, landmark_id):
        """
        Accessor for traffic light state.

        If the traffic ligth does not exist, returns None.
        """
        if landmark_id not in self._tls:
            return None
        return self._tls[landmark_id].state

    def switch_off_traffic_lights(self):
        """
        Switch off all traffic lights.
        """
        for actor in self.world.get_actors():
            if actor.type_id == 'traffic.traffic_light':
                actor.freeze(True)
                # We set the traffic light to 'green' because 'off' state sets the traffic light to
                # 'red'.
                actor.set_state(carla.TrafficLightState.Green)

    def spawn_actor(self, blueprint, transform):
        """
        Spawns a new actor.

            :param blueprint: blueprint of the actor to be spawned.
            :param transform: transform where the actor will be spawned.
            :return: actor id if the actor is successfully spawned. Otherwise, INVALID_ACTOR_ID.
        """
        transform = carla.Transform(transform.location + carla.Location(0, 0, SPAWN_OFFSET_Z),
                                    transform.rotation)

        batch = [
            carla.command.SpawnActor(blueprint, transform).then(
                carla.command.SetSimulatePhysics(carla.command.FutureActor, False))
        ]
        response = self.client.apply_batch_sync(batch, False)[0]
        if response.error:
            logging.error('Spawn carla actor failed. %s', response.error)
            return INVALID_ACTOR_ID

        return response.actor_id

    def destroy_actor(self, actor_id):
        """
        Destroys the given actor.
        """
        actor = self.world.get_actor(actor_id)
        if actor is not None:
            return actor.destroy()
        return False

    def synchronize_vehicle(self, vehicle_id, transform, lights=None):
        """
        Updates vehicle state.

            :param vehicle_id: id of the actor to be updated.
            :param transform: new vehicle transform (i.e., position and rotation).
            :param lights: new vehicle light state.
            :return: True if successfully updated. Otherwise, False.
        """
        # coupled-carla: queued and sent as one batch in tick(); one RPC per vehicle per tick was the
        # bottleneck (real-time factor fell to 0.2 with ~100 SUMO vehicles at 50 Hz).
        self._pending.append(carla.command.ApplyTransform(vehicle_id, transform))
        if not hasattr(self, '_shown'):
            self._shown = {}
        self._shown[vehicle_id] = getattr(self, 'tick_frame', 0) or 0     # on its pose now (follow_vehicle's lift)
        if lights is not None and self._lights.get(vehicle_id) != lights:
            self._lights[vehicle_id] = lights
            self._pending.append(carla.command.SetVehicleLightState(vehicle_id, carla.VehicleLightState(lights)))
        return True

    def road_z(self, vehicle_id, transform, frame):
        """coupled-carla: the height of CARLA's driving lane under a SUMO pose, on SUMO's level (asked at SUMO's
        height: levels are >= 5 m apart, netconvert's heights are off by up to ~3 m at junctions), refreshed every
        levels.CHECK_TICKS ticks per vehicle; None without the height check or off every lane. Between checks the
        road's height above SUMO's is kept, not the height itself: a car on a steep ramp moves 0.8 m in 5 ticks, and
        a kept height made its target a saw tooth that a placed car followed in 0.3 m steps every 0.1 s
        (tokyo_shibuya 2026-12-13, a taxi down an 18 deg ramp). SUMO's height moving more than ROAD_RECHECK_M since
        the check (netconvert's heights step at junctions) asks again at once."""
        from coupledcarla import levels  # pylint: disable=import-outside-toplevel
        if not getattr(self, 'check_level', False):
            return None
        loc = transform.location
        got = self._road_z.get(vehicle_id)
        if got is not None and frame - got[0] < levels.CHECK_TICKS and abs(loc.z - got[2]) <= ROAD_RECHECK_M:
            return None if got[1] is None else loc.z + got[1]
        try:
            if getattr(self, '_cmap', None) is None:       # once: get_map() fetches the whole OpenDRIVE
                self._cmap = self.world.get_map()
            wp = self._cmap.get_waypoint(loc, project_to_road=True, lane_type=carla.LaneType.Driving)
        except RuntimeError:
            wp = None
        z = levels.road_height(wp, loc)
        if z is not None:
            z += self.lane_lift(loc)
        self._road_z[vehicle_id] = (frame, None if z is None else z - loc.z, loc.z)
        return z

    def lane_lift(self, loc):
        """coupled-carla (cycle77): the <height> of the OpenDRIVE lane under loc when it is not a driving lane (a
        sidewalk the cycle track runs over: 0.15 m on the twins; levels.lane_heights), else 0."""
        from coupledcarla import levels  # pylint: disable=import-outside-toplevel
        if getattr(self, '_lane_heights', None) is None:
            try:
                self._lane_heights = levels.lane_heights(self._cmap.to_opendrive())
            except Exception:  # pylint: disable=broad-except
                self._lane_heights = {}
        if not self._lane_heights:
            return 0.0
        try:
            wp = self._cmap.get_waypoint(loc, project_to_road=False, lane_type=carla.LaneType.Any)
        except RuntimeError:
            return 0.0
        if wp is None or wp.lane_type == carla.LaneType.Driving:
            return 0.0
        return self._lane_heights.get((wp.road_id, wp.section_id, wp.lane_id), 0.0)

    def follow_vehicle(self, vehicle_id, transform, speed, yaw_rate, length, lights=None):
        """
        coupled-carla: moves a SUMO vehicle with physics on along its SUMO pose (bridge/animate.py), so its wheels
        roll and steer and a cyclist pedals. Falls back to a transform while CARLA has no pose for it yet.
        """
        from .. import animate  # pylint: disable=import-outside-toplevel
        cmd = carla.command
        frame = getattr(self, 'tick_frame', 0) or 0
        road_z = self.road_z(vehicle_id, transform, frame)
        if road_z is not None:      # put down on CARLA's road of SUMO's level, not at netconvert's height
            transform = carla.Transform(carla.Location(transform.location.x, transform.location.y, road_z),
                                        transform.rotation)
        standing = abs(speed) < animate.STILL_MPS
        if self._unstable.get(vehicle_id, -1) > frame:      # it kept leaving its pose: placed for a while
            if standing:
                self._still.setdefault(vehicle_id, frame)
            else:
                self._still.pop(vehicle_id, None)
            return self.place_vehicle(vehicle_id, transform, lights)
        if standing:
            # standing a while: placed with physics off, so walkers around it cannot shove it (2026-12-03, Shibuya: a
            # truck standing in the scramble box swung 0.9 m and 15 deg among the crowd, 7.4 m/s^2, twice). One that
            # has no physics now (placed for the unstable pause, or animated only now) stays placed at once: physics
            # switched on under a standing car dropped and rocked it until STILL_TICKS put it back (twin_shibuya
            # 2026-12-05: the taxi at the red when its unstable pause ran out, 0.73 m, 0.5 s; the jolt started the clip)
            since = self._still.setdefault(vehicle_id, frame)
            if vehicle_id not in self._physics or frame - since >= animate.STILL_TICKS:
                self._snapped_still.add(vehicle_id)
                return self.place_vehicle(vehicle_id, transform, lights)
        else:
            self._still.pop(vehicle_id, None)
        resumed = vehicle_id not in self._physics and vehicle_id in self._snapped_still
        # a vehicle placed on its pose up to now (it drove into the animate radius, in plain view of a chase camera
        # 60 m ahead) is on the road already: lifted 0.15 m and dropped, it bounced on its suspension (2026-12-12,
        # eindhoven_rush_hour: five buses at the station's stops jumped 0.15 m one after another as the car passed)
        shown = frame - getattr(self, '_shown', {}).get(vehicle_id, -10 ** 9) <= animate.SHOWN_TICKS
        snap = self.snapshot.find(vehicle_id) if self.snapshot is not None else None
        if vehicle_id not in self._physics or snap is None:
            self._physics.add(vehicle_id)
            self._pending.append(cmd.SetSimulatePhysics(vehicle_id, True))
            # pulling away after standing placed, or placed on its pose until now (on the road already): no drop
            # from the usual lift, which is for a vehicle CARLA has not shown on its pose yet. It starts from the
            # pose CARLA shows (a glide or a height still on its way to the target): from the target it moved
            # 0.11 m and rose 0.10 m in one tick (a bus at 15 km/h, eindhoven_rush_hour 2026-12-12); follow pulls
            # it onto the target with physics
            start = transform
            if (resumed or shown) and snap is not None:
                t0 = snap.get_transform()
                off = math.hypot(t0.location.x - transform.location.x, t0.location.y - transform.location.y)
                if off < animate.HANDOVER_SHOWN_M and \
                        abs(t0.location.z - transform.location.z) <= animate.GLIDE_DZ_FAR_M:
                    start = carla.Transform(t0.location, carla.Rotation(transform.rotation.pitch, t0.rotation.yaw,
                                                                          transform.rotation.roll))
            self._pending.append(cmd.ApplyTransform(vehicle_id, _lifted(
                start, animate.SETTLE_LIFT_M if (resumed or shown) else animate.FIRST_LIFT_M)))
            self._snapped_still.discard(vehicle_id)
            self._glide.pop(vehicle_id, None)
            self.__dict__.setdefault('_seated', {}).pop(vehicle_id, None)
            self.__dict__.setdefault('_placed', {}).pop(vehicle_id, None)
            vx, vy = animate.velocity(speed, transform.rotation.yaw)
            self._pending.append(cmd.ApplyTargetVelocity(vehicle_id, carla.Vector3D(vx, vy, 0.0)))
        else:
            now = snap.get_transform()
            f = animate.follow((transform.location.x, transform.location.y, transform.rotation.yaw),
                               (now.location.x, now.location.y, now.rotation.yaw), speed, yaw_rate,
                               animate.wheelbase(length), snap.get_velocity().z,
                               dz=(road_z - now.location.z) if road_z is not None else None,
                               tilt=(now.rotation.pitch, now.rotation.roll))
            if f["why"] in ("level", "tipped"):
                self.level_teleports += 1
            if f["teleport"] and f["why"] in ("position", "heading", "climbing"):
                # held back by something (a kerb, a pole, another body) or off its heading: placed with physics off
                # for a while and slid back onto its SUMO pose over a few ticks, not put back in one jump (buses and
                # bikes jumped 1.2 m in view: Eindhoven rush hour, Tokyo); or up a kerb or a bank beside its lane
                self._teleports[vehicle_id] = self._teleports.get(vehicle_id, []) + [frame]
                self._unstable[vehicle_id] = frame + animate.UNSTABLE_PAUSE_TICKS
                return self.place_vehicle(vehicle_id, transform, lights)
            if f["teleport"]:
                self._pending.append(cmd.ApplyTransform(vehicle_id, _lifted(transform)))
                recent = [t for t in self._teleports.get(vehicle_id, []) if frame - t < animate.UNSTABLE_TICKS]
                self._teleports[vehicle_id] = recent + [frame]
                if len(recent) + 1 >= animate.UNSTABLE_TELEPORTS:
                    # two bikes side by side in SUMO push each other round with physics on (they spun on the spot):
                    # placed with physics off for a while instead
                    self._unstable[vehicle_id] = frame + animate.UNSTABLE_PAUSE_TICKS
                    self._teleports.pop(vehicle_id, None)
                    return self.place_vehicle(vehicle_id, transform, lights)
            self._pending.append(cmd.ApplyTargetVelocity(vehicle_id, carla.Vector3D(*f["velocity"])))
            self._pending.append(cmd.ApplyTargetAngularVelocity(vehicle_id, carla.Vector3D(0.0, 0.0, f["angular_z"])))
            self._pending.append(cmd.ApplyVehicleControl(vehicle_id, carla.VehicleControl(
                throttle=f["throttle"], steer=f["steer"], brake=f["brake"])))
        if lights is not None and self._lights.get(vehicle_id) != lights:
            self._lights[vehicle_id] = lights
            self._pending.append(cmd.SetVehicleLightState(vehicle_id, carla.VehicleLightState(lights)))

    def surface_lift(self, vehicle_id, transform):
        """coupled-carla: how far the road CARLA shows under a vehicle placed after driving with physics lies above its
        lane's height (0 .. animate.GLIDE_DZ_FAR_M; the mean under its four wheels, asked again after SEAT_M). Where
        two roads of a generated map overlap, the upper one is 0.1-0.2 m over the lower one's lane: a car stopping
        there sank into the road and was thrown up 0.11 m as it drove on (eindhoven_rush_hour 2026-12-25)."""
        from .. import animate  # pylint: disable=import-outside-toplevel
        from coupledcarla import geo  # pylint: disable=import-outside-toplevel
        loc, got = transform.location, self._seated.get(vehicle_id)
        if got is not None and math.hypot(loc.x - got[0], loc.y - got[1]) < SEAT_M:
            return got[2]
        lift, world = 0.0, getattr(self, 'world', None)
        if world is not None and hasattr(world, 'cast_ray'):
            yaw = math.radians(transform.rotation.yaw)
            c, s = math.cos(yaw), math.sin(yaw)
            zs = [geo.floor_under(world, loc.x + c * a - s * b, loc.y + s * a + c * b, loc.z)
                  for a in (1.3, -1.3) for b in (0.75, -0.75)]
            if None not in zs:
                lift = sum(zs) / len(zs) - loc.z
                lift = lift if 0.02 < lift <= animate.GLIDE_DZ_FAR_M else 0.0
        self._seated[vehicle_id] = (loc.x, loc.y, lift)
        return lift

    def _seat_slow(self, vehicle_id, loc, seated):
        """coupled-carla: a vehicle placed all along that comes to a stop is seated on the road shown too: physics, which
        starts as it drives on, threw a car up 0.11 m that had stood in the upper of two roads (eindhoven_rush_hour
        2026-12-25). Only slow ones: a look costs four rays a metre."""
        was = self.__dict__.setdefault('_placed', {}).get(vehicle_id)
        if was is None:
            return
        v = math.hypot(loc.x - was[0], loc.y - was[1]) / (getattr(self, 'step_length', None) or 0.02)
        if vehicle_id not in seated and v < SEAT_MPS[0]:
            seated[vehicle_id] = None
        elif vehicle_id in seated and v > SEAT_MPS[1]:
            seated.pop(vehicle_id)

    def place_vehicle(self, vehicle_id, transform, lights=None):
        """coupled-carla: synchronize_vehicle, switching physics off first for a vehicle that followed with it. A vehicle
        whose shown pose is off its target (it followed with physics and fell behind) slides onto it at most
        animate.GLIDE_M per tick and animate.GLIDE_DEG of heading (_glide), instead of jumping."""
        from .. import animate  # pylint: disable=import-outside-toplevel
        # on CARLA's road, as a followed vehicle is (follow_vehicle), not at netconvert's height: switching between
        # the two showed as a 6 cm hop of a car standing at a light (eindhoven_rush_hour 2026-12-12); only when near
        # SUMO's height (animate.PLACED_ROAD_DZ_M), else the lane found may be another road's, metres above or below
        road_z = self.road_z(vehicle_id, transform, getattr(self, 'tick_frame', 0) or 0)
        if road_z is not None and abs(road_z - transform.location.z) <= animate.PLACED_ROAD_DZ_M:
            transform = carla.Transform(carla.Location(transform.location.x, transform.location.y, road_z),
                                        transform.rotation)
        seated = self.__dict__.setdefault('_seated', {})
        if vehicle_id in self._physics:
            seated[vehicle_id] = None       # it stood on what CARLA's road is there, and stays on it
        else:
            self._seat_slow(vehicle_id, transform.location, seated)
        if vehicle_id in seated:
            lift = self.surface_lift(vehicle_id, transform)
            if lift:
                loc = transform.location
                transform = carla.Transform(carla.Location(loc.x, loc.y, loc.z + lift), transform.rotation)
        if vehicle_id in self._physics:
            self._physics.discard(vehicle_id)
            self._pending.append(carla.command.SetSimulatePhysics(vehicle_id, False))
            snap = self.snapshot.find(vehicle_id) if self.snapshot is not None else None
            if snap is not None:
                t = snap.get_transform()
                self._glide[vehicle_id] = (t.location.x, t.location.y, t.location.z, t.rotation.yaw)
                self.__dict__.setdefault('_glide_tilt', {})[vehicle_id] = (t.rotation.pitch, t.rotation.roll)
        elif vehicle_id not in self._glide:
            loc = transform.location
            z = animate.placed_z(self.__dict__.setdefault('_placed', {}).get(vehicle_id), (loc.x, loc.y, loc.z))
            if z != loc.z:
                transform = carla.Transform(carla.Location(loc.x, loc.y, z), transform.rotation)
        g = self._glide.get(vehicle_id)
        if g is not None:
            loc, rot = transform.location, transform.rotation
            pose, done = animate.glide(g, (loc.x, loc.y, loc.z, rot.yaw))
            # pitch and roll too turn from the shown ones at most GLIDE_DEG a tick: from a car's physics pose onto
            # SUMO's they snapped 5 -> 16 deg in one tick on a steep junction (kigali_hills 2026-12-13)
            tilts = self.__dict__.setdefault('_glide_tilt', {})
            tilt = tilts.get(vehicle_id, (rot.pitch, rot.roll))
            tilt = tuple(a + max(-animate.GLIDE_DEG, min(animate.GLIDE_DEG, animate.wrap_deg(b - a)))
                         for a, b in zip(tilt, (rot.pitch, rot.roll)))
            if done and all(abs(animate.wrap_deg(b - a)) < 1e-6 for a, b in zip(tilt, (rot.pitch, rot.roll))):
                self._glide.pop(vehicle_id, None)
                tilts.pop(vehicle_id, None)
            else:
                self._glide[vehicle_id] = pose
                tilts[vehicle_id] = tilt
                transform = carla.Transform(carla.Location(pose[0], pose[1], pose[2]),
                                            carla.Rotation(tilt[0], pose[3], tilt[1]))
        self.__dict__.setdefault('_placed', {})[vehicle_id] = (transform.location.x, transform.location.y,
                                                             transform.location.z)
        return self.synchronize_vehicle(vehicle_id, transform, lights)

    def synchronize_traffic_light(self, landmark_id, state):
        """
        Updates traffic light state.

            :param landmark_id: id of the landmark to be updated.
            :param state: new traffic light state.
            :return: True if successfully updated. Otherwise, False.
        """
        if not landmark_id in self._tls:
            logging.warning('Landmark %s not found in carla', landmark_id)
            return False

        if self._tl_states.get(landmark_id) == state:   # coupled-carla: only send changes
            return True
        self._tl_states[landmark_id] = state
        traffic_light = self._side_tls.get(landmark_id)
        if traffic_light is None:
            traffic_light = self._tls[landmark_id]
        traffic_light.set_state(state)
        return True

    SCAN_EVERY = 10     # ticks: the snapshot's actors are all read at least this often

    def _same_actors(self):
        """
        coupled-carla: whether the snapshot need not be read actor by actor this tick: it holds as many actors as at the
        last full reading, and every vehicle known then. A server that sends static props (a stock one) lists each
        scenery mesh every tick, and reading 49,000 of them took some 0.12 s a tick (Port Said, 2026-12-30). What this
        can miss, a vehicle that came in the very tick another actor left, is found within SCAN_EVERY ticks.
        """
        n, self._since_scan = len(self.snapshot), self._since_scan + 1
        if n == self._n_scanned and self._since_scan < self.SCAN_EVERY and \
                all(self.snapshot.has_actor(i) for i in self._active_actors):
            return True
        self._n_scanned, self._since_scan = n, 0
        return False

    def tick(self):
        """
        Tick to carla simulation.
        """
        if self._pending:
            # sync: on CARLA 1.0 a fire-and-forget batch followed by the tick still waited for a delayed ACK on
            # Windows (win5090: 43 ms per tick against the server's 17 ms); waiting for its reply costs ~0.3 ms
            replies = self.client.apply_batch_sync(self._pending, False)
            # coupled-carla: walkers CARLA 1.0 killed (a vehicle came within their capsule + 50 cm): their controls
            # come back "Walker is already dead"; the crowds replace or remove them (crowdpeds, scramble)
            for cmd, rep in zip(self._pending, replies or ()):
                err = getattr(rep, "error", "") or ""
                if err and "dead" in err.lower() and hasattr(cmd, "actor_id"):
                    self.dead_actors.add(cmd.actor_id)
            self._pending = []
        self.tick_frame = self.world.tick()
        self.tick_wall = time.time()      # coupled-carla: when this frame's tick returned (station latency)
        self.frame_lights = {}

        # Update data structures for the current frame. coupled-carla: from the local snapshot, asking the
        # server only about actors not seen before (get_actors() every tick was another bottleneck).
        self.snapshot = self.world.get_snapshot()
        if self._same_actors():
            self.spawned_actors, self.destroyed_actors = set(), set()
            return
        ids = {a.id for a in self.snapshot}
        for new_id in ids - self._kinds.keys():
            actor = self.world.get_actor(new_id)
            self._kinds[new_id] = actor is not None and actor.type_id.startswith('vehicle.')
        for gone in self._kinds.keys() - ids:
            del self._kinds[gone]
            self._lights.pop(gone, None)
            self._physics.discard(gone)
            self._teleports.pop(gone, None)
            self._unstable.pop(gone, None)
            self._still.pop(gone, None)
            self._snapped_still.discard(gone)
            getattr(self, '_shown', {}).pop(gone, None)
            self.__dict__.setdefault('_placed', {}).pop(gone, None)
            self.__dict__.setdefault('_seated', {}).pop(gone, None)
        current_actors = {i for i in ids if self._kinds.get(i)}
        self.spawned_actors = current_actors.difference(self._active_actors)
        self.destroyed_actors = self._active_actors.difference(current_actors)
        self._active_actors = current_actors

    def close(self):
        """
        Closes carla client.
        """
        # coupled-carla: only the light actors (one filtered list, not every scenery actor's type), and while the
        # server is still synchronous (SimulationSynchronization.close): asynchronous, it answers one call per frame
        for actor in self.world.get_actors().filter('traffic.traffic_light'):
            actor.freeze(False)
