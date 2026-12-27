#!/usr/bin/env python

# Copyright (c) 2020 Computer Vision Center (CVC) at the Universitat Autonoma de
# Barcelona (UAB).
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
"""
SUMO <-> CARLA synchronisation, vendored from CARLA 0.9.16 Co-Simulation/Sumo/run_synchronization.py.

Changes for coupled-carla: imported as a module (no CLI, no SUMO_HOME path hack; traci and sumolib come from
pip), and the Traffic Manager port is configurable because port 8000 is often taken. Level of detail (SUMO actors
in CARLA only near the participants, far ones subscribed to their pose only), batched CARLA updates, light states
from the bridge's own cache and a cached traffic-light index keep a tick within a few ms of the server's own.
"""

# ==================================================================================================
# -- imports ---------------------------------------------------------------------------------------
# ==================================================================================================

import argparse
import logging
import os
import sys
import time


# ==================================================================================================
# -- sumo integration imports ----------------------------------------------------------------------
# ==================================================================================================

from .sumo_integration.bridge_helper import BridgeHelper  # pylint: disable=wrong-import-position
from .sumo_integration.carla_simulation import CarlaSimulation  # pylint: disable=wrong-import-position
from .sumo_integration.constants import INVALID_ACTOR_ID  # pylint: disable=wrong-import-position
from .sumo_integration.sumo_simulation import SumoSimulation  # pylint: disable=wrong-import-position
from . import animate  # pylint: disable=wrong-import-position
from . import pipeline  # pylint: disable=wrong-import-position

# ==================================================================================================
# -- synchronization_loop --------------------------------------------------------------------------
# ==================================================================================================


def model_extent(sumo_hl, sumo_hw, model, cap=2.0):
    """coupled-carla: half extents for a SUMO vehicle's pose: the larger of SUMO's and its CARLA model's (model (half
    length, half width) or None), the model's at most cap times SUMO's (an odd bounding box). 2026-12-02, Shibuya:
    a SUMO car drawn as CARLA's Carlacola truck; walkers kept off the car's discs and walked through the truck's
    front."""
    if not model:
        return sumo_hl, sumo_hw
    return (max(sumo_hl, min(model[0], cap * sumo_hl)), max(sumo_hw, min(model[1], cap * sumo_hw)))


class SimulationSynchronization(object):
    """
    SimulationSynchronization class is responsible for the synchronization of sumo and carla
    simulations.
    """
    def __init__(self,
                 sumo_simulation,
                 carla_simulation,
                 tls_manager='none',
                 sync_vehicle_color=False,
                 sync_vehicle_lights=False,
                 tm_port=8000,
                 focus=None,
                 radius=None,
                 animate_radius=0.0,
                 smooth_paths=True,
                 driver_mix_seed=None,
                 red_running=False,
                 depart_hide_m=0.0):

        self.sumo = sumo_simulation
        self.carla = carla_simulation

        self.tls_manager = tls_manager
        self.sync_vehicle_color = sync_vehicle_color
        self.sync_vehicle_lights = sync_vehicle_lights

        if tls_manager == 'carla':
            self.sumo.switch_off_traffic_lights()
        elif tls_manager == 'sumo':
            self.carla.switch_off_traffic_lights()

        # coupled-carla level of detail: SUMO simulates the whole network, but a SUMO actor exists in CARLA
        # only while it is within `radius` metres of one of the locations focus() returns (the participants);
        # it is removed again beyond radius + 30 m. Each CARLA vehicle costs server time every tick (a
        # cyclist about 3 ms), so this is what keeps a city-sized map real time.
        self.focus = focus
        self.radius = radius
        # coupled-carla: what a drone pilot's camera sees from above reaches far beyond `radius` (run.py sets these
        # for drone pilots: drones.view): a SUMO actor also exists in CARLA within view_radius of the points
        # view_focus() returns (spread over the camera's ground footprint); these never hide departures or decide
        # who moves with physics, which stay with focus()
        self.view_focus = None
        self.view_radius = 0.0
        self.view_max = 0              # at most this many SUMO actors in CARLA for the views alone (0: no limit)
        self._view_ids = set()         # SUMO ids in CARLA only for a view point (not near a participant)
        self.view_capped = 0           # spawns the limit held back (summary)
        # coupled-carla: SUMO vehicles within animate_radius of a participant move with physics on, so wheels roll
        # and cyclists pedal (bridge/animate.py); velocity and poses give every SUMO vehicle's speed to the CARLA
        # side (CARLA reads 0 m/s for one placed with physics off): {carla id: (vx, vy)}, {carla id: (x, y, yaw,
        # speed, half length, half width)}, refilled in place every tick
        self.animate_radius = float(animate_radius or 0.0)
        self.velocity, self.poses, self._prev_yaw = {}, {}, {}
        # coupled-carla: each SUMO vehicle in CARLA drives a smoothed copy of its SUMO path (animate.PathSmoother:
        # lateral acceleration and steering rate of a human driver, a short lag), so a kink in a SUMO lane or a
        # sharp junction shape is not shown as a swerve; a participant on the SUMO driver gets the gentler limits
        # coupled-carla: each new SUMO vehicle gets its own driver (drivermix.py); None: the vTypes' values for all
        self.driver_mix_seed = driver_mix_seed
        self.red_running = red_running
        self.depart_hide_m = depart_hide_m
        self.smooth_paths = bool(smooth_paths)
        self.smoothers = {}
        self.lane_shapes = None
        if self.smooth_paths and getattr(self.sumo, "net_file", None):
            try:
                self.lane_shapes = animate.LaneShapes(self.sumo.net_file)
            except Exception as err:  # noqa: BLE001 - no look-ahead: kinks are smoothed over the body only
                logging.warning("lane shapes for the look-ahead not read (%s)", err)
        # coupled-carla: CARLA actors whose SUMO vehicle drives them (a participant on the SUMO driver, inputs.py):
        # {sumo id: carla id}; mapped like SUMO's own vehicles once SUMO has inserted them, never spawned, despawned
        # or destroyed by the bridge. arrived_adopted: those SUMO took off the network this tick.
        self.adopted, self.arrived_adopted = {}, set()
        self._sumo_live = set()   # SUMO-controlled actors currently in SUMO (subscribed)
        self._lod_tick = 0
        self._common_landmarks = None   # coupled-carla: traffic lights both sides know (cached, see tick())
        # coupled-carla: laps(name) is called after each part of tick() (run.py times them for its profile line)
        self.laps = lambda name: None

        # coupled-carla: the pipelined tick (bridge/pipeline.py; configure_pipeline() turns it on). hooks run at each
        # SUMO-step boundary, before the step starts (where TraCI calls cost no wait); sumo_stepped says whether this
        # tick had a SUMO step (always on the plain tick).
        self.pipelined, self.ratio, self.threaded, self.near = False, 1, False, False
        self.hooks = []
        self.sumo_stepped = True

        # Mapped actor ids.
        self.sumo2carla_ids = {}  # Contains only actors controlled by sumo.
        self.carla2sumo_ids = {}  # Contains only actors controlled by carla.

        BridgeHelper.blueprint_library = self.carla.world.get_blueprint_library()
        BridgeHelper.offset = self.sumo.get_net_offset()

        # Configuring carla simulation in sync mode.
        settings = self.carla.world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = self.carla.step_length
        self.carla.world.apply_settings(settings)

        # coupled-carla: CARLA's Traffic Manager is not used (SUMO drives the traffic), and creating it builds
        # its own map of the whole network, which segfaults on some OSM-derived maps (Luang Prabang). It is
        # only started when a port is given.
        if tm_port:
            traffic_manager = self.carla.client.get_trafficmanager(tm_port)
            traffic_manager.set_synchronous_mode(True)

    def tick(self):
        """
        Tick to simulation synchronization
        """
        if getattr(self, "pipelined", False):
            return self._tick_pipelined()
        laps = self.laps
        lod = bool(self.focus and self.radius)
        # -----------------
        # sumo-->carla sync
        # -----------------
        self.sumo.tick()
        laps("sumo_step")

        # New sumo actors (not controlled by carla) are subscribed; whether they appear in carla is decided
        # by the level-of-detail pass below. coupled-carla: with level of detail, to their pose only until then.
        sumo_spawned_actors = self.sumo.spawned_actors - set(self.carla2sumo_ids.values())
        for sumo_actor_id in sumo_spawned_actors & self.adopted.keys():     # coupled-carla: a SUMO-driven participant
            self.sumo.subscribe(sumo_actor_id)
            self.sumo2carla_ids[sumo_actor_id] = self.adopted[sumo_actor_id]
        sumo_spawned_actors -= self.adopted.keys()
        sumo_spawned_actors = self._new_departures(sumo_spawned_actors)
        for sumo_actor_id in sumo_spawned_actors:
            if lod:
                self.sumo.subscribe_pose(sumo_actor_id)
            else:
                self.sumo.subscribe(sumo_actor_id)
            self._sumo_live.add(sumo_actor_id)

        # Destroying sumo arrived actors in carla.
        self.arrived_adopted = self.sumo.destroyed_actors & self.adopted.keys()
        for sumo_actor_id in self.arrived_adopted:      # coupled-carla: the participant's car stays in CARLA
            self.sumo2carla_ids.pop(sumo_actor_id, None)
        for sumo_actor_id in self.sumo.destroyed_actors - self.adopted.keys():
            self._sumo_live.discard(sumo_actor_id)
            if sumo_actor_id in self.sumo2carla_ids:
                self.carla.destroy_actor(self.sumo2carla_ids.pop(sumo_actor_id))

        # coupled-carla: SUMO also removes the twin of a CARLA-driven car: one standing still for time-to-teleport
        # (120 s, e.g. a participant waiting with SUMO traffic queued behind it) is teleported along its one-edge
        # route and arrives. get_actor() on the gone twin raised KeyError and ended the trial; it gets a new twin
        # below instead, where new CARLA actors get theirs.
        lost_twins = {carla_actor_id for carla_actor_id, sumo_actor_id in self.carla2sumo_ids.items()
                      if sumo_actor_id in self.sumo.destroyed_actors}
        for carla_actor_id in lost_twins:
            logging.warning('SUMO removed the twin %s of CARLA actor %s; adding a new one',
                            self.carla2sumo_ids.pop(carla_actor_id), carla_actor_id)

        # Level of detail: every 5 ticks (and for actors that just appeared), spawn in carla what is near a
        # participant and remove what has gone far.
        self._lod_tick += 1
        centres = self.focus() if (self.focus and self.radius) else None
        check = self._sumo_live if self._lod_tick % 5 == 0 else sumo_spawned_actors & self._sumo_live
        views = self._views() if (centres is not None and check) else []
        for sumo_actor_id in list(check):
            pose = self.sumo.get_pose(sumo_actor_id)
            if pose is None:
                continue
            carla_transform = BridgeHelper.get_carla_transform(*pose)
            loc = carla_transform.location
            if centres is None:
                near = far = None
            else:
                near, far = self._near_far(loc, centres, views)
            in_carla = sumo_actor_id in self.sumo2carla_ids
            by_view = bool(views) and near and not self._near_far(loc, centres, None)[0]
            if not in_carla and near and by_view and self._view_full():
                self.view_capped = getattr(self, "view_capped", 0) + 1
                continue
            if not in_carla and (centres is None or near):
                if lod:   # everything about it now (traci fills the results at once, without a step)
                    self.sumo.subscribe(sumo_actor_id)
                sumo_actor = self.sumo.get_actor(sumo_actor_id)
                carla_blueprint = BridgeHelper.get_carla_blueprint(sumo_actor, self.sync_vehicle_color, sumo_actor_id)
                if carla_blueprint is None:
                    self.sumo.unsubscribe(sumo_actor_id)
                    self._sumo_live.discard(sumo_actor_id)
                    continue
                carla_actor_id = self.carla.spawn_actor(carla_blueprint, carla_transform)
                if carla_actor_id != INVALID_ACTOR_ID:
                    self.sumo2carla_ids[sumo_actor_id] = carla_actor_id
                    self._note_model(carla_actor_id, carla_blueprint)
                    if by_view:
                        self.__dict__.setdefault("_view_ids", set()).add(sumo_actor_id)
                elif lod:
                    self.sumo.unsubscribe(sumo_actor_id)   # SUMO adds to a subscription: drop it first
                    self.sumo.subscribe_pose(sumo_actor_id)
            elif in_carla and far:
                self.__dict__.get("_view_ids", set()).discard(sumo_actor_id)
                self.carla.destroy_actor(self.sumo2carla_ids.pop(sumo_actor_id))
                if lod:
                    self.sumo.unsubscribe(sumo_actor_id)
                    self.sumo.subscribe_pose(sumo_actor_id)
        laps("lod")

        self._place_sumo_actors(self.sumo.get_actor, centres)
        laps("sumo_to_carla")

        # Updates traffic lights in carla based on sumo information.
        if self.tls_manager == 'sumo':
            # coupled-carla: both id sets are fixed (SUMO's changes only with a light's program)
            sumo_ids = self.sumo.traffic_light_ids
            if self._common_landmarks is None or self._common_landmarks[0] != sumo_ids:
                self._common_landmarks = (sumo_ids, sumo_ids & self.carla.traffic_light_ids)
            for landmark_id in self._common_landmarks[1]:
                sumo_tl_state = self.sumo.get_traffic_light_state(landmark_id)
                carla_tl_state = BridgeHelper.get_carla_traffic_light_state(sumo_tl_state)

                self.carla.synchronize_traffic_light(landmark_id, carla_tl_state)
        laps("lights")

        # -----------------
        # carla-->sumo sync
        # -----------------
        self.carla.tick()
        laps("carla_tick")

        # Spawning new carla actors (not controlled by sumo)
        carla_spawned_actors = (self.carla.spawned_actors | (lost_twins - self.carla.destroyed_actors)) - \
            set(self.sumo2carla_ids.values()) - set(self.adopted.values())
        for carla_actor_id in carla_spawned_actors:
            carla_actor = self.carla.get_actor(carla_actor_id)
            if carla_actor is None:     # coupled-carla: gone meanwhile (a lost twin's car)
                continue

            type_id = BridgeHelper.get_sumo_vtype(carla_actor)
            color = carla_actor.attributes.get('color', None) if self.sync_vehicle_color else None
            if type_id is not None:
                sumo_actor_id = self.sumo.spawn_actor(type_id, color)
                if sumo_actor_id != INVALID_ACTOR_ID:
                    self.carla2sumo_ids[carla_actor_id] = sumo_actor_id
                    self.sumo.subscribe(sumo_actor_id)

        # Destroying required carla actors in sumo.
        for carla_actor_id in self.carla.destroyed_actors:
            for sid in [k for k, v in self.adopted.items() if v == carla_actor_id]:   # coupled-carla
                self.adopted.pop(sid)
                if self.sumo2carla_ids.pop(sid, None) is not None:
                    self.sumo.destroy_actor(sid)
            if carla_actor_id in self.carla2sumo_ids:
                self.sumo.destroy_actor(self.carla2sumo_ids.pop(carla_actor_id))

        # Updating carla actors in sumo.
        for carla_actor_id in self.carla2sumo_ids:
            sumo_actor_id = self.carla2sumo_ids[carla_actor_id]

            carla_actor = self.carla.get_actor(carla_actor_id)
            sumo_actor = self.sumo.get_actor(sumo_actor_id)

            sumo_transform = BridgeHelper.get_sumo_transform(carla_actor.get_transform(),
                                                             carla_actor.bounding_box.extent)
            if self.sync_vehicle_lights:
                carla_lights = self.carla.get_actor_light_state(carla_actor_id)
                self.carla.frame_lights[carla_actor_id] = carla_lights   # coupled-carla: the logger reuses it
                if carla_lights is not None:
                    sumo_lights = BridgeHelper.get_sumo_lights_state(sumo_actor.signals,
                                                                     carla_lights)
                else:
                    sumo_lights = None
            else:
                sumo_lights = None

            self.sumo.synchronize_vehicle(sumo_actor_id, sumo_transform, sumo_lights)

        # Updates traffic lights in sumo based on carla information.
        if self.tls_manager == 'carla':
            common_landmarks = self.sumo.traffic_light_ids & self.carla.traffic_light_ids
            for landmark_id in common_landmarks:
                carla_tl_state = self.carla.get_traffic_light_state(landmark_id)
                sumo_tl_state = BridgeHelper.get_sumo_traffic_light_state(carla_tl_state)

                # Updates all the sumo links related to this landmark.
                self.sumo.synchronize_traffic_light(landmark_id, sumo_tl_state)
        laps("carla_to_sumo")

    def _new_departures(self, departed):
        """coupled-carla: SUMO's new vehicles of this step, minus those inserted in sight (_drop_departures_in_sight),
        each given its own driver (drivermix.py) when driver_mix_seed is set. Plain and pipelined tick alike."""
        departed = self._drop_departures_in_sight(departed)
        self._extend_arrivals_in_sight()
        if getattr(self, "driver_mix_seed", None) is not None:
            import traci  # pylint: disable=import-outside-toplevel
            from coupledcarla import drivermix  # pylint: disable=import-outside-toplevel
            for sumo_actor_id in departed:
                if sumo_actor_id.startswith("carla"):      # a CARLA actor's twin: driven by CARLA
                    continue
                try:
                    drivermix.apply(sumo_actor_id, traci.vehicle.getVehicleClass(sumo_actor_id), self.driver_mix_seed,
                                    red_running=getattr(self, "red_running", False))
                except traci.TraCIException:
                    pass
        return departed

    def _drop_departures_in_sight(self, departed):
        """coupled-carla: a car or bike that SUMO inserts within depart_hide_m of a participant or free camera (a
        trip starting on an inner street) would appear out of nowhere in front of them (Tokyo clip: a car 40 m from
        the camera): it is taken out of SUMO before it is shown. So is one that depart_block(x, y) (CARLA) names: a
        trip starting among walkers (a Mini inserted on the Shibuya scramble's corner killed 15 waiting walkers,
        2026-11-29) or in a film camera's picture (run.py). Buses (their line's first stop) and CARLA actors' twins
        and the scripted e-scooters (micromobility.py) stay. Returns the departures that remain."""
        hide = float(getattr(self, "depart_hide_m", 0.0) or 0.0)
        if hide <= 0 or not departed or not self.focus:
            return departed
        centres = self.focus() or []
        if not centres and getattr(self, "depart_block", None) is None:
            return departed
        import traci  # pylint: disable=import-outside-toplevel
        off = BridgeHelper.offset
        keep = set()
        for vid in departed:
            try:
                # (coupledcarla/emergency.py's vehicles are the experiment's: they stay, too)
                if vid.startswith(("carla", "scooter_", "emergency_")) or \
                        traci.vehicle.getVehicleClass(vid) in ("bus", "tram"):
                    keep.add(vid)
                    continue
                x, y = traci.vehicle.getPosition(vid)
            except traci.TraCIException:
                keep.add(vid)
                continue
            cx, cy = x - off[0], -(y - off[1])
            block = getattr(self, "depart_block", None)       # coupled-carla: walkers there, or a film camera sees it
            if any((cx - c.x) ** 2 + (cy - c.y) ** 2 < hide * hide for c in centres) or \
                    (block is not None and block(cx, cy)):
                try:
                    traci.vehicle.remove(vid)
                    self.departures_hidden = getattr(self, "departures_hidden", 0) + 1
                    continue
                except traci.TraCIException:
                    pass
            keep.add(vid)
        return keep

    ARRIVE_EVERY = 5          # SUMO steps between the checks of _extend_arrivals_in_sight
    ARRIVE_LOOK_S = 4.0       # a shown vehicle this close in time (at its speed) to the end of its route ...
    ARRIVE_LOOK_M = 25.0      # ... or this close in metres is checked
    ARRIVE_EDGES = 8          # its route is lengthened by at most this many edges

    def _extend_arrivals_in_sight(self):
        """coupled-carla: a shown SUMO vehicle whose route ends in sight (within depart_hide_m of a participant or
        free camera, or where arrive_block(x, y) names: a film camera's picture, run.py) would vanish there: half of
        the random trips end where the road goes on (twin_shibuya_scramble, 2026-12-05: a Kia vanished 40 m from the
        camera, at the end of a 1.8 m edge; 139 of 280 arrivals mid-network). Its route is lengthened, straight on
        where it can, until it ends out of sight. Buses (their line's last stop), stopping vehicles, CARLA actors'
        twins and adopted participants keep theirs; each vehicle is lengthened once."""
        hide = float(getattr(self, "depart_hide_m", 0.0) or 0.0)
        block = getattr(self, "arrive_block", None)
        if (hide <= 0 or not self.focus) and block is None:
            return
        self._arrive_n = getattr(self, "_arrive_n", 0) + 1
        if self._arrive_n % self.ARRIVE_EVERY:
            return
        import traci  # pylint: disable=import-outside-toplevel
        centres = (self.focus() or []) if self.focus else []
        off = BridgeHelper.offset
        done = self.__dict__.setdefault("_arrive_done", set())

        def seen(edge):
            try:
                n = traci.lane.getLength(f"{edge}_0")
                x, y = traci.simulation.convert2D(edge, n)
            except traci.TraCIException:
                return True
            cx, cy = x - off[0], -(y - off[1])
            return any((cx - c.x) ** 2 + (cy - c.y) ** 2 < hide * hide for c in centres) or \
                bool(block is not None and block(cx, cy))

        def next_edges(edge, avoid):
            order = {"s": 0, "r": 1, "l": 1, "R": 2, "L": 2}
            out = []
            try:
                for i in range(traci.edge.getLaneNumber(edge)):
                    for link in traci.lane.getLinks(f"{edge}_{i}"):
                        to, d = link[0].rsplit("_", 1)[0], link[6] if len(link) > 6 else "s"
                        if d in order and to not in avoid and not to.startswith(":"):
                            out.append((order[d], to))
            except traci.TraCIException:
                return []
            return [e for _, e in sorted(set(out))]
        for vid in list(self.sumo2carla_ids):
            if vid in done or vid in self.adopted or vid.startswith("carla"):
                continue
            try:
                route = traci.vehicle.getRoute(vid)
                idx = traci.vehicle.getRouteIndex(vid)
                if idx < 0 or idx < len(route) - 2:
                    continue
                last = route[-1]
                left = traci.vehicle.getDrivingDistance(vid, last, traci.lane.getLength(f"{last}_0"))
                if left < 0 or left > max(self.ARRIVE_LOOK_M, traci.vehicle.getSpeed(vid) * self.ARRIVE_LOOK_S):
                    continue
                if traci.vehicle.getVehicleClass(vid) == "bus" or traci.vehicle.getStops(vid):
                    done.add(vid)
                    continue
                if not seen(last):
                    continue            # looked at again while it nears the end (a camera may turn to it)
                done.add(vid)
                ext, e = [], last
                for _ in range(self.ARRIVE_EDGES):
                    nxt = next_edges(e, set(route) | set(ext))
                    if not nxt:
                        break
                    e = nxt[0]
                    ext.append(e)
                    if not seen(e):
                        break
                while ext:      # SUMO refuses a route its class may not drive: shorter, down to none
                    try:
                        traci.vehicle.setRoute(vid, list(route[idx:]) + ext)
                        self.arrivals_moved = getattr(self, "arrivals_moved", 0) + 1
                        break
                    except traci.TraCIException:
                        ext.pop()
            except traci.TraCIException:
                continue

    def _lane_yaw(self, sumo_actor_id):
        """coupled-carla: (CARLA yaw of the vehicle's SUMO lane where it is (animate.lane_yaw), the lane's id), Nones
        when unknown (no lane shapes, not subscribed)."""
        if getattr(self, "lane_shapes", None) is None:
            return None, None
        try:
            st = self.sumo.get_lane_state(sumo_actor_id)
        except Exception:  # noqa: BLE001 - no subscription results for it
            return None, None
        if st is None:
            return None, None
        return animate.lane_yaw(self.lane_shapes.shapes.get(st[0]), st[1]), st[0]

    def _path_yaw(self, sumo_actor_id, length, want=True):
        """coupled-carla: CARLA yaw of the vehicle's SUMO lane path under its body (animate.LaneShapes.body_yaw), None
        on a junction or when unknown; want=False only notes its lane (every tick)."""
        if getattr(self, "lane_shapes", None) is None:
            return None
        try:
            st = self.sumo.get_lane_state(sumo_actor_id)
        except Exception:  # noqa: BLE001 - no subscription results for it
            return None
        if st is None:
            return None
        return self.lane_shapes.body_yaw(sumo_actor_id, st[0], st[1], length, want)

    def _note_model(self, carla_actor_id, blueprint):
        """coupled-carla: remembers a SUMO vehicle's CARLA blueprint for _model_extent."""
        if not hasattr(self, "_actor_bp"):
            self._actor_bp, self._bp_extent = {}, {}
        self._actor_bp[carla_actor_id] = getattr(blueprint, "id", None)

    def _model_extent(self, carla_actor_id):
        """(half length, half width) of the CARLA model of a SUMO vehicle's actor from the measured blueprint sizes
        (drivers.sizes: data/blueprint_sizes_*.json; a SUMO type CARLA lacks is drawn as another model, e.g. a car as
        CARLA 1.0's 8 m Carlacola truck), None when unknown. Poses carry the larger of this and SUMO's size
        (model_extent), so walkers keep off the body CARLA shows. (The actor's own bounding box is no help: a client
        does not see the bridge's vehicles on CARLA 1.0, world.get_actor gives None.)"""
        bp_id = getattr(self, "_actor_bp", {}).get(carla_actor_id)
        if bp_id is None:
            return None
        if bp_id not in self._bp_extent:
            from coupledcarla import drivers  # pylint: disable=import-outside-toplevel
            sz = drivers.sizes("1.0").get(bp_id) or drivers.sizes().get(bp_id)
            self._bp_extent[bp_id] = (0.5 * float(sz["length"]), 0.5 * float(sz["width"])) if sz else None
        return self._bp_extent[bp_id]

    def _aim(self, sumo_actor_id, speed):
        """coupled-carla: the CARLA point on the vehicle's SUMO path animate.look_ahead(speed) beyond its front
        bumper (its lane, then the lanes it takes next), or None. None on the pipelined tick (bridge/pipeline.py):
        its poses are interpolated between SUMO steps and a TraCI call there would wait for the step's thread; the
        smoother then works over the body only."""
        if getattr(self, "lane_shapes", None) is None or getattr(self, "pipelined", False):
            return None
        st = self.sumo.get_lane_state(sumo_actor_id)
        if st is None:
            return None
        lane, pos, lat = st
        import traci  # pylint: disable=import-outside-toplevel
        shapes = self.lane_shapes.ahead(sumo_actor_id, lane, lambda: traci.vehicle.getNextLinks(sumo_actor_id))
        q = animate.path_point(shapes, pos, animate.look_ahead(speed), self.lane_shapes.lat_left(lat))
        if q is None:
            return None
        off = BridgeHelper.offset
        return q[0] - off[0], -(q[1] - off[1])

    def _place_sumo_actors(self, get_actor, centres):
        """Moves each SUMO actor's CARLA car to where get_actor(sumo id) says (a SumoActor; KeyError: none this
        tick). The pipelined tick passes an interpolating getter."""
        # Updating sumo actors in carla.
        # coupled-carla: vehicles whose SUMO bodies touch another's (a SUMO collision, logged, not resolved) are placed
        # with physics off: with physics on CARLA pushed them apart, and they spun round (bridge/animate.py)
        touching = set()
        if self.animate_radius > 0 and self.poses:
            from coupledcarla.drivecheck import frame_conflicts  # pylint: disable=import-outside-toplevel
            boxes = {cid: (p[0], p[1], p[2], p[4], p[5]) for cid, p in self.poses.items()}
            if len(boxes) > 1:
                pairs, _ = frame_conflicts(boxes, {}, shrink=0.05)
                touching = {c for pair in pairs for c in pair}
        self.velocity.clear()
        self.poses.clear()
        for sumo_actor_id in self.sumo2carla_ids:
            carla_actor_id = self.sumo2carla_ids[sumo_actor_id]

            try:
                sumo_actor = get_actor(sumo_actor_id)
            except KeyError:     # coupled-carla: off the network for a moment (a SUMO teleport of an adopted car)
                continue

            carla_transform = BridgeHelper.get_carla_transform(sumo_actor.transform,
                                                               sumo_actor.extent)
            loc = carla_transform.location
            yaw = animate.steady_yaw(self._prev_yaw.get(carla_actor_id), carla_transform.rotation.yaw,
                                     sumo_actor.speed)
            if yaw != carla_transform.rotation.yaw:  # a SUMO heading flip is not shown (animate.steady_yaw): the
                # centre was put half a length behind SUMO's front bumper along the flipped heading; along this one
                (ox, oy), (nx, ny) = (animate.velocity(sumo_actor.extent.x, carla_transform.rotation.yaw),
                                      animate.velocity(sumo_actor.extent.x, yaw))
                loc.x, loc.y = loc.x + ox - nx, loc.y + oy - ny
                carla_transform.rotation.yaw = yaw
            align = None
            if sumo_actor.speed < 0.1:
                # coupled-carla: a standing vehicle along its lane: SUMO keeps a stopped vehicle's last heading, and
                # one that finished a lane change sideways while standing (lcMaxSpeedLatStanding) kept the change's
                # angle, 27 deg across its lane with its nose in the next (2026-12-03, Shibuya: a car drove into it)
                ly, lane = self._lane_yaw(sumo_actor_id)
                chord = self._path_yaw(sumo_actor_id, 2.0 * sumo_actor.extent.x) \
                    if lane and not lane.startswith(":") else None
                ly = animate.standing_lane_yaw(yaw, lane, ly, chord)      # None on a junction lane: SUMO's heading
                if ly is not None:
                    # the smoothed body too (off a junction only): it kept its rear in the lane it left
                    # (animate.Trailer.step align)
                    align = ly
                    (ox, oy), (nx, ny) = (animate.velocity(sumo_actor.extent.x, yaw),
                                          animate.velocity(sumo_actor.extent.x, ly))
                    loc.x, loc.y = loc.x + ox - nx, loc.y + oy - ny     # the front bumper stays where SUMO has it
                    yaw = carla_transform.rotation.yaw = ly
            yaw_rate = animate.yaw_rate(self._prev_yaw.get(carla_actor_id, yaw), yaw, self.carla.step_length)
            self._prev_yaw[carla_actor_id] = yaw
            speed = sumo_actor.speed
            hl, hw = model_extent(sumo_actor.extent.x, sumo_actor.extent.y, self._model_extent(carla_actor_id))
            # coupled-carla: slow, off junctions, the body keeps to SUMO's rectangle along its lane path (a car
            # edging over at walking pace was drawn 21-36 deg across its lane, into the next: animate.in_footprint)
            path_yaw = self._path_yaw(sumo_actor_id, 2.0 * sumo_actor.extent.x, sumo_actor.speed < animate.SLOW_MPS)
            if getattr(self, "smooth_paths", False):
                sm = self.smoothers.get(carla_actor_id)
                if sm is None:
                    sm = self.smoothers[carla_actor_id] = (animate.PathSmoother.participant()
                                                           if sumo_actor_id in self.adopted else animate.PathSmoother())
                aim = self._aim(sumo_actor_id, sumo_actor.speed)
                loc.x, loc.y, yaw, yaw_rate, speed = sm.step((loc.x, loc.y, yaw), sumo_actor.speed,
                                                             2.0 * sumo_actor.extent.x, self.carla.step_length,
                                                             aim=aim, align=align, lane=path_yaw, width=2.0 * hw)
                carla_transform.rotation.yaw = yaw
            elif path_yaw is not None:
                loc.x, loc.y, yaw = animate.in_footprint((loc.x, loc.y, yaw), path_yaw, 2.0 * sumo_actor.extent.x,
                                                         2.0 * hw)
                carla_transform.rotation.yaw = yaw
            self.velocity[carla_actor_id] = animate.velocity(speed, yaw)
            self.poses[carla_actor_id] = (loc.x, loc.y, yaw, speed, hl, hw)
            animated = False
            if self.animate_radius > 0 and (centres or sumo_actor_id in self.adopted):
                reach = self.animate_radius + (10.0 if carla_actor_id in self.carla._physics else 0.0)
                animated = sumo_actor_id in self.adopted or (carla_actor_id not in touching and any(
                    (loc.x - c.x) ** 2 + (loc.y - c.y) ** 2 <= reach * reach for c in (centres or ())))
            if self.sync_vehicle_lights:
                # coupled-carla: the lights the bridge last gave it, instead of asking the server for every car
                # every tick (a blocking round trip each)
                carla_lights = BridgeHelper.get_carla_lights_state(self.carla.current_lights(carla_actor_id),
                                                                   sumo_actor.signals)
            else:
                carla_lights = None

            if animated:
                self.carla.follow_vehicle(carla_actor_id, carla_transform, speed, yaw_rate,
                                          2.0 * sumo_actor.extent.x, carla_lights)
            else:
                self.carla.place_vehicle(carla_actor_id, carla_transform, carla_lights)
        for gone in [i for i in self._prev_yaw if i not in self.velocity]:
            del self._prev_yaw[gone]
        for gone in [i for i in getattr(self, "smoothers", {}) if i not in self.velocity]:
            del self.smoothers[gone]
        if getattr(self, "lane_shapes", None) is not None and \
                len(self.lane_shapes.cache) + len(self.lane_shapes.behind) > 4 * len(self.sumo2carla_ids) + 100:
            live = set(self.sumo2carla_ids)
            for vid in [v for v in set(self.lane_shapes.cache) | set(self.lane_shapes.behind) if v not in live]:
                self.lane_shapes.forget(vid)

    # ---------------------------------------------------------------------------------------------------------------
    # coupled-carla: the pipelined tick (bridge/pipeline.py)
    # ---------------------------------------------------------------------------------------------------------------

    def configure_pipeline(self, ratio=1, threaded=False, near=False, near_m=None):
        """SUMO every `ratio` CARLA ticks with interpolated poses in between; with `threaded` that step runs while
        CARLA ticks; with `near` SUMO is asked only about vehicles within the level-of-detail radius (+30 m) and
        traffic lights within near_m (default radius + 50 m) of the participants. All off: the plain tick."""
        self.ratio, self.threaded = max(1, int(ratio)), bool(threaded)
        self.near = bool(near) and bool(self.focus and self.radius)
        self.pipelined = self.ratio > 1 or self.threaded or self.near
        self.near_m = float(near_m or ((self.radius or 250.0) + 50.0))
        self._n = 0
        self._cur, self._prev = {}, {}
        self._acc = pipeline.Accumulator()
        self._from_sumo = set()   # CARLA vehicles this bridge spawned for SUMO actors (never handed back to SUMO)
        self._tls_xy = None
        self._boundaries = 0
        self._new_sumo = set()
        self.hooks = getattr(self, "hooks", [])
        self.sumo_stepped = True

    def _near_far(self, loc, centres, views=None):
        """coupled-carla: (near, far) of a SUMO actor at loc for the level of detail: within radius of a focus
        point (or view_radius of a view point) it comes into CARLA, beyond radius + 30 m of all (view_radius + 30 m)
        it goes."""
        d = min((((loc.x - c.x) ** 2 + (loc.y - c.y) ** 2) ** 0.5 for c in centres), default=1e9)
        near, far = d <= self.radius, d > self.radius + 30.0
        if views and not near:
            vr = float(getattr(self, "view_radius", 0.0) or 0.0)
            dv = min((((loc.x - c.x) ** 2 + (loc.y - c.y) ** 2) ** 0.5 for c in views), default=1e9)
            near = dv <= vr
            far = far and dv > vr + 30.0
        return near, far

    def _view_full(self):
        """coupled-carla: whether the views' share of CARLA actors (drones.view.max_vehicles) is used up (ids that
        left CARLA are no longer counted)."""
        cap = int(getattr(self, "view_max", 0) or 0)
        if cap <= 0:
            return False
        ids = getattr(self, "_view_ids", None)
        if ids is None:
            self._view_ids = ids = set()
        ids &= set(self.sumo2carla_ids)
        return len(ids) >= cap

    def _views(self):
        """coupled-carla: the view points of the level of detail (view_focus), [] without."""
        focus = getattr(self, "view_focus", None)
        if not (focus and getattr(self, "view_radius", 0.0)):
            return []
        try:
            return list(focus() or [])
        except Exception:  # noqa: BLE001 - the participants' radius alone
            return []

    def _sumo_points(self, centres):
        off = BridgeHelper.offset
        return [(c.x + off[0], off[1] - c.y) for c in (centres or ())]

    def _tick_pipelined(self):
        import carla  # pylint: disable=import-outside-toplevel,import-error
        laps = self.laps
        k = self.ratio
        j = self._n % k
        self._n += 1
        centres = self.focus() if (self.focus and self.radius) else None
        if j == 0:
            # the SUMO-step boundary: the step begun at the last one has finished (or runs now, the first time)
            if self._n == 1:
                self.sumo.tick()
            else:
                self.sumo.wait_step()
            laps("sumo_step")
            self.sumo.frozen = None
            lost_twins = self._boundary_sumo_events()
            self._boundary_carla_to_sumo(lost_twins)
            laps("carla_to_sumo")
            self._boundary_lod(centres)
            laps("lod")
            self._boundary_lights(centres)
            laps("lights")
            self._prev, cur = self._cur, {}
            for sumo_actor_id in self.sumo2carla_ids:
                try:
                    cur[sumo_actor_id] = self.sumo.read_actor(sumo_actor_id)
                except KeyError:
                    pass
            self._cur = cur
            self.sumo.frozen = cur
            self.sumo_stepped = True
            for hook in self.hooks:
                hook()
            laps("hooks")
            # the next SUMO step: in a thread while CARLA ticks, or now
            if self.threaded:
                self.sumo.start_step()
            else:
                self.sumo.tick()
            laps("sumo_step")
            self._boundaries += 1
        else:
            self.sumo_stepped = False
            self.arrived_adopted = set()
        f = (j + 1) / float(k)
        cur, prev = self._cur, self._prev

        def make(x, y, z, pitch, yaw):
            return carla.Transform(carla.Location(x, y, z), carla.Rotation(pitch, yaw, 0.0))

        def get(sumo_actor_id):
            return pipeline.lerp_actor(prev.get(sumo_actor_id), cur[sumo_actor_id], f, make)
        self._place_sumo_actors(get, centres)
        laps("sumo_to_carla")
        self.carla.tick()
        self._acc.add(self.carla.spawned_actors, self.carla.destroyed_actors)
        laps("carla_tick")

    def _boundary_sumo_events(self):
        """SUMO's departures and arrivals of the step that just ran (the plain tick's first part); returns the CARLA
        actors whose SUMO twin SUMO removed."""
        lod = bool(self.focus and self.radius)
        spawned = self.sumo.spawned_actors - set(self.carla2sumo_ids.values())
        for sumo_actor_id in sorted(spawned & self.adopted.keys()):
            self.sumo.subscribe(sumo_actor_id)
            self.sumo2carla_ids[sumo_actor_id] = self.adopted[sumo_actor_id]
        spawned -= self.adopted.keys()
        spawned = self._new_departures(spawned)
        for sumo_actor_id in sorted(spawned):
            if not self.near:        # near: the focus context subscriptions see them
                if lod:
                    self.sumo.subscribe_pose(sumo_actor_id)
                else:
                    self.sumo.subscribe(sumo_actor_id)
            self._sumo_live.add(sumo_actor_id)
        self._new_sumo = spawned
        self.arrived_adopted = self.sumo.destroyed_actors & self.adopted.keys()
        for sumo_actor_id in self.arrived_adopted:
            self.sumo2carla_ids.pop(sumo_actor_id, None)
        for sumo_actor_id in sorted(self.sumo.destroyed_actors - self.adopted.keys()):
            self._sumo_live.discard(sumo_actor_id)
            if sumo_actor_id in self.sumo2carla_ids:
                self.carla.destroy_actor(self.sumo2carla_ids.pop(sumo_actor_id))
        lost_twins = {carla_actor_id for carla_actor_id, sumo_actor_id in self.carla2sumo_ids.items()
                      if sumo_actor_id in self.sumo.destroyed_actors}
        for carla_actor_id in sorted(lost_twins):
            logging.warning('SUMO removed the twin %s of CARLA actor %s; adding a new one',
                            self.carla2sumo_ids.pop(carla_actor_id), carla_actor_id)
        return lost_twins

    def _spawn_in_carla(self, sumo_actor_id, carla_transform, lod):
        """The plain tick's spawn of a SUMO actor in CARLA (subscribed to everything first)."""
        if lod:
            self.sumo.subscribe(sumo_actor_id)
        sumo_actor = self.sumo.read_actor(sumo_actor_id)
        carla_blueprint = BridgeHelper.get_carla_blueprint(sumo_actor, self.sync_vehicle_color, sumo_actor_id)
        if carla_blueprint is None:
            self.sumo.unsubscribe(sumo_actor_id)
            self._sumo_live.discard(sumo_actor_id)
            return
        carla_actor_id = self.carla.spawn_actor(carla_blueprint, carla_transform)
        if carla_actor_id != INVALID_ACTOR_ID:
            self.sumo2carla_ids[sumo_actor_id] = carla_actor_id
            self._from_sumo.add(carla_actor_id)
            self._note_model(carla_actor_id, carla_blueprint)
        elif lod:
            self.sumo.unsubscribe(sumo_actor_id)
            if not self.near:
                self.sumo.subscribe_pose(sumo_actor_id)

    def _despawn(self, sumo_actor_id, lod):
        self.carla.destroy_actor(self.sumo2carla_ids.pop(sumo_actor_id))
        if lod:
            self.sumo.unsubscribe(sumo_actor_id)
            if not self.near:
                self.sumo.subscribe_pose(sumo_actor_id)

    def _boundary_lod(self, centres):
        """Level of detail at a SUMO-step boundary: near SUMO actors into CARLA, far ones out (as the plain tick's)."""
        lod = bool(self.focus and self.radius)
        if self.near:
            near = self.sumo.near_poses()       # within radius + 30 m of the focus points of the last step
            self.sumo.set_focus(self._sumo_points(centres), self.radius + 30.0)
            off = BridgeHelper.offset
            for sumo_actor_id in sorted(near):
                if sumo_actor_id in self.adopted or sumo_actor_id not in self._sumo_live \
                        or sumo_actor_id in self.sumo2carla_ids:
                    continue
                x, y = near[sumo_actor_id]
                cx, cy = x - off[0], off[1] - y
                if any((cx - c.x) ** 2 + (cy - c.y) ** 2 <= self.radius ** 2 for c in (centres or ())):
                    self.sumo.subscribe(sumo_actor_id)
                    pose = self.sumo.get_pose(sumo_actor_id)
                    if pose is None:
                        self.sumo.unsubscribe(sumo_actor_id)
                        continue
                    self._spawn_in_carla(sumo_actor_id, BridgeHelper.get_carla_transform(*pose), False)
                    # (one with no CARLA vehicle, a tram, is unsubscribed already: SUMO refuses a second time)
                    if sumo_actor_id not in self.sumo2carla_ids and sumo_actor_id in self._sumo_live:
                        self.sumo.unsubscribe(sumo_actor_id)
            for sumo_actor_id in sorted(self.sumo2carla_ids):
                if sumo_actor_id not in self.adopted and sumo_actor_id not in near and self._boundaries > 0:
                    self._despawn(sumo_actor_id, lod)
            return
        every = max(1, int(round(5.0 / self.ratio)))
        check = self._sumo_live if self._boundaries % every == 0 else self._new_sumo & self._sumo_live
        views = self._views() if (centres is not None and check) else []
        for sumo_actor_id in sorted(check):
            pose = self.sumo.get_pose(sumo_actor_id)
            if pose is None:
                continue
            carla_transform = BridgeHelper.get_carla_transform(*pose)
            loc = carla_transform.location
            if centres is None:
                near = far = None
            else:
                near, far = self._near_far(loc, centres, views)
            in_carla = sumo_actor_id in self.sumo2carla_ids
            if not in_carla and (centres is None or near):
                self._spawn_in_carla(sumo_actor_id, carla_transform, lod)
            elif in_carla and far:
                self._despawn(sumo_actor_id, lod)

    def _boundary_carla_to_sumo(self, lost_twins):
        """The plain tick's carla-->sumo part, for the CARLA ticks since the last boundary."""
        spawned, destroyed = self._acc.take(self.carla._active_actors)
        # minus the cars spawned here for SUMO: one SUMO put into CARLA and took out again (it arrived) since the last
        # boundary is no longer in sumo2carla_ids but still in CARLA's spawned set; handed to SUMO it was a new car
        # of zero size (Portland: "Invalid length")
        carla_spawned_actors = (spawned | (lost_twins - destroyed)) - \
            set(self.sumo2carla_ids.values()) - set(self.adopted.values()) - self._from_sumo
        self._from_sumo -= destroyed
        for carla_actor_id in sorted(carla_spawned_actors):
            carla_actor = self.carla.get_actor(carla_actor_id)
            if carla_actor is None:
                continue
            type_id = BridgeHelper.get_sumo_vtype(carla_actor)
            color = carla_actor.attributes.get('color', None) if self.sync_vehicle_color else None
            if type_id is not None:
                sumo_actor_id = self.sumo.spawn_actor(type_id, color)
                if sumo_actor_id != INVALID_ACTOR_ID:
                    self.carla2sumo_ids[carla_actor_id] = sumo_actor_id
                    self.sumo.subscribe(sumo_actor_id)
        for carla_actor_id in sorted(destroyed):
            for sid in [k for k, v in self.adopted.items() if v == carla_actor_id]:
                self.adopted.pop(sid)
                if self.sumo2carla_ids.pop(sid, None) is not None:
                    self.sumo.destroy_actor(sid)
            if carla_actor_id in self.carla2sumo_ids:
                self.sumo.destroy_actor(self.carla2sumo_ids.pop(carla_actor_id))
        for carla_actor_id in sorted(self.carla2sumo_ids):
            sumo_actor_id = self.carla2sumo_ids[carla_actor_id]
            carla_actor = self.carla.get_actor(carla_actor_id)
            try:
                sumo_actor = self.sumo.read_actor(sumo_actor_id)
            except KeyError:          # added at this boundary: no results before its first step
                sumo_actor = None
            sumo_transform = BridgeHelper.get_sumo_transform(carla_actor.get_transform(),
                                                             carla_actor.bounding_box.extent)
            sumo_lights = None
            if self.sync_vehicle_lights:
                carla_lights = self.carla.get_actor_light_state(carla_actor_id)
                self.carla.frame_lights[carla_actor_id] = carla_lights
                if carla_lights is not None and sumo_actor is not None:
                    sumo_lights = BridgeHelper.get_sumo_lights_state(sumo_actor.signals, carla_lights)
            self.sumo.synchronize_vehicle(sumo_actor_id, sumo_transform, sumo_lights)
        if self.tls_manager == 'carla':
            common_landmarks = self.sumo.traffic_light_ids & self.carla.traffic_light_ids
            for landmark_id in sorted(common_landmarks):
                carla_tl_state = self.carla.get_traffic_light_state(landmark_id)
                sumo_tl_state = BridgeHelper.get_sumo_traffic_light_state(carla_tl_state)
                self.sumo.synchronize_traffic_light(landmark_id, sumo_tl_state)

    def _tls_positions(self):
        """{light id: (x, y)} in SUMO's net: the mean end of its incoming lanes."""
        if self._tls_xy is None:
            out = {}
            net = self.sumo.net
            for tls in (net.getTrafficLights() if net is not None else ()):
                pts = [conn[0].getEdge().getToNode().getCoord() for conn in tls.getConnections()]
                if pts:
                    out[tls.getID()] = (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
            self._tls_xy = out
        return self._tls_xy

    def _boundary_lights(self, centres):
        """SUMO's light states to CARLA (the plain tick's), with near only for the lights near the participants."""
        if self.tls_manager != 'sumo':
            return
        sumo_ids = self.sumo.traffic_light_ids
        if self._common_landmarks is None or self._common_landmarks[0] != sumo_ids:
            self._common_landmarks = (sumo_ids, sumo_ids & self.carla.traffic_light_ids)
        landmarks = self._common_landmarks[1]
        if self.near:
            tm = self.sumo.traffic_light_manager
            near_tls = pipeline.near_ids(self._tls_positions(), self._sumo_points(centres), self.near_m)
            tm.set_near(near_tls)
            index = tm._landmark_index()
            landmarks = {l for l in landmarks if any(t in near_tls for t, _ in index.get(l, ()))}
        for landmark_id in sorted(landmarks):
            sumo_tl_state = self.sumo.get_traffic_light_state(landmark_id)
            carla_tl_state = BridgeHelper.get_carla_traffic_light_state(sumo_tl_state)
            self.carla.synchronize_traffic_light(landmark_id, carla_tl_state)

    def adopt(self, sumo_actor_id, carla_actor_id):
        """
        coupled-carla: SUMO's vehicle sumo_actor_id (added to SUMO, perhaps not yet inserted) drives the existing CARLA
        actor carla_actor_id from now on; that actor gets no SUMO twin. Call it before the actor's first tick() here.
        """
        self.adopted[sumo_actor_id] = carla_actor_id
        twin = self.carla2sumo_ids.pop(carla_actor_id, None)
        if twin is not None:
            self.sumo.destroy_actor(twin)

    def close(self):
        """
        Cleans synchronization.

        coupled-carla: everything that asks the CARLA server is done while it is still in synchronous mode, the
        actors destroyed in one batch, and asynchronous mode comes last. An asynchronous server answers RPCs only
        once per rendered frame (CarlaEngine: RunSome(1 ms) per frame): on the busy Shibuya twin (whole level, far
        ring, 400 walkers) one actor's get_actor + destroy took seconds each and the trial hung ~16 minutes after
        "trial done" (refilm45, 2026-11-29). In synchronous mode the server serves calls at once between ticks.
        A server that is gone is asked nothing more: every call to it takes its whole time-out (120 s an actor, two
        hours held on lin5080, 2026-12-23: the kernel had killed the server for its memory).
        """
        import carla  # pylint: disable=import-outside-toplevel
        t0 = time.time()
        try:      # coupled-carla: a SUMO step still running in its thread
            self.sumo.wait_step()
        except Exception:  # pylint: disable=broad-except
            pass
        self.sumo.frozen = None

        # Destroying synchronized actors (one batch, the server still synchronous).
        ids = [i for i in self.sumo2carla_ids.values() if i is not None and i != INVALID_ACTOR_ID]
        lost = False
        try:
            self.carla.client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids], False)
        except Exception as error:  # pylint: disable=broad-except
            lost = "time-out" in str(error)
            if lost:
                logging.error("the CARLA server is gone: its actors are left (%s)", error)
                self.carla.client.set_timeout(1.0)          # (what else is closed after this)
            for carla_actor_id in () if lost else ids:
                try:
                    self.carla.destroy_actor(carla_actor_id)
                except Exception:  # pylint: disable=broad-except
                    pass

        for sumo_actor_id in self.carla2sumo_ids.values():
            self.sumo.destroy_actor(sumo_actor_id)

        # Closing carla client (lights unfrozen, still synchronous), then asynchronous mode, then sumo.
        if not lost:
            self.carla.close()
            settings = self.carla.world.get_settings()
            settings.synchronous_mode = False
            settings.fixed_delta_seconds = None
            self.carla.world.apply_settings(settings)
        self.close_s = round(time.time() - t0, 2)
        self.sumo.close()
