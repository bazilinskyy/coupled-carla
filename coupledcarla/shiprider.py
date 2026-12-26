"""A passenger on board a ship that others sail (`kind: ship_passenger`), as `av_passenger` rides in an agent's car:

    participants:
      - role: passenger
        kind: ship_passenger
        ship: ferry1                 # an id of ships.fleet, or the role of a participant who steers a ship
        view: deck                   # deck | bridge | bridge_wing | chase
        side: starboard              # deck and bridge_wing: starboard | port
        look: 90                     # where they face at the start, degrees from ahead, + to starboard (default: out over
                                     # the side on deck, ahead elsewhere)
        place: [10, 12, 6]           # instead of the deck's: metres forward and to starboard of amidships, and up from
                                     # the waterline
        input: keyboard              # left/right (or the right stick): look round; Up: back to the first direction
        bot: {look: [[10, 90], [20, 0]]}      # input bot: faces these directions from these times

They steer nothing. The ship is there from the trial's first moment (she cannot have start_s, nor be removed at her
route's end). What they answer with is as for everyone (`response`, responses.py), and `sound` and `displays` as at
other stations; a screen on board can show {heading}, {sog} and {rot} (incar.py). ship_passenger.csv has every tick where
they stood and looked and how the ship moved under them. The place on deck is ours: at the rail beside amidships, the
eye 1.7 m above the deck and 0.3 m outside the side, so that no mesh hides the view. No heave, roll or pitch.
"""
import math

RIDER_KEYS = {"ship", "side", "look", "place"}
PLACES = ("deck", "bridge", "bridge_wing", "chase")
DECK_EYE_M = 1.7
LOG_COLUMNS = ["timestamp", "frame", "role", "ship", "view", "pos_x", "pos_y", "pos_z", "look_deg", "facing_deg",
               "heading_deg", "yaw_rate_dpm", "sog_kn", "nearest_ship", "nearest_range_m"]


class Rider:
    """The passenger: on (the AIShip or PilotShip), the eye, the direction they look in (deg from ahead)."""

    def __init__(self, part, on, eye):
        cfg = part.cfg
        self.part, self.role, self.on = part, part.role, on
        self.view = cfg.get("view") if cfg.get("view") in PLACES else "deck"
        self.side = -1 if cfg.get("side") == "port" else 1
        self.eye = eye                       # shippilot.bridge_eye
        self.place = cfg.get("place")
        first = cfg.get("look")
        self.first = float(first) if first is not None else (90.0 * self.side if self.view == "deck" and not self.place
                                                             else 0.0)
        self.look, self.rate = self.first, 0.0
        self.input = None                    # the host window's PygameHelm; a station sends ship_input
        self.camera_id = None
        self.quit = False
        self.turns = []
        if cfg.get("input") == "bot":
            self.start_bot()

    def start_bot(self):
        look = (self.part.cfg.get("bot") or {}).get("look") or []
        self.turns = sorted([float(t), float(a)] for t, a in look)

    def heed(self, helm):
        """What of a helm's message a passenger can do: look round."""
        self.rate = helm.look
        for e in helm.events:
            if e == "look_ahead":
                self.look = self.first
            elif e == "quit":
                self.quit = True
        helm.events = []

    def step(self, t, dt):
        while self.turns and self.turns[0][0] <= t:
            self.look = self.turns.pop(0)[1]
        self.look = (self.look + self.rate * dt + 180.0) % 360.0 - 180.0

    def stand(self):
        """(forward, starboard, up, look, pitch) of the eye."""
        hull = self.on.hull
        fwd, up, wing = self.eye
        if self.view == "chase":
            return -1.1 * hull.lpp, 0.0, 0.35 * hull.lpp + 10.0, 0.0, -15.0
        if self.place:
            return (*(float(v) for v in self.place), self.look, 0.0)
        if self.view == "bridge":
            return fwd, 0.0, up, self.look, -2.0
        if self.view == "bridge_wing":
            return fwd - 2.0, self.side * (wing + 0.6), up, self.look, -8.0
        return 0.0, self.side * (hull.beam / 2 + 0.3), hull.freeboard + DECK_EYE_M, self.look, 0.0

    def lines(self):
        return []


def riders(tc):
    return [p for p in tc.get("participants") or [] if isinstance(p, dict) and p.get("kind") == "ship_passenger"]


def check_config(tc, where, fleet, error):
    """Problems in a trial's passengers; fleet: its ships (ships.fleet_of)."""
    ids = {str(s.get("id")): s for s in fleet if isinstance(s, dict)}
    helms = {p.get("role") for p in tc.get("participants") or [] if isinstance(p, dict) and p.get("kind") == "ship"}
    for p in riders(tc):
        w = f"{where} participant {p.get('role')}"
        ship = str(p.get("ship"))
        if ship in ids:
            s = ids[ship]
            first = min((float(r[0]) for r in s.get("track") or []), default=float(s.get("start_s") or 0.0))
            if first > 0.0:
                error(f"{w} ship", f"{ship} comes at {first:g} s: the passenger's ship sails from the start (advance_s)")
            if s.get("at_end") == "remove":
                error(f"{w} ship", f"{ship} is removed at her route's end, with the passenger on board (stop or loop)")
        elif p.get("ship") not in helms:
            error(f"{w} ship", f"{p.get('ship')!r} is neither an id of ships.fleet nor a participant of kind ship")
        if p.get("view") not in (None, "vr", *PLACES):
            error(w, f"view {p['view']!r} is not one of {', '.join(PLACES)}")
        if p.get("side", "starboard") not in ("port", "starboard"):
            error(w, f"side {p['side']!r} is not port or starboard")
        if p.get("input") not in (None, "keyboard", "gamepad", "bot"):
            error(w, f"input {p['input']!r} is not one of bot, gamepad, keyboard")

        def number(v):
            return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
        if p.get("look") is not None and not number(p["look"]):
            error(f"{w} look", "needs degrees from ahead, + to starboard")
        if p.get("place") is not None and not (isinstance(p["place"], (list, tuple)) and len(p["place"]) == 3
                                               and all(number(v) for v in p["place"])):
            error(f"{w} place", "needs [forward, starboard, up] in metres")
        for row in (p.get("bot") or {}).get("look") or [] if isinstance(p.get("bot"), dict) else []:
            if not (isinstance(row, (list, tuple)) and len(row) == 2 and all(number(v) for v in row)):
                error(f"{w} bot look", "needs [time, degrees from ahead] rows")
                break
        if p.get("automation"):
            error(f"{w} automation", "a passenger steers nothing: take-overs are for kind ship")
