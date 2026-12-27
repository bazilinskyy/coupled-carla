"""A remote participant's input (remote.py): what a browser may send, the virtual keyboard, mouse and gamepad that the
station's code reads instead of the real ones, and what happens when the input stops.

The page sends the keys held, the keys pressed since its last message, the mouse's movement and the gamepad, 30 times a
second and at every change. clean_input() keeps only what is on the list for the role's kind (KEYS) and in range; the
experimenter's keys (F visual sync, T take-over request, F3, Esc) are on no list, so a browser cannot reach them.

VirtualInput holds the newest state. Its age is how much later than usual the newest message is: the browser's clock
minus this one is taken from the fastest messages of the last two minutes, so input that arrives steadily but seconds
late on a clogged line is old, too. Older than `input_timeout_s`, or with the connection closed, every key counts as
released (a pedestrian stands still, a drone hovers); FailSafeDriver brakes a car gently and FailSafeHelm gives a ship
her heading autopilot and later the ordered engine step (remotelog.DEFAULTS). While an automation drives they give no
order at all: braking by a lost connection must not count as the person's take-over.
"""
import math
import threading
import time

from . import takeover
from .shipinput import order_index

# KeyboardEvent.code (the key's place on the keyboard, whatever the layout) -> the pygame name the station reads
CODES = {**{f"Key{c}": f"K_{c.lower()}" for c in "ABCDEHIKMNPQRSWXZ"}, **{f"Digit{i}": f"K_{i}" for i in range(10)},
         "ArrowUp": "K_UP", "ArrowDown": "K_DOWN", "ArrowLeft": "K_LEFT", "ArrowRight": "K_RIGHT",
         "Space": "K_SPACE", "Enter": "K_RETURN", "ShiftLeft": "K_LSHIFT", "ShiftRight": "K_RSHIFT"}
_ARROWS = "ArrowUp ArrowDown ArrowLeft ArrowRight "
_CAR = "KeyW KeyA KeyS KeyD KeyQ Space KeyZ KeyX KeyR Enter " + _ARROWS
_RESPONSE = " KeyB KeyN KeyM"
KEYS = {k: frozenset((v + _RESPONSE).split()) for k, v in {
    "driver": _CAR, "cyclist": _CAR,
    "pedestrian": "KeyW KeyA KeyS KeyD ShiftLeft ShiftRight " + _ARROWS,
    "av_passenger": " ".join(f"Digit{i}" for i in range(10)),
    "ship": "KeyA KeyD KeyX KeyW KeyS KeyH KeyC KeyZ KeyP KeyR Space Enter ArrowLeft ArrowRight ArrowUp",
    "ship_passenger": "ArrowLeft ArrowRight ArrowUp",
    "drone": "KeyW KeyA KeyS KeyD KeyQ KeyE KeyI KeyK KeyC KeyH Space ShiftLeft " + _ARROWS}.items()}
# what the page tells the participant: [keys, what they do]
HELP = {
    "driver": [["W / Up", "accelerate"], ["S / Down", "brake"], ["A D / Left Right", "steer"], ["Space", "hand brake"],
               ["Q", "reverse on and off"], ["Z X", "blinkers left, right"], ["R", "back onto the lane"],
               ["Gamepad", "left stick steers, right trigger accelerates, left trigger brakes, Y reverse"]],
    "cyclist": [["W / Up", "pedal"], ["S / Down", "brake"], ["A D / Left Right", "steer"],
                ["Gamepad", "left stick steers, right trigger pedals, left trigger brakes"]],
    "pedestrian": [["W S / Up Down", "walk forward, back"], ["A D", "step sideways"], ["Shift", "run"],
                   ["Mouse / Left Right", "look round (click the picture first for the mouse)"],
                   ["Gamepad", "left stick walks, right stick looks round, left trigger runs"]],
    "av_passenger": [["1 - 9", "the message your car shows outside (listed in the picture)"], ["0", "no message"]],
    "ship": [["A D", "rudder to port, starboard (it stays where you put it)"], ["X", "rudder midships"],
             ["W S", "engine telegraph one step ahead, astern"], ["H", "heading autopilot on and off"],
             ["Left Right, Up", "look round, ahead again"], ["C, Z", "view, other bridge wing"],
             ["R", "radar larger, hidden, normal"], ["Space, P", "short, long blast of the whistle"],
             ["Gamepad", "left stick rudder, shoulder buttons engine, right stick looks round, X autopilot"]],
    "ship_passenger": [["Left Right", "look round"], ["Up", "back to the first direction"]],
    "drone": [["W S A D", "forward, back, sideways"], ["Up Down, Left Right", "climb, turn"], ["I K", "camera tilt"],
              ["C, M, H", "view, position or attitude mode, fly home"], ["Gamepad", "both sticks (mode 2)"]],
}
KINDS = tuple(HELP)


def response_help(sp):
    """The rows of the response button and slider (responses.py's keys); sp: its spec or None. The picture shows their
    texts but no keys: in the lab somebody says them, at home nobody does."""
    rows = []
    if sp and sp.get("button"):
        rows.append(["B", str(sp["button"])[:300]])
    if sp and sp.get("slider"):
        rows.append(["N M", f"{str(sp['slider'])[:300]} (down, up)"])
    return rows


MAX_KEYS, MAX_LOOK = 16, 2000.0
MOUSE_KINDS = ("pedestrian",)              # who looks round with the mouse at a station
PAD_AXES, PAD_BUTTONS = 4, 17              # the Gamepad API's "standard" mapping
# standard mapping -> the button numbers pygame gives an Xbox pad: A B X Y LB RB Back Start, the sticks' buttons
PAD_ORDER = (0, 1, 2, 3, 4, 5, 8, 9, 10, 11)
PAD_KEYS = {"driver": {3: "K_q"}, "cyclist": {}}      # a driver's pad button -> the key it stands for
RUN_TRIGGER, STICK = 0.5, 0.35             # our choices: a trigger held; a stick that walks


def kind_of(role, kind=None):
    """The participant's kind: as given, else the one the role's name says (pedestrian2, helm), else driver."""
    if kind in KEYS:
        return kind
    name = str(role).lower()
    for k in sorted(KINDS, key=len, reverse=True):
        if name.startswith(k):
            return k
    return "ship" if name in ("helm", "captain", "pilot") else "pedestrian" if name.startswith("walker") else "driver"


def _number(v, low, high):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError("not a number")
    return max(low, min(high, float(v)))


def clean_input(msg, kind):
    """The `input` message {seq, t, keys, downs, look, pad, hidden} with only what this kind may send, or ValueError
    when its form is wrong (the gateway closes such a connection)."""
    allowed = KEYS.get(kind, KEYS["driver"])
    seq = msg.get("seq")
    if isinstance(seq, bool) or not isinstance(seq, int) or not 0 <= seq < 1 << 31:
        raise ValueError("seq")
    out = {"seq": seq, "t": _number(msg.get("t"), 0.0, 1e12), "hidden": msg.get("hidden") is True}
    for name in ("keys", "downs"):
        v = msg.get(name, [])
        if not isinstance(v, list) or len(v) > MAX_KEYS or not all(isinstance(x, str) for x in v):
            raise ValueError(name)
        out[name] = [CODES[x] for x in v if x in allowed]
    look = msg.get("look", 0)
    out["look"] = _number(look, -MAX_LOOK, MAX_LOOK) if kind in MOUSE_KINDS else 0.0
    pad = msg.get("pad")
    out["pad"] = None
    if pad is not None:
        if not isinstance(pad, dict) or not isinstance(pad.get("axes"), list) or \
                not isinstance(pad.get("buttons"), list) or len(pad["axes"]) != PAD_AXES or \
                len(pad["buttons"]) != PAD_BUTTONS:
            raise ValueError("pad")
        out["pad"] = {"axes": [_number(a, -1.0, 1.0) for a in pad["axes"]],
                      "buttons": [_number(b, 0.0, 1.0) for b in pad["buttons"]]}
    return out


class Pad:
    """The browser's gamepad as pygame.joystick.Joystick shows an Xbox pad (the numbers droneinput.py, shipinput.py
    and responses.py use): axes 0-3 the sticks, 4 and 5 the triggers (-1 at rest), one hat."""

    def __init__(self, vin):
        self.vin = vin

    def init(self):
        pass

    quit = init

    def get_init(self):
        return True

    def get_name(self):
        return "remote gamepad"

    get_guid = get_name

    def get_id(self):
        return 0

    get_instance_id = get_id

    def get_numaxes(self):
        return 6

    def get_numbuttons(self):
        return len(PAD_ORDER)

    def get_numhats(self):
        return 1

    def get_axis(self, i):
        p = self.vin.pad()
        if p is None:
            return -1.0 if i in (4, 5) else 0.0
        return p["axes"][i] if i < 4 else 2.0 * p["buttons"][6 if i == 4 else 7] - 1.0

    def get_button(self, i):
        p = self.vin.pad()
        return bool(p is not None and p["buttons"][PAD_ORDER[i]] > 0.5)

    def get_hat(self, _i=0):
        p = self.vin.pad()
        if p is None:
            return 0, 0
        up, down, left, right = (p["buttons"][k] > 0.5 for k in (12, 13, 14, 15))
        return right - left, up - down

    def rumble(self, *_a):
        return False                        # not sent to the browser

    def stop_rumble(self):
        pass


class VirtualInput:
    """The newest input of one browser. feed() and connection() come from the link's thread, take() and the rest from
    the station's loop."""

    def __init__(self, kind="driver", timeout_s=0.5, clock=time.monotonic):
        self.kind, self.timeout_s, self.clock = kind, float(timeout_s), clock
        self.lock = threading.Lock()
        self.connected = False
        self.hidden = False
        self.seq = -1                       # the newest message; taken: the newest one the station's loop has read
        self.taken = -1
        self._held, self._downs, self._tapped = frozenset(), [], frozenset()
        self._look, self._pad, self._pad_was = 0.0, None, [0.0] * PAD_BUTTONS
        self._fresh = None                  # when the newest input was made, on this clock
        self._least = []                    # [(until, least arrival minus sending time)], 12 pieces of 10 s
        self._last = None

    def feed(self, msg, arrived=None):
        """A clean_input() message that arrived at the gateway at `arrived` (time.monotonic, the same clock in every
        process of a machine)."""
        arrived = self.clock() if arrived is None else arrived
        with self.lock:
            if msg["seq"] <= self.seq:
                return
            lag = arrived - msg["t"] / 1000.0
            if not self._least or arrived > self._least[-1][0]:
                self._least = [*self._least[-11:], [arrived + 10.0, lag]]
            self._least[-1][1] = min(self._least[-1][1], lag)
            self._fresh = msg["t"] / 1000.0 + min(x[1] for x in self._least)
            self.seq, self.hidden = msg["seq"], msg["hidden"]
            self._held = frozenset(msg["keys"])
            self._downs = (self._downs + msg["downs"])[-64:]
            self._look += msg["look"]
            self._pad = msg["pad"]

    def connection(self, up):
        """The browser (re)connected or went away. A new page starts to count, and its clock runs, from zero."""
        with self.lock:
            self.connected = bool(up)
            self._held, self._downs, self._look, self._pad = frozenset(), [], 0.0, None
            self.seq, self._least = -1, []
            if up:
                self.taken = -1
                self._fresh = None

    def age(self):
        """Seconds since the newest input was made (beyond the line's least delay); inf without any."""
        return max(0.0, self.clock() - self._fresh) if self._fresh is not None else math.inf

    @property
    def stale(self):
        return not self.connected or self.age() > self.timeout_s

    def pad(self):
        return None if self.stale else self._pad

    def pressed(self, name):
        """Whether a key (K_w) is down now; one tapped between two reads counts as down for one read."""
        return not self.stale and (name in self._held or name in self._tapped)

    def take(self):
        """What happened since the last call: {downs: [K_ names], buttons: [pygame's pad buttons], look: the mouse's
        pixels to the right}. Called once per tick, before pressed()."""
        now = self.clock()
        dt = 0.0 if self._last is None else min(0.25, max(0.0, now - self._last))
        self._last = now
        with self.lock:
            stale = self.stale
            downs, look, pad = self._downs, self._look, self._pad
            self._downs, self._look = [], 0.0
            self.taken = self.seq
            if stale:
                self._tapped = frozenset()
                return {"downs": [], "buttons": [], "look": 0.0}
            buttons = []
            if pad is not None:
                buttons = [i for i, b in enumerate(PAD_ORDER) if pad["buttons"][b] > 0.5 >= self._pad_was[b]]
                self._pad_was = pad["buttons"]
                downs = downs + [PAD_KEYS.get(self.kind, {})[i] for i in buttons if i in PAD_KEYS.get(self.kind, {})]
            tapped = set(downs)
            if pad is not None and self.kind == "pedestrian":       # a station's walker knows keys and mouse only
                x, y = pad["axes"][:2]
                tapped |= {k for k, on in (("K_w", y < -STICK), ("K_s", y > STICK), ("K_a", x < -STICK),
                                           ("K_d", x > STICK), ("K_LSHIFT", pad["buttons"][6] > RUN_TRIGGER)) if on}
                look += pad["axes"][2] * 90.0 / 0.25 * dt if abs(pad["axes"][2]) > 0.12 else 0.0
            self._tapped = frozenset(tapped)
        return {"downs": downs, "buttons": buttons, "look": look}


class _Proxy:
    """Stands in front of an input object: what it does not know goes through, reads and writes."""

    def __init__(self, inner, **own):
        object.__setattr__(self, "_own", {"inner": inner, **own})

    def __getattr__(self, name):
        own = object.__getattribute__(self, "_own")
        return own[name] if name in own else getattr(own["inner"], name)

    def __setattr__(self, name, value):
        own = object.__getattribute__(self, "_own")
        if name in own:
            own[name] = value
        else:
            setattr(own["inner"], name, value)


class FailSafeDriver(_Proxy):
    """A driver's or cyclist's input (inputs.Keyboard): adds the gamepad's stick and triggers, and brakes when the
    input is old. manual() -> whether the person drives (no automation, or taken over)."""

    def __init__(self, inner, vin, sp, manual=lambda: True, speed=None):
        super().__init__(inner, vin=vin, sp=sp, manual=manual, held=0.0, speed=speed or _speed)

    def control(self, vehicle, events=()):
        from .droneinput import shape
        ctl = self.inner.control(vehicle, events)
        if ctl is None:
            return None
        if self.vin.stale:
            if not self.manual():
                return None
            ctl.throttle, ctl.hand_brake, ctl.steer = 0.0, False, self.held        # on along the bend it was in
            ctl.brake = takeover.brake_for(self.speed(vehicle), float(self.sp["car_decel"])) \
                if self.sp["car"] == "brake" else 0.0
            if hasattr(self.inner, "_send_lights"):
                self.inner._send_lights(vehicle)
            return ctl
        pad = self.vin.pad()
        if pad is not None:
            steer = shape(pad["axes"][0], 0.08, 0.3)
            ctl.steer = steer if steer else ctl.steer
            ctl.throttle, ctl.brake = max(ctl.throttle, pad["buttons"][7]), max(ctl.brake, pad["buttons"][6])
        self.held = ctl.steer
        return ctl


def _speed(vehicle):
    v = vehicle.get_velocity()
    return math.hypot(v.x, v.y)


class FailSafeHelm(_Proxy):
    """A ship's helm (shipinput.PygameHelm). Her orders are standing ones, so she sails on as ordered at first; after
    ship_timeout_s the heading autopilot holds her heading, ship_stop_after_s later the telegraph goes to
    ship_engine. Someone who comes back finds her so: H gives the rudder back, W and S the engine."""

    def __init__(self, inner, vin, sp, manual=lambda: True):
        super().__init__(inner, vin=vin, sp=sp, manual=manual, since=None)

    def poll(self, events):
        helm = self.inner.poll(events)
        now = self.vin.clock()
        if not self.vin.stale:
            self.since = None
            return helm
        self.since = now if self.since is None else self.since
        lost = now - self.since + self.vin.timeout_s
        if self.manual() and lost > float(self.sp["ship_timeout_s"]):
            helm.autopilot, helm.rudder_deg = True, 0.0
            if self.sp["ship_engine"] != "keep" and \
                    lost > float(self.sp["ship_timeout_s"]) + float(self.sp["ship_stop_after_s"]):
                helm.telegraph = order_index(self.sp["ship_engine"])
        return helm


# -- pygame, as the station's code reads it ----------------------------------------------------------------------------

class _Pressed:
    def __init__(self, vin, names):
        self.vin, self.names = vin, names

    def __getitem__(self, key):
        return self.vin.pressed(self.names.get(key))


def install(pygame, vin, on_flip):
    """Puts the browser's input in the place of this process's own keyboard, mouse and joysticks, and on_flip() in
    that of the screen's flip. Only for a process of its own (remotestation.py): it changes the pygame module."""
    names = {getattr(pygame, n): n for n in set(CODES.values())}
    real_get = pygame.event.get
    state = {"mouse": False}

    def get(*_a, **_kw):
        real_get()                          # keeps SDL going; nothing of this machine's own input is used
        got = vin.take()
        events = [pygame.event.Event(pygame.KEYDOWN, key=getattr(pygame, k), mod=0, unicode="") for k in got["downs"]]
        events += [pygame.event.Event(pygame.JOYBUTTONDOWN, joy=0, instance_id=0, button=b) for b in got["buttons"]]
        state["mouse"] = bool(got["look"])
        if got["look"]:
            events.append(pygame.event.Event(pygame.MOUSEMOTION, pos=(0, 0), rel=(got["look"], 0), buttons=(1, 0, 0)))
        return events

    pygame.event.get = get
    pygame.key.get_pressed = lambda: _Pressed(vin, names)
    pygame.mouse.get_pressed = lambda *_a, **_kw: (state["mouse"], False, False)
    pygame.joystick.init = lambda: None
    pygame.joystick.get_init = lambda: True
    pygame.joystick.get_count = lambda: 1
    pygame.joystick.Joystick = lambda _i=0: Pad(vin)
    pygame.display.flip = on_flip
