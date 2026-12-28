"""A ship's helm: the rudder order and the engine telegraph from the keyboard, a gamepad or a bot (participants of
kind `ship`, shippilot.py). Unlike a car's pedals these are standing orders: the rudder and the engine stay where they
are ordered until the next order, and the ship follows in her own time.

Keyboard: A/D order the rudder 5 deg further to port/starboard (held: it keeps going), X midships; W/S the engine
telegraph one step ahead/astern; H the heading autopilot on (holds the present heading) and off, with it on A/D change
the heading by 1 deg; Left/Right look around, Up looks ahead again; C the view (bridge, bridge wing, chase), Z the
other wing; Space a short blast of the whistle, P a prolonged one; F visual sync; Esc quits. Gamepad (Xbox layout):
the left stick orders the rudder (hard over at full stick, midships when released), the shoulder buttons step the
telegraph (right ahead, left astern), the right stick looks around, Y the view, X the autopilot, B midships, Back a
short blast. Steering wheel (--input wheel): the wheel orders
the rudder, its paddles step the telegraph; the keyboard does the rest.
"""
import math
import time
from dataclasses import dataclass, field

from .droneinput import shape

KEYS_HELP = ("A/D rudder  X midships  W/S engine  H autopilot  Left/Right look  Up ahead  C view  Z wing  "
             "Space/P whistle  Esc quit")
VIEWS = ("bridge", "bridge_wing", "chase")

# telegraph steps, astern to ahead; a step's index is its place minus STOP (-4 .. 4)
ORDERS = ("full astern", "half astern", "slow astern", "dead slow astern", "stop",
          "dead slow ahead", "slow ahead", "half ahead", "full ahead")
STOP = ORDERS.index("stop")
MAX_STEP = len(ORDERS) - 1 - STOP
# revolutions of dead slow, slow, half and full as a share of full (ahead: the revolutions of the service speed;
# astern: shipmodel.astern_revolutions). Our choice, a participant's `telegraph` changes it: ships differ
SHARES = (0.3, 0.5, 0.7, 1.0)

RUDDER_STEP_DEG = 5.0
HOLD_AFTER_S, HOLD_DEG_S = 0.4, 10.0          # a held rudder key keeps turning the wheel
LOOK_DEG_S = 45.0

GAMEPAD_AXES = {"rudder": (0, 1.0), "look": (2, 1.0)}                                           # XInput, SDL2
GAMEPAD_BUTTONS = {"view": 3, "autopilot": 2, "midships": 1, "ahead": 5, "astern": 4, "blast": 6}
WHEEL_AXES = {"rudder": (0, 1.0)}             # a car's wheel (Logitech G25/G29): paddles right 4, left 5
WHEEL_BUTTONS = {"ahead": 4, "astern": 5}
EVENTS = {"view", "wing", "port", "starboard", "look_ahead", "quit", "blast", "long_blast"}


def order_index(order):
    """A telegraph order as its step -4 .. 4: the step itself or its name ("half ahead", "stop")."""
    if isinstance(order, str):
        name = order.strip().lower().replace("_", " ")
        if name not in ORDERS:
            raise ValueError(f"unknown telegraph order {order!r}; known: {', '.join(ORDERS)}")
        return ORDERS.index(name) - STOP
    if isinstance(order, bool) or int(order) != order or abs(order) > MAX_STEP:
        raise ValueError(f"telegraph step {order!r} is not a whole number from {-MAX_STEP} to {MAX_STEP}")
    return int(order)


def order_name(step):
    return ORDERS[int(step) + STOP]


@dataclass
class Helm:
    """The standing orders. rudder_deg: + starboard; telegraph: a step, None: not touched yet (the ship keeps the
    revolutions she started with); look: how fast the view turns (deg/s); events: EVENTS since the last one."""
    rudder_deg: float = 0.0
    telegraph: int = None
    autopilot: bool = False
    look: float = 0.0
    events: list = field(default_factory=list)
    base_deg: float = None      # at the window: where an automation held the wheel when these keys were read

    def message(self):
        """The station's ship_input message (without its quit: the station leaves by itself)."""
        return {"type": "ship_input", "rudder": round(self.rudder_deg, 2), "telegraph": self.telegraph,
                "autopilot": bool(self.autopilot), "look": round(self.look, 1),
                "e": [e for e in self.events if e != "quit"]}

    @staticmethod
    def from_message(msg, max_rudder=35.0):
        """A message's orders, held to what a ship can be ordered (a station may be of another version)."""
        rudder = float(msg.get("rudder") or 0.0)
        rudder = max(-max_rudder, min(max_rudder, rudder)) if math.isfinite(rudder) else 0.0
        step = msg.get("telegraph")
        look = float(msg.get("look") or 0.0)
        return Helm(rudder, None if step is None else max(-MAX_STEP, min(MAX_STEP, int(step))),
                    bool(msg.get("autopilot")), max(-90.0, min(90.0, look)) if math.isfinite(look) else 0.0,
                    [e for e in msg.get("e") or () if e in EVENTS])


class HelmKeys:
    """The keyboard as a helm. keys(pressed, keydowns, k, now) -> the standing Helm; k: the pygame module (or
    anything with its K_* names), pressed: callable(key) -> bool, keydowns: the keys pressed since the last call."""

    def __init__(self, telegraph=0, max_rudder=35.0):
        self.helm = Helm()
        self.start_step = int(telegraph)
        self.max_rudder = float(max_rudder)
        self._held = {}
        self._last = None

    def follow(self, rudder_deg, telegraph):
        """Under automation (takeover.py): the wheel and the telegraph go along with its orders, so that a person who
        takes over finds the ship's own; the next key is an order from there."""
        h = self.helm
        h.rudder_deg = h.base_deg = max(-self.max_rudder, min(self.max_rudder, float(rudder_deg)))
        h.telegraph, h.autopilot, self.start_step = None, False, int(telegraph)

    def turn(self, deg):
        h = self.helm
        h.rudder_deg = max(-self.max_rudder, min(self.max_rudder, h.rudder_deg + deg))

    def ring(self, step):
        h = self.helm
        now = self.start_step if h.telegraph is None else h.telegraph
        h.telegraph = max(-MAX_STEP, min(MAX_STEP, now + step))

    def keys(self, pressed, keydowns, k, now):
        h = self.helm
        h.events = []
        dt = 0.0 if self._last is None else max(0.0, min(0.25, now - self._last))
        self._last = now
        for key in keydowns:
            if key in (k.K_a, k.K_d):
                side = 1 if key == k.K_d else -1
                if h.autopilot:
                    h.events.append("starboard" if side > 0 else "port")
                else:
                    self.turn(side * RUDDER_STEP_DEG)
                self._held[key] = now
            elif key == k.K_x:
                h.rudder_deg = 0.0
            elif key == k.K_w:
                self.ring(1)
            elif key == k.K_s:
                self.ring(-1)
            elif key == k.K_h:
                h.autopilot = not h.autopilot
                h.rudder_deg = 0.0
            else:
                name = {k.K_c: "view", k.K_z: "wing", k.K_UP: "look_ahead", k.K_ESCAPE: "quit",
                        k.K_SPACE: "blast", k.K_p: "long_blast"}.get(key)
                if name:
                    h.events.append(name)
        for key, side in ((k.K_a, -1), (k.K_d, 1)):
            if not pressed(key):
                self._held.pop(key, None)
            elif not h.autopilot and now - self._held.setdefault(key, now) > HOLD_AFTER_S:
                self.turn(side * HOLD_DEG_S * dt)
        h.look = LOOK_DEG_S * (float(bool(pressed(k.K_RIGHT))) - float(bool(pressed(k.K_LEFT))))
        return h


class PygameHelm:
    """Keyboard and gamepad at a window (the host's or a station's). poll(events) -> Helm; the keyboard always works
    as well. cfg: the participant's axes, buttons, joystick, deadband; its telegraph step at the start and the
    hull's rudder limit."""

    def __init__(self, kind="keyboard", cfg=None, telegraph=0, max_rudder=35.0):
        import pygame
        self.pg = pygame
        cfg = cfg or {}
        self.keyboard = HelmKeys(telegraph, max_rudder)
        self.joy = None
        self.axes = dict(WHEEL_AXES if kind == "wheel" else GAMEPAD_AXES)
        for name, v in (cfg.get("axes") or {}).items():
            self.axes[name] = (int(v[0]), float(v[1])) if isinstance(v, (list, tuple)) else (int(v), 1.0)
        self.buttons = dict(WHEEL_BUTTONS if kind == "wheel" else GAMEPAD_BUTTONS, **(cfg.get("buttons") or {}))
        self.deadband = float(cfg.get("deadband", 0.02 if kind == "wheel" else 0.08))
        self._stick = 0.0
        if kind in ("gamepad", "wheel"):
            pygame.joystick.init()
            idx = int(cfg.get("joystick", 0))
            if pygame.joystick.get_count() > idx:
                self.joy = pygame.joystick.Joystick(idx)
                self.joy.init()
            else:
                print(f"[ship input] no joystick {idx}: keyboard only", flush=True)

    def sync(self, telegraph, max_rudder=35.0):
        """At a station: where the host's telegraph stands (the first order steps from there) and the hull's limit."""
        self.keyboard.start_step, self.keyboard.max_rudder = int(telegraph), float(max_rudder)

    def follow(self, rudder_deg, telegraph):
        self.keyboard.follow(rudder_deg, telegraph)

    def poll(self, events):
        pg, kb = self.pg, self.keyboard
        pressed = pg.key.get_pressed()
        h = kb.keys(lambda key: pressed[key], [e.key for e in events if e.type == pg.KEYDOWN], pg, time.monotonic())
        if self.joy is None:
            return h

        def axis(name):
            i, sign = self.axes.get(name, (-1, 1.0))
            return shape(sign * self.joy.get_axis(i), self.deadband, 0.0) if 0 <= i < self.joy.get_numaxes() else 0.0
        stick = axis("rudder")
        if not h.autopilot and (stick or self._stick):         # released: midships once, then the keys' order stands
            h.rudder_deg = stick * kb.max_rudder
        self._stick = stick
        look = axis("look")
        h.look = LOOK_DEG_S * look if look else h.look
        for e in events:
            if e.type != pg.JOYBUTTONDOWN:
                continue
            name = next((n for n, b in self.buttons.items() if b == e.button), None)
            if name == "ahead":
                kb.ring(1)
            elif name == "astern":
                kb.ring(-1)
            elif name == "midships":
                h.rudder_deg = 0.0
            elif name == "autopilot":
                h.autopilot, h.rudder_deg = not h.autopilot, 0.0
            elif name in EVENTS:
                h.events.append(name)
        return h


class BotHelm:
    """A helm without a person (tests, demos). path: waypoints [(north, east), ...] in the model's earth frame,
    steered for with the heading autopilot; engine: [[t, order], ...] telegraph orders; rudder: [[t, deg | "auto"],
    ...] rudder orders by hand ("auto": back to the autopilot). Orders hold until the next one; before start_s and
    without orders the ship keeps her revolutions, and she holds her heading when there is no path.
    from_takeover: the times count from the moment she takes the helm from the automation."""

    def __init__(self, path=(), engine=(), rudder=(), start_s=0.0, from_takeover=False):
        self.from_takeover, self.t0 = bool(from_takeover), None
        self.path = [tuple(map(float, p)) for p in path]
        self.engine = sorted((float(t), order_index(o)) for t, o in engine or ())
        self.rudder = sorted(((float(t), None if r == "auto" else float(r)) for t, r in rudder or ()),
                             key=lambda x: x[0])
        self.start_s = float(start_s)

    def orders(self, t):
        """The Helm at time t."""
        if self.from_takeover:
            self.t0 = t if self.t0 is None else self.t0
            t -= self.t0
        steps = [o for at, o in self.engine if at <= t]
        hands = [r for at, r in self.rudder if at <= t]
        by_hand = hands[-1] if hands else None
        return Helm(by_hand or 0.0, steps[-1] if steps else None, autopilot=by_hand is None)
