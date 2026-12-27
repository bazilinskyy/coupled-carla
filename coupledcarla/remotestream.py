"""The picture and the sound of a remote station (remote.py) on their way to the browser: JPEG pictures and mu-law sound
in binary WebSocket messages, a controller that fits them to the line, and the numbers of each second.

Binary messages begin with a byte that says what they are:
  PICTURE  !BIIHH  kind, picture number, the newest input it shows (NO_INPUT: none yet), width, height; then a JPEG
  SOUND    !BBH    kind, channels, rate (Hz); then 8-bit mu-law samples (ITU-T G.711's curve), interleaved
  PADDING  !B      then bytes without meaning (the connection check)

Every picture is a whole one (motion JPEG), so a late or skipped one harms no other. Adapt chooses among LEVELS (width,
JPEG quality, pictures per second) by what the browser reports: each picture is acknowledged once it is drawn, the time
from sending to that acknowledgement beyond the shortest round trip is the queue on the line, and no more pictures than
fit in a round trip are on their way, so that a slow line skips pictures instead of falling behind. H.264 would need
less bandwidth, but an encoder at the gateway and a decoder set up in the page: left out.
"""
import io
import math
import struct
import threading
import time

PICTURE, SOUND, PADDING = 1, 2, 3
HEAD = struct.Struct("!BIIHH")
SOUND_HEAD = struct.Struct("!BBH")
NO_INPUT = 0xFFFFFFFF
# our choice of steps, about 1.3 to 1.6 times the bandwidth each
LEVELS = ((480, 30, 10), (480, 35, 15), (640, 35, 15), (640, 45, 20), (800, 45, 20), (960, 50, 20), (960, 55, 25),
          (1280, 55, 25), (1280, 70, 25))
START = 3
QUEUE_BAD_S, QUEUE_GOOD_S = 0.10, 0.04     # a queue on the line that lowers the level; one that may raise it
SKIP_BAD, SKIP_GOOD = 0.25, 0.05           # the same for the share of pictures that found the line full


def picture(number, iseq, width, height, jpeg):
    return HEAD.pack(PICTURE, number & 0xFFFFFFFF, NO_INPUT if iseq < 0 else iseq, width, height) + jpeg


def open_picture(data):
    """(number, input or -1, width, height, jpeg) of a PICTURE message."""
    _, number, iseq, w, h = HEAD.unpack_from(data)
    return number, -1 if iseq == NO_INPUT else iseq, w, h, data[HEAD.size:]


def jpeg(image, width, quality):
    """A PIL image as JPEG at most `width` wide: (bytes, width, height)."""
    from PIL import Image
    if image.width > width:
        image = image.resize((width, max(1, round(image.height * width / image.width))), Image.BILINEAR)
    buf = io.BytesIO()
    image.save(buf, "JPEG", quality=quality)
    return buf.getvalue(), image.width, image.height


class Adapt:
    """The level for one browser, and how many pictures may be on their way."""

    def __init__(self, level=START, top=len(LEVELS) - 1):
        self.level, self.top = min(level, top), top
        self.rtts = []                      # (time, round trip s) of the pings, the last 30 s
        self.sent = {}                      # picture number -> (when, bytes)
        self.delays, self.offered, self.full = [], 0, 0
        self.t_last = self.t_up = None
        self.t_good = 0.0
        self.hold = 2.0                     # seconds of a good line before the next step up; doubles after a failed one

    @property
    def settings(self):
        return LEVELS[self.level]

    def rtt(self, now, seconds):
        self.rtts = [x for x in self.rtts if now - x[0] < 30.0] + [(now, seconds)]

    @property
    def base(self):
        """The shortest round trip of the last 30 s (s); 0.1 before any."""
        return min((r for _, r in self.rtts), default=0.1)

    def window(self):
        """Pictures that may be on their way: a round trip's worth and a little."""
        return max(2, min(30, 1 + math.ceil((self.base + 0.06) * self.settings[2])))

    def offer(self, replaced):
        """A new picture came from the station; replaced: the one before never found room on the line."""
        self.offered += 1
        self.full += bool(replaced)

    def may_send(self):
        return len(self.sent) < self.window()

    def forget(self):
        """The browser went away: nothing is on its way any more."""
        self.sent, self.delays, self.rtts, self.offered, self.full = {}, [], [], 0, 0

    def on_send(self, now, number, size):
        self.sent[number] = (now, size)

    def on_ack(self, now, number):
        """The browser drew a picture: (seconds since it was sent, its bytes), or None for an unknown one."""
        got = self.sent.pop(number, None)
        if got is None:
            return None
        for n in [n for n, (t, _) in self.sent.items() if t < got[0]]:      # dropped by the browser: a newer one came
            del self.sent[n]
        self.delays.append(now - got[0])
        return now - got[0], got[1]

    def step(self, now):
        """Every half second: the level for the next pictures."""
        if self.t_last is None:
            self.t_last = self.t_good = now
            return self.level
        if now - self.t_last < 0.5:
            return self.level
        self.t_last = now
        if not (self.offered or self.sent or self.delays):       # no pictures (between trials): nothing learned
            self.t_good = now
            return self.level
        oldest = max((now - t for t, _ in self.sent.values()), default=0.0)
        waits = sorted(self.delays) or [oldest]
        queue = max(waits[len(waits) // 2], oldest if oldest > 1.0 else 0.0) - self.base
        skipped = self.full / self.offered if self.offered else 0.0
        self.delays, self.offered, self.full = [], 0, 0
        if queue > QUEUE_BAD_S or skipped > SKIP_BAD:
            down = 3 if queue > 1.0 else 2 if queue > 4 * QUEUE_BAD_S or skipped > 0.6 else 1
            if self.t_up is not None and now - self.t_up < 6.0:
                self.hold = min(60.0, 2.0 * self.hold)      # that step up was too much: wait longer before the next
            self.level = max(0, self.level - down)
            self.t_good, self.t_up = now, None
        elif queue > QUEUE_GOOD_S or skipped > SKIP_GOOD:
            self.t_good = now
        elif now - self.t_good >= self.hold and self.level < self.top:
            self.level += 1
            self.t_good = self.t_up = now
        if self.t_up is not None and now - self.t_up > 30.0:
            self.hold = max(2.0, self.hold / 2.0)
            self.t_up = now
        return self.level


def quantile(xs, q):
    xs = sorted(xs)
    return xs[int(q * (len(xs) - 1))] if xs else None


class Second:
    """Counts of one second, for remote_quality.csv (remotelog.COLUMNS)."""

    def __init__(self):
        self.inputs, self.rtts, self.shown, self.bytes, self.skipped = [], [], 0, 0, 0

    def row(self, seconds, adapt):
        width, quality, _fps = adapt.settings
        return {"input_to_picture_ms": quantile(self.inputs, 0.5),
                "input_to_picture_p95_ms": quantile(self.inputs, 0.95),
                "rtt_ms": quantile(self.rtts, 0.5), "fps": self.shown / seconds,
                "kbps": 8e-3 * self.bytes / seconds, "skipped": self.skipped, "width": width, "height": None,
                "jpeg_quality": quality}


class Encoder:
    """Encodes the newest picture in a thread of its own at the level's rate: offer() from the station's loop costs
    nothing while the thread is busy or the picture is not due. send(iseq, width, height, jpeg)."""

    def __init__(self, send, clock=time.monotonic):
        self.send, self.clock = send, clock
        self.level = LEVELS[START]
        self.due = 0.0
        self.item = None
        self.busy = False
        self.cond = threading.Condition()
        self.ms = []                        # the last encodings' times
        threading.Thread(target=self._loop, name="jpeg", daemon=True).start()

    def wants(self):
        """Whether a picture offered now would be used."""
        now = self.clock()
        return not self.busy and now >= self.due - 0.004

    def offer(self, image, iseq):
        now = self.clock()
        with self.cond:
            self.due = max(self.due + 1.0 / self.level[2], now)
            self.item, self.busy = (image, iseq), True
            self.cond.notify()

    def _loop(self):
        while True:
            with self.cond:
                while self.item is None:
                    self.cond.wait()
                (image, iseq), self.item = self.item, None
            t0 = self.clock()
            try:
                data, w, h = jpeg(image() if callable(image) else image, *self.level[:2])
                self.ms = [*self.ms[-99:], 1000.0 * (self.clock() - t0)]
                self.send(iseq, w, h, data)
            except (OSError, ValueError):
                return                      # the gateway is gone
            finally:
                self.busy = False


# -- sound ------------------------------------------------------------------------------------------------------------

def mu_law(x):
    """Samples -1 .. 1 as 8-bit mu-law (mu = 255): 0 .. 255 for -1 .. 1, 127.5 at silence."""
    import numpy as np
    x = np.clip(np.asarray(x, dtype=np.float32), -1.0, 1.0)
    y = np.sign(x) * np.log1p(255.0 * np.abs(x)) / math.log(256.0)
    return np.round((y + 1.0) * 127.5).astype(np.uint8)


def un_mu_law(b):
    """What the page does with it."""
    import numpy as np
    y = np.asarray(b, dtype=np.float32) / 127.5 - 1.0
    return np.sign(y) * (np.power(256.0, np.abs(y)) - 1.0) / 255.0


def sound(block, rate):
    """A SOUND message from the mixer's stereo block (n x 2, -1 .. 1), at half its rate: two samples averaged, a
    simple filter: the highest frequencies are lost or slightly false."""
    import numpy as np
    x = np.asarray(block, dtype=np.float32)
    x = x[:len(x) // 2 * 2].reshape(-1, 2, x.shape[1]).mean(axis=1)
    return SOUND_HEAD.pack(SOUND, x.shape[1], rate // 2) + mu_law(x).tobytes()
