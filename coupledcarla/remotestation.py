"""The station of a remote participant (started by remote.py, one process per trial): station.Station with the browser's
keys, mouse and gamepad in the place of this machine's (remoteinput.install), an off-screen window whose finished
picture goes to the gateway instead of a monitor, and controls that fail safe when the input stops.

Everything the station draws is in the picture: the in-car displays, the conning panel and the radar, eHMIs, responses,
messages, the take-over warning, the visual-sync bar. Its sound (the experiment's `sound`) goes to the browser too; the
take-over beeps are made by the page. Not carried over: VR, steering wheels, haptics (a gamepad's rumble).

Which input a picture shows: the station reads the input at a tick, CARLA applies it in the next one, so an image shows
the input read at an earlier tick than its own; LAG_TICKS more where the host moves the camera (ships, drones). The
browser takes the time from this number (remote_quality.csv, input_to_picture_ms).
"""
import argparse
import os
import sys

os.environ["SDL_VIDEODRIVER"] = "dummy"        # before pygame: no window, no sound on this machine
os.environ["SDL_AUDIODRIVER"] = "dummy"
os.environ["COUPLED_CARLA_MUTE"] = "1"

from . import remotelog  # noqa: E402
from .remoteinput import FailSafeDriver, FailSafeHelm, VirtualInput, install  # noqa: E402
from .remotelink import StationEnd  # noqa: E402
from .station import EXIT_QUIT, Station  # noqa: E402
from .takeover import MANUAL, REQUESTED  # noqa: E402

LAG_TICKS = {"ship": 1, "ship_passenger": 1, "drone": 1}


class RemoteStation(Station):
    def __init__(self, args, end, vin):
        self.end, self.vin = end, vin           # first: the control channel's thread starts in Station.__init__
        self.applied = []                       # (frame, newest input read at it)
        self.image_frame, self.presented = -1, None
        self.beeping = False
        self.told = None
        import pygame
        super().__init__(args)
        install(pygame, vin, self._present)
        end.report = self._report
        end.on_gone = self._alone
        if end.gone:
            self._alone()

    def _report(self, msg):
        try:
            self.control.send(msg)
        except OSError:                         # the host is gone; its reader ends this process
            pass

    def _alone(self):
        """The gateway is gone. In a trial the controls go on failing safe until the host ends it; before one there
        is nothing to stay for. (SIGTERM would not end this process: SDL makes it an event that nobody reads.)"""
        if not self.running:
            os._exit(EXIT_QUIT)

    # -- the trial --------------------------------------------------------------------------------------------------
    def _on_message(self, msg):
        if msg.get("type") == "state" and msg.get("state") in ("ended", "closed"):
            try:                                # the process may end in the next line: directly, not by the queue
                self.end.link.send(b'J{"type":"state","state":"%s"}' % (
                    b"over" if msg["state"] == "closed" else b"between"))
            except (OSError, ValueError):
                pass
        super()._on_message(msg)

    def start(self, msg):
        kind = self.welcome.get("kind")
        sp = remotelog.settings(self.welcome.get(remotelog.REMOTE))
        self.vin.kind, self.vin.timeout_s = kind, float(sp["input_timeout_s"])
        # the virtual gamepad is always there, and at rest while the person has none
        self.args.input = "gamepad" if kind in ("ship", "ship_passenger", "drone") else "keyboard"
        super().start(msg)
        study = self.study
        if kind == "driver":
            self.input = FailSafeDriver(self.input, self.vin, sp, self._manual)
            if study is not None and study.resp is not None and not study.resp.sp.get("joystick"):
                study.resp.sp["joystick"] = {"axis": None}      # the right trigger is the accelerator
        elif kind == "ship":
            self.input = FailSafeHelm(self.input, self.vin, sp, self._manual)
        if study is not None and study.tor is not None:
            study.tor.beep = self._beep
        if self.ux is not None and self.ux.scape is not None:
            mixer, render = self.ux.scape.mixer, self.ux.scape.mixer.render

            def tapped(*a, **kw):
                block = render(*a, **kw)
                self.end.sound(block, mixer.rate)
                return block
            mixer.render = tapped
        resp = study.resp.sp if study is not None and study.resp is not None else {}
        self.end.link.post(type="info", kind=kind, response={k: resp.get(k) for k in ("button", "slider")})
        self.end.link.post(type="state", state="running")
        self.end.begin()

    def _manual(self):
        """Whether the person drives (no automation, or taken over)."""
        tor = self.study.tor if self.study is not None else None
        return tor is None or tor.state == MANUAL

    def _beep(self):
        tor = self.study.tor
        want = tor.state == REQUESTED and bool(tor.sp["takeover"].get("beep", True))
        if want != self.beeping:
            self.beeping = want
            self.end.link.post(type="beep", on=want)

    # -- every tick -------------------------------------------------------------------------------------------------
    def tick(self):
        going = super().tick()
        self.end.watch()
        return going

    def _flush(self):
        if self.seen:
            self.applied = [*self.applied[-99:], (max(self.seen), self.vin.taken)]
        super()._flush()

    def _on_image(self, image):
        super()._on_image(image)
        self.image_frame = image.frame          # after the image itself: never newer than what is shown

    def shows(self, frame):
        """The newest input whose effect an image of this frame shows (-1: none)."""
        before = frame - LAG_TICKS.get(self.vin.kind, 0)
        return next((seq for f, seq in reversed(self.applied) if f < before), -1)

    def _present(self):
        """Instead of pygame.display.flip: the finished picture to the encoder, when one is due."""
        if not self.end.encoder.wants():
            return
        import pygame
        from PIL import Image
        data = pygame.image.tobytes(self.screen, "RGB") if hasattr(pygame.image, "tobytes") else \
            pygame.image.tostring(self.screen, "RGB")
        self.end.encoder.offer(lambda: Image.frombytes("RGB", self.size, data), self.shows(self.image_frame))

    def idle_screen(self, state):
        """Between trials the page says what it waits for."""
        if state != self.told:
            self.told = state
            self.end.link.post(type="state", state="waiting" if state == "loading" else "between")


def arguments(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("--control-host")
    ap.add_argument("--control-port", type=int, default=2100)
    ap.add_argument("--role", required=True)
    ap.add_argument("--size", default="1280x720")
    ap.add_argument("--fov", type=float)
    ap.add_argument("--camera-hz", type=float, default=25.0)
    ap.add_argument("--response")
    ap.add_argument("--out", default="logs")
    args = ap.parse_args(argv)
    # what Station reads besides (station.main's options), fixed for a remote role
    args.name, args.input, args.headless, args.fullscreen, args.display = "remote", "keyboard", False, False, 0
    args.frames_every, args.audio_device, args.vr_runtime, args.station_id = 0.0, None, None, None
    return args


def main():
    args = arguments()
    vin = VirtualInput()
    end = StationEnd(args.role, vin)
    raise SystemExit(RemoteStation(args, end, vin).run())


if __name__ == "__main__":
    sys.exit(main())
