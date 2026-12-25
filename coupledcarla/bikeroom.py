"""SUMO's bike lanes as wide as its cyclists, so that no cyclist stops for good on a narrow one.

SUMO's cyclists are BIKE_SIDE_M wider on each side than their bodies (drivers.py: the space a driver leaves when
passing), 1.58 to 1.8 m in all, while netconvert's bike lanes beside a road and the junction lanes between them are
1.0 m wide. In the sublane model a vehicle wider than its lane can come to a stop at the end of a junction lane with
nothing in its way, and stay there: 13 cyclists of Lyon's first 200 s and 8 of London's (2026-12-25), each with the
cars that queued behind; none with bikes 0.95 m wide, and none with the lanes widened as here.

prepare() (a hook of traffic.prepare, on the net the trial runs) writes a copy of the net in which every bike-only lane
narrower than ROOM_M, junction lanes included, is ROOM_M wide. Only SUMO's width number changes: no lane's line, no
length, junction, light or connection does, and map.net.xml and map.xodr stay as they are. Positions follow the
lane's middle line, so a cyclist (who keeps right in the lane) stays where the lane is drawn.
"""
import re
from pathlib import Path

ROOM_M = 1.85
BIKE_ONLY = {"bicycle", "pedestrian"}
_LANE = re.compile(r"<lane\b[^>]*>")
_ALLOW = re.compile(r'\sallow="([^"]*)"')
_WIDTH = re.compile(r'\swidth="([\d.]+)"')


def widen(text, room=ROOM_M):
    """(the net's XML with its bike-only lanes at least `room` wide, how many were narrower)."""
    n = 0

    def one(m):
        nonlocal n
        lane = m.group(0)
        allow, width = _ALLOW.search(lane), _WIDTH.search(lane)
        classes = set(allow.group(1).split()) if allow else set()
        # without a width attribute the lane has SUMO's default, 3.2 m
        if "bicycle" not in classes or not classes <= BIKE_ONLY or not width or float(width.group(1)) >= room:
            return lane
        n += 1
        return lane[:width.start()] + f' width="{room:.2f}"' + lane[width.end():]
    return _LANE.sub(one, text), n


def prepare(net_file, work, log=print):
    """traffic.prepare's hook: the trial's net with room for its cyclists (work/bikeroom.net.xml), or None when no
    bike lane is too narrow."""
    text, n = widen(Path(net_file).read_text(encoding="utf-8"))
    if not n:
        return None
    out = Path(work) / "bikeroom.net.xml"
    out.write_text(text, encoding="utf-8")
    log(f"bike lanes: {n} narrower than SUMO's cyclists with the space beside them, {ROOM_M:g} m wide for SUMO")
    return out
