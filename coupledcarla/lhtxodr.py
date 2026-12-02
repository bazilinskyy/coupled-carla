"""Left-hand OpenDRIVE for SUMO's netconvert (stdlib only: netconvert_carla.py loads it as a plain module).

netconvert reads every OpenDRIVE as right-hand traffic: a road's right lanes (negative ids) drive along the
reference line, its left lanes (positive ids) against it. In a left-hand OpenDRIVE (rule="LHT": the twins of Tokyo,
Auckland, ...) it is the other way round. netconvert's --lefthand does not fix that: it keeps the right-hand reading
and mirrors each road's lanes across its reference line. On a two-way road with the same lanes on both sides the
mirror image is the road itself, so cars drive on the left where they should; on any other road the lanes come out
on the wrong side by the difference (2026-12-01, Shibuya: one-way streets drawn with their lanes on one side,
parking lanes on one side only; 209 lanes of SUMO's net ran 3-80 m through buildings, cars on the sidewalk).

swap_sides() writes a copy for netconvert with each road's left and right lanes swapped (ids negated, links and
junction lane links too). Read with --lefthand, the swap and netconvert's mirror cancel: every lane lies where the
OpenDRIVE has it and drives the way left-hand traffic does. restore_orig_ids() then gives the net's origId params
(road_lane, what netconvert_carla.py maps CARLA's lanes and lights with) the original lane ids back.
"""
import re
import xml.etree.ElementTree as ET

VERSION = 1     # map.net.xml of a left-hand OpenDRIVE built this way (mapbuild.stamp_net: "lht")


def _neg(v):
    try:
        return str(-int(v))
    except (TypeError, ValueError):
        return v


def swap_sides(src, dst):
    """Writes `dst`: the OpenDRIVE `src` with each road's left and right lanes swapped (see the module doc).
    Returns the number of roads changed."""
    tree = ET.parse(src)
    root = tree.getroot()
    n = 0
    for road in root.iter("road"):
        if road.get("rule"):
            road.set("rule", "RHT")
        lanes = road.find("lanes")
        if lanes is not None:     # laneOffset kept: netconvert lays the lanes out from the offset line either way
            for sec in lanes.findall("laneSection"):
                left, center, right = sec.find("left"), sec.find("center"), sec.find("right")
                for side in (left, right):
                    if side is None:
                        continue
                    for lane in side.findall("lane"):
                        lane.set("id", _neg(lane.get("id")))
                        link = lane.find("link")
                        for ref in (link if link is not None else []):
                            if ref.tag in ("predecessor", "successor"):
                                ref.set("id", _neg(ref.get("id")))
                    kids = side.findall("lane")
                    for k in kids:
                        side.remove(k)
                    for k in reversed(kids):        # -1, -2, ... on the right; ..., 2, 1 on the left
                        side.append(k)
                if left is not None:
                    left.tag = "right"
                if right is not None:
                    right.tag = "left"
                order = [e for e in (right, center, left) if e is not None]   # left, center, right after renaming
                for e in order:
                    sec.remove(e)
                for i, e in enumerate(order):
                    sec.insert(i, e)
        for group in ("signals", "objects"):
            g = road.find(group)
            if g is None:
                continue
            for item in list(g):
                if item.get("t") is not None:
                    try:
                        item.set("t", repr(-float(item.get("t"))))
                    except ValueError:
                        pass
                for val in item.findall("validity"):
                    a, b = _neg(val.get("fromLane")), _neg(val.get("toLane"))
                    if a is not None and b is not None:
                        lo, hi = sorted((int(a), int(b)))
                        val.set("fromLane", str(lo))
                        val.set("toLane", str(hi))
        n += 1
    for conn in root.iter("connection"):
        for ll in conn.findall("laneLink"):
            ll.set("from", _neg(ll.get("from")))
            ll.set("to", _neg(ll.get("to")))
    tree.write(dst, encoding="UTF-8", xml_declaration=True)
    return n


_ORIG = re.compile(r'(<param key="origId" value=")([^"]*)(")')


def _flip_ids(value):
    out = []
    for tok in value.split():
        road, sep, lane = tok.rpartition("_")
        out.append(f"{road}_{_neg(lane)}" if sep and re.fullmatch(r"-?\d+", lane) else tok)
    return " ".join(out)


def restore_orig_ids(net_file):
    """The origId params of a net built from swap_sides()'s copy, back to the original OpenDRIVE's lane ids
    (in place). Returns how many were changed."""
    with open(net_file, encoding="utf-8") as f:
        text = f.read()
    n = [0]

    def sub(m):
        n[0] += 1
        return m.group(1) + _flip_ids(m.group(2)) + m.group(3)
    text = _ORIG.sub(sub, text)
    with open(net_file, "w", encoding="utf-8") as f:
        f.write(text)
    return n[0]
