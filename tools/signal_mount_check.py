"""Where a map's far-side signal heads hang (Japan's arms, the US's mast arms), offline: no server, no SUMO.

    python tools/signal_mount_check.py maps/shibuya_twin --region JP [--out mounts.json]
    python tools/signal_mount_check.py maps/nyc_twin --region US

Places the heads as a trial does (signals.plan_heads on the map's own net and stop lines, then signals.plan_mounts
with the region's masts from data/street_props.json) and prints how many heads hang on far-side arms, how many stay
at the kerb (no free far-side spot, or no arm reaches their lanes), the arms used, and how far the poles stand past
the stop lines (MUTCD: primary faces 40-180 ft = 12-55 m past it). --out writes the heads and mounts (CARLA
coordinates) for tools/signal_stills.py. Needs the carla client package and sumolib (as signal_placement_audit.py).
"""
import argparse
import json
import math
import statistics
import sys
from pathlib import Path

import sumolib

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from coupledcarla import signals, stoplines  # noqa: E402
from tools.signal_placement_audit import MapGeo, map_offset  # noqa: E402


def plan_map(mdir, region, lefthand=None):
    mdir = Path(mdir)
    meta = json.loads((mdir / "meta.json").read_text()) if (mdir / "meta.json").exists() else {}
    lefthand = bool(meta.get("lefthand")) if lefthand is None else lefthand
    g = MapGeo(mdir)
    net = sumolib.net.readNet(str(mdir / "map.net.xml"))
    offset = map_offset(mdir, net)
    _lanes, aps, _polys = stoplines.plan(mdir, cache=False, log=lambda *a: None)
    stop_offsets = stoplines.offsets(aps) if aps else {}
    controlled, programmes = signals.sumo_controlled(net)
    oc = g.on_cycle if g._cycle else None
    plan = signals.plan_heads(g.cmap, net, offset, controlled, programmes, stop_offsets, lefthand, on_cycle=oc)
    st = signals.regional_style(region, "car")
    mounts = {"masts": [], "heads": {}}
    if st is not None and st["mount"] != "kerb":
        why = {}
        mounts = signals.plan_mounts(g.cmap, net, offset, plan, st["mount"], st["masts"], stop_offsets, lefthand,
                                     oc, st["hang"], why=why)
        mounts["why"] = {k: len(v) for k, v in why.items()}
    return plan, mounts, st


def summary(plan, mounts):
    n = len(plan["heads"])
    hung = len(mounts["heads"])
    arms = {}
    past = []
    for path, foot, _yaw, hs in mounts["masts"]:
        arms[path.rsplit("_", 1)[-1].split(".")[0]] = arms.get(path.rsplit("_", 1)[-1].split(".")[0], 0) + 1
        for h in hs:
            loc = plan["heads"][h][2]
            past.append(math.hypot(foot[0] - loc.x, foot[1] - loc.y))
    return {"heads": n, "far_side": hung, "kerb": n - hung, "poles": len(mounts["masts"]), "arms": arms,
            "pole_past_stop_m": {"median": round(statistics.median(past), 1), "max": round(max(past), 1)}
            if past else None,
            "head_units": sum(len(v) for v in mounts["heads"].values()), "kerb_why": mounts.get("why")}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("map")
    ap.add_argument("--region", required=True)
    ap.add_argument("--lefthand", action="store_true", default=None)
    ap.add_argument("--out")
    a = ap.parse_args(argv)
    plan, mounts, _st = plan_map(a.map, a.region, a.lefthand)
    print(json.dumps({"map": Path(a.map).name, "region": a.region, **summary(plan, mounts)}))
    if a.out:
        Path(a.out).write_text(json.dumps({
            "heads": [[tls, idxs, [loc.x, loc.y, loc.z], yaw] for tls, idxs, loc, yaw in plan["heads"]],
            "head_modes": plan["head_modes"], "head_links": plan["head_links"],
            "masts": mounts["masts"], "mounts": {str(k): v for k, v in mounts["heads"].items()}}))


if __name__ == "__main__":
    main()
