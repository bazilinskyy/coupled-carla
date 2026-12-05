"""Checks the traffic-light stages a trial would run on a map: no two streams that cross, merge or are foes green at
once, and no stream green (or amber) into the middle of a multi-node junction while its way onwards is red (signalplan
.stage_check). For a map whose lights pedsignals.py replaces (non-Dutch nets, scramble crossings) it builds the
trial's net first (cached in <map>/signals/, as a trial does).

    python tools/stage_check.py maps/shibuya_twin [maps/salamanca_twin ...] [--net FILE] [--json]

Exit status 1 when any map has a conflict or a trap.
"""
import argparse
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from coupledcarla import junctions, pedsignals, signalplan  # noqa: E402


def trial_net(map_dir, log=lambda m: None):
    """The net file a trial on this map runs with SUMO's lights replaced as pedsignals.prepare does (or map.net.xml
    when it keeps them)."""
    net = Path(map_dir) / "map.net.xml"
    with tempfile.TemporaryDirectory() as work:
        out, _add = pedsignals.prepare(Path(map_dir), net, Path(work), log, {"traffic": {"walkers": {}}})
    return Path(out) if out else net


def declared_lights(net_file):
    """{light id: declaration id} of the lights running a declared programme (signalprogrammes.py: a <param
    key="declared"> in their tlLogic)."""
    import xml.etree.ElementTree as ET
    out = {}
    for _, el in ET.iterparse(str(net_file), events=("end",)):
        if el.tag == "tlLogic":
            for prm in el.findall("param"):
                if prm.get("key") == "declared":
                    out[el.get("id")] = prm.get("value")
            el.clear()
        elif el.tag == "junction":
            break
    return out


def check(net_file):
    net = junctions.read_net(net_file)
    res = signalplan.stage_check(net)
    lights = len(net.tls)
    # a declared programme's own yields (a turn that goes when clear on another stream's green, as published) are
    # listed apart: they are the junction's real rule, not a design fault
    decl = declared_lights(net_file)

    def declared_yield(c):
        st = (net.tls.get(c[0]) or [""])[c[1]] if c[0] in decl else ""
        return bool(st) and "g" in (st[c[3]:c[3] + 1] + st[c[4]:c[4] + 1])
    conflicts = [c for c in res["conflicts"] if not declared_yield(c)]
    yields = [c for c in res["conflicts"] if declared_yield(c)]
    return {"net": str(net_file), "lights": lights, "conflicts": len(conflicts), "traps": len(res["traps"]),
            "conflict_lights": sorted({c[0] for c in conflicts}), "trap_lights": sorted({t[0] for t in res["traps"]}),
            "declared": decl, "declared_yields": len(yields),
            "examples": {"conflicts": conflicts[:5], "traps": res["traps"][:5], "declared_yields": yields[:3]}}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("maps", nargs="*")
    ap.add_argument("--net", action="append", default=[], help="check this net file as it is")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    results = [check(trial_net(m, print)) for m in a.maps] + [check(Path(n)) for n in a.net]
    bad = False
    for r in results:
        bad |= bool(r["conflicts"] or r["traps"])
        if not a.json:
            print(f"{r['net']}: {r['lights']} lights, {r['conflicts']} conflicting greens "
                  f"({len(r['conflict_lights'])} lights), {r['traps']} box traps ({len(r['trap_lights'])} lights)"
                  + (f"; declared programmes {r['declared']} with {r['declared_yields']} declared yields"
                     if r["declared"] else "")
                  + (f"; e.g. {r['examples']}" if r["conflicts"] or r["traps"] else ""))
    if a.json:
        print(json.dumps(results, indent=1))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
