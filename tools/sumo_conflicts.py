"""Near misses in a SUMO-only run of a trial's traffic (no CARLA): SUMO's fcd output turned into the clip QA's rows
and checked with coupledcarla/clipcheck.interactions, so a change to SUMO's vehicle types or junctions can be measured
before anything is filmed.

    python tools/sumo_conflicts.py <trial>/sumo/trial.sumocfg [--end 120] [--set passenger.minGapLat=1.0 ...]
                                   [--sumo-arg=--time-to-impatience --sumo-arg=30]
    python tools/sumo_conflicts.py --fcd fcd.xml.gz           # an existing fcd output (fcd-output.geo or plain x, y)

--set CLASS.ATTR=VALUE changes every vType of that vClass (passenger, bicycle, bus, delivery, truck, taxi,
motorcycle, emergency) in the run's copies of its route and additional files; --sumo-arg adds an option to SUMO's
command line. Prints the conflicts by pair of road user classes and the closest ones, and the vehicles that stood
still for more than --wait s on end away from a traffic light's stop (long waits: a driver on a minor road or
turning across traffic who never finds a gap).
"""
import argparse
import collections
import gzip
import math
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from coupledcarla import clipcheck, drivers  # noqa: E402

VEH = re.compile(r'<vehicle id="([^"]+)" x="([-\d.]+)" y="([-\d.]+)" z="([-\d.]+)" angle="([-\d.]+)" '
                 r'type="([^"]+)" speed="([-\d.]+)"')
PER = re.compile(r'<person id="([^"]+)" x="([-\d.]+)" y="([-\d.]+)" z="([-\d.]+)" angle="([-\d.]+)"')


def rows_of(fcd, sizes, geo):
    """(t, {id: row}) from an fcd file: centres from SUMO's front positions, CARLA-like yaw."""
    t, rows = None, {}
    opener = gzip.open if str(fcd).endswith(".gz") else open
    lat0 = None
    for line in opener(fcd, "rt"):
        m = re.search(r'<timestep time="([\d.]+)"', line)
        if m:
            if t is not None:
                yield t, rows
            t, rows = float(m.group(1)), {}
            continue
        m = VEH.search(line)
        p = None if m else PER.search(line)
        if not m and not p:
            continue
        g = m or p
        x, y = float(g.group(2)), float(g.group(3))
        if geo:
            lat0 = lat0 if lat0 is not None else y
            x, y = x * 111320.0 * math.cos(math.radians(lat0)), y * 110574.0
        ang = float(g.group(5))
        if m:
            typ = m.group(6).split("@")[0].split("#")[0]
            L = (sizes.get(typ) or {}).get("length", 4.5 if "bike" not in typ else 1.8)
            hx, hy = math.sin(math.radians(ang)), math.cos(math.radians(ang))
            x, y = x - hx * L / 2.0, y - hy * L / 2.0
            kind = "bike" if any(k in typ for k in ("gazelle", "omafiets", "crossbike", "bicycle", "bike",
                                                   "diamondback", "century")) else "car"
        else:
            typ, kind = "walker.pedestrian.sumo", "walker"
        rows[g.group(1)] = {"kind": kind, "role": "", "type": typ, "x": x, "y": -y, "z": float(g.group(4)),
                            "yaw": ang - 90.0}
    if t is not None:
        yield t, rows


def run(cfg, end, sets, keep=None, extra=()):
    cfg = Path(cfg).resolve()
    work = Path(keep or tempfile.mkdtemp(prefix="sumoconf_"))
    if work.exists() and keep:
        shutil.rmtree(work)
    shutil.copytree(cfg.parent, work, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns("sumo_fcd.xml.gz", "*.log"))
    for name in [p.name for p in work.glob("*.xml") if p.name.endswith((".rou.xml", ".add.xml"))]:
        f = work / name
        if not f.exists() or not sets:
            continue
        text = f.read_text()
        for cls, attr, val in sets:
            def fix(m, attr=attr, val=val):
                tag = m.group(0)
                tag = re.sub(fr' {attr}="[^"]*"', "", tag)
                end = "/>" if tag.endswith("/>") else ">"
                return tag[:-len(end)].rstrip() + f' {attr}="{val}"' + end
            text = re.sub(fr'<vType [^>]*vClass="{cls}"[^>]*>', fix, text)
        f.write_text(text)
    import sumo
    fcd = work / "conf_fcd.xml.gz"
    subprocess.run([str(Path(sumo.SUMO_HOME) / "bin" / "sumo"), "-c", str(work / cfg.name), "--end", str(end),
                    "--fcd-output", str(fcd), "--device.fcd.period", "0.1", "--fcd-output.geo", "false",
                    "--no-step-log", "--no-warnings", "--step-length", "0.1", *drivers.SUMO_ARGS,
                    "--tripinfo-output", "/dev/null", "--collision-output", "/dev/null", "--stop-output", "/dev/null",
                    *extra],
                   check=True, cwd=str(work), capture_output=True, text=True)
    return fcd


STAND = re.compile(r'<vehicle id="([^"]+)".*? speed="([-\d.]+)".*? lane="([^"]*)"')


def signal_lanes(cfg):
    """Lanes of the run's net that end at a traffic light (their vehicles wait for green), from its connections."""
    try:
        text = Path(cfg).read_text()
        net = Path(re.search(r'<net-file value="([^"]+)"', text).group(1))
        net = net if net.is_absolute() else Path(cfg).parent / net
        out = set()
        with open(net) as f:
            for line in f:
                if "<connection " in line and ' tl="' in line:
                    a = re.search(r'from="([^"]+)"', line)
                    b = re.search(r'fromLane="(\d+)"', line)
                    if a and b:
                        out.add(f"{a.group(1)}_{b.group(1)}")
        return out
    except (OSError, AttributeError):
        return set()


def long_waits(fcd, wait_s=30.0, skip=()):
    """{vehicle: (start, end, lane)} of its longest stand (speed < 0.1 m/s) when longer than wait_s; vehicles on the
    lanes `skip` (those that end at a traffic light: signal_lanes) are left out."""
    opener = gzip.open if str(fcd).endswith(".gz") else open
    since, best, t = {}, {}, None
    with opener(fcd, "rt") as f:
        for line in f:
            m = re.search(r'<timestep time="([\d.]+)"', line)
            if m:
                t = float(m.group(1))
                continue
            g = STAND.search(line)
            if not g or t is None:
                continue
            vid, sp, lane = g.group(1), float(g.group(2)), g.group(3)
            if sp < 0.1 and lane not in skip:
                s0 = since.setdefault(vid, (t, lane))
                if t - s0[0] > wait_s and (vid not in best or t - s0[0] > best[vid][1] - best[vid][0]):
                    best[vid] = (s0[0], t, s0[1])
            else:
                since.pop(vid, None)
    return best


def summarise(fcd, geo=False):
    sizes = dict(drivers.sizes("1.0"))
    sizes.update(drivers.sizes())
    found = clipcheck.interactions(rows_of(fcd, sizes, geo), sizes, drivers.MAX_WIDTH)
    eps = clipcheck._episodes(found, 0.5, lambda d: -d["gap"])
    by = collections.Counter("-".join(d["classes"]) + " " + d["why"] for _t, _e, _k, d in eps)
    return eps, by


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cfg", nargs="?")
    ap.add_argument("--fcd")
    ap.add_argument("--geo", action="store_true", help="--fcd: the file has lon/lat")
    ap.add_argument("--end", type=float, default=120.0)
    ap.add_argument("--set", action="append", default=[])
    ap.add_argument("--keep")
    ap.add_argument("--sumo-arg", action="append", default=[], help="an extra SUMO option (repeat for its value)")
    ap.add_argument("--wait", type=float, default=30.0, help="report vehicles standing longer than this (s)")
    a = ap.parse_args(argv)
    sets = []
    for s in a.set:
        k, v = s.split("=", 1)
        cls, attr = k.split(".", 1)
        sets.append((cls, attr, v))
    fcd = a.fcd or run(a.cfg, a.end, sets, a.keep, a.sumo_arg)
    eps, by = summarise(fcd, a.geo)
    waits = long_waits(fcd, a.wait, signal_lanes(a.cfg) if a.cfg else ())
    print(f"{len(waits)} vehicles stood still for more than {a.wait:.0f} s on end"
          + (": " + ", ".join(f"{v} {e - s0:.0f} s ({lane})" for v, (s0, e, lane) in
                              sorted(waits.items(), key=lambda kv: kv[1][0] - kv[1][1])[:12]) if waits else ""))
    print(f"{len(eps)} conflicts: " + ", ".join(f"{k} {v}" for k, v in sorted(by.items())))
    for t, t_e, key, d in sorted(eps, key=lambda e: e[3]["gap"])[:15]:
        print(f"  {t:7.1f} {'-'.join(d['classes']):12s} {d['why']:4s} gap {d['gap']:.2f} m rel {d['rel'] * 3.6:.0f} km/h "
              f"{key[0]} {key[1]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
