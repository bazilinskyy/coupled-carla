"""How many cars a yielding road passes in SUMO with the trials' own drivers, against signaltiming.py's formula.

    python tools/yield_capacity.py [--jobs 8] [--out DIR]

A crossing of two one-lane roads: 0 to 1,200 cars/h on the main road (both ways together), and a side road that always
has a queue and turns into the near lane, goes straight across or takes the far turn. An hour of SUMO each, the first
ten minutes not counted. coupledcarla/signaltiming.CRITICAL_GAP_S is fitted to this.
"""
import argparse
import math
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from coupledcarla import config, drivers, signaltiming, traffic  # noqa: E402

FLOWS = (0, 200, 400, 600, 900, 1200)
TURNS = {"near": "E", "across": "N", "far": "W"}


def build(d):
    """The crossing's net and the default car types in folder d."""
    nodes = {"C": (0, 0), "W": (-300, 0), "E": (300, 0), "N": (0, 300), "S": (0, -300)}
    (d / "n.nod.xml").write_text("<nodes>" + "".join(
        f'<node id="{k}" x="{x}" y="{y}" type="priority"/>' for k, (x, y) in nodes.items()) + "</nodes>")
    (d / "n.edg.xml").write_text("<edges>" + "".join(
        f'<edge id="{a}{b}" from="{a}" to="{b}" numLanes="1" speed="13.9" priority="{9 if x in "WE" else 1}"/>'
        for x in "WENS" for a, b in ((x, "C"), ("C", x))) + "</edges>")
    subprocess.run(["netconvert", "-n", str(d / "n.nod.xml"), "-e", str(d / "n.edg.xml"), "-o", str(d / "n.net.xml"),
                    "--no-turnarounds"], check=True, capture_output=True)
    text = traffic._vtypes(dict(config.DEFAULTS["traffic"]))
    return re.search(r'<vTypeDistribution id="cars">.*?</vTypeDistribution>', text, re.S).group(0)


def passed(d, types, flow, turn):
    """Cars/h out of the side road."""
    f = d / f"{flow}_{turn}"
    f.mkdir()
    main = "".join(f'<flow id="m{a}" type="cars" from="{a}C" to="C{b}" begin="0" end="3600" '
                   f'probability="{flow / 2 / 3600}" departSpeed="max"/>' for a, b in ("WE", "EW") if flow)
    (f / "r.rou.xml").write_text(f'<routes>{types}{main}<flow id="s" type="cars" from="SC" to="C{TURNS[turn]}" '
                                 'begin="0" end="3600" period="1.5" departSpeed="max"/></routes>')
    subprocess.run(["sumo", "-n", str(d / "n.net.xml"), "-r", str(f / "r.rou.xml"), "--step-length", "0.1",
                    *drivers.SUMO_ARGS, "--time-to-teleport", "-1", "--no-step-log", "--no-warnings", "--end", "3600",
                    "--tripinfo-output", str(f / "t.xml"), "--seed", "1"], check=True, capture_output=True)
    times = re.findall(r'<tripinfo id="s\.\d+".*? arrival="([\d.]+)', (f / "t.xml").read_text())
    return sum(float(t) > 600 for t in times) * 3600 / 3000


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--out", help="folder for the runs (default: a temporary one)")
    a = ap.parse_args()
    d = Path(a.out or tempfile.mkdtemp(prefix="yield_"))
    d.mkdir(parents=True, exist_ok=True)
    types = build(d)
    cases = [(q, t) for t in TURNS for q in FLOWS]
    print("| side road | main road (cars/h) | SUMO (cars/h) | formula (cars/h) |\n|---|---|---|---|")
    with ThreadPoolExecutor(a.jobs) as pool:
        for (q, t), n in zip(cases, pool.map(lambda c: passed(d, types, *c), cases)):
            print(f"| {t} | {q} | {n:.0f} | {signaltiming.gap_formula(q, t):.0f} |")


if __name__ == "__main__":
    main()
