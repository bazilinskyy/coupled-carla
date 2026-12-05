"""tools/pose_jump.py: which side jumped, SUMO or the step into CARLA (no CARLA, no SUMO)."""
import gzip
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import pose_jump  # noqa: E402


def track(n, dlat, heading, t0=0.0, step=0.1, lat=52.0, lon=4.0, flip_at=None, flip=None):
    out = []
    for i in range(n):
        h = heading if flip_at is None or i < flip_at else flip
        out.append((round(t0 + i * step, 3), lat + i * dlat, lon, h))
    return out


def test_compare_names_the_side_that_jumped():
    sumo = track(20, 1e-6, 0.0)                                   # 0.11 m north per 0.1 s
    carla = [(t, la, lo, h) for t, la, lo, h in sumo]
    assert all(v == "" for *_, v in pose_jump.compare(carla, sumo))
    bad = list(carla)                                             # CARLA turned round and moved 2.5 m at 1.0 s
    for i in range(10, 20):
        t, la, lo, h = bad[i]
        bad[i] = (t, la - 2.3e-5, lo, 180.0)
    v = {round(r[0], 1): r[5] for r in pose_jump.compare(bad, sumo)}
    assert v[1.0] == "carla" and v[1.1] == ""
    hop = list(sumo)                                              # SUMO itself moved 9 m in one step
    for i in range(10, 20):
        t, la, lo, h = hop[i]
        hop[i] = (t, la + 8e-5, lo, h)
    v = {round(r[0], 1): r[5] for r in pose_jump.compare(hop, hop)}
    assert v[1.0] == "sumo"
    assert pose_jump.compare([], sumo) == []


def test_report_reads_a_trial(tmp_path):
    (tmp_path / "sumo").mkdir()
    rows = ["timestamp;frame;actor_id;kind;role;type_id;pos_x;pos_y;pos_z;rot_pitch;rot_yaw;rot_roll;lat;lon"]
    fcd = ['<fcd-export>']
    for i in range(20):
        t = i * 0.1
        rows.append(f"{t:.3f};{i};7;vehicle;;car;0;0;0;0;-90;0;{52 + i * 1e-6:.7f};4.0")
        fcd.append(f'<timestep time="{t:.2f}"><vehicle id="car1" x="4.0" y="{52 + i * 1e-6:.7f}" angle="0"/>'
                   f'</timestep>')
    fcd.append('</fcd-export>')
    (tmp_path / "frames.csv").write_text("\n".join(rows) + "\n")
    with gzip.open(tmp_path / "sumo" / "sumo_fcd.xml.gz", "wt") as f:
        f.write("\n".join(fcd))
    lines = []
    got = pose_jump.report(tmp_path, "7", "car1", 1.0, 0.5, out=lines.append)
    assert got and all(r[5] == "" for r in got) and "no jump" in lines[-1]
    assert got[0][1] == pytest.approx(0.111, abs=0.01)
