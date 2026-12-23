"""Makers' emblems modelled into the vehicle meshes (tools/mesh_badges.py, data/mesh_badges.json)."""
import json
import struct
from pathlib import Path

import pytest

from coupledcarla import badges, liveries

np = pytest.importorskip("numpy")
pytest.importorskip("scipy")
from tools import mesh_badges as mb  # noqa: E402

DATA = json.loads(mb.DATA.read_text(encoding="utf-8"))["meshes"]


def box(x, y, z, s):
    """A closed box of side s with its low corner at (x, y, z): 8 vertices, 12 triangles."""
    v = [(x + a * s, y + b * s, z + c * s) for a in (0, 1) for b in (0, 1) for c in (0, 1)]
    q = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return v, [t for a, b, c, d in q for t in ((a, b, c), (a, c, d))]


def dump(path, *boxes):
    V, T = [], []
    for b in boxes:
        v, t = box(*b)
        T += [tuple(i + len(V) for i in x) for x in t]
        V += v
    out = struct.pack("<ii", len(V), len(T)) + b"".join(struct.pack("<fff", *v) for v in V)
    out += b"".join(struct.pack("<iii", *t) for t in T) + struct.pack(f"<{len(T)}i", *[0] * len(T))
    Path(path).write_bytes(out + struct.pack(f"<{6 * len(T)}f", *[0.0] * (6 * len(T))))


BODY, STAR, LETTER = (0, 0, 0, 100), (100.1, 45, 45, 10), (100.1, 10, 10, 3)
EDIT = {"what": "star", "boxes": [[100, 44, 44, 111, 56, 56]], "shells": 1, "tris": 12}


def test_only_the_shell_inside_the_box_goes(tmp_path):
    dump(tmp_path / "a.bin", BODY, STAR, LETTER)
    r = mb.plan(tmp_path / "a.bin", [EDIT])
    assert r["delete"] == list(range(12, 24)) and (r["n_tris"], r["n_verts"]) == (36, 24)


def test_a_clean_mesh_is_left_alone_and_a_changed_one_stops(tmp_path):
    dump(tmp_path / "clean.bin", BODY, LETTER)
    assert mb.plan(tmp_path / "clean.bin", [EDIT]) is None
    dump(tmp_path / "other.bin", BODY, STAR, (100.1, 50, 46, 2))
    with pytest.raises(ValueError, match="2 shells 24 triangles, expected 1 12"):
        mb.plan(tmp_path / "other.bin", [EDIT])


def test_largest_takes_one_shell_and_does_not_make_a_clean_mesh_look_dirty(tmp_path):
    frame = (100.2, 50, 50, 2)
    e = dict(EDIT, largest=True)
    dump(tmp_path / "a.bin", BODY, STAR, frame, LETTER)
    letter = {"what": "letter", "boxes": [[100, 9, 9, 104, 14, 14]], "shells": 1, "tris": 12}
    assert mb.plan(tmp_path / "a.bin", [e, letter])["delete"] == list(range(12, 24)) + list(range(36, 48))
    dump(tmp_path / "b.bin", BODY, frame)
    assert mb.plan(tmp_path / "b.bin", [e, letter]) is None


def test_a_coarser_lod_follows_the_first(tmp_path):
    dump(tmp_path / "x_lod0.bin", BODY, STAR, (100.1, 57, 45, 10))
    dump(tmp_path / "x_lod1.bin", BODY, (100.3, 45.2, 45.1, 10), (100.3, 57.4, 45, 10))
    p0 = mb.plan(tmp_path / "x_lod0.bin", [EDIT])
    r = mb.coarse(tmp_path / "x_lod1.bin", tmp_path / "x_lod0.bin", [EDIT], np.array(p0["delete"]))
    assert r["delete"] == list(range(12, 24))


def test_pick_reports_and_goes_on(tmp_path, capsys):
    data = {"meshes": {"/Game/A/SM_A": {"edits": [EDIT]}, "/Game/A/SM_B": {"edits": [EDIT]}}}
    dump(tmp_path / "SM_A_lod0.bin", BODY, STAR, (100.1, 50, 46, 2))
    dump(tmp_path / "SM_B_lod0.bin", BODY, STAR)
    assert list(mb.pick(tmp_path, data)) == ["/Game/A/SM_B"]
    assert "WRONG SM_A" in capsys.readouterr().err


def test_every_edit_of_the_data_is_complete():
    for path, m in DATA.items():
        assert path.startswith("/Game/Carla/Static/") and m["edits"], path
        for e in m["edits"]:
            assert e["what"] and e["shells"] > 0 and e["tris"] > 0, path
            assert all(len(b) == 6 and all(b[i] < b[i + 3] for i in range(3)) for b in e["boxes"]), (path, e["what"])


def test_the_badge_table_lists_every_edited_mesh():
    listed = {b["asset"].split(".")[0] for v in badges.vehicles().values() for b in v["badges"] if b["where"] == "mesh"}
    assert listed == set(DATA)


def test_a_freed_parked_mesh_has_its_emblem_edits():
    names = {p.rsplit("/", 1)[-1] for p in DATA}
    for m in liveries.markers().values():
        assert set(m["parked"]) <= names
