"""The fills of tools/clothes_marks.py that are its own."""
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
Image = pytest.importorskip("PIL.Image")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import clothes_marks as cm  # noqa: E402


def test_recolour_changes_one_garment_and_keeps_its_shading(tmp_path):
    a = np.zeros((40, 40, 3), "uint8")
    a[:] = (200, 5, 5)                        # the jacket
    a[10:20, :20] = (40, 100, 30)             # the shirt, a lighter and a darker row of knit
    a[20:30, :20] = (50, 140, 40)
    src, dst = tmp_path / "a.png", tmp_path / "b.png"
    Image.fromarray(a).save(src)
    m = {"region": [0, 0.2, 0.6, 0.8], "fill": "recolour", "from": [45, 110, 35], "colour": [160, 8, 8]}
    assert cm.left(src, m) > cm.LEFT_MAX
    cm.recolour(src, m, dst)
    b = np.array(Image.open(dst)).astype(int)
    assert (b[a[..., 0] == 200] == (200, 5, 5)).all()
    assert 100 < b[15, 5, 0] < b[25, 5, 0] < 200 and b[15, 5, 1] < 20
    assert cm.left(dst, m) == 0


def test_every_mark_names_a_region_and_a_fill_the_tool_knows():
    for e in cm.table():
        for m in e["marks"]:
            assert m["fill"] in ("inpaint", "marks", "plain", "recolour") and isinstance(m["real"], bool)
            x0, y0, x1, y1 = m["region"]
            assert 0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1
