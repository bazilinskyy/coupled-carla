"""tools/ue_sweep.py: an import cleans up after itself and never takes away what was there before (no Unreal needed)."""
import re
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from tools import ue_sweep      # noqa: E402

STREET = "/Game/CoupledCarla/Street"
OWN = ("M_CC_Street", "MI_CC_", "SM_CC_", "T_CC_")
LAMP = "Lights/BP_CC_NL_LampArm9"


class Editor:
    """EditorAssetLibrary's two calls, on a folder."""
    def __init__(self, folder):
        self.folder = folder

    def list_assets(self, root, recursive):
        return [f"{root}/{rel}.{rel.split('/')[-1]}" for rel in sorted(ue_sweep.files(self.folder))]

    def delete_asset(self, path):
        (self.folder / (path[len(STREET) + 1:] + ".uasset")).unlink()


def put(folder, *names):
    for n in names:
        f = folder / (n + ".uasset")
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_bytes(b"x")


def test_only_this_runs_placeholders_go(tmp_path):
    put(tmp_path, LAMP, "NL/Pole/SM_CC_NL_LampArm9", "Materials/MI_CC_Steel")
    before = ue_sweep.files(tmp_path)
    put(tmp_path, "NL/Static/SM_CC_NL_Bollard", "NL/Static/Steel", "Materials/MI_CC_Red")     # "Steel": a glTF slot
    assert ue_sweep.sweep(Editor(tmp_path), STREET, before, OWN) == [STREET + "/NL/Static/Steel"]
    ue_sweep.check(before, tmp_path)
    assert ue_sweep.files(tmp_path) == before | {"NL/Static/SM_CC_NL_Bollard", "Materials/MI_CC_Red"}


def test_a_lost_file_is_an_error(tmp_path):
    put(tmp_path, LAMP, "Materials/MI_CC_Steel")
    before = ue_sweep.files(tmp_path)
    (tmp_path / (LAMP + ".uasset")).unlink()
    with pytest.raises(RuntimeError, match="BP_CC_NL_LampArm9"):
        ue_sweep.check(before, tmp_path)


def test_first_import_into_a_folder_that_does_not_exist(tmp_path):
    assert ue_sweep.files(tmp_path / "new") == set()


def test_every_import_script_uses_it():
    """No tools/ue_*.py goes through its folder and deletes what it does not know by name."""
    for f in sorted((ROOT / "tools").glob("ue_*.py")):
        if f.name == "ue_sweep.py":
            continue
        text = f.read_text(encoding="utf-8")
        assert not re.search(r"for \w+ in EAL\.list_assets\([^\n]*\n(?:[^\n]*\n){0,2}?[^\n]*not \w+\.startswith", text), f.name
        assert text.count("ue_sweep.sweep(") == text.count("ue_sweep.check(") == text.count("= ue_sweep.files("), f.name
    users = [f.name for f in (ROOT / "tools").glob("ue_*.py") if "ue_sweep.sweep(" in f.read_text(encoding="utf-8")]
    assert {"ue_street_props.py", "ue_ship_assets.py", "ue_port_assets.py", "ue_bird_assets.py",
            "ue_drone_assets.py"} <= set(users)
