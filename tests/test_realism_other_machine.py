"""realism_score.py score, on a round rendered on another machine: its run.json names a photo cache that is not here."""
import json
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT), str(ROOT / "tools")]
import realism_score as S      # noqa: E402


def _run(folder, photos):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "run.json").write_text(json.dumps({"photos": str(photos), "map": "m", "still": 1}))


def _photos(folder):
    return json.loads((folder / "run.json").read_text())["photos"]


def test_the_frozen_sets_photos_when_the_rounds_are_elsewhere(tmp_path):
    here, there = tmp_path / "here", tmp_path / "there"
    here.mkdir()
    _run(tmp_path / "fz", here)
    _run(tmp_path / "out", there)
    S.own_photos(tmp_path / "fz", tmp_path / "out")
    assert _photos(tmp_path / "out") == str(here)
    assert json.loads((tmp_path / "out" / "run.json").read_text())["still"] == 1      # the rest stays
    there.mkdir()                                          # rendered and scored on one machine: untouched
    _run(tmp_path / "out", there)
    S.own_photos(tmp_path / "fz", tmp_path / "out")
    assert _photos(tmp_path / "out") == str(there)
    S.own_photos(tmp_path / "none", tmp_path / "out")      # no frozen run.json: nothing to take


def test_renders_that_could_not_be_compared_are_an_error(tmp_path, monkeypatch, capsys):
    pilot = tmp_path / "pilot.yaml"
    pilot.write_text(json.dumps({"places": [{"name": "town", "role": "train", "experiment": "x.yaml"}]}))
    (tmp_path / "frozen" / "town").mkdir(parents=True)
    out = tmp_path / "rounds" / "r1" / "town"
    out.mkdir(parents=True)
    (out / "renders.csv").write_text("id\n")
    (out / "views.csv").write_text("id\n")
    monkeypatch.setattr(S.subprocess, "run", lambda *a, **k: None)      # compare breaks off without a summary
    monkeypatch.setattr(S, "_top_scores", lambda *a, **k: {})
    monkeypatch.setattr(S, "_defects_place", lambda *a, **k: None)
    args = types.SimpleNamespace(pilot=str(pilot), root=str(tmp_path), round="r1", places=None, pairs_ref="town",
                                 perceptual=False, device=None, again=False, align_from=None, top_sets="top",
                                 model="m", random_pairs=True)
    with pytest.raises(SystemExit, match="NOT SCORED"):
        S.cmd_score(args)
    assert (out / "score.json").exists() and "NOT SCORED" in capsys.readouterr().out
