"""tools/clip_check.py on a clip cut between cameras: each camera is checked over its own share of the window."""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import clip_check  # noqa: E402


def test_a_cut_clip_is_checked_camera_by_camera(tmp_path, monkeypatch):
    """The Hoek van Holland traffic clip (2026-12-14): bikes leaving the road traffic under the station camera while
    the crane was on screen blocked it, as the whole window was judged by the first camera."""
    trial = tmp_path / "trial"
    trial.mkdir()
    (trial / "frames.csv").write_text("timestamp\n")
    (tmp_path / "c").mkdir()
    (tmp_path / "c" / "run.json").write_text(json.dumps({"trial_dir": str(trial)}))
    calls = []

    def fake(trial_, t0, t1, camera="main", **kw):
        calls.append((round(t0, 3), round(t1, 3), camera))
        bad = camera == "station" and t0 <= 81.0 <= t1
        probs = [{"check": "jump", "t": 81.5, "blocking": True}] if camera == "station" else []
        return {"window": [t0, t1], "ok": not (probs and bad), "blocking": int(bool(probs and bad)),
                "counts_in_window": {"jump": len(probs)}, "metrics": {"sumo": {}}, "problems": probs if bad else []}

    monkeypatch.setattr(clip_check.clipcheck, "check_trial", fake)
    monkeypatch.setattr(clip_check, "film_start", lambda trial, default: float(default))
    monkeypatch.setattr(clip_check, "map_dir_of", lambda trial, root: None)
    clip = {"name": "c", "kind": "film", "edit": "cut", "start_s": 60, "duration_s": 24, "fps": 25,
            "cameras": [{"name": "station"}, {"name": "terminal"}, {"name": "crane"}]}
    rep, _ = clip_check.check_clip(clip, tmp_path)
    assert calls == [(60.0, 68.0, "station"), (68.0, 76.0, "terminal"), (76.0, 84.0, "crane")]
    assert rep["ok"] and rep["window"] == [60.0, 84.0] and set(rep["metrics"]["by_camera"]) == {"station", "terminal", "crane"}
    calls.clear()
    rep, _ = clip_check.check_clip(dict(clip, edit="first"), tmp_path)      # one camera: the whole window as before
    assert calls == [(60.0, 84.0, "station")]
