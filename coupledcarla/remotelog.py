"""Remote participants (remote.py): the settings, their check, and what the host writes about each connection.

    participants:
      - role: pedestrian
        kind: pedestrian
        station: remote                # takes part in a web browser, through python -m coupledcarla.remote
        remote: {input_timeout_s: 0.8}       # this person's own settings, over the experiment's `remote`
    remote:                            # config.DEFAULTS["remote"], every number our own choice
      car: brake
      ship_engine: stop

For the host `station: remote` is `station: true` plus the log here. Events (events.csv): remote_joined, remote_lost
(the input stopped or the connection closed; the detail says which), remote_back (after how many seconds) and
remote_quality (it became poor or good again, by `flag`). <trial>/remote_quality.csv has one row per second and role
(COLUMNS). flags() reads both and says which participants' trials to leave out, and why:

    python -m coupledcarla.remote --check logs/<experiment>        # every trial below it; exit code 1 with bad ones

No name, address or browser is written anywhere: only the role, the connection's numbers and times.
"""
import csv
import math
from pathlib import Path

from . import config

REMOTE = "remote"                      # participants: station: remote
DEFAULTS = config.DEFAULTS["remote"]
COLUMNS = ["time", "frame", "role", "lost_s", "input_to_picture_ms", "input_to_picture_p95_ms", "rtt_ms", "fps",
           "kbps", "skipped", "width", "height", "jpeg_quality", "input_age_ms", "hidden"]
POOR_AFTER = 3                         # seconds in a row before remote_quality says poor, or good again


def settings(*values):
    """The `remote` settings of the experiment, then the participant's, over DEFAULTS."""
    out = {k: dict(v) if isinstance(v, dict) else v for k, v in DEFAULTS.items()}
    for value in values:
        for k, v in (value or {}).items():
            out[k] = {**out[k], **v} if isinstance(out.get(k), dict) and isinstance(v, dict) else v
    return out


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _check_settings(value, where, error, keys=True):
    from .shipinput import ORDERS
    if value is None:
        return
    if not isinstance(value, dict):
        return error(where, "needs a mapping")
    for part, known in ((value, DEFAULTS), (value.get("check") or {}, DEFAULTS["check"]),
                        (value.get("flag") or {}, DEFAULTS["flag"])):
        if not isinstance(part, dict):
            return error(where, "check and flag need mappings")
        for k in sorted(set(map(str, part)) - set(known)) if keys else ():      # the experiment's: validate._keys
            error(where, f"unknown key {k!r} ({', '.join(known)})")
    sp = settings(value)
    for k, low, high in (("input_timeout_s", 0.2, 10.0), ("ship_timeout_s", 0.2, 120.0),
                         ("ship_stop_after_s", 0.0, 3600.0), ("car_decel", 0.3, 8.0)):
        if not _num(sp[k]) or not low <= sp[k] <= high:
            error(where, f"{k} must be a number from {low:g} to {high:g}")
    if sp["car"] not in ("brake", "coast"):
        error(where, "car must be brake or coast")
    if sp["ship_engine"] != "keep" and sp["ship_engine"] not in ORDERS:
        error(where, f"ship_engine must be keep or a telegraph order ({', '.join(ORDERS)})")
    if sp["instructions"] is not None and (not isinstance(sp["instructions"], str) or len(sp["instructions"]) > 4000):
        error(where, "instructions must be a text of at most 4000 characters")
    if not isinstance(sp["check"].get("required"), bool):
        error(where, "check required must be true or false")
    for name in ("check", "flag"):
        for k in DEFAULTS[name]:
            if k != "required" and (not _num(sp[name][k]) or sp[name][k] < 0):
                error(where, f"{name} {k} must be a number, 0 or more")
    if _num(sp["flag"]["max_poor_share"]) and sp["flag"]["max_poor_share"] > 1:
        error(where, "flag max_poor_share is a share, 0 to 1")


def check_config(tc, where, error, warn):
    """Problems in a trial's `station` and `remote` settings (validate.py)."""
    _check_settings(tc.get("remote"), f"{where} remote", error, keys=False)
    for p in tc.get("participants") or []:
        if not isinstance(p, dict):
            continue
        pw, station = f"{where} participant {p.get('role')}", p.get("station")
        if station not in (None, True, False, REMOTE):
            error(pw, f"station {station!r} is not true, false or {REMOTE}")
        _check_settings(p.get("remote"), f"{pw} remote", error)
        if station != REMOTE:
            if p.get("remote") is not None:
                warn(pw, f"its `remote` settings do nothing without station: {REMOTE}")
            continue
        if p.get("view") == "vr" or p.get("vr"):
            error(pw, f"station: {REMOTE} is a web browser: no VR headset")
        if p.get("input") in ("wheel", "rc", "myosuite"):
            error(pw, f"input {p['input']} does not work with station: {REMOTE} (keyboard, mouse, gamepad)")
        if (p.get("automation") or {}) and p.get("kind", "driver") in ("driver", "ship"):
            warn(pw, f"with station: {REMOTE} take-over times include the connection: subtract input_to_picture_ms "
                     f"(remote_quality.csv)")


def roles_of(tc):
    """{role: its settings} of a trial's remote participants."""
    return {p["role"]: settings(tc.get("remote"), p.get("remote")) for p in (tc or {}).get("participants") or []
            if isinstance(p, dict) and p.get("station") == REMOTE}


def poor(row, flag):
    """Whether one second was poor, by the `flag` settings. A second without pictures or without a measured delay
    is poor as well."""
    delay = row.get("input_to_picture_ms")
    return bool((row.get("lost_s") or 0) > 0 or delay is None or delay > flag["max_input_to_picture_ms"]
                or (row.get("fps") or 0) < flag["min_fps"])


class HostRemote:
    """The host's log of one trial's remote participants. event(t, frame, name, actor, detail) writes an event."""

    def __init__(self, roles, out, event, log=print):
        self.roles, self.path, self.event, self.log = roles, Path(out) / "remote_quality.csv", event, log
        self.f = self.w = None
        self.lost_at, self.run, self.state = {}, {}, {}

    def welcome(self, role):
        return {REMOTE: self.roles[role]} if role in self.roles else {}

    def on_message(self, msg, t, frame):
        """A remote station's `remote` message; True when it was one."""
        if msg.get("type") != REMOTE:
            return False
        role, what = msg.get("role"), msg.get("event")
        if role not in self.roles:           # a gateway for a participant with station: true: logged all the same
            self.roles[role] = settings()
        if what == "quality":
            self._quality(role, msg.get("row") or {}, t, frame)
        elif what in ("joined", "lost", "back"):
            detail = str(msg.get("why") or "")[:80]
            if what == "lost":
                self.lost_at.setdefault(role, t)
            elif what == "back" and role in self.lost_at:
                detail = f"after {t - self.lost_at.pop(role):.1f} s"
            self.event(t, frame, f"remote_{what}", "", f"{role} {detail}".strip())
            if what != "joined":
                self.log(f"remote {role}: {'connection lost' if what == 'lost' else 'back'} ({detail})")
        return True

    def _quality(self, role, row, t, frame):
        clean = {k: (round(float(row[k]), 3) if _num(row.get(k)) else None) for k in COLUMNS[3:]}
        if self.f is None:
            self.f = open(self.path, "w", newline="", buffering=1)
            self.w = csv.writer(self.f, delimiter=";")
            self.w.writerow(COLUMNS)
        self.w.writerow([f"{t:.3f}", frame, role, *("" if clean[k] is None else f"{clean[k]:g}" for k in COLUMNS[3:])])
        now = "poor" if poor(clean, self.roles[role]["flag"]) else "good"
        last, n = self.run.get(role, (now, 0))
        self.run[role] = (now, n + 1 if now == last else 1)
        if self.run[role][1] == POOR_AFTER and self.state.get(role, "good") != now:
            self.state[role] = now
            self.event(t, frame, "remote_quality", "", f"{role} {now}: input to picture "
                       f"{clean['input_to_picture_ms'] or 0:.0f} ms, {clean['fps'] or 0:.0f} pictures/s, "
                       f"{clean['kbps'] or 0:.0f} kbit/s")

    def close(self, summary=None):
        if self.f is not None:
            self.f.close()
            self.f = None
        if summary is not None and self.roles:
            summary[REMOTE] = flags(self.path.parent, roles=self.roles, t_end=summary.get("sim_s"))


def rows_of(trial_dir):
    path = Path(trial_dir) / "remote_quality.csv"
    if not path.exists():
        return []
    with open(path, newline="") as f:
        return [{k: v if k == "role" else (float(v) if v else None) for k, v in r.items()}
                for r in csv.DictReader(f, delimiter=";")]


def _median(xs):
    xs = sorted(x for x in xs if x is not None)
    return round(xs[len(xs) // 2], 1) if xs else None


SUMMARY = ["role", "ok", "reasons", "seconds", "poor_share", "lost_n", "lost_s", "longest_lost_s",
           "input_to_picture_ms", "input_to_picture_p95_ms", "fps", "kbps"]


def flags(trial_dir, thresholds=None, roles=None, t_end=None):
    """One dict (SUMMARY) per remote participant of a trial folder: ok, or the reasons to leave the trial out.
    thresholds: over the experiment's `remote.flag`; roles and t_end: from config.yaml and the last row when not
    given. Seconds without a row (the gateway was gone) count as poor."""
    trial_dir, rows = Path(trial_dir), rows_of(trial_dir)
    if roles is None:
        roles, cfg = {}, trial_dir / "config.yaml"
        if cfg.exists():
            import yaml
            roles = roles_of(yaml.safe_load(cfg.read_text()) or {})
    out = []
    for role in sorted(set(roles) | {r["role"] for r in rows}):
        mine = [r for r in rows if r["role"] == role]
        th = {**(roles.get(role) or settings())["flag"], **(thresholds or {})}
        if not mine:
            out.append({**dict.fromkeys(SUMMARY), "role": role, "ok": False, "reasons": "no remote data"})
            continue
        end = max(t_end or 0.0, mine[-1]["time"])
        span = max(1.0, end - mine[0]["time"] + 1.0)
        missing = max(0.0, round(span) - len(mine))
        share = min(1.0, (sum(poor(r, th) for r in mine) + missing) / max(span, len(mine)))
        longest = run = 0.0
        n, was = 0, False
        for r in mine:
            lost = r["lost_s"] or 0.0
            n += lost > 0 and not was
            run = run + lost if lost > 0 else 0.0
            longest, was = max(longest, run), lost > 0
        why = []
        if share > th["max_poor_share"]:
            why.append(f"{100 * share:.0f} % of the seconds poor")
        if longest > th["max_lost_s"]:
            why.append(f"connection lost for {longest:.1f} s")
        out.append({"role": role, "ok": not why, "reasons": "; ".join(why), "seconds": len(mine),
                    "poor_share": round(share, 3), "lost_n": n, "lost_s": round(sum(r["lost_s"] or 0 for r in mine), 1),
                    "longest_lost_s": round(longest, 1),
                    **{k: _median(r[k] for r in mine) for k in SUMMARY[8:]}})
    return out


def trial_dirs(path):
    """The trial folders at or below a path that had remote participants."""
    import yaml
    path, found = Path(path), set()
    for f in [*path.rglob("remote_quality.csv"), *path.rglob("config.yaml")]:
        if f.name == "remote_quality.csv" or roles_of(yaml.safe_load(f.read_text()) or {}):
            found.add(f.parent)
    return sorted(found)


def report(path, say=print):
    """Prints every trial's flags; the number of participants' trials to leave out (--check)."""
    bad, dirs = 0, trial_dirs(path)
    for d in dirs:
        for r in flags(d):
            bad += not r["ok"]
            say(f"{'ok ' if r['ok'] else 'BAD'} {d.name} {r['role']}: " + (r["reasons"] + "; " if r["reasons"] else "")
                + f"input to picture {r['input_to_picture_ms']} ms (median), {r['fps']} pictures/s, "
                  f"{r['kbps']} kbit/s, lost {r['lost_n'] or 0} times ({r['lost_s'] or 0} s)")
    if not dirs:
        say(f"no trial with remote participants in {path}")
    return bad
