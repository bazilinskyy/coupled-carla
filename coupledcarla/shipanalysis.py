"""A trial's ship encounters and voyages (analysis.py calls this for a trial with a participant's ship), read from its
frames.csv, events.csv, ship_bridge.csv and config.yaml. In <trial>/analysis/:

  ship_encounters.csv  one row per participant's ship and other ship whose hulls came within RADIUS_M (ENCOUNTER)
  ship_voyages.csv     one row per participant's ship: the way, the orders, groundings and contacts (VOYAGE)
  ship_timeline.png    gap, CPA, speed, course and orders over time (when matplotlib is installed)

The encounters also say whether she kept to the collision regulations (judge()). For a ship with automation that is judged
from the moment the person took the helm, and not at all while nobody did.

and for an experiment folder study_ship_encounters.csv and study_ship_voyages.csv, with each trial's participant,
position and condition.

Geometry: a hull is its waterline's outline (shippilot.outline), so a gap is hull to hull. CPA and TCPA are between the
two ships' middles, both sailing on as they do at that moment. The post-encroachment time (PET) is the least time
between one hull lying on a piece of water and the other hull lying on it, sampled once a second.

Our own choices: RADIUS_M; an encounter's kind is taken when the CPA first falls below RISK_CPA_M with less than
RISK_TCPA_S to go (else at the least gap: `kind_at` says which); an action is a rudder order of ACTION_RUDDER_DEG or
more, a heading order changed by ACTION_HEADING_DEG or more, or a telegraph order, from RISK_TCPA_S before the CPA.
"""
import csv
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from . import colregs, smallcraft

RADIUS_M = 1000.0
RISK_CPA_M, RISK_TCPA_S = 500.0, 600.0
ACTION_RUDDER_DEG, ACTION_HEADING_DEG = 5.0, 5.0
ALTER_DEG, SLOWED = 10.0, 0.2            # judge(): an alteration that the other can see (rule 8), a share of speed lost
OVERTAKING_DEG = 5.0                     # ... and when she overtakes, where a smaller one in good time keeps her clear
LATE_S = {True: 20.0, False: 60.0}       # ... and what is late for a small craft and for a ship

ENCOUNTER = ["trial", "role", "ship", "hull", "t_first", "t_last",
             "kind", "gives_way", "kind_at", "t_kind",       # head_on | crossing | overtaking | overtaken | stopped (as
                                                             # the ship sees it, colregs.encounter) | no risk
             "cpa_then_m", "tcpa_then_s",                    # the CPA and the time to it at that moment
             "min_gap_m", "t_min_gap", "min_range_m",        # hull to hull; middle to middle
             "min_cpa_m", "t_min_cpa",                       # the least CPA predicted while they closed
             "pet_s", "first",                               # and who was on the shared water first
             "action", "t_action", "tcpa_action_s",          # her first order from the risk on, how long before the CPA
             "course_change_deg", "speed_change_kn",         # largest from the risk to the least gap (+ starboard)
             "bow_cross_m",                                  # how far ahead of the other ship she crossed, if she did
             "contact",
             "rule", "conduct", "t_judged",                  # what the collision regulations asked of her (rule 13-18; 17: to
                                                             # stand on), what she did (judge()), and from when it counts
             "turn_deg", "tcpa_turn_s"]                      # her largest alteration of course up to the CPA (+ starboard), and how
                                                             # long before the CPA it could first be seen
VOYAGE = ["trial", "role", "hull", "duration_s", "sailed_m", "mean_sog_kn", "max_sog_kn", "min_shore_m",
          "rudder_orders", "max_rudder_order_deg", "telegraph_orders", "autopilot_share", "automated_share",
          "groundings", "contacts"]


def _hulls(cfg):
    """role -> hull, from the trial's config.yaml (estimated hulls too)."""
    from .ships import fleet_of, hull_of
    ships = cfg.get("ships") or {}
    try:
        fleet = fleet_of(ships)
    except (OSError, ValueError):               # a replay file that is not here
        fleet = list(ships.get("fleet") or [])
    out = {}
    for s in fleet + [{"hull": p.get("hull", "feeder"), "id": p.get("role")} for p in cfg.get("participants") or []
                      if p.get("kind") == "ship"]:
        try:
            hull = hull_of(s)
            out[str(s.get("id") or hull.name.lower())] = hull
        except (TypeError, ValueError):
            continue
    return out


def _bridge(trial_dir):
    """ship_bridge.csv: role -> {column: array}."""
    path = Path(trial_dir) / "ship_bridge.csv"
    if not path.exists():
        return {}
    keep = ("sog_kn", "autopilot", "heading_order_deg", "rudder_order_deg", "rudder_deg", "telegraph_step", "speed_kn",
            "revolutions_rpm", "shore_m", "heading_deg")
    rows = {}
    with open(path, newline="") as f:
        for r in csv.DictReader(f, delimiter=";"):
            rows.setdefault(r["role"], []).append([float(r["timestamp"])] + [float(r[k]) if r[k] else math.nan
                                                                             for k in keep])
    return {role: dict(zip(("t",) + keep, np.array(v).T)) for role, v in rows.items()}


def _xy(tr):
    """A frames.csv track in the model's frame: north, east, heading (rad), velocity north, east."""
    return -tr.y, tr.x, tr.yaw + math.pi / 2.0, -tr.vy, tr.vx


def _at_1hz(tr):
    return np.unique(np.searchsorted(tr.t, np.arange(tr.t[0], tr.t[-1] + 1e-6, 1.0)).clip(0, len(tr.t) - 1))


def _rings(tr, ring, idx):
    from .shippilot import placed
    return [placed(ring, tr.x[i], tr.y[i], math.degrees(tr.yaw[i])) for i in idx]


def pet(a, ring_a, b, ring_b):
    """(PET in s, positive: ship a was there first; who was) or (None, "") when their ways do not overlap."""
    from .shippilot import gap
    ia, ib = _at_1hz(a), _at_1hz(b)
    ra, rb = _rings(a, ring_a, ia), _rings(b, ring_b, ib)
    reach = np.abs(ring_a).max() + np.abs(ring_b).max() + ring_a[:, 1].max() + ring_b[:, 1].max()
    near = np.hypot(a.x[ia][:, None] - b.x[ib][None, :], a.y[ia][:, None] - b.y[ib][None, :]) < reach
    dt = b.t[ib][None, :] - a.t[ia][:, None]
    pairs = np.argwhere(near)
    for i, j in pairs[np.argsort(np.abs(dt[near]), kind="stable")]:       # from the shortest time on
        if gap(ra[i], rb[j]) <= 0.0:
            v = float(dt[i, j])
            return round(v, 1), a.name if v > 0 else b.name if v < 0 else "both"
    return None, ""


def _action(br, t0, t1):
    """(what, when) of her first order between t0 and t1."""
    if br is None:
        return "", None
    t = br["t"]
    k = np.flatnonzero((t >= t0) & (t <= t1))
    if not len(k):
        return "", None
    i0, found = k[0], []
    by_hand = br["autopilot"][k] < 0.5
    rud = by_hand & (np.abs(br["rudder_order_deg"][k]) >= ACTION_RUDDER_DEG) & \
        (np.abs(br["rudder_order_deg"][k] - br["rudder_order_deg"][i0]) > 0.5)
    head = br["heading_order_deg"]
    turned = np.abs((head[k] - (head[i0] if math.isfinite(head[i0]) else br["heading_deg"][i0]) + 180.0) % 360.0 - 180.0)
    tele = br["telegraph_step"][k] != br["telegraph_step"][i0]
    for name, on in (("rudder", rud), ("heading", np.nan_to_num(turned) >= ACTION_HEADING_DEG), ("engine", tele)):
        if on.any():
            found.append((float(t[k[int(np.argmax(on))]]), name))
    return (min(found)[1], min(found)[0]) if found else ("", None)


def _asked(own, ship, events, until):
    """(when a person took the helm before `until`: None if she was never automated; the take-over request's words about
    this ship: {kind, gives_way} or None). -1: automated all the time."""
    taken, about, auto = None, None, False
    for t, _, ev, _, d in events:
        if t > until or d.split(" ")[0] != own:
            continue
        if ev == "takeover_request":
            auto = True
            said = dict(x.split("=", 1) for x in d.split(" ")[1:] if "=" in x)
            if said.get("ship") == ship:
                about = {"kind": said["kind"], "gives_way": said["gives_way"] == "1"}
        elif ev == "takeover":
            auto, taken = True, t
        elif ev == "automation_engaged":
            auto, taken = True, None
    return (taken if taken is not None else -1.0) if auto else None, about


def judge(kind, gives, turn, slowed, tcpa, late_s, wait_s, crossed_ahead, contact, side):
    """(what she did, her largest alteration in deg, the time to the CPA when it began) against the collision regulations. turn, slowed, tcpa:
    per moment from when she is judged to the CPA: heading against the first (deg, + starboard), share of the speed lost,
    time to the CPA; side: the other's bearing (deg, + starboard).

    Gives way: kept | no action | late (less than late_s before the CPA) | turned to port (head-on, rule 14) | crossed
    ahead (rule 15). Stands on: kept (also when she acts at last, rule 17(a)(ii), (b)) | did not stand on (altered or
    slowed with more than wait_s to go) | turned to port (for a ship on her port side, rule 17(c)). Either: contact.
    A simple reading with thresholds of our own, no legal judgement."""
    a, s = np.flatnonzero(np.abs(turn) >= (OVERTAKING_DEG if kind == "overtaking" else ALTER_DEG)), np.flatnonzero(slowed >= SLOWED)
    deg = round(float(turn[a[0]]), 1) if len(a) else None                    # the first way she turned counts
    most = round(float(turn[np.argmax(np.abs(turn))]), 1) if len(a) else None
    left = round(float(tcpa[a[0]]), 1) if len(a) else None
    first = min([x[0] for x in (a, s) if len(x)], default=None)
    if contact:
        return "contact", most, left
    if gives:
        if first is None:
            what = "no action"
        elif kind == "head_on" and deg is not None and deg < 0:
            what = "turned to port"
        elif kind == "crossing" and crossed_ahead:
            what = "crossed ahead"
        else:
            what = "late" if tcpa[first] < late_s else "kept"
    elif first is not None and tcpa[first] > wait_s:
        what = "did not stand on"
    elif kind == "crossing" and deg is not None and deg < 0 and side < 0:
        what = "turned to port"
    else:
        what = "kept"
    return what, most, left


def encounter(own, ship, hulls, br, events):
    """The ENCOUNTER fields of one pair, or None when they stayed further apart than RADIUS_M."""
    from .shippilot import gap, outline
    ha, hb = hulls.get(own.name), hulls.get(ship.name)
    _, ia, ib = np.intersect1d(own.frame, ship.frame, return_indices=True)
    if len(ia) < 2 or ha is None or hb is None:
        return None
    n, e, psi, vn, ve = (v[ia] for v in _xy(own))
    m, f, chi, wn, we = (v[ib] for v in _xy(ship))
    t = own.t[ia]
    rng = np.hypot(m - n, f - e)
    near = rng < RADIUS_M + (ha.lpp + hb.lpp) / 2.0
    if not near.any():
        return None
    ra, rb = outline(ha), outline(hb)
    step = max(1, int(round(0.5 / max(float(np.median(np.diff(t))), 1e-6))))
    gaps = np.full(len(t), np.nan)

    def fill(idx):
        idx = [i for i in idx if near[i] and math.isnan(gaps[i])]
        for i, a, b in zip(idx, _rings(own, ra, ia[idx]), _rings(ship, rb, ib[idx])):
            gaps[i] = gap(a, b)
    fill(np.arange(0, len(t), step))
    if not np.isfinite(gaps).any():
        return None
    k = int(np.nanargmin(gaps))
    fill(np.arange(max(0, k - step), min(len(t), k + step + 1)))         # every frame about the least one
    k = int(np.nanargmin(gaps))
    if gaps[k] > RADIUS_M:
        return None
    du, dv, dn, de = wn - vn, we - ve, m - n, f - e
    s2 = du * du + dv * dv
    with np.errstate(divide="ignore", invalid="ignore"):
        tcpa = np.where(s2 > 1e-9, np.maximum(0.0, -(dn * du + de * dv) / s2), 0.0)
    cpa = np.hypot(dn + du * tcpa, de + dv * tcpa)
    craft = smallcraft.is_craft(ha)          # a small craft's risk begins nearer: 2.5 and 1.5 times her colregs defaults
    near_m, soon_s = (2.5 * ha.colregs["cpa_m"], 1.5 * ha.colregs["tcpa_s"]) if craft else (RISK_CPA_M, RISK_TCPA_S)
    risk = (cpa < near_m) & (tcpa > 0.0) & (tcpa < soon_s)
    i = int(np.argmax(risk)) if risk.any() else k
    kind, gives = colregs.encounter((n[i], e[i]), psi[i], (vn[i], ve[i]), (m[i], f[i]), chi[i], (wn[i], we[i]))
    # small craft: rule 18 (`narrow_channel` is not looked at)
    kind, gives = smallcraft.conduct((kind, gives), SimpleNamespace(hull=ha), SimpleNamespace(hull=hb), {})
    if not risk.any():                       # they never came close enough for a rule to apply
        kind, gives = "no risk", False
    out = {"role": own.name, "ship": ship.name, "hull": hb.name, "t_first": round(float(t[0]), 2),
           "t_last": round(float(t[-1]), 2), "kind": kind, "gives_way": int(gives),
           "kind_at": "risk" if risk.any() else "least gap", "t_kind": round(float(t[i]), 2),
           "cpa_then_m": round(float(cpa[i]), 1), "tcpa_then_s": round(float(tcpa[i]), 1),
           "min_gap_m": round(float(gaps[k]), 1), "t_min_gap": round(float(t[k]), 2),
           "min_range_m": round(float(rng.min()), 1)}
    closing = tcpa > 0.0
    if closing.any():
        j = int(np.argmin(np.where(closing, cpa, np.inf)))
        out.update(min_cpa_m=round(float(cpa[j]), 1), t_min_cpa=round(float(t[j]), 2))
    out["pet_s"], out["first"] = pet(own, ra, ship, rb)
    if risk.any() and k > i:
        what, when = _action(br, t[i], t[k])
        out["action"] = what
        if when is not None:
            j = int(np.searchsorted(t, when).clip(0, len(t) - 1))
            out.update(t_action=round(when, 2), tcpa_action_s=round(float(tcpa[j]), 1))
        turn = np.degrees(np.unwrap(psi[i:k + 1]) - psi[i])
        out["course_change_deg"] = round(float(turn[int(np.argmax(np.abs(turn)))]), 1)
        if br is not None:
            sp = np.interp(t[i:k + 1], br["t"], br["speed_kn"])
            out["speed_change_kn"] = round(float((sp - sp[0])[int(np.argmax(np.abs(sp - sp[0])))]), 2)
    # her middle passing across the other's course line, ahead of the other
    fwd = -dn * np.cos(chi) - de * np.sin(chi)
    side = dn * np.sin(chi) - de * np.cos(chi)
    cross = np.flatnonzero((np.sign(side[1:]) != np.sign(side[:-1])) & (fwd[1:] > hb.lpp / 2.0))
    if len(cross):
        out["bow_cross_m"] = round(float(fwd[cross[0] + 1]) - hb.lpp / 2.0, 1)
    out["contact"] = int(any(ev == "ship_contact" and d.startswith(f"{own.name} with {ship.name} ")
                             for _, _, ev, _, d in events) or gaps[k] <= 0.0)
    end = max(int(np.argmin(rng)), 1)            # judged until they were nearest
    taken, about = _asked(own.name, ship.name, events, float(t[end]))
    if about:                                # what the request said, whether the person was shown it or not
        kind, gives = out["kind"], out["gives_way"] = about["kind"], int(about["gives_way"])
    if (risk.any() or about) and taken != -1.0:
        b = min(end - 1, max(i, int(np.searchsorted(t, taken))) if taken is not None else i)
        v = np.hypot(vn, ve)[b:end]
        after = cross[cross >= b] if len(cross) else cross
        out["conduct"], out["turn_deg"], out["tcpa_turn_s"] = judge(
            kind, gives, np.degrees(np.unwrap(psi[b:end]) - psi[b]), 1.0 - v / max(float(v[0]), 0.1), tcpa[b:end],
            LATE_S[craft], colregs.settings(True, ha)["stand_on_s"], len(after) > 0, out["contact"],
            colregs.relative_bearing((n[b], e[b]), psi[b], (m[b], f[b])))
        out["rule"], out["t_judged"] = colregs.rule(kind, gives), round(float(t[b]), 2)
    out["_series"] = (t, gaps, np.where(closing, cpa, np.nan), tcpa)
    return out


def _changes(x, least):
    """How often a standing order changed by `least` or more from the last one counted."""
    n, last = 0, None
    for v in x[np.isfinite(x)]:
        if last is None:
            last = v
        elif abs(v - last) >= least:
            n, last = n + 1, v
    return n


def voyage(own, hull, br, events):
    d = np.hypot(np.diff(own.x), np.diff(own.y))
    kn = own.speed * 3600.0 / 1852.0
    out = {"role": own.name, "hull": hull.name if hull else "", "duration_s": round(float(own.t[-1] - own.t[0]), 2),
           "sailed_m": round(float(d.sum()), 1), "mean_sog_kn": round(float(kn.mean()), 2),
           "max_sog_kn": round(float(kn.max()), 2),
           "groundings": sum(ev == "ship_aground" and d.startswith(own.name + " ") for _, _, ev, _, d in events),
           "contacts": sum(ev == "ship_contact" and d.startswith(own.name + " ") for _, _, ev, _, d in events)}
    if br is not None:
        hand = br["autopilot"] < 0.5
        rud = np.where(hand, br["rudder_order_deg"], np.nan)
        out.update(rudder_orders=_changes(rud, 1.0), telegraph_orders=_changes(br["telegraph_step"], 1.0),
                   autopilot_share=round(float(1.0 - hand.mean()), 3),
                   max_rudder_order_deg=round(float(np.nanmax(np.abs(rud))), 1) if hand.any() else None)
        if np.isfinite(br["shore_m"]).any():
            out["min_shore_m"] = round(float(np.nanmin(br["shore_m"])), 1)
        auto, since = 0.0, None
        states = [(t, ev) for t, _, ev, _, d in events if ev in ("takeover", "automation_engaged")
                  and d.split(" ")[0] == own.name]
        if "automated" in br:
            since = br["t"][0]
            for t, ev in states:
                if ev == "takeover" and since is not None:
                    auto, since = auto + t - since, None
                elif ev == "automation_engaged":
                    since = t
            auto += br["t"][-1] - since if since is not None else 0.0
            out["automated_share"] = round(float(auto / max(br["t"][-1] - br["t"][0], 1e-9)), 3)
    return out


def plot(role, enc, br, events, path, title):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    fig, (a, b, c) = plt.subplots(3, 1, figsize=(11, 8.4), sharex=True)
    colours = ["#3b6fb6", "#c0392b", "#2e8b57", "#8e44ad", "#d68910", "#555555"]
    for e, col in zip(sorted(enc, key=lambda e: e["min_gap_m"]), colours):
        t, gaps, cpa, _ = e["_series"]
        ok = np.isfinite(gaps)
        a.plot(t[ok], gaps[ok], color=col, lw=1.6, label=f"{e['ship']} ({e['kind'].replace('_', ' ')}): least gap "
                                                        f"{e['min_gap_m']:.0f} m")
        a.plot(t, cpa, color=col, lw=0.9, ls=":")
    a.set_ylabel("m (solid: hull to hull,\ndotted: CPA while closing)")
    a.set_ylim(0, RADIUS_M)
    if enc:
        a.legend(fontsize=8, loc="upper right")
    t = br["t"]
    b.plot(t, br["speed_kn"], color="#3b6fb6", lw=1.6, label="speed (kn)")
    b.step(t, br["telegraph_step"], color="#d68910", lw=1.2, where="post", label="telegraph (-4 .. 4)")
    b.axhline(0, color="#bbb", lw=0.6)
    b.set_ylabel("kn / telegraph step")
    b2 = b.twinx()
    b2.plot(t, np.degrees(np.unwrap(np.radians(br["heading_deg"]))), color="#555", lw=1.0, ls="--", label="heading (deg)")
    b2.set_ylabel("heading deg")
    h1, l1 = b.get_legend_handles_labels()
    h2, l2 = b2.get_legend_handles_labels()
    b.legend(h1 + h2, l1 + l2, fontsize=8, loc="upper right", ncol=3)
    c.plot(t, br["rudder_order_deg"], color="#d68910", lw=1.0, label="rudder order")
    c.plot(t, br["rudder_deg"], color="#3b6fb6", lw=1.6, label="rudder")
    c.set_ylabel("deg, + starboard")
    c.set_xlabel("trial time (s)")
    c.legend(fontsize=8, loc="upper right", ncol=2)
    marks = {"takeover_request": ("take over!", "#c0392b"), "takeover": ("taken over", "#2e8b57"),
             "automation_engaged": ("automated", "#3b6fb6"), "takeover_no_reaction": ("no reaction", "#c0392b"),
             "ship_aground": ("aground", "#c0392b"), "ship_contact": ("contact", "#c0392b")}
    for et, _, ev, _, d in events:
        if ev in marks and d.split(" ")[0] == role:
            for ax in (a, b, c):
                ax.axvline(et, color=marks[ev][1], lw=0.9, ls="--")
            c.text(et, c.get_ylim()[1], " " + marks[ev][0], fontsize=7, color=marks[ev][1], va="top", rotation=90)
    fig.suptitle(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
    return True


def analyse(trial_dir, tracks, events, cfg, out, trial="", plots=True):
    """Writes the tables and the figure; returns (encounter rows, voyage rows). Nothing without a participant's ship."""
    from .analysis import _write
    owns = [tr for tr in tracks.values() if tr.kind == "ship" and len(tr.t) > 1]
    if not owns:
        return [], []
    hulls, bridge = _hulls(cfg), _bridge(trial_dir)
    ships = [tr for tr in tracks.values() if tr.type_id.startswith("ship.") and len(tr.t) > 1]
    automated = {p.get("role") for p in cfg.get("participants") or [] if p.get("automation")}
    encs, voys = [], []
    for own in owns:
        br = bridge.get(own.name)
        if br is not None and own.name in automated:
            br["automated"] = True
        mine = [e for s in ships if s is not own and (e := encounter(own, s, hulls, br, events))]
        voys.append({"trial": trial, **voyage(own, hulls.get(own.name), br, events)})
        for e in mine:
            e["trial"] = trial
        encs += sorted(mine, key=lambda e: e["min_gap_m"])
        if plots and br is not None:
            name = "ship_timeline.png" if len(owns) == 1 else f"ship_timeline_{own.name}.png"
            plot(own.name, mine, br, events, out / name, f"{Path(trial_dir).name}: {own.name}")
    _write(out / "ship_encounters.csv", ENCOUNTER, encs)
    _write(out / "ship_voyages.csv", VOYAGE, voys)
    return [{k: v for k, v in e.items() if k != "_series"} for e in encs], voys


def lines(encs, voys):
    """What the log prints."""
    out = []
    for v in voys:
        shore = f", least distance to the shore {v['min_shore_m']} m" if v.get("min_shore_m") is not None else ""
        out.append(f"{v['role']}: sailed {v['sailed_m']} m at {v['mean_sog_kn']} kn on average{shore}, "
                   f"{v['groundings']} groundings, {v['contacts']} contacts")
    for e in encs:
        duty = " (gives way)" if e["gives_way"] else " (stands on)" if e["kind"] != "no risk" else ""
        bits = [e["kind"].replace("_", " ") + duty,
                f"least gap {e['min_gap_m']} m at {e['t_min_gap']} s"]
        if e.get("pet_s") is not None:
            bits.append(f"PET {e['pet_s']} s ({e['first']} first)")
        if e.get("t_action") is not None:
            bits.append(f"first action {e['action']} at {e['t_action']} s, {e['tcpa_action_s']} s before the CPA")
        if e.get("conduct"):
            bits.append((f"rule {e['rule']}: " if e.get("rule") else "") + e["conduct"])
        if e.get("contact"):
            bits.append("CONTACT")
        out.append(f"{e['role']} / {e['ship']}: " + ", ".join(bits))
    return out


def collect(dirs, path):
    """Every trial's rows in one table each for an experiment folder."""
    import yaml

    from .analysis import _write
    keys = ["trial_dir", "participant", "position", "condition"]
    got = {"ship_encounters.csv": ([], ENCOUNTER), "ship_voyages.csv": ([], VOYAGE)}
    for d in dirs:
        cfg = d / "config.yaml"
        st = ((yaml.safe_load(cfg.read_text()) or {}).get("study") or {}) if cfg.exists() else {}
        info = {"trial_dir": d.name, **{k: st.get(k, "") for k in keys[1:]}}
        for name, (rows, _) in got.items():
            p = d / "analysis" / name
            if p.exists():
                with open(p, newline="") as f:
                    rows += [{**info, **r} for r in csv.DictReader(f, delimiter=";")]
    for name, (rows, fields) in got.items():
        if rows:
            _write(path / f"study_{name}", keys + fields, rows)
    return [len(rows) for rows, _ in got.values()]
