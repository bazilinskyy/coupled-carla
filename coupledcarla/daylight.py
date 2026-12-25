"""The daylight a new map gets (mapmaker.py, twinmaker.py): a date and a local clock time at the place, written as
simulation.time, so run.set_weather puts the sun where it stands there. Experiments without it run as before."""
from datetime import date, datetime, timedelta, timezone

from . import realworld

# The chosen moment: the afternoon time at which the sun is down to this share of the day's highest altitude. Well
# up in every season, yet low enough (about 14:00-18:00 solar time) for facades to be lit from the side and shadows
# to show the shape of the street, unlike noon.
SUN_SHARE = 2.0 / 3.0
# A day whose sun stays at or below this (deg) shows a map in twilight or darkness (polar night, high latitudes in
# winter): the last equinox is used instead. The chosen time's sun is kept at least this high too.
MIN_SUN = 10.0
EQUINOXES = ((3, 20), (9, 23))     # within a day of the astronomical equinox; a degree of declination at most
STEP_MIN = 5                       # the time written is a round five minutes (under 1.3 degrees of sun)


def last_equinox(day):
    """The latest March or September equinox on or before `day` (in the past: Open-Meteo has its weather)."""
    return max(d for y in (day.year - 1, day.year) for m, dd in EQUINOXES if (d := date(y, m, dd)) <= day)


def _afternoon(lat, lon, day):
    """(UTC instant, sun altitude) of `day` at the place by SUN_SHARE, and the day's highest altitude."""
    def alt(utc):
        return realworld.sun_position(lat, lon, utc.replace(tzinfo=timezone.utc))[0]

    # solar noon is within 20 minutes of 12:00 solar time (the equation of time is under 17 minutes)
    mean_noon = datetime(day.year, day.month, day.day, 12) - timedelta(minutes=4 * lon)
    noon = max((mean_noon + timedelta(minutes=m) for m in range(-30, 31)), key=alt)
    peak = alt(noon)
    target = max(SUN_SHARE * peak, MIN_SUN)
    t = noon
    while alt(t) > target and t - noon < timedelta(hours=12):     # 12 h: next to the poles it never gets that low
        t += timedelta(minutes=1)
    return t, peak


def _offset(lat, lon, utc, fetch):
    """(UTC offset in s at `utc`, zone name) of the place: realworld.ZONES, else Open-Meteo's zone (fetch(url,
    params) -> JSON), else solar time from the longitude (zone None), as run.set_weather does offline."""
    zone = realworld.zone_of(lat, lon)
    if zone is None and fetch is not None:
        try:
            zone = fetch(realworld.METEO, {"latitude": round(lat, 3), "longitude": round(lon, 3), "timezone": "auto",
                                           "current": "temperature_2m"}).get("timezone")
        except Exception:  # noqa: BLE001 - offline: the map is still made, in solar time
            zone = None
    off = realworld._zone_offset(zone, utc + timedelta(seconds=lon * 240), None)
    return (off, zone) if off is not None else (lon * 240.0, None)


def setting(lat, lon, day, fetch=None):
    """The daylight of a place for a map made on `day`: {"date", "time" (simulation.time: local clock), "altitude",
    "azimuth" (compass, deg), "zone" (None: solar time), "equinox" (True: `day` itself was too dark)}."""
    t, peak = _afternoon(lat, lon, day)
    equinox = peak <= MIN_SUN
    if equinox:
        day = last_equinox(day)
        t, peak = _afternoon(lat, lon, day)
    off, zone = _offset(lat, lon, t, fetch)
    local = t + timedelta(seconds=off)
    local += timedelta(seconds=30)
    local = local.replace(second=0, microsecond=0)
    local -= timedelta(minutes=local.minute % STEP_MIN)     # earlier, so the sun is never lower than chosen
    alt, az = realworld.sun_at(lat, lon, local, off)
    return {"date": local.date().isoformat(), "time": local.strftime("%Y-%m-%d %H:%M"), "altitude": round(alt, 1),
            "azimuth": round(az), "zone": zone, "equinox": equinox}


def header(light):
    """The experiment file's comment lines about the daylight."""
    why = (f"the sun stays under {MIN_SUN:g} deg on the day it was made: the last equinox instead; "
           if light["equinox"] else "")
    clock = f"{light['zone']} time" if light["zone"] else "solar time, the time zone was not found: check it"
    return [
        f"#   daylight: {light['time']} ({clock}), sun {light['altitude']:g} deg up at azimuth {light['azimuth']:g} "
        f"({why}afternoon, sun at two thirds",
        f"#     of its day's height, at least {MIN_SUN:g} deg). Traffic, timetables and leaves follow this time.",
        '#   For live weather and the time of now: under simulation set  weather: real  and  time: "now".',
    ]
