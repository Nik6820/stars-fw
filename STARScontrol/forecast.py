
from datetime import datetime, timedelta, timezone
from skyfield.api import EarthSatellite, load, wgs84


def get_time(p):
    return p["time_iso"]


def calculate_passes(catalog, min_angle=15, hours=24):
    ts = load.timescale()
    station = wgs84.latlon(55.93, 37.52)

    now = datetime.now(timezone.utc)
    start = ts.from_datetime(now)
    end = ts.from_datetime(now + timedelta(hours=hours))

    result = []

    for norad, data in catalog.items():
        satellite = EarthSatellite.from_omm(ts, data)

        times, events = satellite.find_events(
            station, start, end, altitude_degrees=min_angle
        )

        
        for i in range(1, len(events) - 1):
            if events[i - 1] == 0 and events[i] == 1 and events[i + 1] == 2:
                rise = times[i - 1].utc_datetime().astimezone()
                peak = times[i].utc_datetime().astimezone()
                setting = times[i + 1].utc_datetime().astimezone()

                duration = (setting - rise).total_seconds() / 60

                position = (satellite - station).at(times[i])
                altitude, azimuth, distance = position.altaz()

                result.append({
                    "norad": norad,
                    "name": data["OBJECT_NAME"],
                    "rise": rise.strftime("%d.%m %H:%M"),
                    "time": peak.strftime("%d.%m %H:%M"),
                    "time_iso": times[i].utc_datetime().isoformat(),
                    "set": setting.strftime("%d.%m %H:%M"),
                    "duration": round(duration, 1),
                    "altitude": round(altitude.degrees, 2),
                    "rise_iso": rise.isoformat(),
                    "set_iso": setting.isoformat()
                })

    result.sort(key=get_time)
    return result
