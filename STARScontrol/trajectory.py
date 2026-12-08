
import base64
from io import BytesIO
from datetime import datetime, timedelta

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from skyfield.api import EarthSatellite, load, wgs84


def make_trajectory(data, rise_iso, set_iso):
    rise = datetime.fromisoformat(rise_iso)
    setting = datetime.fromisoformat(set_iso)

    duration = (setting - rise).total_seconds()
    seconds = np.linspace(0, duration, 120)

    moments = []
    for second in seconds:
        moments.append(rise + timedelta(seconds=float(second)))

    ts = load.timescale()
    satellite = EarthSatellite.from_omm(ts, data)
    station = wgs84.latlon(55.93, 37.52)

    times = ts.from_datetimes(moments)
    position = (satellite - station).at(times)
    altitude, azimuth, distance = position.altaz()
    azimuth_smooth = np.degrees(np.unwrap(np.radians(azimuth.degrees)))

    
    fig, axes = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)

    fig.patch.set_facecolor("#20242b")

    for ax in axes:
        ax.set_facecolor("#20242b")
        ax.tick_params(colors="#c5cbd3")
        ax.grid(color="#535b66", alpha=0.4)

        for spine in ax.spines.values():
            spine.set_color("#535b66")

    axes[0].plot(moments, altitude.degrees, color="#e6ad64", linewidth=2)
    axes[0].set_ylabel("Угол места, °", color="#c5cbd3")

    azimuth_smooth = np.degrees(np.unwrap(np.radians(azimuth.degrees)))

    axes[1].plot(moments, azimuth_smooth, color="#70b8e8", linewidth=2)
    axes[1].set_ylabel("Азимут, °", color="#c5cbd3")
    axes[1].set_xlabel("Время", color="#c5cbd3")

    fig.autofmt_xdate()
    fig.tight_layout(pad=1.5)

    buffer = BytesIO()
    fig.savefig(
        buffer,
        format="png",
        dpi=120,
        facecolor=fig.get_facecolor(),
        bbox_inches="tight"
    )

    plt.close(fig)

    return base64.b64encode(buffer.getvalue()).decode("ascii")
