
import math
import time

start_time = time.monotonic()


def generate_track_line():
    t = time.monotonic() - start_time

    satellite_az = 120 + 0.03 * t
    satellite_el = 45 + 3 * math.sin(t / 20)

    lag = math.exp(-t / 15)

    antenna_az = satellite_az - 15 * lag
    antenna_el = satellite_el - 8 * lag

    error = math.hypot(
        (satellite_az - antenna_az) * math.cos(math.radians(satellite_el)),
        satellite_el - antenna_el
    )

    return (
        f"[track] Спутник az {satellite_az:.2f}° el {satellite_el:.2f}° (600 км) | "
        f"антенна az {antenna_az:.2f}° (накоплено {antenna_az:.2f}°) "
        f"el {antenna_el:.2f}° | ошибка {error:.2f}°"
    )
