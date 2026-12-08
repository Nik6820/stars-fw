
import re


def parse_track_line(line):
    pattern = (
        r'^\[track\]\s+Спутник az\s+(-?\d+(?:\.\d+)?)°\s+el\s+(-?\d+(?:\.\d+)?)°'
        r'.*?\|\s+антенна az\s+(-?\d+(?:\.\d+)?)°\s+\(накоплено\s+(-?\d+(?:\.\d+)?)°\)'
        r'\s+el\s+(-?\d+(?:\.\d+)?)°\s+\|\s+ошибка\s+(-?\d+(?:\.\d+)?)°'
    )

    match = re.search(pattern, line)

    if match is None:
        return None

    sat_az, sat_el, ant_az, ant_total, ant_el, error = map(
        float, match.groups()
    )

    return {
        "satellite_az": sat_az,
        "satellite_el": sat_el,
        "antenna_az": ant_az,
        "antenna_total": ant_total,
        "antenna_el": ant_el,
        "error": error,
        "mode": "track"
    }


if __name__ == "__main__":
    sample = (
        "[track] Спутник az 120.0° el 45.0° (600 км) | "
        "антенна az 118.5° (накоплено 118.5°) "
        "el 44.2° | ошибка 1.33°"
    )

    print(parse_track_line(sample))

# Additional console formats in stars-fw c630ee7.
NUMBER = r"[+-]?\d+(?:\.\d+)?"


def parse_position_line(line):
    match = re.match(
        rf"^(?:Антенна в точке|Калибровка завершена): az\s+({NUMBER})°,\s+el\s+({NUMBER})°\.?$",
        line,
    )
    if match:
        return dict(zip(("azimuth", "elevation"), map(float, match.groups())))
    return None


def parse_rx_status(line):
    match = re.match(r'^\[rx\] принято сообщений: (\d+), принято (\d+) МБ IQ(?:, пропущено блоков (\d+))?', line)
    if match:
        count, mb, dropped = match.groups()
        return {"count": int(count), "megabytes": int(mb), "dropped": int(dropped or 0)}
    return None


def parse_message_header(line):
    match = re.match(
        rf'^\[(\d{{2}}:\d{{2}}:\d{{2}})\] ПРИНЯТО id=(\d+), пакетов: (\d+), SNR ({NUMBER}) дБ, сдвиг частоты ({NUMBER}) кГц$',
        line,
    )
    if match:
        stamp, mid, chunks, snr, shift = match.groups()
        return {"time": stamp, "id": int(mid), "chunks": int(chunks),
                "snr": float(snr), "shift_khz": float(shift), "text": ""}
    return None
