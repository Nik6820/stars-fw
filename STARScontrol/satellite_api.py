import json
from urllib.error import URLError
from urllib.request import urlopen

def get_satellite(norad):
    url = "https://celestrak.org/NORAD/elements/gp.php?CATNR=" + norad + "&FORMAT=JSON"

    with urlopen(url, timeout=15) as response:
        satellites = json.load(response)

    if len(satellites) > 0:
        return satellites[0]

    return None
def update_catalog(catalog):
    updated = 0

    for norad in catalog:
        try:
            satellite = get_satellite(norad)

            if satellite is not None:
                catalog[norad] = satellite
                updated += 1

        except (URLError, TimeoutError, json.JSONDecodeError):
            print("Не удалось обновить:", norad)

    return updated