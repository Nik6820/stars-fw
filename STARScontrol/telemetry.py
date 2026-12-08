from telemetry_parser import parse_track_line
from controller_simulator import generate_track_line
import math
import time


def get_antenna_state(demo=False):
    if demo:
        t = time.monotonic()

        return {
            "connected": False,
            "simulation": True,
            "azimuth": round((t * 3) % 360, 1),
            "elevation": round(45 + 25 * math.sin(t / 8), 1),
            "mode": "Демонстрация",
            "satellite": "Тестовая траектория"
        }

    return {
        "connected": False,
        "simulation": False,
        "azimuth": None,
        "elevation": None,
        "mode": "Нет данных",
        "satellite": "Не выбран"
    }

def get_controller_test_state():
    sample = (
        "[track] Спутник az 120.0° el 45.0° (600 км) | "
        "антенна az 118.5° (накоплено 118.5°) "
        "el 44.2° | ошибка 1.33°"
    )

    data = parse_track_line(sample)

    return {
        "connected": False,
        "simulation": True,
        "source": "controller-test",
        "azimuth": data["antenna_az"],
        "elevation": data["antenna_el"],
        "target_azimuth": data["satellite_az"],
        "target_elevation": data["satellite_el"],
        "pointing_error": data["error"],
        "mode": "Тестовое сопровождение",
        "satellite": "Тестовый спутник"
    }

def get_controller_simulated_state():
    line = generate_track_line()
    data = parse_track_line(line)

    if data is None:
        raise ValueError("Не удалось разобрать строку симулятора")

    return {
        "connected": False,
        "simulation": True,
        "source": "controller-sim",
        "azimuth": data["antenna_az"],
        "elevation": data["antenna_el"],
        "target_azimuth": data["satellite_az"],
        "target_elevation": data["satellite_el"],
        "pointing_error": data["error"],
        "mode": "Симуляция сопровождения",
        "satellite": "Тестовый спутник"
    }
