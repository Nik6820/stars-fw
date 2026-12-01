#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Компас HMC5883L (на плате GY-85) для Raspberry Pi 4 Model B.

Датчик лежит плашмя (ось Z смотрит вверх), поэтому азимут считается
только по осям X и Y: heading = atan2(Y, X).

Подключение (I2C-1):
    GY-85 VCC -> Pi pin 1  (3.3V)
    GY-85 GND -> Pi pin 6  (GND)
    GY-85 SDA -> Pi pin 3  (GPIO2 / SDA1)
    GY-85 SCL -> Pi pin 5  (GPIO3 / SCL1)

Подготовка:
    sudo raspi-config           # Interface Options -> I2C -> Enable
    sudo apt install -y i2c-tools python3-pip
    pip3 install smbus2 --break-system-packages
    i2cdetect -y 1              # должны появиться 0x1E (HMC5883L), 0x53, 0x68

Запуск:
    python3 compass.py --calibrate      # один раз: медленно вращайте датчик на 360°
    python3 compass.py                  # обычная работа
    python3 compass.py --csv > log.csv  # вывод в CSV: время, X, Y, Z (мкТл), азимут
    python3 compass.py --declination 11 # поправка на магнитное склонение (°, + к востоку)
    python3 compass.py --invert         # если азимут растёт в обратную сторону
"""

import argparse
import json
import math
import struct
import sys
import time
from pathlib import Path

from smbus2 import SMBus

I2C_BUS = 1
HMC_ADDR = 0x1E

# Регистры HMC5883L
REG_CONF_A = 0x00
REG_CONF_B = 0x01
REG_MODE = 0x02
REG_DATA = 0x03     # X MSB, X LSB, Z MSB, Z LSB, Y MSB, Y LSB (именно в таком порядке!)
REG_STATUS = 0x09
REG_ID = 0x0A       # 'H', '4', '3'

UT_PER_LSB = 0.092  # при диапазоне ±1.3 Гс: 0.92 мГс/LSB = 0.092 мкТл/LSB
OVERFLOW = -4096    # значение, которое датчик выдаёт при переполнении

CALIB_FILE = Path(__file__).resolve().parent / "compass_calibration.json"
POINTS = ["С", "СВ", "В", "ЮВ", "Ю", "ЮЗ", "З", "СЗ"]


class HMC5883L:
    def __init__(self, bus=I2C_BUS, addr=HMC_ADDR):
        self.addr = addr
        self.bus = SMBus(bus)
        ident = bytes(self.bus.read_i2c_block_data(addr, REG_ID, 3))
        if ident != b"H43":
            raise RuntimeError(
                f"Неожиданный ID датчика: {ident!r} (ожидалось b'H43'). "
                "Возможно, это не HMC5883L."
            )
        self.bus.write_byte_data(addr, REG_CONF_A, 0x70)  # усреднение 8 отсчётов, 15 Гц
        self.bus.write_byte_data(addr, REG_CONF_B, 0x20)  # диапазон ±1.3 Гс
        self.bus.write_byte_data(addr, REG_MODE, 0x00)    # непрерывные измерения
        time.sleep(0.1)

    def read(self, timeout=0.5):
        """Возвращает (x, y, z) в мкТл или None при переполнении."""
        t_end = time.monotonic() + timeout
        while not (self.bus.read_byte_data(self.addr, REG_STATUS) & 0x01):  # бит RDY
            if time.monotonic() > t_end:
                raise TimeoutError("Датчик не выдал новых данных")
            time.sleep(0.005)
        raw = bytes(self.bus.read_i2c_block_data(self.addr, REG_DATA, 6))
        x, z, y = struct.unpack(">hhh", raw)  # порядок в датчике: X, Z, Y
        if OVERFLOW in (x, y, z):
            return None
        return x * UT_PER_LSB, y * UT_PER_LSB, z * UT_PER_LSB

    def close(self):
        try:
            self.bus.write_byte_data(self.addr, REG_MODE, 0x03)  # idle
        finally:
            self.bus.close()


# ---------- калибровка ----------

def load_calibration():
    if CALIB_FILE.exists():
        return json.loads(CALIB_FILE.read_text())
    print("Внимание: калибровка не найдена, запустите `compass.py --calibrate`.",
          file=sys.stderr)
    return {"offset_x": 0.0, "offset_y": 0.0, "scale_x": 1.0, "scale_y": 1.0}


def calibrate(sensor, duration):
    print(f"Калибровка {duration:.0f} с. Медленно и плавно поверните датчик "
          "(лёжа плашмя) на несколько полных оборотов.")
    x_min = y_min = float("inf")
    x_max = y_max = float("-inf")
    t0 = time.monotonic()
    while time.monotonic() - t0 < duration:
        s = sensor.read()
        if s is None:
            continue
        x, y, _ = s
        x_min, x_max = min(x_min, x), max(x_max, x)
        y_min, y_max = min(y_min, y), max(y_max, y)
        left = duration - (time.monotonic() - t0)
        print(f"\rОсталось {left:4.1f} с | X: {x_min:6.1f}..{x_max:6.1f} "
              f"Y: {y_min:6.1f}..{y_max:6.1f} мкТл", end="", flush=True)
    print()

    rx = (x_max - x_min) / 2
    ry = (y_max - y_min) / 2
    if rx < 3 or ry < 3:
        sys.exit("Слишком малый размах значений — датчик не провернули на полный оборот. "
                 "Повторите калибровку.")

    avg = (rx + ry) / 2
    calib = {
        "offset_x": (x_max + x_min) / 2,   # hard-iron смещение
        "offset_y": (y_max + y_min) / 2,
        "scale_x": avg / rx,               # грубая компенсация soft-iron
        "scale_y": avg / ry,
    }
    CALIB_FILE.write_text(json.dumps(calib, indent=2))
    print(f"Калибровка сохранена в {CALIB_FILE}:\n{json.dumps(calib, indent=2)}")


# ---------- азимут ----------

def heading_deg(x, y, calib, invert=False):
    xc = (x - calib["offset_x"]) * calib["scale_x"]
    yc = (y - calib["offset_y"]) * calib["scale_y"]
    h = math.degrees(math.atan2(yc, xc))
    return -h if invert else h


class AngleFilter:
    """Сглаживание угла через sin/cos, чтобы не было скачков на переходе 359° -> 0°."""

    def __init__(self, alpha):
        self.alpha = alpha
        self.s = self.c = None

    def update(self, deg):
        r = math.radians(deg)
        s, c = math.sin(r), math.cos(r)
        if self.s is None:
            self.s, self.c = s, c
        else:
            self.s += self.alpha * (s - self.s)
            self.c += self.alpha * (c - self.c)
        return math.degrees(math.atan2(self.s, self.c))


def point_name(deg):
    return POINTS[int((deg + 22.5) // 45) % 8]


# ---------- основной цикл ----------

def main():
    ap = argparse.ArgumentParser(description="Компас HMC5883L на Raspberry Pi")
    ap.add_argument("--calibrate", action="store_true", help="выполнить калибровку")
    ap.add_argument("--duration", type=float, default=30, help="длительность калибровки, с")
    ap.add_argument("--declination", type=float, default=0.0,
                    help="магнитное склонение, ° (восточное — положительное)")
    ap.add_argument("--invert", action="store_true", help="инвертировать направление отсчёта")
    ap.add_argument("--smooth", type=float, default=0.3,
                    help="коэффициент сглаживания 0..1 (1 — без сглаживания)")
    ap.add_argument("--csv", action="store_true", help="вывод в формате CSV")
    args = ap.parse_args()

    try:
        sensor = HMC5883L()
    except OSError as e:
        sys.exit(f"Ошибка I2C: {e}\nПроверьте подключение и включён ли I2C (`i2cdetect -y 1`).")

    try:
        if args.calibrate:
            calibrate(sensor, args.duration)
            return

        calib = load_calibration()
        filt = AngleFilter(args.smooth)
        if args.csv:
            print("time,x_uT,y_uT,z_uT,heading_deg")

        while True:
            s = sensor.read()
            if s is None:
                print("Переполнение датчика (слишком сильное поле рядом?)", file=sys.stderr)
                continue
            x, y, z = s
            h = filt.update(heading_deg(x, y, calib, args.invert))
            h = (h + args.declination) % 360

            if args.csv:
                print(f"{time.time():.3f},{x:.2f},{y:.2f},{z:.2f},{h:.1f}", flush=True)
            else:
                print(f"\rX={x:7.2f}  Y={y:7.2f}  Z={z:7.2f} мкТл | "
                      f"азимут {h:6.1f}° {point_name(h):<3}", end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        sensor.close()


if __name__ == "__main__":
    main()
