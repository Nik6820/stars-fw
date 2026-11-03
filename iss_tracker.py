#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
  - по TLE (Skyfield/SGP4) каждую долю секунды считает азимут/высоту МКС;
  - сообщает, находится ли МКС над горизонтом, и когда будет следующий пролёт;
  - по команде пользователя (Enter) начинает сопровождение и ведёт антенну
    до захода МКС за горизонт.

  - при запуске антенна смотрит на ИСТИННЫЙ север (az = 0) и параллельна земле (el = 0);
  - местоположение вводится вручную.

Установка:  pip install skyfield numpy rpi-hardware-pwm
Запуск:     python3 iss_tracker.py --lat 55.75 --lon 37.62 --alt 150
            (без --lat/--lon/--alt координаты спросит программа)
"""

import argparse
import math
import os
import select
import sys
import time
import urllib.request

import numpy as np
from skyfield.api import EarthSatellite, load, wgs84

from rpi_hardware_pwm import HardwarePWM
import RPi.GPIO as GPIO

# =====================  НАСТРОЙКИ  =====================

# --- драйверы / двигатели ---
STEPS_PER_REV = 200 * 32        # 200 шагов * микрошаг 1/32
MAX_RPM = 60                   # предел скорости вала двигателя
ACCEL_RPM_PER_S = 10.0         # макс. ускорение вала, об/мин в секунду.
MIN_HZ = 0.1                    # ниже этого аппаратный ШИМ не работает -> стоп

AZ_MOTOR = dict(pwm_channel=0, dir_pin=27)   # двигатель 1 = азимут (STEP = GPIO 18)
EL_MOTOR = dict(pwm_channel=1, dir_pin=22)   # двигатель 2 = угол места (STEP = GPIO 19)

# --- механика ---
AZ_GEAR = 60.0    # оборотов вала двигателя на 1 оборот антенны по азимуту
EL_GEAR = 60.0    # то же по углу места (редуктор, червячная пара и т.п.)
AZ_INVERT = False   # True, если при "az растёт" антенна едет против часовой (вид сверху)
EL_INVERT = False   # True, если при "el растёт" антенна опускается

# Допустимый диапазон углов (защита кабелей и механики), градусы
AZ_MIN_DEG, AZ_MAX_DEG = -270.0, 270.0   # 540° хода: кабель не закручивается больше 1.5 оборота
EL_MIN_DEG, EL_MAX_DEG = 5.0, 90.0

# --- наведение ---
MIN_ELEVATION_DEG = 20.0   # МКС "видна", если выше этого угла (можно поставить 5-10° из-за застройки)
CONTROL_DT = 0.1          # период цикла управления, с
KP = 3.0                  # коэффициент П-регулятора, 1/с
LOCK_ERROR_DEG = 1.0      # ошибка наведения, при которой считаем, что антенна "на цели"

# --- TLE ---
TLE_URL = "https://celestrak.org/NORAD/elements/gp.php?CATNR=25544&FORMAT=TLE"
TLE_MAX_AGE_WARN_DAYS = 3.0

# =====================  ВСПОМОГАТЕЛЬНОЕ  =====================

def rpm_to_hz(rpm):
    return rpm * STEPS_PER_REV / 60


def real_hz(hz):
    """Частота, которую реально выдаст аппаратный ШИМ: период округляется до
    целых наносекунд и (на Pi 4, тактирование 100 МГц) до кратного 10 нс."""
    period_ns = int(1e9 / hz) // 10 * 10
    return 1e9 / period_ns


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


# =====================  ДВИГАТЕЛЬ  =====================

class Stepper:

    def __init__(self, name, pwm_channel, dir_pin):
        self.name = name
        self.dir_pin = dir_pin
        GPIO.setup(dir_pin, GPIO.OUT, initial=GPIO.HIGH)
        self.pwm = HardwarePWM(pwm_channel=pwm_channel, hz=rpm_to_hz(1), chip=0)
        self.running = False
        self.steps = 0.0        # положение вала в микрошагах (со знаком)
        self._hz = 0.0          # текущая частота шагов со знаком
        self._t = time.monotonic()

    def _account(self, new_hz):
        now = time.monotonic()
        self.steps += self._hz * (now - self._t)
        self._t = now
        self._hz = new_hz

    def set_speed(self, rpm):
        """rpm > 0: вперёд, rpm < 0: назад, ~0: остановка"""
        rpm = max(-MAX_RPM, min(MAX_RPM, rpm))
        hz = rpm_to_hz(abs(rpm))
        if hz < MIN_HZ:
            if self.running:
                self.pwm.stop()
                self.running = False
            self._account(0.0)
            return
        GPIO.output(self.dir_pin, GPIO.HIGH if rpm > 0 else GPIO.LOW)
        self.pwm.change_frequency(hz)
        if not self.running:
            self.pwm.start(50)   # скважность 50%
            self.running = True
        self._account(math.copysign(real_hz(hz), rpm))

    def close(self):
        self.set_speed(0)


class Axis:

    def __init__(self, name, stepper, gear, invert, lo, hi):
        self.name, self.stepper, self.gear = name, stepper, gear
        self.sign = -1 if invert else 1
        self.lo, self.hi = lo, hi
        self.deg_per_step = 360.0 / (STEPS_PER_REV * gear)
        self.vmax = MAX_RPM * 6.0 / gear            # °/с (1 об/мин = 6°/с)
        self.acc = ACCEL_RPM_PER_S * 6.0 / gear     # °/с²
        self.v_cmd = 0.0                            # текущая заданная скорость, °/с

    @property
    def pos(self):
        return self.sign * self.stepper.steps * self.deg_per_step

    def update(self, dt, target=None, v_target=0.0):
        """target=None -> просто плавно остановиться."""
        if target is None:
            v_des = 0.0
        else:
            if target < self.lo or target > self.hi:
                target = min(max(target, self.lo), self.hi)
                v_target = 0.0
            e = target - self.pos
            # профиль: линейный вблизи цели, торможение по корню на большом расстоянии
            v_corr = math.copysign(min(KP * abs(e), math.sqrt(self.acc * abs(e)), self.vmax), e)
            v_des = max(-self.vmax, min(self.vmax, v_target + v_corr))
        # не вылезать за механические пределы: тормозим заранее
        v_des = min(v_des, math.sqrt(self.acc * max(0.0, self.hi - self.pos)))
        v_des = max(v_des, -math.sqrt(self.acc * max(0.0, self.pos - self.lo)))
        # ограничение ускорения
        dv = self.acc * dt
        self.v_cmd += max(-dv, min(dv, v_des - self.v_cmd))
        self.stepper.set_speed(self.sign * self.v_cmd / 6.0 * self.gear)

    def stop(self):
        self.v_cmd = 0.0
        self.stepper.set_speed(0)


# =====================  ОРБИТА  =====================

def parse_tle(text):
    lines = [l.rstrip() for l in text.splitlines() if l.strip()]
    for i, l in enumerate(lines):
        if l.startswith("1 ") and i + 1 < len(lines) and lines[i + 1].startswith("2 "):
            name = lines[i - 1].strip() if i > 0 and not lines[i - 1].startswith(("1 ", "2 ")) else "ISS"
            return name, l, lines[i + 1]
    raise ValueError("в TLE не найдены строки '1 ...' и '2 ...'")


def download_tle(path):
    req = urllib.request.Request(TLE_URL, headers={"User-Agent": "iss-antenna-tracker"})
    with urllib.request.urlopen(req, timeout=15) as r:
        text = r.read().decode("ascii", "replace")
    parse_tle(text)                       # проверка формата до записи
    with open(path, "w") as f:
        f.write(text)


class Tracker:
    def __init__(self, ts, sat, observer):
        self.ts, self.observer = ts, observer
        self.set_sat(sat)

    def set_sat(self, sat):
        self.sat = sat
        self.rel = sat - self.observer

    def _altaz(self, tt):
        alt, az, dist = self.rel.at(tt).altaz()
        return alt.degrees, az.degrees, dist.km

    def look(self, t=None):
        """(высота°, азимут°, дальность км, скорость az °/с, скорость el °/с) — центральная разность ±0.5 с."""
        if t is None:
            t = self.ts.now()
        tt = self.ts.tt_jd(t.tt + np.array([-0.5, 0.0, 0.5]) / 86400.0)
        alt, az, dist = self._altaz(tt)
        return alt[1], az[1], dist[1], wrap180(az[2] - az[0]), alt[2] - alt[0]

    def _pass_stats(self, rise, sett, culm):
        dur = (sett.tt - rise.tt) * 86400.0
        n = max(3, int(dur * 2))                      # шаг 0.5 с
        tt = self.ts.tt_jd(np.linspace(rise.tt, sett.tt, n))
        alt, az, _ = self._altaz(tt)
        az_unw = np.degrees(np.unwrap(np.radians(az)))
        rate = np.abs(np.diff(az_unw)) / (dur / (n - 1))
        return dict(max_el=float(alt.max()), az_in=float(az[0]), az_out=float(az[-1]),
                    max_az_rate=float(rate.max()))

    def passes(self, t0, hours=24.0):
        t1 = self.ts.tt_jd(t0.tt + hours / 24.0)
        times, events = self.sat.find_events(self.observer, t0, t1,
                                             altitude_degrees=MIN_ELEVATION_DEG)
        result, cur = [], {}
        for t, e in zip(times, events):
            if e == 0:
                cur = {"rise": t}
            elif e == 1 and "rise" in cur:
                cur["culm"] = t
            elif e == 2 and "rise" in cur and "culm" in cur:
                cur["set"] = t
                cur.update(self._pass_stats(cur["rise"], cur["set"], cur["culm"]))
                result.append(cur)
                cur = {}
        return result

    def next_set(self, t):
        t1 = self.ts.tt_jd(t.tt + 40.0 / 1440.0)
        times, events = self.sat.find_events(self.observer, t, t1,
                                             altitude_degrees=MIN_ELEVATION_DEG)
        for ti, e in zip(times, events):
            if e == 2:
                return ti
        return t1

    def plan_az_branch(self, t_start, t_end, current_az):
        """Выбирает «ветку» азимута (±360°·k), чтобы весь пролёт уложился в
        [AZ_MIN, AZ_MAX] без разворота через границу и с минимальным
        доворотом из текущего положения. Возвращает (az в t_start, нарушение пределов°)."""
        n = max(3, int((t_end.tt - t_start.tt) * 86400 / 2) + 1)
        tt = self.ts.tt_jd(np.linspace(t_start.tt, t_end.tt, n))
        _, az, _ = self._altaz(tt)
        track = np.degrees(np.unwrap(np.radians(az)))
        best = None
        for k in range(-3, 4):
            tr = track + 360.0 * k
            viol = max(0.0, AZ_MIN_DEG - tr.min()) + max(0.0, tr.max() - AZ_MAX_DEG)
            cost = (round(viol, 1), abs(tr[0] - current_az))
            if best is None or cost < best[0]:
                best = (cost, float(tr[0]), viol)
        return best[1], best[2]


def fmt_t(t):
    return t.utc_datetime().astimezone().strftime("%d.%m %H:%M:%S %Z")


def fmt_dur(sec):
    sec = int(max(0, sec))
    return f"{sec // 3600:d}:{sec % 3600 // 60:02d}:{sec % 60:02d}"


# =====================  ПРОГРАММА  =====================

HELP = """Команды (Enter — начать сопровождение):
  Enter / t   начать сопровождение МКС (если она над горизонтом)
  s           остановить сопровождение (антенна остаётся на месте)
  pre         заранее выставить антенну в точку появления МКС в ближайшем пролёте
  n           список ближайших пролётов
  home        вернуть антенну на север / параллельно земле
  goto AZ EL  навести антенну в заданную точку (для калибровки), напр.: goto 90 20
  u           скачать свежий TLE
  q           вернуть антенну в исходное положение и выйти (Ctrl+C — аварийный выход)"""


class App:
    def __init__(self, tracker, az_axis, el_axis, tle_path):
        self.tr, self.az, self.el, self.tle_path = tracker, az_axis, el_axis, tle_path
        self.mode = "idle"            # idle | track | goto
        self.goal = (0.0, 0.0)
        self.prev_az = 0.0
        self.locked = False
        self.quit_when_done = False
        self.done = False
        self.was_visible = None
        self.passes = []
        self.t_print = 0.0

    # ---- пролёты ----
    def refresh_passes(self):
        self.passes = self.tr.passes(self.tr.ts.now(), 24.0)

    def upcoming(self):
        now = self.tr.ts.now()
        return [p for p in self.passes if p["set"].tt > now.tt]

    def describe(self, p):
        s = (f"{fmt_t(p['rise'])} → {fmt_t(p['set'])}, макс. высота {p['max_el']:.0f}°, "
             f"азимут {p['az_in']:.0f}° → {p['az_out']:.0f}°")
        if p["max_az_rate"] > 0.7 * self.az.vmax:
            s += (f"\n    ⚠ азимутальная скорость до ~{p['max_az_rate']:.0f}°/с при пределе оси "
                  f"{self.az.vmax:.0f}°/с — у зенита антенна может не успевать")
        return s

    def print_next(self, count=1):
        ups = self.upcoming()
        if not ups:
            print("В ближайшие 24 ч пролётов выше горизонта нет (проверьте TLE/координаты).")
        for p in ups[:count]:
            left = (p["rise"].tt - self.tr.ts.now().tt) * 86400
            when = "идёт сейчас" if left < 0 else f"через {fmt_dur(left)}"
            print(f"  {self.describe(p)}   [{when}]")

    # ---- команды ----
    def goto(self, az, el, quit_after=False):
        self.mode, self.goal, self.quit_when_done = "goto", (az, el), quit_after

    def start_tracking(self):
        now = self.tr.ts.now()
        alt, az, rng, _, _ = self.tr.look(now)
        if alt < MIN_ELEVATION_DEG:
            print(f"МКС сейчас ниже горизонта (высота {alt:.1f}°). Ближайший пролёт:")
            self.print_next()
            return
        az0, viol = self.tr.plan_az_branch(now, self.tr.next_set(now), self.az.pos)
        if viol > 0.1:
            print(f"⚠ траектория выходит за пределы по азимуту на {viol:.0f}° — часть пролёта будет потеряна")
        self.prev_az = az0
        self.mode, self.locked = "track", False
        print(f"Сопровождение начато. Цель: az {az:.1f}°, el {alt:.1f}°, дальность {rng:.0f} км. "
              f"Антенна сейчас: az {self.az.pos:.1f}°, el {self.el.pos:.1f}° — идёт наведение...")

    def stop_tracking(self):
        if self.mode == "track":
            self.mode = "idle"
            print("Сопровождение остановлено.")
        else:
            print("Сопровождение не активно.")

    def preposition(self):
        ups = self.upcoming()
        if not ups:
            print("Нет предстоящих пролётов.")
            return
        p = ups[0]
        if p["rise"].tt <= self.tr.ts.now().tt:
            print("МКС уже над горизонтом — нажмите Enter для сопровождения.")
            return
        az0, viol = self.tr.plan_az_branch(p["rise"], p["set"], self.az.pos)
        el0 = max(EL_MIN_DEG, MIN_ELEVATION_DEG)
        print(f"Антенна выставляется в точку появления: az {az0:.1f}°, el {el0:.1f}°. "
              f"Пролёт: {fmt_t(p['rise'])}")
        if viol > 0.1:
            print(f"⚠ траектория выходит за пределы по азимуту на {viol:.0f}°")
        self.goto(az0, el0)

    def update_tle(self):
        if self.mode == "track":
            print("Во время сопровождения TLE не обновляется (расчёты блокируют управление).")
            return
        try:
            download_tle(self.tle_path)
            sat = load_sat(self.tle_path, self.tr.ts)
            self.tr.set_sat(sat)
            self.refresh_passes()
            print("TLE обновлён.")
            self.print_next(3)
        except Exception as e:
            print(f"Не удалось обновить TLE: {e}")

    def handle(self, line):
        cmd = line.strip().lower()
        if cmd in ("", "t", "track"):
            self.start_tracking()
        elif cmd in ("s", "stop"):
            self.stop_tracking()
        elif cmd == "pre":
            self.preposition()
        elif cmd in ("n", "next", "passes"):
            self.print_next(5)
        elif cmd == "home":
            self.goto(0.0, 0.0)
            print("Возврат в исходное положение.")
        elif cmd.startswith("goto"):
            try:
                _, a, e = cmd.split()
                self.goto(float(a), float(e))
                print(f"Наведение в az {float(a):.1f}°, el {float(e):.1f}°.")
            except ValueError:
                print("Формат: goto <азимут°> <высота°>")
        elif cmd in ("u", "update"):
            self.update_tle()
        elif cmd in ("q", "quit", "exit"):
            self.goto(0.0, 0.0, quit_after=True)
            print("Возвращаю антенну в исходное положение и выхожу...")
        elif cmd in ("h", "help", "?"):
            print(HELP)
        else:
            print("Неизвестная команда. h — справка.")

    # ---- цикл управления (вызывается каждые CONTROL_DT) ----
    def control_step(self, dt):
        now = self.tr.ts.now()
        alt, az, rng, az_rate, el_rate = self.tr.look(now)
        visible = alt >= MIN_ELEVATION_DEG

        if visible != self.was_visible:
            if visible and self.mode != "track":
                print(f"\n*** МКС В ЗОНЕ ВИДИМОСТИ (az {az:.0f}°, el {alt:.0f}°). "
                      f"Нажмите Enter, чтобы начать сопровождение. ***")
            elif not visible and self.was_visible:
                print("МКС ушла за горизонт.")
            self.was_visible = visible

        if self.mode == "track":
            if not visible:
                print("Сопровождение завершено (МКС за горизонтом). Антенна остаётся на месте; "
                      "'home' — вернуть на север.")
                self.mode = "idle"
            else:
                self.prev_az += wrap180(az - self.prev_az)   # непрерывный азимут без скачка 360°
                self.az.update(dt, self.prev_az, az_rate)
                self.el.update(dt, alt, el_rate)
                self._report_tracking(alt, az, rng)
                return

        if self.mode == "goto":
            gaz, gel = self.goal
            self.az.update(dt, gaz)
            self.el.update(dt, gel)
            if abs(gaz - self.az.pos) < 0.05 and abs(gel - self.el.pos) < 0.05:
                self.az.stop()
                self.el.stop()
                self.mode = "idle"
                print(f"Антенна в точке: az {self.az.pos:.2f}°, el {self.el.pos:.2f}°.")
                if self.quit_when_done:
                    self.done = True
            return

        # idle
        self.az.update(dt)
        self.el.update(dt)
        self._report_idle(alt, az, visible)

    def _report_tracking(self, alt, az, rng):
        e_az = self.prev_az - self.az.pos
        e_el = min(max(alt, EL_MIN_DEG), EL_MAX_DEG) - self.el.pos
        err = math.hypot(e_az * math.cos(math.radians(alt)), e_el)   # угловая ошибка на небе
        if not self.locked and err <= LOCK_ERROR_DEG:
            self.locked = True
            print("Антенна наведена на МКС.")
        elif self.locked and err > 2 * LOCK_ERROR_DEG:
            self.locked = False
            print(f"⚠ ПОТЕРЯ НАВЕДЕНИЯ: ошибка {err:.1f}° (быстрое перемещение цели / предел оси)")
        if time.monotonic() - self.t_print >= 1.0:
            self.t_print = time.monotonic()
            print(f"[track] МКС az {az:6.1f}° el {alt:5.1f}° ({rng:5.0f} км) | "
                  f"антенна az {self.az.pos % 360:6.1f}° (накоплено {self.az.pos:7.1f}°) "
                  f"el {self.el.pos:5.1f}° | ошибка {err:4.2f}°")

    def _report_idle(self, alt, az, visible):
        period = 5.0 if visible else 30.0
        if time.monotonic() - self.t_print < period:
            return
        self.t_print = time.monotonic()
        if visible:
            print(f"[idle] МКС над горизонтом: az {az:.0f}°, el {alt:.0f}°. Enter — сопровождать.")
        else:
            ups = self.upcoming()
            if not ups and self.az.v_cmd == 0 and self.el.v_cmd == 0:
                self.refresh_passes()      # тяжёлый расчёт — только когда моторы стоят
                ups = self.upcoming()
            if ups:
                left = (ups[0]["rise"].tt - self.tr.ts.now().tt) * 86400
                print(f"[idle] МКС ниже горизонта (el {alt:.0f}°). Следующий пролёт через "
                      f"{fmt_dur(left)} (макс. высота {ups[0]['max_el']:.0f}°).")

    def run(self):
        last = time.monotonic()
        while not self.done:
            timeout = max(0.0, CONTROL_DT - (time.monotonic() - last))
            ready, _, _ = select.select([sys.stdin], [], [], timeout)
            if ready:
                line = sys.stdin.readline()
                if line == "":          # EOF
                    break
                self.handle(line)
            now = time.monotonic()
            if now - last >= CONTROL_DT:
                dt, last = now - last, now
                self.control_step(min(dt, 0.5))


def load_sat(path, ts):
    with open(path) as f:
        name, l1, l2 = parse_tle(f.read())
    return EarthSatellite(l1, l2, name, ts)


def ask_float(prompt, lo, hi):
    while True:
        try:
            v = float(input(prompt).replace(",", "."))
            if lo <= v <= hi:
                return v
        except ValueError:
            pass
        print(f"Введите число от {lo} до {hi}.")


def main():
    ap = argparse.ArgumentParser(description="Слежение антенны за МКС")
    ap.add_argument("--lat", type=float, help="широта, ° (север +)")
    ap.add_argument("--lon", type=float, help="долгота, ° (восток +)")
    ap.add_argument("--alt", type=float, help="высота над уровнем моря, м")
    ap.add_argument("--tle", default="iss.tle", help="файл с TLE (2 или 3 строки)")
    args = ap.parse_args()

    lat = args.lat if args.lat is not None else ask_float("Широта, ° (север +): ", -90, 90)
    lon = args.lon if args.lon is not None else ask_float("Долгота, ° (восток +): ", -180, 180)
    alt = args.alt if args.alt is not None else ask_float("Высота над уровнем моря, м: ", -500, 9000)

    ts = load.timescale()
    observer = wgs84.latlon(lat, lon, elevation_m=alt)

    # TLE: берём из файла; если файла нет или он старше 12 ч — пробуем скачать
    old = (not os.path.exists(args.tle)) or time.time() - os.path.getmtime(args.tle) > 12 * 3600
    if old:
        try:
            download_tle(args.tle)
            print("TLE скачан с CelestTrak.")
        except Exception as e:
            print(f"Не удалось скачать TLE ({e}).")
    if not os.path.exists(args.tle):
        sys.exit(f"Нет файла {args.tle}. Положите в него TLE МКС (2 или 3 строки) и запустите снова.")
    sat = load_sat(args.tle, ts)
    age = ts.now().tt - sat.epoch.tt
    print(f"TLE: {sat.name}, эпоха {sat.epoch.utc_strftime('%Y-%m-%d %H:%M')} UTC (возраст {age:.1f} сут.)")
    if age > TLE_MAX_AGE_WARN_DAYS:
        print("⚠ TLE устарел — точность наведения упадёт. Команда 'u' скачает свежий.")
    print("Время берётся из системных часов Pi — убедитесь, что они синхронизированы (NTP).")

    GPIO.setmode(GPIO.BCM)
    az_axis = Axis("Азимут", Stepper("Двигатель 1", **AZ_MOTOR), AZ_GEAR, AZ_INVERT, AZ_MIN_DEG, AZ_MAX_DEG)
    el_axis = Axis("Высота", Stepper("Двигатель 2", **EL_MOTOR), EL_GEAR, EL_INVERT, EL_MIN_DEG, EL_MAX_DEG)

    app = App(Tracker(ts, sat, observer), az_axis, el_axis, args.tle)
    try:
        print("Расчёт пролётов...")
        app.refresh_passes()
        print("Ближайшие пролёты:")
        app.print_next(3)
        print("\nПредполагается: антенна на истинный север (az 0°), параллельно земле (el 0°).")
        print(HELP)
        app.run()
    except KeyboardInterrupt:
        print("\nАварийная остановка.")
    finally:
        az_axis.stop()
        el_axis.stop()
        print(f"Последнее положение антенны: az {az_axis.pos:.1f}°, el {el_axis.pos:.1f}° "
              f"(при следующем запуске она должна стоять на севере, el 0°!)")
        GPIO.cleanup()


if __name__ == "__main__":
    main()
