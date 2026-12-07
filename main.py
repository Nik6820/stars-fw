"""
Слежение антенны за спутником + запись сигнала через RTL-SDR.

Файлы проекта:
  main.py      - настройки, App (режимы и команды), запуск   <- этот файл
  tracker.py   - двигатели (Stepper, Axis) и расчёт орбиты (Tracker, TLE)
  recorder.py  - запись сырого IQ (rtl_sdr) в файл .cu8
  decoder.py   - отдельная программа: обработка записей
  cc1101_decoder.py - расшифровка СВОЕГО сигнала (Pico + CC1101) в параллельном потоке

Исходное положение антенны: ИСТИННЫЙ север (az = 0) и вертикально вверх (el = 90).
Два концевика (один на севере, второй на вертикали) позволяют антенне найти его самой:
команда cal (или запуск с --cal). Без калибровки программа считает, что при запуске антенна
уже стоит в исходном положении. Местоположение вводится вручную.

РЕЖИМЫ (выбираются при запуске в меню или аргументами):
  спутник      - слежение антенны за спутником + запись IQ (как раньше)
  свой сигнал  - --own: приём 433.92 МГц от Pico + CC1101 и расшифровка сообщений "на лету"
                 (параллельно с остальной программой; антенну можно наводить вручную: goto/cal/home)

Спутник выбирается при запуске (меню) или аргументами:
  --sat alferov            спутник из каталога satellites.json
  --norad N [--freq МГц]   любой другой спутник по NORAD ID

Примеры:
  python3 main.py                                                    # меню выбора спутника
  python3 main.py --sat alferov --lat 55.75 --lon 37.62 --alt 150
  python3 main.py --sat alferov --lat 55.75 --lon 37.62 --alt 150 --auto
  python3 main.py --sat alferov --lat 55.75 --lon 37.62 --alt 150 --cal --auto   # сначала калибровка
  python3 main.py --norad 25544 --freq 437.8                         # свой спутник
  python3 main.py --own                                              # принять и расшифровать свой сигнал
  python3 main.py --own --save-iq --cal                              # то же + писать IQ + калибровка антенны

Запись: всегда сырой IQ через rtl_sdr (.cu8, 250 кГц). WAV/FM-демодуляция делается
потом из .cu8 (например, в decoder.py).
Частота берётся из каталога; --freq её переопределяет.
Файлы лежат в папке recordings/ (имя начинается с ключа спутника).
"""

import argparse
import json
import math
import os
import select
import shutil
import sys
import time
from collections import deque

from skyfield.api import load, wgs84

from recorder import SdrRecorder, REC_DIR
from cc1101_decoder import LiveDecoder, OWN_FREQ_MHZ
from tracker import (GPIO, Stepper, Axis, Switch, AxisHoming, Tracker, MIN_ELEVATION_DEG,
                     wrap180, download_tle, load_sat)


# ================================================================ НАСТРОЙКИ
# (общие параметры драйверов, KP, ускорение - наверху tracker.py;
#  скорости и каталог записей SDR - в recorder.py)

# пины двигателей
AZ_MOTOR = dict(pwm_channel=0, dir_pin=27)   # двигатель 1 = азимут (STEP = GPIO 18)
EL_MOTOR = dict(pwm_channel=1, dir_pin=22)   # двигатель 2 = угол места (STEP = GPIO 19)

AZ_GEAR = 60.0    # оборотов вала двигателя на 1 оборот антенны по азимуту
EL_GEAR = 60.0    # то же по углу места
AZ_INVERT = False   # True, если при "az растёт" антенна едет против часовой
EL_INVERT = False   # True, если при "el растёт" антенна опускается

# допустимый диапазон углов в градусах
AZ_MIN_DEG, AZ_MAX_DEG = -360.0, 360.0
EL_MIN_DEG, EL_MAX_DEG = 0.0, 180.0

# исходное положение: север / вертикально вверх. Это же угол, который соответствует
# центру зоны срабатывания концевика; его же считаем положением при старте без калибровки
AZ_HOME_DEG = 0.0
EL_HOME_DEG = 90.0

# концевики (номера BCM, только 3.3 В!). active_high=False: датчик при срабатывании замыкает пин на GND
AZ_SWITCH = dict(name="Концевик «север»", pin=5, active_high=True)
EL_SWITCH = dict(name="Концевик «вертикаль»", pin=6, active_high=True)

# калибровка: проходы поиска [(направление, макс. путь в °), ...].
# Направление ПЕРВОГО прохода = направление точного захода на концевик (повторяемость).
# Азимут: один полный оборот с запасом (концевик срабатывает раз за оборот).
# Высота: сначала вверх по углу на 100°, затем обратно на 200°. ВНИМАНИЕ: положение при поиске неизвестно,
# программные пределы не действуют - перед первой калибровкой не оставляйте антенну у механического упора
# с той стороны, куда идёт первый проход (при необходимости поменяйте порядок).
AZ_HOME_SWEEPS = [(+1, 370.0)]
EL_HOME_SWEEPS = [(+1, 100.0), (-1, 200.0)]
HOME_FAST_DEG_S = 1.0     # скорость поиска, °/с (не выше 0.9 от предела оси)
HOME_FINE_DEG_S = 0.25    # скорость точного захода, °/с
HOME_CLEAR_DEG = 3.0      # на сколько отъезжать от зоны перед точным заходом, °
HOME_ZONE_MAX_DEG = 10.0  # максимальная ожидаемая ширина зоны срабатывания, °
CAL_DT = 0.05             # период цикла управления во время калибровки, с

# наведение
CONTROL_DT = 0.1          # период цикла управления, с
LOCK_ERROR_DEG = 1.0      # ошибка наведения, считающаяся "наведено"

# автоматический режим: берём только пролёты с максимальной высотой не ниже этой
AUTO_MIN_MAX_EL_DEG = 30.0

# SDR
SDR_GAIN_DB = 40.0        # усиление спутникового режима, дБ (-1 = автоматическое)
OWN_GAIN_DB = 30.0        # усиление режима "свой сигнал" (передатчик рядом - меньше, чтобы не перегружать)
FREQ_MIN_MHZ, FREQ_MAX_MHZ = 420.0, 440.0   # рабочий диапазон приёма (UHF-антенна)

# каталог спутников лежит в satellites.json рядом с main.py (выбор при запуске: меню или --sat <ключ>)
SATELLITES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "satellites.json")

# TLE
TLE_MAX_AGE_WARN_DAYS = 3.0


# ================================================================ ПРИЛОЖЕНИЕ

def fmt_t(t):
    return t.utc_datetime().astimezone().strftime("%d.%m %H:%M:%S %Z")

def fmt_dur(sec):
    sec = int(max(0, sec))
    return f"{sec // 3600:d}:{sec % 3600 // 60:02d}:{sec % 60:02d}"


HELP = """Команды (Enter — начать сопровождение):
  Enter / t   начать сопровождение спутника и запись (если он над горизонтом)
  s           остановить сопровождение и запись (антенна остаётся на месте); прерывает калибровку
  auto        вкл/выкл АВТОМАТ: сама выставляет антенну, сопровождает и пишет каждый хороший пролёт
  pre         заранее выставить антенну в точку появления спутника в ближайшем пролёте
  n           список ближайших пролётов
  home        вернуть антенну на север / вертикально вверх
  cal [az|el] автокалибровка по концевикам: антенна сама находит север и вертикаль
  goto AZ EL  навести антенну в заданную точку (для калибровки), напр.: goto 90 20
  rec         вкл/выкл запись вручную (без сопровождения)
  u           скачать свежий TLE
  q           вернуть антенну в исходное положение и выйти (Ctrl+C — аварийный выход)"""


class App:
    def __init__(self, tracker, az_axis, el_axis, tle_path, norad, recorder=None,
                 auto_min_el=AUTO_MIN_MAX_EL_DEG, az_switch=None, el_switch=None):
        self.tr, self.az, self.el, self.tle_path = tracker, az_axis, el_axis, tle_path
        self.norad = norad
        self.rec = recorder
        self.auto_min_el = auto_min_el
        self.auto = False
        self.mode = "idle"
        self.goal = (AZ_HOME_DEG, EL_HOME_DEG)
        self.prev_az = 0.0
        self.locked = False
        self.quit_when_done = False
        self.done = False
        self.was_visible = None
        self.passes = []
        self.t_print = 0.0
        self.az_sw, self.el_sw = az_switch, el_switch
        self.homers = []
        self.cal_ok = set()          # оси, откалиброванные по концевику ('az', 'el')
        self.auto_after_cal = False
        self._warned_cal = False

    # запись
    def rec_start(self):
        if self.rec:
            self.rec.start()

    def rec_stop(self):
        if self.rec:
            self.rec.stop()

    # пролёты
    def refresh_passes(self):
        self.passes = self.tr.passes(self.tr.ts.now(), 24.0)

    def upcoming(self):
        now = self.tr.ts.now()
        return [p for p in self.passes if p["set"].tt > now.tt]

    def next_good(self):
        # ближайший пролёт, который стоит записывать (в автомате фильтруем по макс. высоте)
        for p in self.upcoming():
            if not self.auto or p["max_el"] >= self.auto_min_el:
                return p
        return None

    def current_pass_ok(self, now):
        # пролёт, идущий прямо сейчас, достаточно высокий для автомата?
        for p in self.passes:
            if p["rise"].tt - 60 / 86400.0 <= now.tt <= p["set"].tt:
                return p["max_el"] >= self.auto_min_el
        return True

    def describe(self, p):
        s = (f"{fmt_t(p['rise'])} → {fmt_t(p['set'])}, макс. высота {p['max_el']:.0f}°, "
             f"азимут {p['az_in']:.0f}° → {p['az_out']:.0f}°")
        if p["max_az_rate"] > 0.7 * self.az.vmax:
            s += (f"\n !!! азимутальная скорость до ~{p['max_az_rate']:.0f}°/с при пределе оси "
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

    # команды
    def goto(self, az, el, quit_after=False):
        # ИСПРАВЛЕНО: цель ограничивается пределами осей, иначе при goto за пределы
        # проверка "достигли точки" никогда не срабатывала и режим зависал
        az = min(max(az, AZ_MIN_DEG), AZ_MAX_DEG)
        el = min(max(el, EL_MIN_DEG), EL_MAX_DEG)
        self.rec_stop()
        self.mode, self.goal, self.quit_when_done = "goto", (az, el), quit_after

    # калибровка по концевикам
    @property
    def calibrated(self):
        return {"az", "el"} <= self.cal_ok

    def warn_uncalibrated(self):
        if self.calibrated or self._warned_cal:
            return
        self._warned_cal = True
        print("!!! Антенна не откалибрована (команда 'cal'): считаю, что при запуске она стояла "
              "на север и вертикально вверх.")

    def calibrate(self, which="all"):
        if self.az_sw is None or self.el_sw is None:
            print("Концевики не подключены в программе.")
            return
        if self.mode == "track":
            self.stop_tracking()
        self.rec_stop()
        if self.auto:
            self.auto = False
            print("Автоматический режим выключен на время калибровки.")
        self.homers = []
        if which in ("all", "az"):
            self.homers.append(AxisHoming("az", self.az, self.az_sw, AZ_HOME_DEG, AZ_HOME_SWEEPS,
                                          HOME_FAST_DEG_S, HOME_FINE_DEG_S, HOME_CLEAR_DEG, HOME_ZONE_MAX_DEG))
        if which in ("all", "el"):
            self.homers.append(AxisHoming("el", self.el, self.el_sw, EL_HOME_DEG, EL_HOME_SWEEPS,
                                          HOME_FAST_DEG_S, HOME_FINE_DEG_S, HOME_CLEAR_DEG, HOME_ZONE_MAX_DEG))
        for h in self.homers:
            self.cal_ok.discard(h.key)
        self.mode, self.t_print = "calibrate", 0.0
        print("Калибровка по концевикам запущена (s — прервать, Ctrl+C — аварийный выход).")

    def abort_calibration(self):
        for h in self.homers:
            h.axis.stop()
        self.mode = "idle"
        self.auto_after_cal = False
        print("Калибровка прервана. Положение осей не определено — выполните 'cal' заново.")

    def _calibration_step(self, dt):
        for h in self.homers:
            h.step(dt)
            if h.phase == "done":
                self.cal_ok.add(h.key)
                if h.note:
                    print(f"!!! {h.axis.name}: {h.note}")
        failed = [h for h in self.homers if h.phase == "failed"]
        if failed:
            for h in self.homers:
                h.axis.stop()
            for h in failed:
                print(f"!!! Калибровка не удалась ({h.axis.name}): {h.error}")
            self.mode, self.auto_after_cal = "idle", False
            print("Антенна остановлена. Исправьте причину и выполните 'cal' ещё раз.")
            return
        if all(h.phase == "done" for h in self.homers):
            self.mode = "idle"
            print(f"Калибровка завершена: az {self.az.pos:.2f}°, el {self.el.pos:.2f}°.")
            if self.auto_after_cal:
                self.auto_after_cal = False
                self.toggle_auto()
            return
        if time.monotonic() - self.t_print >= 2.0:
            self.t_print = time.monotonic()
            print("[cal] " + " | ".join(h.describe() for h in self.homers))

    def start_tracking(self):
        self.warn_uncalibrated()
        now = self.tr.ts.now()
        alt, az, rng, _, _ = self.tr.look(now)
        if alt < MIN_ELEVATION_DEG:
            print(f"Спутник сейчас ниже горизонта (высота {alt:.1f}°). Ближайший пролёт:")
            self.print_next()
            return
        az0, viol = self.tr.plan_az_branch(now, self.tr.next_set(now), self.az.pos)
        if viol > 0.1:
            print(f"!!! траектория выходит за пределы по азимуту на {viol:.0f}° — часть пролёта будет потеряна")
        self.prev_az = az0
        self.mode, self.locked = "track", False
        print(f"Сопровождение начато. Цель: az {az:.1f}°, el {alt:.1f}°, дальность {rng:.0f} км. "
              f"Антенна сейчас: az {self.az.pos:.1f}°, el {self.el.pos:.1f}° — идёт наведение...")
        self.rec_start()

    def stop_tracking(self):
        if self.mode == "track":
            self.mode = "idle"
            self.rec_stop()
            print("Сопровождение остановлено.")
        else:
            print("Сопровождение не активно.")

    def preposition(self):
        p = self.next_good()
        if p is None:
            print("Нет подходящих предстоящих пролётов.")
            return
        if p["rise"].tt <= self.tr.ts.now().tt:
            print("Спутник уже над горизонтом — нажмите Enter для сопровождения.")
            return
        self.warn_uncalibrated()
        az0, viol = self.tr.plan_az_branch(p["rise"], p["set"], self.az.pos)
        el0 = max(EL_MIN_DEG, MIN_ELEVATION_DEG)
        print(f"Антенна выставляется в точку появления: az {az0:.1f}°, el {el0:.1f}°. "
              f"Пролёт: {fmt_t(p['rise'])}, макс. высота {p['max_el']:.0f}°")
        if viol > 0.1:
            print(f"!!! траектория выходит за пределы по азимуту на {viol:.0f}°")
        self.goto(az0, el0)

    def toggle_auto(self):
        self.auto = not self.auto
        if not self.auto:
            print("Автоматический режим выключен.")
            return
        print(f"Автоматический режим ВКЛЮЧЁН: беру пролёты с макс. высотой ≥ {self.auto_min_el:.0f}°. "
              f"Запись: {'да' if self.rec else 'нет'}.")
        if self.mode != "idle":
            return
        now = self.tr.ts.now()
        alt = self.tr.look(now)[0]
        if alt >= MIN_ELEVATION_DEG and self.current_pass_ok(now):
            self.start_tracking()
        else:
            self.preposition()

    def toggle_rec(self):
        if not self.rec:
            print("Запись отключена (--no-rec).")
        elif self.rec.active:
            self.rec.stop()
        else:
            self.rec.start()

    def update_tle(self):
        if self.mode == "track":
            print("Во время сопровождения TLE не обновляется (расчёты блокируют управление).")
            return
        try:
            download_tle(self.tle_path, self.norad)
            sat = load_sat(self.tle_path, self.tr.ts)
            self.tr.set_sat(sat)
            self.refresh_passes()
            print("TLE обновлён.")
            self.print_next(3)
        except Exception as e:
            print(f"Не удалось обновить TLE: {e}")

    def handle(self, line):
        cmd = line.strip().lower()
        if self.mode == "calibrate":
            if cmd in ("s", "stop"):
                self.abort_calibration()
            elif cmd in ("h", "help", "?"):
                print(HELP)
            elif cmd in ("n", "next", "passes"):
                self.print_next(5)
            else:
                print("Идёт калибровка — доступны только s (прервать), n и h. Ctrl+C — аварийный выход.")
            return
        if cmd in ("", "t", "track"):
            self.start_tracking()
        elif cmd in ("s", "stop"):
            if self.auto:
                self.auto = False
                print("Автоматический режим выключен.")
            self.stop_tracking()
            self.rec_stop()
        elif cmd == "auto":
            self.toggle_auto()
        elif cmd == "pre":
            self.preposition()
        elif cmd in ("n", "next", "passes"):
            self.print_next(5)
        elif cmd == "home":
            self.auto = False
            self.goto(AZ_HOME_DEG, EL_HOME_DEG)
            print("Возврат в исходное положение (автомат выключен).")
        elif cmd.startswith("goto"):
            try:
                _, a, e = cmd.split()
                self.auto = False
                self.goto(float(a), float(e))
                print(f"Наведение в az {self.goal[0]:.1f}°, el {self.goal[1]:.1f}° (автомат выключен).")
            except ValueError:
                print("Формат: goto <азимут°> <высота°>")
        elif cmd.startswith("cal"):
            parts = cmd.split()
            which = parts[1] if len(parts) > 1 else "all"
            if parts[0] in ("cal", "calibrate") and len(parts) <= 2 and which in ("all", "az", "el"):
                self.calibrate(which)
            else:
                print("Формат: cal [az|el]")
        elif cmd == "rec":
            self.toggle_rec()
        elif cmd in ("u", "update"):
            self.update_tle()
        elif cmd in ("q", "quit", "exit"):
            self.auto = False
            self.goto(AZ_HOME_DEG, EL_HOME_DEG, quit_after=True)
            print("Возвращаю антенну в исходное положение и выхожу...")
        elif cmd in ("h", "help", "?"):
            print(HELP)
        else:
            print("Неизвестная команда. h — справка.")

    # цикл управления
    def control_step(self, dt):
        if self.rec:
            self.rec.check()

        if self.mode == "calibrate":      # расчёт орбиты на это время не нужен
            self._calibration_step(dt)
            return

        now = self.tr.ts.now()
        alt, az, rng, az_rate, el_rate = self.tr.look(now)
        visible = alt >= MIN_ELEVATION_DEG

        if visible != self.was_visible:
            if visible and self.mode != "track":
                if self.auto and self.current_pass_ok(now):
                    print(f"\n*** СПУТНИК ПОЯВИЛСЯ (az {az:.0f}°, el {alt:.0f}°) — автозапуск сопровождения ***")
                    self.start_tracking()
                elif self.auto:
                    print(f"\nПролёт слишком низкий (< {self.auto_min_el:.0f}° макс.) — пропускаю.")
                else:
                    print(f"\n*** СПУТНИК В ЗОНЕ ВИДИМОСТИ (az {az:.0f}°, el {alt:.0f}°). "
                          f"Нажмите Enter, чтобы начать сопровождение. ***")
            elif not visible and self.was_visible:
                print("Спутник ушёл за горизонт.")
            self.was_visible = visible

        if self.mode == "track":
            if not visible:
                self.mode = "idle"
                self.rec_stop()
                if self.auto:
                    print("Пролёт завершён. Автомат: готовлюсь к следующему...")
                    self.refresh_passes()
                    self.preposition()
                else:
                    print("Сопровождение завершено (Спутник за горизонтом). Антенна остаётся на месте; "
                          "'home' — вернуть на север.")
            else:
                self.prev_az += wrap180(az - self.prev_az)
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
                elif self.auto:
                    print("Жду спутник (автомат)...")
            return

        # idle
        self.az.update(dt)
        self.el.update(dt)
        self._report_idle(alt, az, visible)

    def _report_tracking(self, alt, az, rng):
        e_az = self.prev_az - self.az.pos
        e_el = min(max(alt, EL_MIN_DEG), EL_MAX_DEG) - self.el.pos
        err = math.hypot(e_az * math.cos(math.radians(alt)), e_el)
        if not self.locked and err <= LOCK_ERROR_DEG:
            self.locked = True
            print("Антенна наведена на спутник.")
        elif self.locked and err > 2 * LOCK_ERROR_DEG:
            self.locked = False
            print(f"!!! ПОТЕРЯ НАВЕДЕНИЯ: ошибка {err:.1f}° (быстрое перемещение цели / предел оси)")
        if time.monotonic() - self.t_print >= 1.0:
            self.t_print = time.monotonic()
            rec = ""
            if self.rec and self.rec.active:
                rec = f" | запись {self.rec.bytes_written / 1e6:.1f} МБ"
            print(f"[track] Спутник az {az:6.1f}° el {alt:5.1f}° ({rng:5.0f} км) | "
                  f"антенна az {self.az.pos % 360:6.1f}° (накоплено {self.az.pos:7.1f}°) "
                  f"el {self.el.pos:5.1f}° | ошибка {err:4.2f}°{rec}")

    def _report_idle(self, alt, az, visible):
        period = 5.0 if visible else 30.0
        if time.monotonic() - self.t_print < period:
            return
        self.t_print = time.monotonic()
        if visible:
            if not self.auto:
                print(f"[idle] Спутник над горизонтом: az {az:.0f}°, el {alt:.0f}°. Enter — сопровождать.")
        else:
            ups = self.upcoming()
            if not ups and self.az.v_cmd == 0 and self.el.v_cmd == 0:
                self.refresh_passes()
                ups = self.upcoming()
                if self.auto:
                    self.preposition()
            if ups:
                p = self.next_good() or ups[0]
                left = (p["rise"].tt - self.tr.ts.now().tt) * 86400
                tag = "[auto]" if self.auto else "[idle]"
                print(f"{tag} Спутник ниже горизонта (el {alt:.0f}°). Следующий пролёт через "
                      f"{fmt_dur(left)} (макс. высота {p['max_el']:.0f}°).")

    def run(self):
        last = time.monotonic()
        while not self.done:
            period = CAL_DT if self.mode == "calibrate" else CONTROL_DT
            timeout = max(0.0, period - (time.monotonic() - last))
            ready, _, _ = select.select([sys.stdin], [], [], timeout)
            if ready:
                line = sys.stdin.readline()
                if line == "":  # EOF (например, запуск без терминала) — не выходим, если идёт автомат
                    if self.auto:
                        time.sleep(CONTROL_DT)
                    else:
                        break
                else:
                    self.handle(line)
            now = time.monotonic()
            if now - last >= period:
                dt, last = now - last, now
                self.control_step(min(dt, 0.5))


HELP_OWN = """Режим "свой сигнал" - команды:
  Enter / rx  запустить приём и расшифровку (запускается сам при старте)
  s           остановить приём
  last        последние принятые сообщения
  goto AZ EL  навести антенну вручную (приём продолжается)
  home        вернуть антенну на север / вертикально вверх
  cal [az|el] автокалибровка по концевикам
  q           выход (если антенну двигали - сначала вернуть в исходное положение)
  h           справка"""


class OwnApp(App):
    """Режим "свой сигнал": SDR -> LiveDecoder (отдельный поток) + ручное наведение антенны.
    Расшифровка идёт в своём потоке и не зависит от цикла управления двигателями."""

    def __init__(self, az_axis, el_axis, recorder, decoder, az_switch=None, el_switch=None):
        super().__init__(None, az_axis, el_axis, None, None, recorder,
                         az_switch=az_switch, el_switch=el_switch)
        self.dec = decoder
        self.dec.on_message = self.messages_add
        self.messages = deque(maxlen=20)
        self.moved = False
        self.t_stat = time.monotonic()

    # внутренние вызовы базового App (goto, calibrate) не должны трогать приём
    def rec_start(self):
        pass

    def rec_stop(self):
        pass

    def messages_add(self, info):
        self.messages.append(info)

    def rx_start(self):
        if self.dec.active:
            print("Приём уже идёт.")
            return
        self.dec.start()                # сначала декодер, потом поток IQ
        if not self.rec.start():
            self.dec.stop()
            return
        print("Приём и расшифровка запущены (433.92 МГц). Жду сообщений...")

    def rx_stop(self):
        self.rec.stop()
        self.dec.stop()

    def goto(self, az, el, quit_after=False):
        az = min(max(az, AZ_MIN_DEG), AZ_MAX_DEG)
        el = min(max(el, EL_MIN_DEG), EL_MAX_DEG)
        self.mode, self.goal, self.quit_when_done = "goto", (az, el), quit_after
        self.moved = True

    def handle(self, line):
        cmd = line.strip().lower()
        if self.mode == "calibrate":
            if cmd in ("s", "stop"):
                self.abort_calibration()
            elif cmd in ("h", "help", "?"):
                print(HELP_OWN)
            else:
                print("Идёт калибровка - доступны только s (прервать) и h. Ctrl+C - аварийный выход.")
            return
        if cmd in ("", "rx", "r"):
            self.rx_start()
        elif cmd in ("s", "stop"):
            self.rx_stop()
        elif cmd in ("last", "l"):
            if not self.messages:
                print("Сообщений пока нет.")
            for m in self.messages:
                print(f"  [{time.strftime('%H:%M:%S', time.localtime(m['t']))}] id={m['id']}: {m['text']}")
        elif cmd == "home":
            self.goto(AZ_HOME_DEG, EL_HOME_DEG)
            print("Возврат в исходное положение.")
        elif cmd.startswith("goto"):
            try:
                _, a, e = cmd.split()
                self.goto(float(a), float(e))
                print(f"Наведение в az {self.goal[0]:.1f}°, el {self.goal[1]:.1f}°.")
            except ValueError:
                print("Формат: goto <азимут°> <высота°>")
        elif cmd.startswith("cal"):
            parts = cmd.split()
            which = parts[1] if len(parts) > 1 else "all"
            if parts[0] in ("cal", "calibrate") and len(parts) <= 2 and which in ("all", "az", "el"):
                self.calibrate(which)
            else:
                print("Формат: cal [az|el]")
        elif cmd in ("q", "quit", "exit"):
            if self.moved:
                self.goto(AZ_HOME_DEG, EL_HOME_DEG, quit_after=True)
                print("Возвращаю антенну в исходное положение и выхожу...")
            else:
                self.done = True
        elif cmd in ("h", "help", "?"):
            print(HELP_OWN)
        else:
            print("Неизвестная команда. h - справка.")

    def control_step(self, dt):
        if self.rec:
            self.rec.check()
            if self.dec.active and not self.rec.active:
                self.dec.stop()         # rtl_sdr завершился сам - гасим и декодер
        if self.mode == "calibrate":
            self._calibration_step(dt)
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
        self.az.update(dt)
        self.el.update(dt)
        if self.dec.active and time.monotonic() - self.t_stat >= 30.0:
            self.t_stat = time.monotonic()
            drop = f", пропущено блоков {self.dec.dropped} (декодер не успевает!)" if self.dec.dropped else ""
            print(f"[rx] принято сообщений: {self.dec.count}, принято {self.rec.bytes_written / 1e6:.0f} МБ IQ{drop}")


# ================================================================ ЗАПУСК

def ask_float(prompt, lo, hi):
    while True:
        try:
            v = float(input(prompt).replace(",", "."))
            if lo <= v <= hi:
                return v
        except ValueError:
            pass
        print(f"Введите число от {lo} до {hi}.")


def load_satellites(path=SATELLITES_FILE):
    """Читает каталог спутников из JSON: {ключ: {name, norad, freq_mhz, note}}.
    Некорректные записи пропускаются с сообщением, остальные работают."""
    try:
        with open(path, encoding="utf-8") as f:
            raw = json.load(f)
    except FileNotFoundError:
        print(f"Нет файла {os.path.basename(path)} - каталог пуст (можно ввести NORAD вручную).")
        return {}
    except (OSError, ValueError) as e:
        sys.exit(f"Не удалось прочитать {path}: {e}")
    catalog = {}
    for key, s in raw.items():
        try:
            norad, freq = int(s["norad"]), float(s["freq_mhz"])
            if not FREQ_MIN_MHZ <= freq <= FREQ_MAX_MHZ:
                raise ValueError(f"частота {freq} МГц вне {FREQ_MIN_MHZ:.0f}-{FREQ_MAX_MHZ:.0f}")
            catalog[key] = dict(name=str(s.get("name", key)), norad=norad,
                                freq_mhz=freq, note=str(s.get("note", "")))
        except (KeyError, TypeError, ValueError) as e:
            print(f"!!! {os.path.basename(path)}: запись '{key}' пропущена ({e})")
    return catalog


def choose_satellite(args, satellites):
    """Возвращает dict(name, norad, freq_mhz, prefix): из каталога, по --norad или из меню."""
    if args.norad is not None:
        target = dict(name=f"NORAD {args.norad}", norad=args.norad, freq_mhz=None,
                      prefix=f"sat{args.norad}")
    else:
        key = args.sat
        if key is None:
            keys = list(satellites)
            if sys.stdin.isatty():
                print("Выберите спутник:")
                for i, k in enumerate(keys, 1):
                    s = satellites[k]
                    print(f"  {i}. {s['name']}  (NORAD {s['norad']}, {s['freq_mhz']:.3f} МГц) - {s['note']}")
                print("  0. Другой спутник (ввести NORAD ID и частоту)")
                n = int(ask_float("Номер: ", 0, len(keys)))
                key = keys[n - 1] if n else None
            else:
                if not keys:
                    sys.exit("Спутник не указан, а каталог пуст (--sat, --norad или satellites.json).")
                key = keys[0]
                print(f"Спутник не указан - беру '{key}' (--sat или --norad, чтобы выбрать другой).")
        if key is None:          # пункт 0 меню: свой спутник
            norad = int(ask_float("NORAD ID спутника: ", 1, 999999))
            target = dict(name=f"NORAD {norad}", norad=norad, freq_mhz=None, prefix=f"sat{norad}")
        else:
            target = dict(satellites[key], prefix=key)
    # переопределения из командной строки
    if args.freq is not None:
        target["freq_mhz"] = args.freq
    if target["freq_mhz"] is None:
        target["freq_mhz"] = ask_float(f"Частота приёма, МГц ({FREQ_MIN_MHZ:.0f}-{FREQ_MAX_MHZ:.0f}): ",
                                         FREQ_MIN_MHZ, FREQ_MAX_MHZ)
    if not FREQ_MIN_MHZ <= target["freq_mhz"] <= FREQ_MAX_MHZ:
        sys.exit(f"Частота {target['freq_mhz']:.3f} МГц вне рабочего диапазона "
                 f"{FREQ_MIN_MHZ:.0f}-{FREQ_MAX_MHZ:.0f} МГц.")
    return target


def choose_mode(args):
    """'own' - принимать и расшифровывать свой сигнал, 'sat' - следить за спутником."""
    if args.own:
        return "own"
    if args.sat or args.norad is not None or not sys.stdin.isatty():
        return "sat"
    print("Режим работы:")
    print("  1. Слежение за спутником и запись сигнала")
    print(f"  2. Приём и расшифровка своего сигнала (Pico + CC1101, {OWN_FREQ_MHZ:.2f} МГц)")
    return "own" if int(ask_float("Номер: ", 1, 2)) == 2 else "sat"


def make_axes():
    GPIO.setmode(GPIO.BCM)
    az_axis = Axis("Азимут", Stepper("Двигатель 1", **AZ_MOTOR), AZ_GEAR, AZ_INVERT,
                   AZ_MIN_DEG, AZ_MAX_DEG, AZ_HOME_DEG)
    el_axis = Axis("Высота", Stepper("Двигатель 2", **EL_MOTOR), EL_GEAR, EL_INVERT,
                   EL_MIN_DEG, EL_MAX_DEG, EL_HOME_DEG)
    return az_axis, el_axis, Switch(**AZ_SWITCH), Switch(**EL_SWITCH)


def run_own(args):
    freq = args.freq if args.freq is not None else OWN_FREQ_MHZ
    if not FREQ_MIN_MHZ <= freq <= FREQ_MAX_MHZ:
        sys.exit(f"Частота {freq:.3f} МГц вне рабочего диапазона {FREQ_MIN_MHZ:.0f}-{FREQ_MAX_MHZ:.0f} МГц.")
    if shutil.which("rtl_sdr") is None:
        sys.exit("Не найден rtl_sdr (sudo apt install rtl-sdr).")
    gain = args.gain if args.gain is not None else OWN_GAIN_DB
    os.makedirs(args.rec_dir, exist_ok=True)

    recorder = SdrRecorder(freq * 1e6, gain, args.ppm, args.rec_dir, args.device,
                           prefix="own", save=args.save_iq)
    # сигнал лежит в записи на -offset Гц от центра (SDR настроен на сигнал + offset)
    decoder = LiveDecoder(shift_hz=-recorder.offset_hz,
                          log_path=os.path.join(args.rec_dir, "own_messages.txt"), verbose=args.verbose)
    recorder.add_sink(decoder.feed)
    print(f"Режим: свой сигнал, {freq:.4f} МГц, усиление {gain} дБ; "
          f"запись IQ в файл: {'да' if args.save_iq else 'нет (--save-iq)'}; "
          f"принятые сообщения дублируются в {args.rec_dir}/own_messages.txt")

    az_axis, el_axis, az_switch, el_switch = make_axes()
    app = OwnApp(az_axis, el_axis, recorder, decoder, az_switch, el_switch)
    try:
        app.rx_start()
        print(HELP_OWN)
        if args.cal:
            app.calibrate()
        app.run()
    except KeyboardInterrupt:
        print("\nАварийная остановка.")
    finally:
        app.rx_stop()
        az_axis.stop()
        el_axis.stop()
        if app.moved or args.cal:
            print(f"Последнее положение антенны: az {az_axis.pos:.1f}°, el {el_axis.pos:.1f}° "
                  f"(при следующем запуске выполните 'cal' или поставьте её на север и вертикально вверх!)")
        GPIO.cleanup()


def main():
    satellites = load_satellites()
    ap = argparse.ArgumentParser(description="Слежение антенны за спутником и запись сигнала RTL-SDR")
    ap.add_argument("--lat", type=float, help="широта, ° (север +)")
    ap.add_argument("--lon", type=float, help="долгота, ° (восток +)")
    ap.add_argument("--alt", type=float, help="высота над уровнем моря, м")
    ap.add_argument("--sat", choices=list(satellites),
                    help="спутник из каталога (без --sat и --norad показывается меню)")
    ap.add_argument("--norad", type=int, help="NORAD ID любого другого спутника (вместо --sat)")
    ap.add_argument("--tle", help="файл с TLE (по умолчанию tle_<NORAD>.tle)")
    ap.add_argument("--freq", type=float, help="частота приёма, МГц (по умолчанию из каталога)")
    ap.add_argument("--own", action="store_true",
                    help="режим 'свой сигнал': принять и расшифровать передачу Pico + CC1101 (433.92 МГц)")
    ap.add_argument("--save-iq", action="store_true", help="в режиме --own дополнительно писать IQ в файл .cu8")
    ap.add_argument("-v", "--verbose", action="store_true", help="в режиме --own печатать каждый принятый пакет")
    ap.add_argument("--gain", type=float, default=None,
                    help=f"усиление RTL-SDR, дБ (-1 = авто); по умолчанию {SDR_GAIN_DB:g} для спутника, "
                         f"{OWN_GAIN_DB:g} для --own")
    ap.add_argument("--ppm", type=int, default=0, help="поправка частоты RTL-SDR, ppm")
    ap.add_argument("--device", type=int, default=0, help="номер RTL-SDR (если их несколько)")
    ap.add_argument("--rec-dir", default=REC_DIR, help="папка для записей")
    ap.add_argument("--no-rec", action="store_true", help="не записывать сигнал")
    ap.add_argument("--auto", action="store_true", help="сразу включить автоматический режим")
    ap.add_argument("--cal", action="store_true", help="сразу после запуска откалибровать антенну по концевикам")
    ap.add_argument("--auto-min-el", type=float, default=AUTO_MIN_MAX_EL_DEG,
                    help="автомат берёт пролёты с макс. высотой не ниже, ° (по умолчанию 30)")
    args = ap.parse_args()
    if args.sat and args.norad is not None:
        ap.error("укажите либо --sat, либо --norad")
    if args.own and (args.sat or args.norad is not None):
        ap.error("--own нельзя сочетать с --sat/--norad")

    if GPIO is None:
        sys.exit("Не найдены RPi.GPIO / rpi_hardware_pwm — запускайте на Raspberry Pi.")

    if choose_mode(args) == "own":
        run_own(args)
        return

    target = choose_satellite(args, satellites)
    tle_path = args.tle or f"tle_{target['norad']}.tle"
    print(f"Спутник: {target['name']} (NORAD {target['norad']}), приём {target['freq_mhz']:.4f} МГц")

    lat = args.lat if args.lat is not None else ask_float("Широта, ° (север +): ", -90, 90)
    lon = args.lon if args.lon is not None else ask_float("Долгота, ° (восток +): ", -180, 180)
    alt = args.alt if args.alt is not None else ask_float("Высота над уровнем моря, м: ", -500, 9000)

    ts = load.timescale()
    observer = wgs84.latlon(lat, lon, elevation_m=alt)

    # TLE берём из файла; если файла нет или он старше 12 ч — пробуем скачать
    old = (not os.path.exists(tle_path)) or time.time() - os.path.getmtime(tle_path) > 12 * 3600
    if old:
        try:
            download_tle(tle_path, target["norad"])
            print("TLE скачан с CelestTrak.")
        except Exception as e:
            print(f"Не удалось скачать TLE ({e}).")
    if not os.path.exists(tle_path):
        sys.exit(f"Нет файла {tle_path}. Положите в него TLE спутника (2 или 3 строки) и запустите снова.")
    sat = load_sat(tle_path, ts)
    age = ts.now().tt - sat.epoch.tt
    print(f"TLE: {sat.name}, эпоха {sat.epoch.utc_strftime('%Y-%m-%d %H:%M')} UTC (возраст {age:.1f} сут.)")
    if age > TLE_MAX_AGE_WARN_DAYS:
        print("!!! TLE устарел — точность наведения упадёт. Команда 'u' скачает свежий.")
    print("Время берётся из системных часов Pi — убедитесь, что они синхронизированы (NTP).")

    recorder = None
    if not args.no_rec:
        gain = args.gain if args.gain is not None else SDR_GAIN_DB
        recorder = SdrRecorder(target["freq_mhz"] * 1e6, gain, args.ppm,
                               args.rec_dir, args.device, prefix=target["prefix"])
        if shutil.which("rtl_sdr") is None:
            print("!!! не найден rtl_sdr — запись работать не будет (sudo apt install rtl-sdr)")
        else:
            print(f"Запись IQ (.cu8): {target['freq_mhz']:.4f} МГц, папка {args.rec_dir}/")

    az_axis, el_axis, az_switch, el_switch = make_axes()

    app = App(Tracker(ts, sat, observer, AZ_MIN_DEG, AZ_MAX_DEG), az_axis, el_axis,
              tle_path, target["norad"], recorder, args.auto_min_el, az_switch, el_switch)
    try:
        print("Расчёт пролётов...")
        app.refresh_passes()
        print("Ближайшие пролёты:")
        app.print_next(3)
        print("\nИсходное положение: истинный север (az 0°), вертикально вверх (el 90°). "
              "Без команды 'cal' считается, что антенна уже стоит там.")
        print(HELP)
        if args.cal:
            app.auto_after_cal = args.auto
            app.calibrate()
        elif args.auto:
            app.toggle_auto()
        app.run()
    except KeyboardInterrupt:
        print("\nАварийная остановка.")
    finally:
        if recorder:
            recorder.stop()
        az_axis.stop()
        el_axis.stop()
        print(f"Последнее положение антенны: az {az_axis.pos:.1f}°, el {el_axis.pos:.1f}° "
              f"(при следующем запуске выполните 'cal' или поставьте её на север и вертикально вверх!)")
        GPIO.cleanup()


if __name__ == "__main__":
    main()
