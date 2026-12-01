"""
Слежение антенны за спутником + запись сигнала через RTL-SDR.

Файлы проекта:
  main.py      - настройки, App (режимы и команды), запуск   <- этот файл
  tracker.py   - двигатели (Stepper, Axis) и расчёт орбиты (Tracker, TLE)
  recorder.py  - запись сигнала (rtl_fm / rtl_sdr)
  decoder.py   - отдельная программа: WAV -> картинка -> отправка по сети

Предполагаем, что при запуске антенна смотрит на ИСТИННЫЙ север (az = 0) и параллельна земле (el = 0);
местоположение вводится вручную.

Спутник выбирается при запуске (меню) или аргументами:
  --sat iss | alferov      спутник из каталога SATELLITES (ниже, в настройках)
  --norad N [--freq МГц]   любой другой спутник по NORAD ID

Примеры:
  python3 main.py                                                    # меню выбора спутника
  python3 main.py --sat iss --lat 55.75 --lon 37.62 --alt 150
  python3 main.py --sat alferov --lat 55.75 --lon 37.62 --alt 150 --auto
  python3 main.py --norad 25544 --freq 145.8 --rec-mode wav          # свой спутник

Запись:
  wav - rtl_fm, узкополосная FM, WAV 48 кГц (SSTV, голос)
  iq  - rtl_sdr, сырые отсчёты .cu8 (цифровые сигналы, ручная обработка/доплер)
Частота и режим берутся из каталога; --freq и --rec-mode их переопределяют.
Файлы лежат в папке recordings/ (имя начинается с ключа спутника).
Картинку из WAV (SSTV) делает decoder.py.
"""

import argparse
import math
import os
import select
import shutil
import sys
import time

from skyfield.api import load, wgs84

from recorder import SdrRecorder, REC_DIR
from tracker import (GPIO, Stepper, Axis, Tracker, MIN_ELEVATION_DEG,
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
EL_INVERT = True   # True, если при "el растёт" антенна опускается

# допустимый диапазон углов в градусах
AZ_MIN_DEG, AZ_MAX_DEG = -360.0, 360.0
EL_MIN_DEG, EL_MAX_DEG = 0.0, 180.0

# наведение
CONTROL_DT = 0.1          # период цикла управления, с
LOCK_ERROR_DEG = 1.0      # ошибка наведения, считающаяся "наведено"

# автоматический режим: берём только пролёты с максимальной высотой не ниже этой
AUTO_MIN_MAX_EL_DEG = 30.0

# SDR
SDR_GAIN_DB = 40.0        # усиление, дБ (-1 = автоматическое)

# каталог спутников (выбор при запуске: меню или --sat <ключ>)
#   freq_mhz - частота приёма;  rec_mode: "wav" (rtl_fm, FM) или "iq" (rtl_sdr, сырой IQ)
SATELLITES = {
    "iss": dict(name="МКС (ISS)", norad=25544, freq_mhz=145.800, rec_mode="wav",
                note="SSTV/голос на 145.8; SSTV бывает только в дни событий ARISS"),
    "alferov": dict(name="239Alferov", norad=64891, freq_mhz=436.270, rec_mode="iq",
                    note="GFSK 9k6, телеметрия; нужна UHF-антенна, декодирование - gr-satellites"),
}
DEFAULT_SAT = "iss"       # если запуск без терминала и спутник не указан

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
  s           остановить сопровождение и запись (антенна остаётся на месте)
  auto        вкл/выкл АВТОМАТ: сама выставляет антенну, сопровождает и пишет каждый хороший пролёт
  pre         заранее выставить антенну в точку появления спутника в ближайшем пролёте
  n           список ближайших пролётов
  home        вернуть антенну на север / параллельно земле
  goto AZ EL  навести антенну в заданную точку (для калибровки), напр.: goto 90 20
  rec         вкл/выкл запись вручную (без сопровождения)
  u           скачать свежий TLE
  q           вернуть антенну в исходное положение и выйти (Ctrl+C — аварийный выход)"""


class App:
    def __init__(self, tracker, az_axis, el_axis, tle_path, norad, recorder=None,
                 auto_min_el=AUTO_MIN_MAX_EL_DEG):
        self.tr, self.az, self.el, self.tle_path = tracker, az_axis, el_axis, tle_path
        self.norad = norad
        self.rec = recorder
        self.auto_min_el = auto_min_el
        self.auto = False
        self.mode = "idle"
        self.goal = (0.0, 0.0)
        self.prev_az = 0.0
        self.locked = False
        self.quit_when_done = False
        self.done = False
        self.was_visible = None
        self.passes = []
        self.t_print = 0.0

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

    def start_tracking(self):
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
            self.goto(0.0, 0.0)
            print("Возврат в исходное положение (автомат выключен).")
        elif cmd.startswith("goto"):
            try:
                _, a, e = cmd.split()
                self.auto = False
                self.goto(float(a), float(e))
                print(f"Наведение в az {self.goal[0]:.1f}°, el {self.goal[1]:.1f}° (автомат выключен).")
            except ValueError:
                print("Формат: goto <азимут°> <высота°>")
        elif cmd == "rec":
            self.toggle_rec()
        elif cmd in ("u", "update"):
            self.update_tle()
        elif cmd in ("q", "quit", "exit"):
            self.auto = False
            self.goto(0.0, 0.0, quit_after=True)
            print("Возвращаю антенну в исходное положение и выхожу...")
        elif cmd in ("h", "help", "?"):
            print(HELP)
        else:
            print("Неизвестная команда. h — справка.")

    # цикл управления
    def control_step(self, dt):
        if self.rec:
            self.rec.check()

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
            timeout = max(0.0, CONTROL_DT - (time.monotonic() - last))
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
            if now - last >= CONTROL_DT:
                dt, last = now - last, now
                self.control_step(min(dt, 0.5))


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


def choose_satellite(args):
    """Возвращает dict(name, norad, freq_mhz, rec_mode, prefix): из каталога, по --norad или из меню."""
    if args.norad is not None:
        target = dict(name=f"NORAD {args.norad}", norad=args.norad, freq_mhz=None,
                      rec_mode="iq", prefix=f"sat{args.norad}")
    else:
        key = args.sat
        if key is None:
            keys = list(SATELLITES)
            if sys.stdin.isatty():
                print("Выберите спутник:")
                for i, k in enumerate(keys, 1):
                    s = SATELLITES[k]
                    print(f"  {i}. {s['name']}  (NORAD {s['norad']}, {s['freq_mhz']:.3f} МГц, "
                          f"запись {s['rec_mode']}) - {s['note']}")
                print("  0. Другой спутник (ввести NORAD ID и частоту)")
                n = int(ask_float("Номер: ", 0, len(keys)))
                key = keys[n - 1] if n else None
            else:
                key = DEFAULT_SAT
                print(f"Спутник не указан - беру '{key}' (--sat или --norad, чтобы выбрать другой).")
        if key is None:          # пункт 0 меню: свой спутник
            norad = int(ask_float("NORAD ID спутника: ", 1, 999999))
            target = dict(name=f"NORAD {norad}", norad=norad, freq_mhz=None,
                          rec_mode="iq", prefix=f"sat{norad}")
            mode = input("Режим записи wav/iq [iq]: ").strip().lower()
            if mode in ("wav", "iq"):
                target["rec_mode"] = mode
        else:
            target = dict(SATELLITES[key], prefix=key)
    # переопределения из командной строки
    if args.freq is not None:
        target["freq_mhz"] = args.freq
    if args.rec_mode is not None:
        target["rec_mode"] = args.rec_mode
    if target["freq_mhz"] is None:
        target["freq_mhz"] = ask_float("Частота приёма, МГц: ", 0.5, 6000)
    if not 24 <= target["freq_mhz"] <= 1766:
        print(f"!!! {target['freq_mhz']:.3f} МГц вне диапазона обычного RTL-SDR (примерно 24-1766 МГц) - "
              "запись, скорее всего, не получится.")
    return target


def main():
    ap = argparse.ArgumentParser(description="Слежение антенны за спутником и запись сигнала RTL-SDR")
    ap.add_argument("--lat", type=float, help="широта, ° (север +)")
    ap.add_argument("--lon", type=float, help="долгота, ° (восток +)")
    ap.add_argument("--alt", type=float, help="высота над уровнем моря, м")
    ap.add_argument("--sat", choices=list(SATELLITES),
                    help="спутник из каталога (без --sat и --norad показывается меню)")
    ap.add_argument("--norad", type=int, help="NORAD ID любого другого спутника (вместо --sat)")
    ap.add_argument("--tle", help="файл с TLE (по умолчанию tle_<NORAD>.tle)")
    ap.add_argument("--freq", type=float, help="частота приёма, МГц (по умолчанию из каталога)")
    ap.add_argument("--gain", type=float, default=SDR_GAIN_DB, help="усиление RTL-SDR, дБ (-1 = авто)")
    ap.add_argument("--ppm", type=int, default=0, help="поправка частоты RTL-SDR, ppm")
    ap.add_argument("--device", type=int, default=0, help="номер RTL-SDR (если их несколько)")
    ap.add_argument("--rec-mode", choices=["wav", "iq"],
                    help="wav = звук FM, iq = сырой IQ (по умолчанию из каталога)")
    ap.add_argument("--rec-dir", default=REC_DIR, help="папка для записей")
    ap.add_argument("--no-rec", action="store_true", help="не записывать сигнал")
    ap.add_argument("--auto", action="store_true", help="сразу включить автоматический режим")
    ap.add_argument("--auto-min-el", type=float, default=AUTO_MIN_MAX_EL_DEG,
                    help="автомат берёт пролёты с макс. высотой не ниже, ° (по умолчанию 30)")
    args = ap.parse_args()
    if args.sat and args.norad is not None:
        ap.error("укажите либо --sat, либо --norad")

    if GPIO is None:
        sys.exit("Не найдены RPi.GPIO / rpi_hardware_pwm — запускайте на Raspberry Pi.")

    target = choose_satellite(args)
    tle_path = args.tle or f"tle_{target['norad']}.tle"
    print(f"Спутник: {target['name']} (NORAD {target['norad']}), приём {target['freq_mhz']:.4f} МГц, "
          f"запись {target['rec_mode']}")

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
        recorder = SdrRecorder(target["freq_mhz"] * 1e6, args.gain, args.ppm, target["rec_mode"],
                               args.rec_dir, args.device, prefix=target["prefix"])
        exe = "rtl_fm" if target["rec_mode"] == "wav" else "rtl_sdr"
        if shutil.which(exe) is None:
            print(f"!!! не найден {exe} — запись работать не будет (sudo apt install rtl-sdr)")
        else:
            print(f"Запись: {target['freq_mhz']:.4f} МГц, режим {target['rec_mode']}, папка {args.rec_dir}/")

    GPIO.setmode(GPIO.BCM)
    az_axis = Axis("Азимут", Stepper("Двигатель 1", **AZ_MOTOR), AZ_GEAR, AZ_INVERT, AZ_MIN_DEG, AZ_MAX_DEG)
    el_axis = Axis("Высота", Stepper("Двигатель 2", **EL_MOTOR), EL_GEAR, EL_INVERT, EL_MIN_DEG, EL_MAX_DEG)

    app = App(Tracker(ts, sat, observer, AZ_MIN_DEG, AZ_MAX_DEG), az_axis, el_axis,
              tle_path, target["norad"], recorder, args.auto_min_el)
    try:
        print("Расчёт пролётов...")
        app.refresh_passes()
        print("Ближайшие пролёты:")
        app.print_next(3)
        print("\nПредполагается: антенна на истинный север (az 0°), параллельно земле (el 0°).")
        print(HELP)
        if args.auto:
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
              f"(при следующем запуске она должна стоять на севере, el 0°!)")
        GPIO.cleanup()


if __name__ == "__main__":
    main()
