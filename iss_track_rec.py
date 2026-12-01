"""
Слежение антенны за МКС + запись сигнала через RTL-SDR.

Предполагаем, что при запуске антенна смотрит на ИСТИННЫЙ север (az = 0) и параллельна земле (el = 0);
местоположение вводится вручную.

Примеры:
  python3 iss_tracker_rec.py --lat 55.75 --lon 37.62 --alt 150
  python3 iss_tracker_rec.py --lat 55.75 --lon 37.62 --alt 150 --auto        # полный автомат
  python3 iss_tracker_rec.py --lat 55.75 --lon 37.62 --alt 150 --rec-mode iq # писать сырой IQ

Запись:
  wav (по умолчанию) - rtl_fm, узкополосная FM, WAV 48 кГц -> сразу в SSTV-декодер
  iq                 - rtl_sdr, сырые отсчёты .cu8 (для ручной обработки/доплера)
Файлы лежат в папке recordings/. Нужен пакет:  sudo apt install rtl-sdr

Картинка из WAV:  pip install sstv ;  sstv -d recordings/iss_XXXX.wav result.png   (или QSSTV)
"""

import argparse
import math
import os
import select
import shutil
import subprocess
import sys
import threading
import time
import urllib.request
import wave

import numpy as np
from skyfield.api import EarthSatellite, load, wgs84

from rpi_hardware_pwm import HardwarePWM
import RPi.GPIO as GPIO


# драйверы/двигатели
STEPS_PER_REV = 200 * 32        # 200 шагов * микрошаг 1/32
MAX_RPM = 60                    # предел скорости вала двигателя
ACCEL_RPM_PER_S = 10.0          # макс. ускорение вала, об/мин в секунду.
MIN_HZ = 0.1                    # ниже этого аппаратный ШИМ не работает -> стоп

AZ_MOTOR = dict(pwm_channel=0, dir_pin=27)   # двигатель 1 = азимут (STEP = GPIO 18)
EL_MOTOR = dict(pwm_channel=1, dir_pin=22)   # двигатель 2 = угол места (STEP = GPIO 19)

AZ_GEAR = 60.0    # оборотов вала двигателя на 1 оборот антенны по азимуту
EL_GEAR = 60.0    # то же по углу места
AZ_INVERT = False   # True, если при "az растёт" антенна едет против часовой
EL_INVERT = False   # True, если при "el растёт" антенна опускается

# допустимый диапазон углов в градусах
AZ_MIN_DEG, AZ_MAX_DEG = -360.0, 360.0
EL_MIN_DEG, EL_MAX_DEG = 0.0, 180.0

# наведение
MIN_ELEVATION_DEG = 10.0  # спутник "виден", если выше этого угла
CONTROL_DT = 0.1          # период цикла управления, с
KP = 3.0                  # коэффициент П-регулятора, 1/с
LOCK_ERROR_DEG = 1.0      # ошибка наведения

# автоматический режим: берём только пролёты с максимальной высотой не ниже этой
AUTO_MIN_MAX_EL_DEG = 10.0

# --- SDR ---
SDR_FREQ_MHZ = 145.800    # частота SSTV с МКС
SDR_GAIN_DB = 40.0        # усиление, дБ (-1 = автоматическое)
AUDIO_RATE = 48000        # частота WAV, Гц
IQ_RATE = 250000          # частота IQ, Гц
REC_DIR = "recordings"

# --- TLE ---
TLE_URL = "https://celestrak.org/NORAD/elements/gp.php?CATNR=25544&FORMAT=TLE"
TLE_MAX_AGE_WARN_DAYS = 3.0


def rpm_to_hz(rpm):
    return rpm * STEPS_PER_REV / 60

def real_hz(hz):
    period_ns = int(1e9 / hz) // 10 * 10
    return 1e9 / period_ns

def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


class SdrRecorder:
    """Запускает rtl_fm / rtl_sdr и пишет результат в файл (в отдельном потоке)."""

    def __init__(self, freq_hz, gain, ppm=0, mode="wav", out_dir=REC_DIR, device=0):
        self.freq_hz, self.gain, self.ppm = int(freq_hz), gain, ppm
        self.mode, self.out_dir, self.device = mode, out_dir, device
        self.proc = None
        self.thread = None
        self.path = None
        self.bytes_written = 0
        self._stop = threading.Event()
        self._log = None

    @property
    def active(self):
        return self.proc is not None

    def _command(self):
        common = ["-d", str(self.device), "-f", str(self.freq_hz), "-p", str(self.ppm)]
        if self.gain is not None and self.gain >= 0:
            common += ["-g", str(self.gain)]
        if self.mode == "wav":
            # -s ширина канала, -r частота звука, -l 0 без шумоподавителя, -E dc убрать постоянную составляющую
            return ["rtl_fm"] + common + ["-M", "fm", "-s", "24000", "-r", str(AUDIO_RATE),
                                          "-l", "0", "-E", "dc", "-"]
        return ["rtl_sdr"] + common + ["-s", str(IQ_RATE), "-"]

    def start(self):
        if self.active:
            return True
        exe = "rtl_fm" if self.mode == "wav" else "rtl_sdr"
        if shutil.which(exe) is None:
            print(f"!!! запись невозможна: не найден {exe} (sudo apt install rtl-sdr)")
            return False
        os.makedirs(self.out_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%SZ", time.gmtime())
        base = os.path.join(self.out_dir, f"iss_{stamp}")
        self.path = base + (".wav" if self.mode == "wav" else ".cu8")
        self.bytes_written = 0
        self._stop.clear()

        cmd = self._command()
        self._log = open(base + ".log", "w")
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=self._log, bufsize=0)
        except OSError as e:
            print(f"!!! не удалось запустить {exe}: {e}")
            self._log.close()
            self.proc = None
            return False

        with open(base + ".txt", "w") as f:
            f.write(f"start_utc={stamp}\nmode={self.mode}\nfreq_hz={self.freq_hz}\n"
                    f"sample_rate={AUDIO_RATE if self.mode == 'wav' else IQ_RATE}\n"
                    f"gain={self.gain}\nppm={self.ppm}\ncmd={' '.join(cmd)}\n")

        self.thread = threading.Thread(target=self._pump, daemon=True)
        self.thread.start()
        print(f"Запись начата: {self.path} ({self.freq_hz / 1e6:.4f} МГц, режим {self.mode})")
        return True

    def _pump(self):
        out = None
        try:
            if self.mode == "wav":
                out = wave.open(self.path, "wb")
                out.setnchannels(1)
                out.setsampwidth(2)          # rtl_fm отдаёт int16 little-endian
                out.setframerate(AUDIO_RATE)
                write = out.writeframes
            else:
                out = open(self.path, "wb")
                write = out.write
            while not self._stop.is_set():
                chunk = self.proc.stdout.read(16384)
                if not chunk:
                    break
                if self.mode == "wav" and len(chunk) % 2:
                    chunk = chunk[:-1]
                write(chunk)
                self.bytes_written += len(chunk)
        except Exception as e:
            print(f"!!! ошибка записи: {e}")
        finally:
            if out is not None:
                out.close()

    def stop(self):
        if not self.active:
            return
        self._stop.set()
        proc, self.proc = self.proc, None
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
        if self.thread:
            self.thread.join(timeout=3)
        if self._log:
            self._log.close()
        print(f"Запись остановлена: {self.path} ({self.bytes_written / 1e6:.1f} МБ)")
        if self.bytes_written == 0:
            print("!!! файл пустой — смотрите .log рядом с записью (RTL-SDR занят/не найден?)")

    def check(self):
        # сообщает, если rtl_fm/rtl_sdr неожиданно завершился
        if self.proc is not None and self.proc.poll() is not None:
            print(f"!!! процесс SDR завершился (код {self.proc.returncode}), запись прервана")
            self.stop()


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
        # rpm > 0: вперёд, rpm < 0: назад, 0: остановка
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
        # target=None => просто плавно остановиться.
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
    parse_tle(text)  # проверка формата до записи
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
        # (высота°, азимут°, дальность км, скорость az °/с, скорость el °/с) — центральная разность ±0.5 с.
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
    def __init__(self, tracker, az_axis, el_axis, tle_path, recorder=None,
                 auto_min_el=AUTO_MIN_MAX_EL_DEG):
        self.tr, self.az, self.el, self.tle_path = tracker, az_axis, el_axis, tle_path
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
                print(f"Наведение в az {float(a):.1f}°, el {float(e):.1f}° (автомат выключен).")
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
    ap = argparse.ArgumentParser(description="Слежение антенны за МКС и запись сигнала RTL-SDR")
    ap.add_argument("--lat", type=float, help="широта, ° (север +)")
    ap.add_argument("--lon", type=float, help="долгота, ° (восток +)")
    ap.add_argument("--alt", type=float, help="высота над уровнем моря, м")
    ap.add_argument("--tle", default="iss.tle", help="файл с TLE (2 или 3 строки)")
    ap.add_argument("--freq", type=float, default=SDR_FREQ_MHZ, help="частота приёма, МГц (по умолчанию 145.800)")
    ap.add_argument("--gain", type=float, default=SDR_GAIN_DB, help="усиление RTL-SDR, дБ (-1 = авто)")
    ap.add_argument("--ppm", type=int, default=0, help="поправка частоты RTL-SDR, ppm")
    ap.add_argument("--device", type=int, default=0, help="номер RTL-SDR (если их несколько)")
    ap.add_argument("--rec-mode", choices=["wav", "iq"], default="wav", help="wav = звук FM, iq = сырой IQ")
    ap.add_argument("--rec-dir", default=REC_DIR, help="папка для записей")
    ap.add_argument("--no-rec", action="store_true", help="не записывать сигнал")
    ap.add_argument("--auto", action="store_true", help="сразу включить автоматический режим")
    ap.add_argument("--auto-min-el", type=float, default=AUTO_MIN_MAX_EL_DEG,
                    help="автомат берёт пролёты с макс. высотой не ниже, ° (по умолчанию 30)")
    args = ap.parse_args()

    lat = args.lat if args.lat is not None else ask_float("Широта, ° (север +): ", -90, 90)
    lon = args.lon if args.lon is not None else ask_float("Долгота, ° (восток +): ", -180, 180)
    alt = args.alt if args.alt is not None else ask_float("Высота над уровнем моря, м: ", -500, 9000)

    ts = load.timescale()
    observer = wgs84.latlon(lat, lon, elevation_m=alt)

    # TLE берём из файла; если файла нет или он старше 12 ч — пробуем скачать
    old = (not os.path.exists(args.tle)) or time.time() - os.path.getmtime(args.tle) > 12 * 3600
    if old:
        try:
            download_tle(args.tle)
            print("TLE скачан с CelestTrak.")
        except Exception as e:
            print(f"Не удалось скачать TLE ({e}).")
    if not os.path.exists(args.tle):
        sys.exit(f"Нет файла {args.tle}. Положите в него TLE спутника (2 или 3 строки) и запустите снова.")
    sat = load_sat(args.tle, ts)
    age = ts.now().tt - sat.epoch.tt
    print(f"TLE: {sat.name}, эпоха {sat.epoch.utc_strftime('%Y-%m-%d %H:%M')} UTC (возраст {age:.1f} сут.)")
    if age > TLE_MAX_AGE_WARN_DAYS:
        print("!!! TLE устарел — точность наведения упадёт. Команда 'u' скачает свежий.")
    print("Время берётся из системных часов Pi — убедитесь, что они синхронизированы (NTP).")

    recorder = None
    if not args.no_rec:
        recorder = SdrRecorder(args.freq * 1e6, args.gain, args.ppm, args.rec_mode,
                               args.rec_dir, args.device)
        exe = "rtl_fm" if args.rec_mode == "wav" else "rtl_sdr"
        if shutil.which(exe) is None:
            print(f"!!! не найден {exe} — запись работать не будет (sudo apt install rtl-sdr)")
        else:
            print(f"Запись: {args.freq:.4f} МГц, режим {args.rec_mode}, папка {args.rec_dir}/")

    GPIO.setmode(GPIO.BCM)
    az_axis = Axis("Азимут", Stepper("Двигатель 1", **AZ_MOTOR), AZ_GEAR, AZ_INVERT, AZ_MIN_DEG, AZ_MAX_DEG)
    el_axis = Axis("Высота", Stepper("Двигатель 2", **EL_MOTOR), EL_GEAR, EL_INVERT, EL_MIN_DEG, EL_MAX_DEG)

    app = App(Tracker(ts, sat, observer), az_axis, el_axis, args.tle, recorder, args.auto_min_el)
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
