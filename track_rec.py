"""
предполагаем, что при запуске антенна смотрит на ИСТИННЫЙ север (az = 0) и параллельна земле (el = 0);
местоположение вводится вручную.

python3 iss_tracker.py --lat 55.75 --lon 37.62 --alt 150 --client 10.0.0.2
(без --lat/--lon/--alt координаты спросит программа)

Приём RTL-SDR работает независимо от наведения антенны: радио и SSTV можно
включать и выключать в любой момент, с сопровождением спутника и без него.

Зависимости для приёма:
  sudo apt install python3-numpy python3-scipy librtlsdr0 ffmpeg
  pip install pyrtlsdr --break-system-packages
"""

import argparse
import math
import os
import select
import socket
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

# SDR-часть необязательна: без неё программа работает как обычный трекер
try:
    from scipy import signal as dsp
    from rtlsdr import RtlSdr
    SDR_AVAILABLE = True
except ImportError as _e:
    SDR_AVAILABLE = False
    SDR_IMPORT_ERROR = str(_e)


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
MIN_ELEVATION_DEG = 20.0  # спутник "виден", если выше этого угла
CONTROL_DT = 0.1          # период цикла управления, с
KP = 3.0                  # коэффициент П-регулятора, 1/с
LOCK_ERROR_DEG = 1.0      # ошибка наведения

# --- TLE ---
TLE_URL = "https://celestrak.org/NORAD/elements/gp.php?CATNR=25544&FORMAT=TLE"
TLE_MAX_AGE_WARN_DAYS = 3.0

# --- SDR ---
ISS_FREQ = 145.800e6        # частота SSTV МКС, Гц
DEFAULT_FM = 101.7e6        # радиостанция по умолчанию, Гц
SDR_PPM = 0                 # поправка кварца донгла, ppm
SDR_GAIN = {"radio": 30, "sstv": 40}   # дБ или "auto"
SDR_FS = 240_000            # частота дискретизации SDR, Гц
SDR_BLOCK = 12_800          # ~0.05 с; ОБЯЗАТЕЛЬНО кратно 256 (требование USB-чтения) и 5 (децимация)
AUDIO_FS = 48_000
SSTV_OFFSET = 40e3          # уводим сигнал от DC-пика донгла
STREAM_PORT = 5004          # UDP-порт для потока радио
LIGHT_SPEED = 299_792_458.0


def rpm_to_hz(rpm):
    return rpm * STEPS_PER_REV / 60

def real_hz(hz):
    period_ns = int(1e9 / hz) // 10 * 10
    return 1e9 / period_ns

def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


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
    parse_tle(text) # проверка формата до записи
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

    def doppler_hz(self, f0, t=None):
        # сдвиг принимаемой частоты относительно f0, Гц (+ при сближении, − при удалении)
        if t is None:
            t = self.ts.now()
        tt = self.ts.tt_jd(t.tt + np.array([-0.5, 0.5]) / 86400.0)
        _, _, dist = self._altaz(tt)
        range_rate = (dist[1] - dist[0]) * 1000.0     # м/с, > 0 — удаляется
        return -f0 * range_rate / LIGHT_SPEED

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


# ======================= ПРИЁМ RTL-SDR =======================

class Fir:
    """КИХ-фильтр с сохранением состояния между блоками."""
    def __init__(self, taps):
        self.b, self.zi = taps, None

    def run(self, x):
        if self.zi is None:
            self.zi = np.zeros(len(self.b) - 1, dtype=x.dtype)
        y, self.zi = dsp.lfilter(self.b, 1.0, x, zi=self.zi)
        return y


class Demod:
    def __init__(self, mode):
        self.mode = mode
        self.prev = 0j
        if mode == "sstv":
            self.chan = Fir(dsp.firwin(81, 10e3, fs=SDR_FS))            # канал ±10 кГц
            self.audio = Fir(dsp.firwin(101, 3400, fs=AUDIO_FS))        # SSTV: 1.2-2.3 кГц
        else:
            self.chan = Fir(dsp.firwin(33, 100e3, fs=SDR_FS))           # WFM канал
            self.audio = Fir(dsp.firwin(101, 15e3, fs=SDR_FS))
            a = np.exp(-1.0 / (AUDIO_FS * 50e-6))                       # деэмфазис 50 мкс
            self.de_b, self.de_a, self.de_zi = [1 - a], [1, -a], np.zeros(1)

    def _fm(self, x, fs, dev):
        x = np.concatenate(([self.prev], x))
        self.prev = x[-1]
        return np.angle(x[1:] * np.conj(x[:-1])) * fs / (2 * np.pi * dev)

    def process(self, iq):
        iq = iq.astype(np.complex128)
        if self.mode == "sstv":
            x = self.chan.run(iq)[::5]                                  # 240k -> 48k
            a = self.audio.run(self._fm(x, AUDIO_FS, 5000))
        else:
            x = self.chan.run(iq)
            a = self.audio.run(self._fm(x, SDR_FS, 75000))[::5]         # 240k -> 48k
            a, self.de_zi = dsp.lfilter(self.de_b, self.de_a, a, zi=self.de_zi)
        return (np.clip(a * 0.8, -1, 1) * 32767).astype(np.int16)


class FfmpegSink:
    """Радио -> MP3 в MPEG-TS по UDP. Слушать: ffplay udp://@:5004"""
    def __init__(self, client_ip):
        dest = f"udp://{client_ip}:{STREAM_PORT}?pkt_size=1316"
        self.p = subprocess.Popen(
            ["ffmpeg", "-loglevel", "error", "-f", "s16le", "-ar", str(AUDIO_FS),
             "-ac", "1", "-i", "-", "-c:a", "libmp3lame", "-b:a", "96k",
             "-f", "mpegts", dest],
            stdin=subprocess.PIPE)
        print(f"Звук идёт на {client_ip}:{STREAM_PORT} (на ПК: ffplay udp://@:{STREAM_PORT})")

    def write(self, pcm):
        try:
            self.p.stdin.write(pcm.tobytes())
        except (BrokenPipeError, ValueError):
            pass

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=5)
        except Exception:
            self.p.kill()


class RawUdpSink:
    """Радио -> сырой PCM (s16le, 48 кГц, моно) по UDP. Минимальная задержка."""
    CHUNK = 1440                                    # байт на датаграмму (< MTU)

    def __init__(self, client_ip):
        self.addr = (client_ip, STREAM_PORT)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        print(f"Звук (PCM) идёт на {client_ip}:{STREAM_PORT}")

    def write(self, pcm):
        b = pcm.tobytes()
        for i in range(0, len(b), self.CHUNK):
            try:
                self.s.sendto(b[i:i + self.CHUNK], self.addr)
            except OSError:
                pass

    def close(self):
        self.s.close()


class WavSink:
    def __init__(self):
        self.name = time.strftime("iss_%Y%m%d_%H%M%S.wav")
        self.w = wave.open(self.name, "wb")
        self.w.setnchannels(1)
        self.w.setsampwidth(2)
        self.w.setframerate(AUDIO_FS)
        print(f"Запись SSTV в {self.name} (~5.5 МБ в минуту; 'rx off' — остановить)")

    def write(self, pcm):
        self.w.writeframes(pcm.tobytes())

    def close(self):
        self.w.close()
        print(f"Файл {self.name} закрыт. Декодирование: sstv -d {self.name} -o img.png")


class Receiver(threading.Thread):
    """Приёмник в отдельном потоке. Не зависит от режима наведения антенны.
    Допплер для SSTV берётся из трекера, даже если антенна не сопровождает спутник."""

    def __init__(self, doppler_fn, client_ip, stream="raw"):
        super().__init__(daemon=True)
        self.doppler_fn = doppler_fn
        self.client_ip = client_ip
        self.stream = stream
        self.sdr = None
        self.n = np.arange(SDR_BLOCK)
        self.mode = self.sink = self.demod = None
        self.freq = 0.0
        self.offset = 0.0
        self.phase = 0.0
        self.dop = 0.0
        self._t_dop = 0.0
        self._req = None
        self._lock = threading.Lock()
        self._quit = False

    def request(self, mode, freq=None):
        with self._lock:
            self._req = (mode, freq)

    def quit(self):
        self._quit = True

    def _open_sdr(self):
        if self.sdr is None:
            self.sdr = RtlSdr()
            self.sdr.sample_rate = SDR_FS
            if SDR_PPM:
                self.sdr.freq_correction = SDR_PPM

    def _nearest_gain(self, g):
        # у разных тюнеров свой набор усилений (у FC0012 всего 5 значений) — берём ближайшее
        if g == "auto":
            return g
        gains = [x / 10.0 for x in self.sdr.get_gains()]
        return min(gains, key=lambda x: abs(x - g)) if gains else g

    def _stop_mode(self):
        if self.sink:
            self.sink.close()
        self.sink = self.demod = self.mode = None

    def _apply(self, mode, freq):
        self._stop_mode()
        if mode is None:
            print("Приём выключен.")
            return
        try:
            self._open_sdr()
            self.freq = freq or (ISS_FREQ if mode == "sstv" else DEFAULT_FM)
            self.offset = SSTV_OFFSET if mode == "sstv" else 0.0
            self.sdr.center_freq = self.freq - self.offset
            self.sdr.gain = self._nearest_gain(SDR_GAIN[mode])
            self.demod = Demod(mode)
            self.phase = 0.0
            self._t_dop = 0.0
            self.sdr.read_samples(SDR_BLOCK)       # выбросить блок после перестройки
            if mode == "sstv":
                self.sink = WavSink()
            elif self.stream == "mp3":
                self.sink = FfmpegSink(self.client_ip)
            else:
                self.sink = RawUdpSink(self.client_ip)
            self.mode = mode
            print(f"Приём: {mode}, {self.freq / 1e6:.4f} МГц")
        except Exception as e:
            self._stop_mode()
            print(f"!!! Не удалось включить приём: {e}")

    def _update_doppler(self):
        now = time.monotonic()
        if now - self._t_dop >= 0.5:
            self._t_dop = now
            try:
                self.dop = self.doppler_fn(self.freq)
            except Exception:
                pass                                # оставляем прошлое значение

    def run(self):
        while not self._quit:
            with self._lock:
                req, self._req = self._req, None
            if req:
                self._apply(*req)
            if self.mode is None:
                time.sleep(0.1)
                continue

            try:
                iq = self.sdr.read_samples(SDR_BLOCK)

                shift = self.offset
                if self.mode == "sstv":
                    self._update_doppler()
                    shift += self.dop
                if shift:
                    # фаза непрерывна между блоками -> допплер подстраивается плавно
                    inc = 2 * np.pi * shift / SDR_FS
                    iq = iq * np.exp(-1j * (self.phase + inc * self.n))
                    self.phase = (self.phase + inc * SDR_BLOCK) % (2 * np.pi)

                self.sink.write(self.demod.process(iq))
            except Exception as e:
                print(f"!!! Ошибка приёма: {e}")
                self._stop_mode()

        self._stop_mode()
        if self.sdr:
            try:
                self.sdr.close()
            except Exception:
                pass


# =============================================================

def fmt_t(t):
    return t.utc_datetime().astimezone().strftime("%d.%m %H:%M:%S %Z")

def fmt_dur(sec):
    sec = int(max(0, sec))
    return f"{sec // 3600:d}:{sec % 3600 // 60:02d}:{sec % 60:02d}"


HELP = """Команды (Enter — начать сопровождение):
  Enter / t   начать сопровождение спутника (если он над горизонтом)
  s           остановить сопровождение (антенна остаётся на месте)
  pre         заранее выставить антенну в точку появления спутника в ближайшем пролёте
  n           список ближайших пролётов
  home        вернуть антенну на север / параллельно земле
  goto AZ EL  навести антенну в заданную точку (для калибровки), напр.: goto 90 20
  u           скачать свежий TLE
  q           вернуть антенну в исходное положение и выйти (Ctrl+C — аварийный выход)

Приём RTL-SDR (независим от наведения антенны):
  radio [МГц] радио WFM -> по сети на ПК (по умолчанию 101.7), напр.: radio 99.5
  sstv        приём 145.800 МГц (NFM) с компенсацией допплера -> WAV-файл
  rx off      выключить приём"""


class App:
    def __init__(self, tracker, az_axis, el_axis, tle_path, receiver):
        self.tr, self.az, self.el, self.tle_path = tracker, az_axis, el_axis, tle_path
        self.rx = receiver
        self.mode = "idle"
        self.goal = (0.0, 0.0)
        self.prev_az = 0.0
        self.locked = False
        self.quit_when_done = False
        self.done = False
        self.was_visible = None
        self.passes = []
        self.t_print = 0.0

    # пролёты
    def refresh_passes(self):
        self.passes = self.tr.passes(self.tr.ts.now(), 24.0)

    def upcoming(self):
        now = self.tr.ts.now()
        return [p for p in self.passes if p["set"].tt > now.tt]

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
            print("Спутник уже над горизонтом — нажмите Enter для сопровождения.")
            return
        az0, viol = self.tr.plan_az_branch(p["rise"], p["set"], self.az.pos)
        el0 = max(EL_MIN_DEG, MIN_ELEVATION_DEG)
        print(f"Антенна выставляется в точку появления: az {az0:.1f}°, el {el0:.1f}°. "
              f"Пролёт: {fmt_t(p['rise'])}")
        if viol > 0.1:
            print(f"!!! траектория выходит за пределы по азимуту на {viol:.0f}°")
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

    def handle_rx(self, cmd):
        if self.rx is None:
            print(f"Приём недоступен (не установлены pyrtlsdr/scipy): {SDR_IMPORT_ERROR}")
            return
        parts = cmd.split()
        if parts[0] == "radio":
            try:
                freq = float(parts[1].replace(",", ".")) * 1e6 if len(parts) > 1 else None
            except ValueError:
                print("Формат: radio [частота в МГц], напр.: radio 99.5")
                return
            self.rx.request("radio", freq)
        elif parts[0] == "sstv":
            self.rx.request("sstv")
        else:                                   # rx off
            self.rx.request(None)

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
        elif cmd.split()[0] in ("radio", "sstv") or cmd in ("rx off", "rx", "off"):
            self.handle_rx(cmd if cmd not in ("rx", "off") else "rx off")
        elif cmd in ("q", "quit", "exit"):
            self.goto(0.0, 0.0, quit_after=True)
            print("Возвращаю антенну в исходное положение и выхожу...")
        elif cmd in ("h", "help", "?"):
            print(HELP)
        else:
            print("Неизвестная команда. h — справка.")

    # цикл управления
    def control_step(self, dt):
        now = self.tr.ts.now()
        alt, az, rng, az_rate, el_rate = self.tr.look(now)
        visible = alt >= MIN_ELEVATION_DEG

        if visible != self.was_visible:
            if visible and self.mode != "track":
                print(f"\n*** СПУТНИК В ЗОНЕ ВИДИМОСТИ (az {az:.0f}°, el {alt:.0f}°). "
                      f"Нажмите Enter, чтобы начать сопровождение. ***")
            elif not visible and self.was_visible:
                print("Спутник ушёл за горизонт.")
            self.was_visible = visible

        if self.mode == "track":
            if not visible:
                print("Сопровождение завершено (Спутник за горизонтом). Антенна остаётся на месте; "
                      "'home' — вернуть на север.")
                self.mode = "idle"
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
            print(f"[track] Спутник az {az:6.1f}° el {alt:5.1f}° ({rng:5.0f} км) | "
                  f"антенна az {self.az.pos % 360:6.1f}° (накоплено {self.az.pos:7.1f}°) "
                  f"el {self.el.pos:5.1f}° | ошибка {err:4.2f}°")

    def _report_idle(self, alt, az, visible):
        period = 5.0 if visible else 30.0
        if time.monotonic() - self.t_print < period:
            return
        self.t_print = time.monotonic()
        if visible:
            print(f"[idle] Спутник над горизонтом: az {az:.0f}°, el {alt:.0f}°. Enter — сопровождать.")
        else:
            ups = self.upcoming()
            if not ups and self.az.v_cmd == 0 and self.el.v_cmd == 0:
                self.refresh_passes()
                ups = self.upcoming()
            if ups:
                left = (ups[0]["rise"].tt - self.tr.ts.now().tt) * 86400
                print(f"[idle] Спутник ниже горизонта (el {alt:.0f}°). Следующий пролёт через "
                      f"{fmt_dur(left)} (макс. высота {ups[0]['max_el']:.0f}°).")

    def run(self):
        last = time.monotonic()
        while not self.done:
            timeout = max(0.0, CONTROL_DT - (time.monotonic() - last))
            ready, _, _ = select.select([sys.stdin], [], [], timeout)
            if ready:
                line = sys.stdin.readline()
                if line == "": # EOF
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
    ap = argparse.ArgumentParser(description="Слежение антенны за спутником + приём RTL-SDR")
    ap.add_argument("--lat", type=float, help="широта, ° (север +)")
    ap.add_argument("--lon", type=float, help="долгота, ° (восток +)")
    ap.add_argument("--alt", type=float, help="высота над уровнем моря, м")
    ap.add_argument("--tle", default="iss.tle", help="файл с TLE (2 или 3 строки)")
    ap.add_argument("--client", default="192.168.137.1",
                    help="IP компьютера, куда отправлять звук радио по UDP")
    ap.add_argument("--stream", choices=["raw", "mp3"], default="raw",
                    help="raw — PCM по UDP, минимальная задержка (по умолчанию); "
                         "mp3 — сжатый поток через ffmpeg, задержка больше")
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

    tracker = Tracker(ts, sat, observer)

    receiver = None
    if SDR_AVAILABLE:
        receiver = Receiver(tracker.doppler_hz, args.client, args.stream)
        receiver.start()
    else:
        print(f"SDR-приём отключён ({SDR_IMPORT_ERROR}); трекер работает без него.")

    GPIO.setmode(GPIO.BCM)
    az_axis = Axis("Азимут", Stepper("Двигатель 1", **AZ_MOTOR), AZ_GEAR, AZ_INVERT, AZ_MIN_DEG, AZ_MAX_DEG)
    el_axis = Axis("Высота", Stepper("Двигатель 2", **EL_MOTOR), EL_GEAR, EL_INVERT, EL_MIN_DEG, EL_MAX_DEG)

    app = App(tracker, az_axis, el_axis, args.tle, receiver)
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
        if receiver:
            receiver.quit()
            receiver.join(timeout=5)
        print(f"Последнее положение антенны: az {az_axis.pos:.1f}°, el {el_axis.pos:.1f}° "
              f"(при следующем запуске она должна стоять на севере, el 0°!)")
        GPIO.cleanup()


if __name__ == "__main__":
    main()
