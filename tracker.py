
"""
Железо и астрономия.

  Stepper  - один шаговый двигатель (аппаратный ШИМ + пин направления)
  Axis     - одна ось антенны (градусы, редуктор, профиль скорости, пределы)
  Tracker  - где сейчас спутник и когда ближайшие пролёты (skyfield)
  TLE      - parse_tle / download_tle / load_sat

Вне Raspberry Pi файл тоже импортируется (GPIO = None), так что расчёт пролётов
можно проверять на обычном компьютере. Двигатели без Raspberry Pi создать нельзя.
"""

import math
import time
import urllib.request

import numpy as np
from skyfield.api import EarthSatellite

try:
    from rpi_hardware_pwm import HardwarePWM
    import RPi.GPIO as GPIO
except ImportError:
    HardwarePWM = None
    GPIO = None


# --- параметры драйверов и регулятора (общие для обеих осей) ---
STEPS_PER_REV = 200 * 32        # 200 шагов * микрошаг 1/32
MAX_RPM = 15                    # предел скорости вала двигателя
ACCEL_RPM_PER_S = 2.0          # макс. ускорение вала, об/мин в секунду
MIN_HZ = 0.1                    # ниже этого аппаратный ШИМ не работает -> стоп
KP = 3.0                        # коэффициент П-регулятора, 1/с

# --- орбита ---
MIN_ELEVATION_DEG = 15.0        # спутник "виден", если выше этого угла


# ---------------------------------------------------------------- помощники

def rpm_to_hz(rpm):
    return rpm * STEPS_PER_REV / 60

def real_hz(hz):
    period_ns = int(1e9 / hz) // 10 * 10
    return 1e9 / period_ns

def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- двигатели

class Stepper:

    def __init__(self, name, pwm_channel, dir_pin):
        if GPIO is None or HardwarePWM is None:
            raise RuntimeError("RPi.GPIO / rpi_hardware_pwm не найдены: "
                               "двигатели работают только на Raspberry Pi")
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


# ---------------------------------------------------------------- TLE

def parse_tle(text):
    lines = [l.rstrip() for l in text.splitlines() if l.strip()]
    for i, l in enumerate(lines):
        if l.startswith("1 ") and i + 1 < len(lines) and lines[i + 1].startswith("2 "):
            name = lines[i - 1].strip() if i > 0 and not lines[i - 1].startswith(("1 ", "2 ")) else "ISS"
            return name, l, lines[i + 1]
    raise ValueError("в TLE не найдены строки '1 ...' и '2 ...'")


def tle_url(norad):
    return f"https://celestrak.org/NORAD/elements/gp.php?CATNR={int(norad)}&FORMAT=TLE"


def download_tle(path, norad):
    req = urllib.request.Request(tle_url(norad), headers={"User-Agent": "antenna-tracker"})
    with urllib.request.urlopen(req, timeout=15) as r:
        text = r.read().decode("ascii", "replace")
    _, l1, _ = parse_tle(text)  # проверка формата до записи
    # защита от подмены: в TLE должен быть именно запрошенный спутник
    if l1[2:7].strip() != str(int(norad)):
        raise ValueError(f"получен другой объект (в TLE номер {l1[2:7].strip()}, ожидался {norad})")
    with open(path, "w") as f:
        f.write(text)


def load_sat(path, ts):
    with open(path) as f:
        name, l1, l2 = parse_tle(f.read())
    return EarthSatellite(l1, l2, name, ts)


# ---------------------------------------------------------------- астрономия

class Tracker:
    def __init__(self, ts, sat, observer, az_min, az_max):
        # az_min / az_max - допустимый диапазон азимута оси (нужен plan_az_branch)
        self.ts, self.observer = ts, observer
        self.az_min, self.az_max = az_min, az_max
        self.set_sat(sat)

    def set_sat(self, sat):
        self.sat = sat
        self.rel = sat - self.observer

    def _altaz(self, tt):
        alt, az, dist = self.rel.at(tt).altaz()
        return alt.degrees, az.degrees, dist.km

    def look(self, t=None):
        # (высота°, азимут°, дальность км, скорость az °/с, скорость el °/с) - центральная разность ±0.5 с.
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
        # ИСПРАВЛЕНО: если спутник уже выше порога, события "rise" не будет -
        # считаем, что пролёт начался в момент t0, иначе он терялся.
        if self._altaz(t0)[0] >= MIN_ELEVATION_DEG:
            cur = {"rise": t0, "culm": t0}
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
            viol = max(0.0, self.az_min - tr.min()) + max(0.0, tr.max() - self.az_max)
            cost = (round(viol, 1), abs(tr[0] - current_az))
            if best is None or cost < best[0]:
                best = (cost, float(tr[0]), viol)
        return best[1], best[2]
