#!/usr/bin/env python3
"""GY-85 sensor driver: ADXL345 + ITG3205 + HMC5883L."""

import smbus
import time
import math
import atexit



# =====================  КОНФИГ  =====================

I2C_BUS = 1
SAMPLES_GYRO_CAL = 300
SAMPLES_MAG_CAL = 200       # для hard-iron калибровки
COMPLEMENTARY_ALPHA = 0.98  # вес гироскопа в комплементарном фильтре
DT_UPDATE = 0.1             # период обновления (совпадает с time.sleep)


# =====================  I2C-утилита  =====================

class I2CError(Exception):
    pass


def _read_block(bus, addr, reg, n, retries=5):
    for attempt in range(retries):
        try:
            return bus.read_i2c_block_data(addr, reg, n)
        except OSError:
            if attempt == retries - 1:
                raise I2CError(f"{addr:#04x} reg {reg:#04x} after {retries} retries")
            time.sleep(0.005)


def _write_byte(bus, addr, reg, val):
    try:
        bus.write_byte_data(addr, reg, val)
    except OSError as e:
        raise I2CError(f"{addr:#04x} reg {reg:#04x}: {e}")


def _s16(lo, hi):
    v = lo | (hi << 8)
    return v - 65536 if v & 0x8000 else v


# =====================  ADXL345  =====================

ADXL345 = 0x53


class Accelerometer:
    """ADXL345 — акселерометр, ±2g, full resolution."""

    SCALE = 0.0039  # g на LSB

    def __init__(self, bus):
        self.bus = bus
        _write_byte(bus, ADXL345, 0x2D, 0x08)  # measure
        _write_byte(bus, ADXL345, 0x31, 0x08)  # full-res, ±2g
        self._check_alive()

    def _check_alive(self):
        """Проверяем, отвечает ли датчик."""
        try:
            who_am_i = self.bus.read_i2c_block_data(ADXL345, 0x00, 1)[0]
            if who_am_i != 0xE5:
                raise I2CError(f"ADXL345 WHO_AM_I = {who_am_i:#04x}, ожидалось 0xE5")
        except I2CError:
            raise I2CError("ADXL345 не отвечает на шине I2C")

    def read(self):
        d = _read_block(self.bus, ADXL345, 0x32, 6)
        return (
            _s16(d[0], d[1]) * self.SCALE,
            _s16(d[2], d[3]) * self.SCALE,
            _s16(d[4], d[5]) * self.SCALE,
        )


# =====================  ITG3205  =====================

ITG3205 = 0x68


class Gyroscope:
    """ITG3205 — гироскоп, ±2000°/с, комплементарный фильтр."""

    SCALE = 1.0 / 14.375  # LSB → °/с

    def __init__(self, bus):
        self.bus = bus
        _write_byte(bus, ITG3205, 0x15, 0x07)  # sample rate divider
        _write_byte(bus, ITG3205, 0x16, 0x1A)  # ±2000°/с, DLPF 98 Гц
        _write_byte(bus, ITG3205, 0x3E, 0x00)  # INT_CONF
        self._check_alive()
        self._offset = (0.0, 0.0, 0.0)
        self._quat = (1.0, 0.0, 0.0, 0.0)  # w, x, y, z

    def _check_alive(self):
        try:
            who_am_i = self.bus.read_i2c_block_data(ITG3205, 0x00, 1)[0]
            if who_am_i != 0xB3:
                raise I2CError(f"ITG3205 WHO_AM_I = {who_am_i:#04x}, ожидалось 0xB3")
        except I2CError:
            raise I2CError("ITG3205 не отвечает на шине I2C")

    def calibrate(self, samples=SAMPLES_GYRO_CAL):
        """Калибровка нуля гироскопа. Не двигать плату!"""
        print("Калибровка гироскопа, не двигайте плату...")
        sx = sy = sz = 0.0
        for _ in range(samples):
            raw = self._read_raw()
            sx += raw[0]
            sy += raw[1]
            sz += raw[2]
            time.sleep(0.005)
        self._offset = (sx / samples, sy / samples, sz / samples)
        print(f"  offsets: {self._offset}")

    def _read_raw(self):
        d = _read_block(self.bus, ITG3205, 0x1D, 6)
        return (
            _s16(d[0], d[1]),
            _s16(d[2], d[3]),
            _s16(d[4], d[5]),
        )

    def read(self):
        raw = self._read_raw()
        return (
            (raw[0] - self._offset[0]) * self.SCALE,
            (raw[1] - self._offset[1]) * self.SCALE,
            (raw[2] - self._offset[2]) * self.SCALE,
        )

    def complementary_filter(self, accel, gyro, dt=DT_UPDATE):
        """
        Комплементарный фильтр:gyro + акселерометр для pitch/roll.
        Возвращает (roll, pitch) в радианах.
        """
        gx, gy, gz = gyro

        # угол по акселерометру
        roll_acc = math.atan2(accel[1], accel[2])
        pitch_acc = math.atan2(-accel[0], math.sqrt(accel[1] ** 2 + accel[2] ** 2))

        # интегрирование гироскопа
        roll = self._quat[1]
        pitch = self._quat[2]
        roll += gx * dt
        pitch += gy * dt

        # комплементарное смешивание
        alpha = COMPLEMENTARY_ALPHA
        self._quat[1] = alpha * roll + (1 - alpha) * roll_acc
        self._quat[2] = alpha * pitch + (1 - alpha) * pitch_acc

        return self._quat[1], self._quat[2]


# =====================  HMC5883L  =====================

HMC5883L = 0x1E


class Magnetometer:
    """HMC5883L — магнитометр, ±1.3 Гс, hard-iron калибровка."""

    SCALE = 1.0 / 1090.0  # Гс на LSB при ±1.3 Гс

    def __init__(self, bus):
        self.bus = bus
        _write_byte(bus, HMC5883L, 0x00, 0x70)  # 8x avg, 15 Hz
        _write_byte(bus, HMC5883L, 0x01, 0x20)  # ±1.3 Гс
        _write_byte(bus, HMC5883L, 0x02, 0x00)  # continuous mode
        time.sleep(0.1)
        self._check_alive()
        self._offset = (0.0, 0.0, 0.0)  # hard-iron offset
        self._calib_data = []

    def _check_alive(self):
        try:
            who_am_i = self.bus.read_i2c_block_data(HMC5883L, 0x0A, 1)[0]
            if who_am_i != 0x96:
                raise I2CError(f"HMC5883L WHO_AM_I = {who_am_i:#04x}, ожидалось 0x96")
        except I2CError:
            raise I2CError("HMC5883L не отвечает на шине I2C")

    def _read_raw(self):
        d = _read_block(self.bus, HMC5883L, 0x03, 6)
        # ХЗY порядок регистров
        x = _s16(d[0], d[1])
        z = _s16(d[2], d[3])
        y = _s16(d[4], d[5])
        return x, y, z

    def read(self):
        raw = self._read_raw()
        return (
            (raw[0] - self._offset[0]) * self.SCALE,
            (raw[1] - self._offset[1]) * self.SCALE,
            (raw[2] - self._offset[2]) * self.SCALE,
        )

    def collect_calib_data(self, duration_s=15):
        """Сбор данных для hard-iron калибровки. Вращать плату во все стороны."""
        print(f"Сбор данных для калибровки магнитометра ({duration_s}с). Вращайте плату!")
        t0 = time.time()
        while time.time() - t0 < duration_s:
            raw = self._read_raw()
            self._calib_data.append(raw)
            time.sleep(0.02)
        self._compute_hard_iron()

    def _compute_hard_iron(self):
        """Вычисляем hard-iron offset как среднее."""
        if not self._calib_data:
            return
        xs = [r[0] for r in self._calib_data]
        ys = [r[1] for r in self._calib_data]
        zs = [r[2] for r in self._calib_data]
        self._offset = (
            sum(xs) / len(xs),
            sum(ys) / len(ys),
            sum(zs) / len(zs),
        )
        self._calib_data.clear()
        print(f"  hard-iron offsets: {self._offset}")

    def heading_from_raw(self, raw_mag, roll, pitch):
        """
        Heading с компенсацией крена и тангажа из сырых данных.
        raw_mag — кортеж (rx, ry, rz) до масштабирования.
        Возвращает курс в градусах [0, 360).

        Вращение магнитного поля в горизонтальную плоскость:
          1) убираем roll (вращение вокруг X)
          2) убираем pitch (вращение вокруг Y)
        """
        rx, ry, rz = raw_mag
        mx, my, mz = rx * self.SCALE, ry * self.SCALE, rz * self.SCALE

        cy, sy = math.cos(roll), math.sin(roll)
        cx, sx = math.cos(pitch), math.sin(pitch)

        # шаг 1: убираем roll
        my1 = my * cy - mz * sy
        mz1 = my * sy + mz * cy

        # шаг 2: убираем pitch
        mx_h = mx * cx + mz1 * sx
        my_h = my1

        h = math.degrees(math.atan2(my_h, mx_h))
        if h < 0:
            h += 360.0
        return h


# =====================  TEMPERATURE  =====================


def read_temp(bus):
    """Температура ITG3205 (чипа, не окружающей среды)."""
    d = _read_block(bus, ITG3205, 0x1B, 2)
    raw = _s16(d[0], d[1])
    return 35.0 + (raw + 13200) / 280.0


# =====================  MAIN  =====================


def main():
    bus = smbus.SMBus(I2C_BUS)
    atexit.register(bus.close)

    try:
        accel = Accelerometer(bus)
        gyro = Gyroscope(bus)
        mag = Magnetometer(bus)
    except I2CError as e:
        print(f"Ошибка инициализации: {e}")
        return

    gyro.calibrate()

    # hard-iron калибровка магнитометра (опционально)
    # mag.collect_calib_data(duration_s=15)

    print(f"{'Acc [g]':>22} | {'Gyro [°/s]':>22} | {'Mag [Гс]':>18} | {'Heading':>8} | T")
    print("-" * 110)

    try:
        while True:
            a = accel.read()
            g = gyro.read()
            roll, pitch = gyro.complementary_filter(a, g)

            mx, my, mz = mag.read()
            raw_mag = mag._read_raw()

            heading = mag.heading_from_raw(raw_mag, roll, pitch)

            print(
                f"  {a[0]:7.3f} {a[1]:7.3f} {a[2]:7.3f} |"
                f"  {g[0]:7.2f} {g[1]:7.2f} {g[2]:7.2f} |"
                f"  {mx:6.3f} {my:6.3f} {mz:6.3f} |"
                f"  {heading:5.1f}° | {read_temp(bus):.1f}°C"
            )
            time.sleep(DT_UPDATE)

    except KeyboardInterrupt:
        print("\nstopped.")


if __name__ == "__main__":
    main()
