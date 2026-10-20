#!/usr/bin/env python3
import smbus
import time
import math

bus = smbus.SMBus(1)

ADXL345 = 0x53
ITG3205 = 0x68
HMC5883L = 0x1E

def read_block(addr, reg, n, retries=5):
    for attempt in range(retries):
        try:
            return bus.read_i2c_block_data(addr, reg, n)
        except OSError:
            if attempt == retries - 1:
                raise
            time.sleep(0.005)

def s16_le(lo, hi):
    v = lo | (hi << 8)
    return v - 65536 if v & 0x8000 else v


def s16_be(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


def init_sensors():
    # ADXL345: режим измерения, full resolution, ±2g
    bus.write_byte_data(ADXL345, 0x2D, 0x08)
    bus.write_byte_data(ADXL345, 0x31, 0x08)

    # ITG3205: делитель частоты, ±2000°/с, фильтр 98 Гц, выход из сна
    bus.write_byte_data(ITG3205, 0x15, 0x07)
    bus.write_byte_data(ITG3205, 0x16, 0x1A)
    bus.write_byte_data(ITG3205, 0x3E, 0x00)

    # HMC5883L: усреднение 8, 15 Гц, диапазон ±1.3 Гс, непрерывный режим
    bus.write_byte_data(HMC5883L, 0x00, 0x70)
    bus.write_byte_data(HMC5883L, 0x01, 0x20)
    bus.write_byte_data(HMC5883L, 0x02, 0x00)
    time.sleep(0.1)


def read_accel():
    d = read_block(ADXL345, 0x32, 6)
    scale = 0.0039  # g на LSB (full resolution)
    return (s16_le(d[0], d[1]) * scale,
            s16_le(d[2], d[3]) * scale,
            s16_le(d[4], d[5]) * scale)

def read_gyro_raw():
    d = read_block(ITG3205, 0x1D, 6)
    return (s16_be(d[0], d[1]),
            s16_be(d[2], d[3]),
            s16_be(d[4], d[5]))


def read_temp():
    d = read_block(ITG3205, 0x1B, 2)
    raw = s16_be(d[0], d[1])
    return 35.0 + (raw + 13200) / 280.0


def read_mag():
    d = read_block(HMC5883L, 0x03, 6)
    # порядок регистров у HMC5883L: X, Z, Y
    x = s16_be(d[0], d[1])
    z = s16_be(d[2], d[3])
    y = s16_be(d[4], d[5])
    scale = 1.0 / 1090.0  # Гс на LSB при ±1.3 Гс
    return x * scale, y * scale, z * scale


def calibrate_gyro(samples=200):
    print("Калибровка гироскопа, не двигайте плату...")
    sx = sy = sz = 0
    for _ in range(samples):
        gx, gy, gz = read_gyro_raw()
        sx += gx
        sy += gy
        sz += gz
        time.sleep(0.005)
    return sx / samples, sy / samples, sz / samples


if __name__ == "__main__":
    init_sensors()
    bx, by, bz = calibrate_gyro()
    GYRO_SCALE = 1.0 / 14.375  # LSB → °/с

    try:
        while True:
            ax, ay, az = read_accel()
            gx, gy, gz = read_gyro_raw()
            gx = (gx - bx) * GYRO_SCALE
            gy = (gy - by) * GYRO_SCALE
            gz = (gz - bz) * GYRO_SCALE
            mx, my, mz = read_mag()

            heading = math.degrees(math.atan2(my, mx))
            if heading < 0:
                heading += 360

            print(f"Acc [g]:   {ax:7.3f} {ay:7.3f} {az:7.3f} | "
                  f"Gyro [°/s]: {gx:7.2f} {gy:7.2f} {gz:7.2f} | "
                  f"Mag [Гс]: {mx:6.3f} {my:6.3f} {mz:6.3f} | "
                  f"Курс: {heading:5.1f}° | T: {read_temp():.1f}°C")
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
