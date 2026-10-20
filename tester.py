#!/usr/bin/env python3
"""Управление шаговиками + непрерывное чтение GY-85.

Команды:
  <номер> <об/мин>   например: 1 30   или   2 -50   (0 = стоп)
  plot [секунды]     записать данные (по умолчанию 30 с) и построить график
  q                  выход
"""
import csv
import math
import threading
import time
from datetime import datetime

import matplotlib
matplotlib.use("Agg")          # рисуем в файл, дисплей не нужен
import matplotlib.pyplot as plt
import numpy as np
import smbus
import RPi.GPIO as GPIO
from rpi_hardware_pwm import HardwarePWM

# ============================ ШАГОВИКИ ============================
STEPS_PER_REV = 200 * 32   # 200 шагов * микрошаг 1/32
MAX_RPM = 150


def rpm_to_hz(rpm):
    return rpm * STEPS_PER_REV / 60


class Stepper:
    def __init__(self, name, pwm_channel, dir_pin):
        self.name = name
        self.dir_pin = dir_pin
        GPIO.setup(dir_pin, GPIO.OUT, initial=GPIO.HIGH)
        self.pwm = HardwarePWM(pwm_channel=pwm_channel, hz=rpm_to_hz(1), chip=0)
        self.running = False

    def set_speed(self, rpm):
        """rpm > 0: вперёд, rpm < 0: назад, rpm == 0: остановка"""
        rpm = max(-MAX_RPM, min(MAX_RPM, rpm))
        if rpm == 0:
            if self.running:
                self.pwm.stop()
                self.running = False
            return
        GPIO.output(self.dir_pin, GPIO.HIGH if rpm > 0 else GPIO.LOW)
        self.pwm.change_frequency(rpm_to_hz(abs(rpm)))
        if not self.running:
            self.pwm.start(50)
            self.running = True

    def close(self):
        if self.running:
            self.pwm.stop()
            self.running = False


# ============================== GY-85 ==============================
ADXL345 = 0x53
ITG3205 = 0x68
HMC5883L = 0x1E
GYRO_SCALE = 1.0 / 14.375      # LSB -> °/с


def s16_le(lo, hi):
    v = lo | (hi << 8)
    return v - 65536 if v & 0x8000 else v


def s16_be(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


class GY85:
    def __init__(self, bus_num=1):
        self.bus = smbus.SMBus(bus_num)
        self.bias = (0.0, 0.0, 0.0)

    def init(self):
        b = self.bus
        b.write_byte_data(ADXL345, 0x2D, 0x08)
        b.write_byte_data(ADXL345, 0x31, 0x08)
        b.write_byte_data(ITG3205, 0x15, 0x07)
        b.write_byte_data(ITG3205, 0x16, 0x1A)
        b.write_byte_data(ITG3205, 0x3E, 0x00)
        b.write_byte_data(HMC5883L, 0x00, 0x70)
        b.write_byte_data(HMC5883L, 0x01, 0x20)
        b.write_byte_data(HMC5883L, 0x02, 0x00)
        time.sleep(0.1)

    def read_accel(self):
        d = self.bus.read_i2c_block_data(ADXL345, 0x32, 6)
        s = 0.0039
        return (s16_le(d[0], d[1]) * s,
                s16_le(d[2], d[3]) * s,
                s16_le(d[4], d[5]) * s)

    def read_gyro_raw(self):
        d = self.bus.read_i2c_block_data(ITG3205, 0x1D, 6)
        return (s16_be(d[0], d[1]), s16_be(d[2], d[3]), s16_be(d[4], d[5]))

    def read_gyro(self):
        gx, gy, gz = self.read_gyro_raw()
        bx, by, bz = self.bias
        return ((gx - bx) * GYRO_SCALE,
                (gy - by) * GYRO_SCALE,
                (gz - bz) * GYRO_SCALE)

    def read_mag(self):
        d = self.bus.read_i2c_block_data(HMC5883L, 0x03, 6)
        x = s16_be(d[0], d[1])
        z = s16_be(d[2], d[3])
        y = s16_be(d[4], d[5])
        s = 1.0 / 1090.0
        return x * s, y * s, z * s

    def calibrate_gyro(self, samples=200):
        print("Калибровка гироскопа, не двигайте плату...")
        sx = sy = sz = 0
        for _ in range(samples):
            gx, gy, gz = self.read_gyro_raw()
            sx += gx; sy += gy; sz += gz
            time.sleep(0.005)
        self.bias = (sx / samples, sy / samples, sz / samples)


class SensorThread(threading.Thread):
    """Читает датчики в фоне, умеет записывать данные на заданное время."""

    def __init__(self, imu, period=0.02):
        super().__init__(daemon=True)
        self.imu = imu
        self.period = period
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.latest = None
        self._rec = None            # список строк при записи
        self._rec_end = 0.0
        self._rec_done = None       # Event, который сработает по окончании

    def start_recording(self, duration):
        with self.lock:
            if self._rec is not None:
                return None
            self._rec = []
            self._rec_t0 = time.perf_counter()
            self._rec_end = self._rec_t0 + duration
            self._rec_done = threading.Event()
            return self._rec_done

    def take_recording(self):
        with self.lock:
            data, self._rec = self._rec, None
            return data

    def run(self):
        imu = self.imu
        next_t = time.perf_counter()
        while not self.stop_event.is_set():
            try:
                ax, ay, az = imu.read_accel()
                gx, gy, gz = imu.read_gyro()
                mx, my, mz = imu.read_mag()
            except OSError:
                time.sleep(0.01)    # сбой I2C, пробуем снова
                continue

            heading = math.degrees(math.atan2(my, mx)) % 360
            now = time.perf_counter()

            with self.lock:
                self.latest = (ax, ay, az, gx, gy, gz, mx, my, mz, heading)
                if self._rec is not None:
                    self._rec.append((now - self._rec_t0, heading, gx, gy, gz))
                    if now >= self._rec_end:
                        self._rec_done.set()

            next_t += self.period
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()


# ============================ ГРАФИК ============================
def save_plot(data):
    arr = np.array(data)
    t, heading, gz = arr[:, 0], arr[:, 1], arr[:, 4]
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    csv_name = f"log_{stamp}.csv"
    with open(csv_name, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "heading_deg", "gyro_x", "gyro_y", "gyro_z"])
        w.writerows(data)

    # убираем скачки 359° -> 0°, чтобы кривая была непрерывной
    heading_u = np.degrees(np.unwrap(np.radians(heading)))

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 7))
    ax1.plot(t, heading_u)
    ax1.set_ylabel("Курс, °")
    ax1.grid(True)
    ax2.plot(t, gz, color="tab:red")
    ax2.set_ylabel("Gyro Z, °/с")
    ax2.set_xlabel("Время, с")
    ax2.grid(True)
    fig.tight_layout()

    png_name = f"plot_{stamp}.png"
    fig.savefig(png_name, dpi=120)
    plt.close(fig)
    return png_name, csv_name


def plot_worker(sensors, done_event):
    done_event.wait()
    data = sensors.take_recording()
    png, csv_name = save_plot(data)
    print(f"\nЗапись завершена ({len(data)} точек). "
          f"График: {png}, данные: {csv_name}\n> ", end="", flush=True)


# ============================== MAIN ==============================
def main():
    GPIO.setmode(GPIO.BCM)
    motors = {
        1: Stepper("Двигатель 1", pwm_channel=0, dir_pin=27),
        2: Stepper("Двигатель 2", pwm_channel=1, dir_pin=22),
    }

    imu = GY85()
    imu.init()
    imu.calibrate_gyro()
    sensors = SensorThread(imu)
    sensors.start()

    print("Команды: '<двигатель> <об/мин>' (1 30, 2 -50, 0 = стоп), "
          "'plot [сек]' (по умолчанию 30 с), 'q' = выход")

    try:
        while True:
            line = input("> ").strip()
            low = line.lower()
            if low in ("q", "quit", "exit"):
                break

            if low.split()[:1] == ["plot"]:
                parts = low.split()
                try:
                    duration = float(parts[1]) if len(parts) > 1 else 30.0
                except ValueError:
                    print("Неверная длительность. Пример: plot 30")
                    continue
                done = sensors.start_recording(duration)
                if done is None:
                    print("Запись уже идёт")
                    continue
                threading.Thread(target=plot_worker, args=(sensors, done),
                                 daemon=True).start()
                print(f"Идёт запись {duration:.0f} с... "
                      f"Можно продолжать управлять моторами.")
                continue

            try:
                num_str, rpm_str = line.split()
                num, rpm = int(num_str), float(rpm_str)
                motor = motors[num]
            except (ValueError, KeyError):
                print("Неверная команда. Пример: 1 30")
                continue

            motor.set_speed(rpm)
            if rpm == 0:
                print(f"{motor.name}: остановлен")
            else:
                r = max(-MAX_RPM, min(MAX_RPM, rpm))
                print(f"{motor.name}: {r} об/мин ({rpm_to_hz(abs(r)):.0f} Гц)")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        sensors.stop_event.set()
        sensors.join(timeout=1)
        for m in motors.values():
            m.close()
        GPIO.cleanup()


if __name__ == "__main__":
    main()
