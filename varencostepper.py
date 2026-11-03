from rpi_hardware_pwm import HardwarePWM
import RPi.GPIO as GPIO
import smbus
import time
import threading

STEPS_PER_REV = 200 * 32   # 200 шагов * микрошаг 1/32
MAX_RPM = 150

# --- AS5600 ---
AS5600_ADDR = 0x36
ANGLE_REG = 0x0C
bus = smbus.SMBus(1)

def read_raw_angle():
    data = bus.read_i2c_block_data(AS5600_ADDR, ANGLE_REG, 2)
    return (data[0] << 8) | data[1]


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


# --- фоновое чтение энкодера: считаем время круга ---
stop_event = threading.Event()

# половина диапазона 12-битного энкодера — порог для детекции пересечения 0/4096
HALF = 2048

def encoder_worker():
    """Каждый полный оборот печатает время, прошедшее с предыдущего оборота."""
    t_start = time.monotonic()      # старт отсчёта — сразу при запуске
    prev_raw = read_raw_angle()
    prev_cross_t = t_start          # время последнего пересечения 0/4096
    revolutions = 0

    while not stop_event.is_set():
        try:
            raw = read_raw_angle()
        except Exception:
            time.sleep(0.01)
            continue

        # Пересечение границы 0 <-> 4095: |raw - prev_raw| > 2048
        if abs(raw - prev_raw) > HALF:
            now = time.monotonic()
            revolutions += 1
            dt = now - prev_cross_t          # время одного круга
            total = now - t_start            # всего с начала
            if dt > 0.5:
                print(f"Круг {revolutions}: {dt:.4f} с  (всего {total:.2f} с)")
                prev_cross_t = now

        prev_raw = raw
        # без sleep — читаем так быстро, как позволяет I²C

encoder_thread = threading.Thread(target=encoder_worker, daemon=True)
encoder_thread.start()


# --- инициализация моторов ---
GPIO.setmode(GPIO.BCM)

motors = {
    1: Stepper("Двигатель 1", pwm_channel=0, dir_pin=27),   # STEP = GPIO 18
    2: Stepper("Двигатель 2", pwm_channel=1, dir_pin=22),   # STEP = GPIO 19
}

print("Формат команды: <номер двигателя> <об/мин>, например: 1 30 или 2 -50")
print("Отрицательное число = обратное направление, 0 = стоп, q = выход")

try:
    while True:
        line = input("> ").strip()
        if line.lower() in ("q", "quit", "exit"):
            break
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
except KeyboardInterrupt:
    pass
finally:
    stop_event.set()
    encoder_thread.join(timeout=1.0)
    for m in motors.values():
        m.close()
    GPIO.cleanup()
