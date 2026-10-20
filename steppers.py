from rpi_hardware_pwm import HardwarePWM
import RPi.GPIO as GPIO

STEPS_PER_REV = 200 * 32   # 200 шагов * микрошаг 1/32
MAX_RPM = 150


def rpm_to_hz(rpm):
    return rpm * STEPS_PER_REV / 60


class Stepper:
    def __init__(self, name, pwm_channel, dir_pin):
        self.name = name
        self.dir_pin = dir_pin
        GPIO.setup(dir_pin, GPIO.OUT, initial=GPIO.HIGH)
        # стартовая частота нужна только для инициализации, мотор пока стоит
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
            self.pwm.start(50)   # скважность 50%
            self.running = True

    def close(self):
        if self.running:
            self.pwm.stop()
            self.running = False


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
    for m in motors.values():
        m.close()
    GPIO.cleanup()
