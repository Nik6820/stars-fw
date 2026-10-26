import smbus
import time
import RPi.GPIO as GPIO  # если используете GPIO для драйверов

# ---------- Настройка энкодера AS5600 ----------
AS5600_ADDR = 0x36
ANGLE_REG = 0x0C
bus = smbus.SMBus(1)

def read_raw_angle():
    data = bus.read_i2c_block_data(AS5600_ADDR, ANGLE_REG, 2)
    return (data[0] << 8) | data[1]

def read_degrees():
    raw = read_raw_angle()
    return raw, (raw / 4096.0) * 360.0

# ---------- Настройка шаговых двигателей ----------
# Пример: DIR/STEP пины для двух моторов (замените на свои)
STEP1, DIR1 = 17, 27
STEP2, DIR2 = 22, 23
GPIO.setmode(GPIO.BCM)
GPIO.setup([STEP1, DIR1, STEP2, DIR2], GPIO.OUT)

def step_motor(step_pin, delay=0.001):
    """Один шаг двигателя"""
    GPIO.output(step_pin, GPIO.HIGH)
    time.sleep(delay)
    GPIO.output(step_pin, GPIO.LOW)
    time.sleep(delay)

# ---------- Главный цикл ----------
try:
    while True:
        # 1) Читаем угол энкодера
        raw, deg = read_degrees()
        print(f"Сырое: {raw}, Угол: {deg:.2f}°")

        # 2) Делаем несколько шагов моторами (пример: 10 шагов каждым)
        for _ in range(10):
            step_motor(STEP1)
            step_motor(STEP2)

        # 3) Небольшая пауза
        time.sleep(0.05)

except KeyboardInterrupt:
    print("Выход")
finally:
    GPIO.cleanup()
