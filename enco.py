import smbus
import time

# Адрес AS5600 по умолчанию
AS5600_ADDR = 0x36
# Регистр для чтения "сырого" угла (0x0C или 0x0E в зависимости от документации)
ANGLE_REG = 0x0C 

bus = smbus.SMBus(1)

def read_raw_angle():
    # Читаем 2 байта данных начиная с регистра ANGLE_REG
    data = bus.read_i2c_block_data(AS5600_ADDR, ANGLE_REG, 2)
    # Объединяем старший и младший байты
    angle = (data[0] << 8) | data[1]
    return angle

try:
    while True:
        raw = read_raw_angle()
        # Перевод в градусы (опционально)
        degrees = (raw / 4096.0) * 360.0
        print(f"Сырое значение: {raw}, Угол: {degrees:.2f}°")
        time.sleep(0.5)
except KeyboardInterrupt:
    print("Выход")
