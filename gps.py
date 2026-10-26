import serial
import pynmea2
import time

# Для аппаратного UART на Raspberry Pi 4 (порт /dev/serial0)
# Если используете USB-переходник, замените на /dev/ttyUSB0
PORT = '/dev/serial0'
BAUD = 9600  # Стандартная скорость для ATGM336H

try:
    ser = serial.Serial(PORT, BAUD, timeout=1)
    print(f"Слушаем порт {PORT} на скорости {BAUD}...")
    
    while True:
        # Читаем строку, игнорируя ошибки декодирования
        line = ser.readline().decode('ascii', errors='ignore').strip()
        
        # Нас интересуют строки с рекомендациями (RMC) или координатами (GGA)
        if line.startswith(('$GPRMC', '$GNRMC', '$GPGGA', '$GNGGA')):
            try:
                msg = pynmea2.parse(line)
                
                # Проверяем, что данные валидны (статус 'A' = активен)
                if hasattr(msg, 'status') and msg.status == 'A':
                    print(f"Широта: {msg.latitude} {msg.lat_dir}")
                    print(f"Долгота: {msg.longitude} {msg.lon_dir}")
                    print(f"Время (UTC): {msg.timestamp}")
                    print("-" * 30)
                elif hasattr(msg, 'gps_qual') and msg.gps_qual > 0:
                    # Для GGA сообщений
                    print(f"Координаты: {msg.lat}, {msg.lon}")
                    
            except pynmea2.ParseError:
                continue
                
except serial.SerialException as e:
    print(f"Ошибка порта: {e}")
except KeyboardInterrupt:
    print("\nВыход.")
    ser.close()
