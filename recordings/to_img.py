import sstv
from PIL import Image

# Имя вашего файла
filename = "iss_20261109_173738Z.wav"

# Пробуем декодировать в режиме Robot 36 (самый вероятный для МКС)
try:
    # header=False говорит библиотеке, что можно не искать заголовок, а сразу декодировать
    images = sstv.decode_from_wav(filename, mode=sstv.Mode.ROBOT_36, header=False)
    for i, image in enumerate(images):
        image.save(f"robot36_{i}.png")
        print(f"Сохранено (Robot 36): robot36_{i}.png")
except Exception as e:
    print(f"Robot 36 не сработал: {e}")

# Если не вышло, пробуем PD120
try:
    images = sstv.decode_from_wav(filename, mode=sstv.Mode.PD_120, header=False)
    for i, image in enumerate(images):
        image.save(f"pd120_{i}.png")
        print(f"Сохранено (PD120): pd120_{i}.png")
except Exception as e:
    print(f"PD120 не сработал: {e}")
