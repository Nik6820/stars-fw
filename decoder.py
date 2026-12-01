"""
Декодирование SSTV и отправка картинки на компьютер.

Отдельная программа: не мешает циклу управления антенной (main.py).
Следит за папкой recordings/, берёт записи с маркером .done (его создаёт
recorder.py, когда запись дописана), делает из WAV картинку PNG и, если задан
--dest, отправляет её по SSH (scp). Записи IQ (.cu8) пропускаются: этот
декодер понимает только SSTV из WAV, независимо от спутника.

Установка:   pip install sstv
Запуск:      python3 decoder.py                                  # только декодировать
             python3 decoder.py --dest user@192.168.1.10:~/iss/  # + отправлять по сети
             python3 decoder.py --once                           # один проход и выход

Для --dest нужен вход по SSH-ключу без пароля (ssh-keygen, ssh-copy-id).
Обработанные записи помечаются файлом .decoded и повторно не берутся.
"""

import argparse
import glob
import os
import subprocess
import time


def decode(wav, png):
    """WAV -> PNG. Возвращает False, если сигнал SSTV не распознан."""
    from sstv.decode import SSTVDecoder
    dec = SSTVDecoder(wav)
    try:
        img = dec.decode()
    finally:
        close = getattr(dec, "close", None)
        if close:
            close()
    if img is None:
        return False
    img.save(png)
    return True


def send(png, dest):
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", png, dest],
                   check=True, timeout=120)


def process(base, out_dir, dest):
    wav = base + ".wav"
    png = os.path.join(out_dir, os.path.basename(base) + ".png")
    mark = base + ".decoded"

    if not os.path.exists(png):
        if not os.path.exists(wav):          # например, запись IQ (.cu8) - нечего декодировать
            print(f"{os.path.basename(base)}: нет WAV, пропускаю")
            open(mark, "w").close()
            return
        print(f"{os.path.basename(base)}: декодирую...")
        if not decode(wav, png):
            print(f"{os.path.basename(base)}: SSTV-сигнал не найден")
            open(mark, "w").close()
            return
        print(f"{os.path.basename(base)}: картинка {png}")

    if dest:
        send(png, dest)                       # при ошибке исключение: попробуем в следующем проходе
        print(f"{os.path.basename(base)}: отправлено в {dest}")
    open(mark, "w").close()


def main():
    ap = argparse.ArgumentParser(description="Декодер SSTV: WAV -> PNG -> отправка по сети")
    ap.add_argument("--dir", default="recordings", help="папка с записями")
    ap.add_argument("--out", default="decoded", help="папка для картинок")
    ap.add_argument("--dest", help="куда отправлять (scp), напр. user@192.168.1.10:~/iss/")
    ap.add_argument("--interval", type=float, default=10.0, help="период проверки папки, с")
    ap.add_argument("--once", action="store_true", help="один проход и выход")
    args = ap.parse_args()

    try:
        os.nice(10)   # пониже приоритет, чтобы не мешать наведению антенны
    except OSError:
        pass
    os.makedirs(args.out, exist_ok=True)
    print(f"Слежу за {args.dir}/ ... (Ctrl+C - выход)")

    try:
        while True:
            for done in sorted(glob.glob(os.path.join(args.dir, "*.done"))):
                base = done[:-len(".done")]
                if os.path.exists(base + ".decoded"):
                    continue
                try:
                    process(base, args.out, args.dest)
                except Exception as e:
                    print(f"{os.path.basename(base)}: ошибка: {e}")
            if args.once:
                break
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print("\nВыход.")


if __name__ == "__main__":
    main()
