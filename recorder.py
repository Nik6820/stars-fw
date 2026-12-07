"""
Приём сигнала: запуск rtl_sdr и запись сырого IQ в файл .cu8.

Для каждой записи создаются файлы в папке recordings/:
  <спутник>_<время>.cu8   - сырой IQ (uint8, I/Q попеременно), 250 кГц
  <спутник>_<время>.log   - stderr rtl_sdr
  <спутник>_<время>.txt   - параметры записи: freq_hz - частота, на которую настроен SDR,
                            signal_freq_hz - частота сигнала, offset_hz - смещение между ними
  <спутник>_<время>.done  - маркер "запись закончена" (его ждёт decoder.py)
(<спутник> - ключ из каталога в main.py, например iss или alferov, либо sat<NORAD>)

Нужен пакет:  sudo apt install rtl-sdr
"""

import os
import shutil
import subprocess
import threading
import time


IQ_RATE = 250000          # частота IQ, Гц
REC_DIR = "recordings"
# Смещение настройки. В центре полосы RTL-SDR есть пик постоянной составляющей, поэтому
# SDR настраивается на (частота сигнала + смещение), и в записи сигнал оказывается на -смещение Гц.
# При декодировании его нужно сдвинуть обратно (умножить IQ на exp(+2j*pi*offset_hz*t/fs)).
# 0 - без смещения.
IQ_OFFSET_HZ = 60000


class SdrRecorder:
    """Запускает rtl_sdr и пишет IQ в файл (в отдельном потоке)."""

    def __init__(self, freq_hz, gain, ppm=0, out_dir=REC_DIR, device=0, prefix="sat",
                 offset_hz=IQ_OFFSET_HZ):
        self.freq_hz, self.gain, self.ppm = int(freq_hz), gain, ppm      # freq_hz - частота СИГНАЛА
        self.offset_hz = int(offset_hz)
        if abs(self.offset_hz) > 0.4 * IQ_RATE:
            raise ValueError(f"смещение {self.offset_hz} Гц слишком велико для полосы {IQ_RATE} Гц "
                             f"(не больше {int(0.4 * IQ_RATE)} Гц)")
        self.prefix = prefix
        self.out_dir, self.device = out_dir, device
        self.proc = None
        self.thread = None
        self.path = None
        self.base = None
        self.bytes_written = 0
        self._stop = threading.Event()
        self._log = None

    @property
    def active(self):
        return self.proc is not None

    @property
    def tune_hz(self):
        # частота, на которую реально настраивается SDR
        return self.freq_hz + self.offset_hz

    def _command(self):
        cmd = ["rtl_sdr", "-d", str(self.device), "-f", str(self.tune_hz), "-p", str(self.ppm)]
        if self.gain is not None and self.gain >= 0:
            cmd += ["-g", str(self.gain)]
        return cmd + ["-s", str(IQ_RATE), "-"]

    def start(self):
        if self.active:
            return True
        if shutil.which("rtl_sdr") is None:
            print("!!! запись невозможна: не найден rtl_sdr (sudo apt install rtl-sdr)")
            return False
        os.makedirs(self.out_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%SZ", time.gmtime())
        self.base = os.path.join(self.out_dir, f"{self.prefix}_{stamp}")
        self.path = self.base + ".cu8"
        self.bytes_written = 0
        self._stop.clear()

        cmd = self._command()
        self._log = open(self.base + ".log", "w")
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=self._log, bufsize=0)
        except OSError as e:
            print(f"!!! не удалось запустить rtl_sdr: {e}")
            self._log.close()
            self.proc = None
            return False

        with open(self.base + ".txt", "w") as f:
            f.write(f"start_utc={stamp}\nsat={self.prefix}\nmode=iq\nfreq_hz={self.tune_hz}\n"
                    f"signal_freq_hz={self.freq_hz}\noffset_hz={self.offset_hz}\n"
                    f"sample_rate={IQ_RATE}\n"
                    f"gain={self.gain}\nppm={self.ppm}\ncmd={' '.join(cmd)}\n")

        # процесс передаётся потоку аргументом, чтобы stop() (self.proc = None) не ломал чтение
        self.thread = threading.Thread(target=self._pump, args=(self.proc,), daemon=True)
        self.thread.start()
        off = f", смещение {self.offset_hz / 1e3:+.1f} кГц" if self.offset_hz else ""
        print(f"Запись начата: {self.path} ({self.freq_hz / 1e6:.4f} МГц{off})")
        return True

    def _pump(self, proc):
        try:
            with open(self.path, "wb") as out:
                while not self._stop.is_set():
                    chunk = proc.stdout.read(16384)
                    if not chunk:
                        break
                    out.write(chunk)
                    self.bytes_written += len(chunk)
        except Exception as e:
            print(f"!!! ошибка записи: {e}")

    def stop(self):
        if not self.active:
            return
        self._stop.set()
        proc, self.proc = self.proc, None
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
        if self.thread:
            self.thread.join(timeout=3)
        if self._log:
            self._log.close()
        print(f"Запись остановлена: {self.path} ({self.bytes_written / 1e6:.1f} МБ)")
        if self.bytes_written == 0:
            print("!!! файл пустой - смотрите .log рядом с записью (RTL-SDR занят/не найден?)")
        else:
            # маркер для decoder.py: файл дописан, можно обрабатывать
            open(self.base + ".done", "w").close()

    def check(self):
        # сообщает, если rtl_sdr неожиданно завершился
        if self.proc is not None and self.proc.poll() is not None:
            print(f"!!! процесс SDR завершился (код {self.proc.returncode}), запись прервана")
            self.stop()
