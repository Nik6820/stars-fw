"""
Приём сигнала: запуск rtl_fm / rtl_sdr и запись в файл.

Для каждой записи создаются файлы в папке recordings/:
  <спутник>_<время>.wav (или .cu8)  - сам сигнал
  <спутник>_<время>.log             - stderr rtl_fm / rtl_sdr
  <спутник>_<время>.txt             - параметры записи
  <спутник>_<время>.done            - маркер "запись закончена" (его ждёт decoder.py)
(<спутник> - ключ из каталога в main.py, например iss или alferov, либо sat<NORAD>)

Нужен пакет:  sudo apt install rtl-sdr
"""

import os
import shutil
import subprocess
import threading
import time
import wave


AUDIO_RATE = 48000        # частота WAV, Гц
IQ_RATE = 250000          # частота IQ, Гц
REC_DIR = "recordings"


class SdrRecorder:
    """Запускает rtl_fm / rtl_sdr и пишет результат в файл (в отдельном потоке)."""

    def __init__(self, freq_hz, gain, ppm=0, mode="wav", out_dir=REC_DIR, device=0, prefix="sat"):
        self.freq_hz, self.gain, self.ppm = int(freq_hz), gain, ppm
        self.prefix = prefix
        self.mode, self.out_dir, self.device = mode, out_dir, device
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

    def _command(self):
        common = ["-d", str(self.device), "-f", str(self.freq_hz), "-p", str(self.ppm)]
        if self.gain is not None and self.gain >= 0:
            common += ["-g", str(self.gain)]
        if self.mode == "wav":
            # -s ширина канала, -r частота звука, -l 0 без шумоподавителя, -E dc убрать постоянную составляющую
            return ["rtl_fm"] + common + ["-M", "fm", "-s", "24000", "-r", str(AUDIO_RATE),
                                          "-l", "0", "-E", "dc", "-"]
        return ["rtl_sdr"] + common + ["-s", str(IQ_RATE), "-"]

    def start(self):
        if self.active:
            return True
        exe = "rtl_fm" if self.mode == "wav" else "rtl_sdr"
        if shutil.which(exe) is None:
            print(f"!!! запись невозможна: не найден {exe} (sudo apt install rtl-sdr)")
            return False
        os.makedirs(self.out_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%SZ", time.gmtime())
        self.base = os.path.join(self.out_dir, f"{self.prefix}_{stamp}")
        self.path = self.base + (".wav" if self.mode == "wav" else ".cu8")
        self.bytes_written = 0
        self._stop.clear()

        cmd = self._command()
        self._log = open(self.base + ".log", "w")
        try:
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=self._log, bufsize=0)
        except OSError as e:
            print(f"!!! не удалось запустить {exe}: {e}")
            self._log.close()
            self.proc = None
            return False

        with open(self.base + ".txt", "w") as f:
            f.write(f"start_utc={stamp}\nsat={self.prefix}\nmode={self.mode}\nfreq_hz={self.freq_hz}\n"
                    f"sample_rate={AUDIO_RATE if self.mode == 'wav' else IQ_RATE}\n"
                    f"gain={self.gain}\nppm={self.ppm}\ncmd={' '.join(cmd)}\n")

        # ИСПРАВЛЕНО: процесс передаётся потоку аргументом, чтобы stop() (self.proc = None)
        # не ломал чтение
        self.thread = threading.Thread(target=self._pump, args=(self.proc,), daemon=True)
        self.thread.start()
        print(f"Запись начата: {self.path} ({self.freq_hz / 1e6:.4f} МГц, режим {self.mode})")
        return True

    def _pump(self, proc):
        out = None
        try:
            if self.mode == "wav":
                out = wave.open(self.path, "wb")
                out.setnchannels(1)
                out.setsampwidth(2)          # rtl_fm отдаёт int16 little-endian
                out.setframerate(AUDIO_RATE)
                write = out.writeframes
            else:
                out = open(self.path, "wb")
                write = out.write
            leftover = b""
            while not self._stop.is_set():
                chunk = proc.stdout.read(16384)
                if not chunk:
                    break
                # ИСПРАВЛЕНО: лишний байт переносится в следующий кусок, а не теряется
                # (иначе все следующие int16 сместились бы на байт -> шум)
                chunk = leftover + chunk
                if self.mode == "wav" and len(chunk) % 2:
                    leftover, chunk = chunk[-1:], chunk[:-1]
                else:
                    leftover = b""
                write(chunk)
                self.bytes_written += len(chunk)
        except Exception as e:
            print(f"!!! ошибка записи: {e}")
        finally:
            if out is not None:
                out.close()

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
        # сообщает, если rtl_fm/rtl_sdr неожиданно завершился
        if self.proc is not None and self.proc.poll() is not None:
            print(f"!!! процесс SDR завершился (код {self.proc.returncode}), запись прервана")
            self.stop()
