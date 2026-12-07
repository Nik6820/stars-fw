"""
Приём и дешифровка собственного сигнала: Raspberry Pi Pico + CC1101 (E07-M1101D) -> RTL-SDR.

Радиоканал (прошивка pico_cc1101_tx): 433.92 МГц, GFSK, 2.4 кБод, девиация ~5.2 кГц,
преамбула 0xAA x4, синхрослово 0xD391, байт длины, данные. Кадр (после байта длины):
    [0xA5][id][idx][total][данные 0..40 байт][CRC16 hi][CRC16 lo]     CRC16-CCITT, init 0xFFFF
Сообщение (UTF-8) режется на кадры, приёмник собирает их по id; повторы отбрасываются.

Модуль работает в двух режимах:
  LiveDecoder  - отдельный ПОТОК: получает блоки IQ от recorder.SdrRecorder (feed) и
                 расшифровывает параллельно с управлением антенной. Основной цикл не ждёт.
  decode_file  - разбор готовой записи .cu8 (python3 cc1101_decoder.py запись.cu8 --shift -60000)

IQ: uint8, I/Q попеременно, 250 кГц. shift_hz - на какой частоте относительно центра записи
лежит сигнал: recorder настраивает SDR на (сигнал + offset), поэтому shift_hz = -offset.
"""

import argparse
import queue
import threading
import time
from collections import deque

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

OWN_FREQ_MHZ = 433.92

# ---- параметры канала (должны совпадать с прошивкой Pico) ----
FS = 250_000                                      # = recorder.IQ_RATE
BAUD = (256 + 131) * 2 ** 6 * 26e6 / 2 ** 28      # ~2399 бод (DRATE_E=6, DRATE_M=131)
SPS = FS / BAUD                                   # отсчётов на бит, ~104
FRAME_MAGIC = 0xA5
HDR_LEN, CRC_LEN, MAX_LEN = 4, 2, 61

# последний байт преамбулы + синхрослово
SYNC_BITS = np.array([int(c) for c in format(0xAAD391, "024b")], dtype=np.uint8)
MAX_SYNC_ERR = 2
SYNC16 = [int(c) for c in format(0xD391, "016b")]      # второе синхрослово

LPF_CUTOFF = 55_000       # Гц: полоса канала (допуск на уход частоты кварцев до +-45 кГц)
LPF_TAPS = 101
DETECT_SNR_DB = 7.0       # порог обнаружения пакета над шумом
STEP = FS // 4            # анализ каждые 0.25 с новых отсчётов
WIN = int(FS * 0.7)       # окно анализа 0.7 с (пакет <= ~0.26 с)


def crc16_ccitt(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def _make_lpf():
    n = np.arange(LPF_TAPS) - (LPF_TAPS - 1) / 2
    h = np.sinc(2 * LPF_CUTOFF / FS * n) * np.hamming(LPF_TAPS)
    return (h / h.sum()).astype(np.float32)


LPF = _make_lpf()


def boxcar(x, n):
    """Скользящее среднее длиной n (центрированное), длина результата = len(x)."""
    n = max(1, int(n))
    c = np.cumsum(np.concatenate(([0.0], x)), dtype=np.float64)
    idx = np.arange(len(x))
    lo = np.clip(idx - n // 2, 0, len(x))
    hi = np.clip(idx - n // 2 + n, 0, len(x))
    return (c[hi] - c[lo]) / np.maximum(hi - lo, 1)


def parse_bits(bits):
    """Поиск синхрослова и кадра в потоке битов -> (id, idx, total, data) или None."""
    n = len(bits)
    if n < 32:
        return None
    dist = (sliding_window_view(bits, 24) != SYNC_BITS).sum(axis=1)
    cands = np.where(dist <= MAX_SYNC_ERR)[0]
    for c in cands[np.argsort(dist[cands], kind="stable")]:
        p = int(c) + 24
        # CC1101 в режиме sync 30/32 передаёт синхрослово ДВАЖДЫ (D3 91 D3 91) - пропускаем второе.
        # Байт длины не может быть 0xD3 (>61), поэтому путаницы нет и с прошивкой в режиме 16/16.
        if p + 16 <= n and int((np.array(SYNC16) != bits[p:p + 16]).sum()) <= MAX_SYNC_ERR:
            p += 16
        if p + 8 > n:
            continue
        ln = int(np.packbits(bits[p:p + 8])[0])
        if ln < HDR_LEN + CRC_LEN or ln > MAX_LEN:
            continue
        end = p + 8 + ln * 8
        if end > n:
            continue
        body = bytes(np.packbits(bits[p + 8:end]))
        if body[0] != FRAME_MAGIC:
            continue
        if crc16_ccitt(body[:-2]) != (body[-2] << 8) | body[-1]:
            continue
        return body[1], body[2], body[3], body[4:-2]
    return None


class Demod:
    """Потоковый демодулятор: push(байты IQ) -> список (кадр, snr_дБ, сдвиг_Гц)."""

    def __init__(self, shift_hz, snr_db=DETECT_SNR_DB):
        self.shift = int(shift_hz)
        self.snr_db = snr_db
        self.n = 0                                   # всего принято отсчётов
        self.hist = np.zeros(LPF_TAPS - 1, dtype=np.complex64)
        self.prev = np.complex64(0)
        self.p = np.zeros(0, dtype=np.float32)       # мощность (после фильтра)
        self.f = np.zeros(0, dtype=np.float32)       # мгновенная частота, Гц
        self.floor_hist = deque(maxlen=12)
        self.seen = deque()                          # начала уже разобранных пакетов (абс. отсчёт)

    def push(self, raw):
        u = np.frombuffer(raw, dtype=np.uint8).astype(np.float32) - 127.5
        x = (u[0::2] + 1j * u[1::2]).astype(np.complex64)
        # возвращаем сигнал в ноль: умножение на exp(-j2pi*shift*t) (целочисленная фаза - без накопления ошибки)
        k = ((self.n + np.arange(len(x), dtype=np.int64)) * self.shift) % FS
        x *= np.exp(-2j * np.pi * k / FS).astype(np.complex64)
        self.n += len(x)
        # фильтр канала (с историей между блоками), отдельно I и Q - быстрее, чем complex
        z = np.concatenate((self.hist, x))
        self.hist = z[-(LPF_TAPS - 1):]
        y = (np.convolve(z.real, LPF, "valid") + 1j * np.convolve(z.imag, LPF, "valid")).astype(np.complex64)
        p = (y.real ** 2 + y.imag ** 2).astype(np.float32)
        yy = np.concatenate(([self.prev], y))
        f = (np.angle(yy[1:] * np.conj(yy[:-1])) * (FS / (2 * np.pi))).astype(np.float32)
        self.prev = y[-1]
        self.p = np.concatenate((self.p, p))[-WIN:]
        self.f = np.concatenate((self.f, f))[-WIN:]
        return self._analyze()

    def _analyze(self):
        if len(self.p) < WIN // 2:
            return []
        ps = boxcar(self.p, FS // 1000)              # огибающая, окно 1 мс
        self.floor_hist.append(float(np.percentile(ps, 10)))
        floor = max(min(self.floor_hist), 1e-12)
        mask = ps > floor * 10 ** (self.snr_db / 10)
        d = np.diff(mask.astype(np.int8))
        starts = list(np.where(d == 1)[0] + 1)
        ends = list(np.where(d == -1)[0] + 1)
        if mask[0]:
            starts.insert(0, 0)
        if mask[-1]:
            ends.append(len(mask))
        runs = []
        for s, e in zip(starts, ends):
            if runs and s - runs[-1][1] < FS * 0.003:    # склеиваем провалы < 3 мс
                runs[-1][1] = e
            else:
                runs.append([s, e])
        runs = [r for r in runs if (r[1] - r[0]) > FS * 0.03]

        base = self.n - len(self.p)
        while self.seen and self.seen[0] < base - FS:
            self.seen.popleft()
        out, fsm = [], None
        for s, e in runs:
            if s == 0 or e >= len(ps):               # пакет обрезан краем окна - дождёмся полного
                continue
            if any(abs(base + s - a) < FS * 0.05 for a in self.seen):
                continue                              # этот пакет уже разобран
            self.seen.append(base + s)
            if fsm is None:
                fsm = boxcar(self.f, SPS)             # интегрирование частоты по длине бита
            frame = self._decode_burst(fsm, s, e)
            if frame:
                snr = 10 * np.log10(ps[s:e].mean() / floor)
                out.append((frame[0], float(snr), frame[1]))
        return out

    @staticmethod
    def _decode_burst(fsm, s, e):
        s0, e0 = max(0, s - int(FS * 0.002)), min(len(fsm), e + int(FS * 0.002))
        seg = fsm[s0:e0]
        core = seg[int(SPS):-int(SPS)] if len(seg) > 4 * SPS else seg
        lo, hi = np.percentile(core, [10, 90])
        if hi - lo < 2000:                            # нет FSK-манипуляции
            return None
        mid = (lo + hi) / 2                           # порог между "0" и "1" - убирает уход частоты
        nb = int(len(seg) / SPS)
        for pol in (0, 1):
            for ph in np.linspace(0, SPS, 16, endpoint=False):   # перебор фазы тактирования
                idx = (ph + np.arange(nb) * SPS).astype(int)
                idx = idx[idx < len(seg)]
                bits = (seg[idx] > mid).astype(np.uint8)
                if pol:
                    bits ^= 1
                fr = parse_bits(bits)
                if fr:
                    return fr, float(mid)
        return None


class Assembler:
    """Собирает сообщения из кадров; дубли (повторы передатчика) отбрасывает."""
    DUP_WINDOW = 30.0     # с: то же сообщение с тем же id - дубль
    PARTIAL_TTL = 60.0    # с: неполное сообщение забываем

    def __init__(self, on_done, on_note=print):
        self.pending, self.done = {}, {}
        self.on_done, self.on_note = on_done, on_note

    def add(self, frame, snr, shift):
        now = time.time()
        mid, idx, total, data = frame
        if total == 0 or idx >= total:
            return
        m = self.pending.get(mid)
        if m is None or m["total"] != total:
            m = self.pending[mid] = dict(total=total, chunks={}, t=now, snr=[], shift=[])
        m["chunks"][idx] = data
        m["snr"].append(snr)
        m["shift"].append(shift)
        if len(m["chunks"]) == total:
            payload = b"".join(m["chunks"][i] for i in range(total))
            del self.pending[mid]
            key = (mid, hash(payload))
            dup = now - self.done.get(key, -1e9) < self.DUP_WINDOW
            self.done[key] = now
            if not dup:
                self.on_done(dict(id=mid, chunks=total, payload=payload,
                                  text=payload.decode("utf-8", errors="replace"),
                                  snr=float(np.mean(m["snr"])), shift_hz=float(np.mean(m["shift"])), t=now))
        for k in [k for k, v in self.pending.items() if now - v["t"] > self.PARTIAL_TTL]:
            v = self.pending.pop(k)
            self.on_note(f"[rx] сообщение id={k}: принято {len(v['chunks'])}/{v['total']} пакетов - сброшено")
        for k in [k for k, v in self.done.items() if now - v > self.DUP_WINDOW]:
            del self.done[k]


def format_message(info):
    return (f"[{time.strftime('%H:%M:%S', time.localtime(info['t']))}] ПРИНЯТО id={info['id']}, "
            f"пакетов: {info['chunks']}, SNR {info['snr']:.0f} дБ, сдвиг частоты {info['shift_hz'] / 1000:+.1f} кГц\n"
            f"    {info['text']}")


class LiveDecoder:
    """Расшифровка в отдельном потоке. feed(блок IQ) можно вызывать из любого потока и он не блокируется:
    если декодер не успевает, блоки отбрасываются (счётчик dropped), антенна от этого не страдает."""

    def __init__(self, shift_hz, snr_db=DETECT_SNR_DB, on_message=None, log_path=None, verbose=False):
        self.shift_hz, self.snr_db = int(shift_hz), snr_db
        self.on_message = on_message          # необязательно: f(info) для каждого принятого сообщения
        self.log_path, self.verbose = log_path, verbose
        self.q = None
        self.thread = None
        self.dropped = 0
        self.count = 0                        # принято сообщений

    @property
    def active(self):
        return self.thread is not None

    def start(self):
        if self.active:
            return
        self.q = queue.Queue(maxsize=400)     # 400 x 16 КБ = ~13 с запаса
        self.dropped = 0
        self.thread = threading.Thread(target=self._run, args=(self.q,), daemon=True, name="cc1101-decoder")
        self.thread.start()

    def stop(self):
        if not self.active:
            return
        th, q, self.thread = self.thread, self.q, None
        try:
            q.put(None, timeout=1)
        except queue.Full:
            pass
        th.join(timeout=5)

    def feed(self, chunk):
        if self.thread is None:
            return
        try:
            self.q.put_nowait(chunk)
        except queue.Full:
            self.dropped += 1

    # --- поток ---
    def _emit(self, info):
        self.count += 1
        print(format_message(info), flush=True)
        if self.log_path:
            try:
                with open(self.log_path, "a", encoding="utf-8") as f:
                    f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(info['t']))}\t"
                            f"id={info['id']}\tsnr={info['snr']:.0f}\t{info['text']}\n")
            except OSError as e:
                print(f"[rx] не удалось записать лог: {e}")
        if self.on_message:
            try:
                self.on_message(info)
            except Exception as e:
                print(f"[rx] ошибка обработчика сообщения: {e}")

    def _run(self, q):
        demod, asm = Demod(self.shift_hz, self.snr_db), Assembler(self._emit)
        pending = bytearray()
        while True:
            try:
                chunk = q.get(timeout=0.5)
            except queue.Empty:
                continue
            if chunk is None:
                break
            pending += chunk
            if len(pending) < STEP * 2:
                continue
            n = len(pending) // 2 * 2             # рвать пару I/Q нельзя (read() из pipe может вернуть нечётное число байт)
            data = bytes(pending[:n])
            del pending[:n]
            try:
                for frame, snr, shift in demod.push(data):
                    if self.verbose:
                        print(f"[rx] пакет id={frame[0]} {frame[1] + 1}/{frame[2]} SNR {snr:.0f} дБ", flush=True)
                    asm.add(frame, snr, shift)
            except Exception as e:
                print(f"[rx] ошибка декодера: {e!r}", flush=True)


def decode_file(path, shift_hz, snr_db=DETECT_SNR_DB, verbose=False):
    msgs = []
    asm = Assembler(lambda i: (msgs.append(i), print(format_message(i), flush=True)))
    demod = Demod(shift_hz, snr_db)
    with open(path, "rb") as f:
        while True:
            raw = f.read(STEP * 2)
            if len(raw) < 2:
                break
            for frame, snr, shift in demod.push(raw[:len(raw) // 2 * 2]):
                if verbose:
                    print(f"пакет id={frame[0]} {frame[1] + 1}/{frame[2]} SNR {snr:.0f} дБ")
                asm.add(frame, snr, shift)
    return msgs


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Разбор записи .cu8 с сигналом Pico + CC1101")
    ap.add_argument("file")
    ap.add_argument("--shift", type=float, default=-60000,
                    help="частота сигнала относительно центра записи, Гц (= -offset_hz из .txt рядом с записью)")
    ap.add_argument("--snr", type=float, default=DETECT_SNR_DB)
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    decode_file(a.file, a.shift, a.snr, a.verbose)
