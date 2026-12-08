import sys
import os
import math
import signal
import subprocess
import time
from collections import deque
from pathlib import Path
from threading import Lock, Thread

from telemetry_parser import (parse_track_line, parse_position_line,
                              parse_rx_status, parse_message_header)

COMMON = {"home": "home", "calibrate": "cal", "calibrate_az": "cal az",
          "calibrate_el": "cal el", "quit": "q", "stop_tracking": "s"}
SAT = {"track": "t", "auto": "auto", "preposition": "pre", "next_passes": "n",
       "update_tle": "u", "toggle_record": "rec"}
OWN = {"rx_start": "rx", "rx_stop": "s", "last": "last"}
CAL_ACTIONS = {"calibrate", "calibrate_az", "calibrate_el"}


class StarsBridge:
    def __init__(self, project_dir, python_path):
        self.project_dir = Path(project_dir)
        self.python_path = str(python_path)
        # Windows never starts the real controller. Optional explicit Linux test mode.
        self.simulation = sys.platform == "win32" or os.environ.get("STARS_SIMULATION") == "1"
        self.lock = Lock()
        self.lock_file = None
        self.process = None
        self.sim_running = False
        self.logs = deque(maxlen=150)
        self.messages = deque(maxlen=50)
        self.reset()

    def reset(self):
        self.mode = None
        self.phase = "stopped"
        self.ready = False
        self.telemetry = None
        self.telemetry_time = None
        self.position = None
        self.norad = None
        self.satellite_name = "Не выбран"
        self.calibration = "not_done"
        self.rx_active = False
        self.rx = {"count": 0, "megabytes": None, "dropped": None}
        self.pending_message = None
        self.exit_code = None
        self.sim_next = 0.0
        self.sim_goal = None
        self.sim_auto = False
        self.sim_record = False
        self.sim_quit = False
        self.sim_cal_axes = set()
        self.logs.clear()
        self.messages.clear()

    def is_running(self):
        return self.sim_running if self.simulation else (
            self.process is not None and self.process.poll() is None)

    @staticmethod
    def build_command(python_path, main_file, *, mode, norad, frequency,
                      latitude, longitude, height, record, calibrate, auto,
                      auto_min_el, save_iq, verbose):
        command = [str(python_path), "-u", str(main_file)]
        if mode == "sat":
            command += ["--norad", str(norad), "--freq", str(frequency),
                        "--lat", str(latitude), "--lon", str(longitude),
                        "--alt", str(height), "--auto-min-el", str(auto_min_el)]
            if not record:
                command.append("--no-rec")
            if auto:
                command.append("--auto")
        else:
            command += ["--own", "--freq", str(frequency)]
            if save_iq:
                command.append("--save-iq")
            if verbose:
                command.append("--verbose")
        if calibrate:
            command.append("--cal")
        return command

    def start(self, norad=None, frequency=433.92, latitude=None, longitude=None,
              height=None, origin_confirmed=False, satellite_name="Спутник",
              record=False, mode="sat", calibrate=False, auto=False,
              auto_min_el=30, save_iq=False, verbose=False):
        if mode not in ("sat", "own"):
            raise ValueError("Неизвестный режим")
        if not origin_confirmed:
            raise ValueError("Подтверди исходное положение: север, угол места 90°")
        if not math.isfinite(frequency) or not 420 <= frequency <= 440:
            raise ValueError("Частота должна быть в диапазоне 420–440 МГц")
        if mode == "sat":
            if not isinstance(norad, int) or not 1 <= norad <= 999999:
                raise ValueError("Некорректный NORAD")
            if not all(math.isfinite(x) for x in (latitude, longitude, height, auto_min_el)):
                raise ValueError("Параметры должны быть конечными числами")
            if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
                raise ValueError("Некорректные координаты")
            if not -500 <= height <= 9000 or not 0 <= auto_min_el <= 90:
                raise ValueError("Некорректная высота станции или угол автопролёта")
        elif auto:
            raise ValueError("Автоматическое сопровождение доступно только в спутниковом режиме")
        main_file = self.project_dir / "main.py"
        command = self.build_command(self.python_path, main_file, mode=mode,
            norad=norad, frequency=frequency, latitude=latitude, longitude=longitude,
            height=height, record=record, calibrate=calibrate, auto=auto,
            auto_min_el=auto_min_el, save_iq=save_iq, verbose=verbose)

        with self.lock:
            if self.is_running() or self.lock_file is not None:
                raise RuntimeError("Контроллер уже запущен или завершает работу")
            if not self.simulation:
                if sys.platform != "linux":
                    raise RuntimeError("Реальный контроллер доступен только на Raspberry Pi")
                if not main_file.is_file():
                    raise FileNotFoundError(main_file)
                import fcntl
                lock_file = open(Path.home() / ".starscontrol-controller.lock", "a+")
                try:
                    fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                    process = subprocess.Popen(command, cwd=self.project_dir,
                        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                        errors="replace", bufsize=1)
                except BlockingIOError:
                    lock_file.close()
                    raise RuntimeError("Контроллер занят другим STARS Control")
                except Exception:
                    lock_file.close()
                    raise
                self.process, self.lock_file = process, lock_file
            self.reset()
            self.mode, self.norad = mode, norad if mode == "sat" else None
            self.satellite_name = satellite_name if mode == "sat" else "Свой сигнал"
            self.phase = "starting"
            if calibrate:
                self.calibration = "running"
            if self.simulation:
                self.sim_running, self.ready = True, True
                self.position = {"azimuth": 0.0, "elevation": 90.0}
                self.phase = "calibrating" if calibrate else "idle"
                self.sim_next = time.monotonic() + (2 if calibrate else 0)
                self.sim_auto = auto
                self.sim_record = record
                self.sim_cal_axes = {"az", "el"} if calibrate else set()
                self.rx_active = mode == "own"
                self.logs.append("[SIM] Контроллер запущен; оборудование не используется")
            else:
                Thread(target=self.read_output, args=(process,), daemon=True).start()

    def consume_line(self, raw):
        # Called under the lock. Preserve leading spaces for the first line of RX text.
        raw = raw.rstrip("\r\n")
        line = raw.strip()
        self.logs.append(raw)
        if self.pending_message is not None:
            if raw.startswith("    "):
                self.pending_message["text"] = raw[4:]
                self.messages.append(self.pending_message)
                self.pending_message = None
                return
            self.messages.append(self.pending_message)
            self.pending_message = None
        if raw.startswith(" "):
            return
        if self.mode == "own":
            message = parse_message_header(line)
            if message:
                self.pending_message = message
                self.rx["count"] += 1
                return
            rx = parse_rx_status(line)
            if rx:
                self.rx = rx
            if line.startswith("Приём и расшифровка запущены"):
                self.rx_active = True
            elif line.startswith(("Приём остановлен", "Запись остановлена:", "!!! процесс SDR завершился")):
                self.rx_active = False
        if line.startswith(("Команды (Enter", 'Режим "свой сигнал" - команды:')):
            self.ready = True
            if self.phase == "starting":
                self.phase = "calibrating" if self.calibration == "running" else "idle"
        if line.startswith("Калибровка по концевикам запущена"):
            self.calibration, self.phase = "running", "calibrating"
            self.position, self.telemetry = None, None
        elif line.startswith("Калибровка завершена:"):
            # The firmware's textual completion message does not identify both axes.
            self.calibration, self.phase = "finished", "idle"
        elif line.startswith(("!!! Калибровка не удалась", "Калибровка прервана")):
            self.calibration, self.phase = "failed", "idle"
            self.position, self.telemetry = None, None
        elif line.startswith(("Сопровождение начато", "*** СПУТНИК ПОЯВИЛСЯ")):
            self.phase = "tracking"
        elif line.startswith(("Сопровождение остановлено", "Сопровождение завершено", "Пролёт завершён")):
            self.phase = "idle"
            self.telemetry = None
        elif line.startswith(("Наведение в az", "Возврат в исходное положение", "Антенна выставляется", "Возвращаю антенну")):
            self.phase = "goto"
            self.position, self.telemetry = None, None
        pose = parse_position_line(line)
        if pose:
            self.position, self.phase = pose, "idle"
            self.telemetry = None
        t = parse_track_line(line) if self.mode == "sat" else None
        if t:
            self.telemetry, self.telemetry_time = t, time.monotonic()
            self.phase = "tracking"
            self.position = {"azimuth": t["antenna_total"], "elevation": t["antenna_el"]}

    def read_output(self, process):
        try:
            for raw in process.stdout:
                with self.lock:
                    if process is not self.process:
                        return
                    self.consume_line(raw)
        finally:
            code = process.wait()
            with self.lock:
                if process is self.process:
                    self.ready, self.rx_active = False, False
                    self.phase, self.exit_code = "stopped", code
                    self.telemetry, self.position = None, None
                    if self.pending_message:
                        self.messages.append(self.pending_message)
                        self.pending_message = None
                    self.logs.append(f"[web] Контроллер завершился (код {code})")
                    if self.lock_file is not None:
                        self.lock_file.close()
                        self.lock_file = None

    def send(self, action, azimuth=None, elevation=None):
        with self.lock:
            if not self.is_running():
                raise RuntimeError("Сначала запусти контроллер")
            if not self.ready:
                raise RuntimeError("Контроллер ещё запускается")
            commands = {**COMMON, **(SAT if self.mode == "sat" else OWN)}
            if action == "goto":
                azimuth, elevation = float(azimuth), float(elevation)
                if not all(math.isfinite(x) for x in (azimuth, elevation)):
                    raise ValueError("Некорректные углы")
                if not (-360 <= azimuth <= 360 and 0 <= elevation <= 180):
                    raise ValueError("Азимут −360…360°, угол места 0…180°")
                command = f"goto {azimuth:.2f} {elevation:.2f}"
            elif action in commands:
                command = commands[action]
            else:
                raise ValueError("Команда недоступна в выбранном режиме")
            if self.calibration == "running" and action not in ("stop_tracking", "rx_stop", "next_passes"):
                raise RuntimeError("Идёт калибровка; сначала дождись завершения или прерви её")
            if self.calibration == "failed" and action not in {"calibrate", "stop_tracking", "rx_stop", "next_passes", "last"}:
                raise RuntimeError("Положение после калибровки не определено; повтори калибровку или останови контроллер")
            if self.simulation:
                self.sim_send(action, azimuth, elevation)
                return
            self.process.stdin.write(command + "\n")
            self.process.stdin.flush()
            if action in CAL_ACTIONS:
                self.calibration, self.phase = "running", "calibrating"
                self.position, self.telemetry = None, None
            elif action in ("goto", "home", "preposition", "quit"):
                self.position, self.telemetry = None, None
            elif action == "stop_tracking" and self.phase == "tracking":
                self.telemetry = None

    def emergency_stop(self):
        with self.lock:
            if not self.is_running():
                raise RuntimeError("Контроллер не запущен")
            if self.simulation:
                self.sim_running, self.ready, self.rx_active = False, False, False
                self.phase = "stopped"
                self.telemetry, self.position = None, None
                self.logs.append("[SIM] Остановка симуляции")
            else:
                self.process.send_signal(signal.SIGINT)
                self.logs.append("[web] SIGINT отправлен. Исходное положение требует проверки.")

    def sim_send(self, action, azimuth, elevation):
        self.logs.append("[SIM] " + action)
        if action in CAL_ACTIONS:
            self.calibration, self.phase = "running", "calibrating"
            self.sim_auto = False
            self.sim_cal_axes = {"az", "el"} if action == "calibrate" else {"az" if action == "calibrate_az" else "el"}
            self.sim_next = time.monotonic() + 2
            self.telemetry = None
        elif action in ("stop_tracking", "rx_stop"):
            if self.calibration == "running":
                self.calibration, self.phase = "failed", "idle"
                self.position = None
            else:
                if self.mode == "own":
                    self.rx_active = False
                else:
                    self.sim_auto = False
                    if self.phase == "tracking":
                        self.phase = "idle"
                        self.telemetry = None
        elif action in ("goto", "home", "quit", "preposition"):
            self.sim_goal = (azimuth, elevation) if action == "goto" else ((120, 10) if action == "preposition" else (0, 90))
            self.sim_quit = action == "quit"
            self.sim_auto = False
            self.telemetry = None
            self.phase = "goto"
            self.sim_next = time.monotonic() + 1
        elif action == "track":
            self.phase = "tracking"
        elif action == "auto":
            self.sim_auto = not self.sim_auto
            if self.sim_auto:
                self.phase = "tracking"
        elif action == "toggle_record":
            self.sim_record = not self.sim_record
        elif action == "rx_start":
            self.rx_active = True
        elif action == "last":
            for m in self.messages:
                self.logs.append(f"[SIM] id={m['id']}: {m['text']}")

    def sim_tick(self):
        if not self.sim_running:
            return
        now = time.monotonic()
        if self.phase == "calibrating" and now >= self.sim_next:
            previous = self.position or {"azimuth": None, "elevation": None}
            self.position = {"azimuth": 0.0 if "az" in self.sim_cal_axes else previous["azimuth"],
                             "elevation": 90.0 if "el" in self.sim_cal_axes else previous["elevation"]}
            self.calibration, self.phase = "finished", "idle"
            self.logs.append("[SIM] Калибровка завершена")
            if self.sim_auto:
                self.phase = "tracking"
        if self.phase == "goto" and now >= self.sim_next:
            self.position = dict(zip(("azimuth", "elevation"), self.sim_goal))
            self.phase = "idle"
            if self.sim_quit:
                self.sim_running, self.ready, self.rx_active = False, False, False
                self.phase = "stopped"
                self.position = None
        if self.phase == "idle" and self.sim_auto and self.mode == "sat":
            self.phase = "tracking"
        if self.phase == "tracking":
            az = 180 + 100 * math.sin(now / 20)
            el = 45 + 35 * math.sin(now / 30)
            self.telemetry = {"satellite_az": az, "satellite_el": el, "antenna_az": az-1,
                "antenna_total": az-1, "antenna_el": el-0.5, "error": 1.12, "mode": "track"}
            self.position = {"azimuth": az-1, "elevation": el-0.5}
            self.telemetry_time = now
        if self.mode == "own" and self.rx_active and now >= self.sim_next and self.phase not in ("goto", "calibrating"):
            self.rx["count"] += 1
            self.rx["megabytes"] = self.rx["count"] * 2
            self.rx["dropped"] = 0
            m = {"time": time.strftime("%H:%M:%S"), "id": self.rx["count"], "chunks": 3,
                 "snr": 24.0, "shift_khz": 1.2, "text": "[SIM] Тестовое сообщение STARS"}
            self.messages.append(m)
            self.logs.append(m["text"])
            self.sim_next = now + 5

    def get_status(self):
        with self.lock:
            if self.simulation:
                self.sim_tick()
            running = self.is_running()
            fresh = running and self.telemetry_time is not None and time.monotonic()-self.telemetry_time < 4
            return {"running": running, "ready": running and self.ready,
                    "simulation": self.simulation, "mode": self.mode,
                    "phase": self.phase if running else "stopped", "calibration": self.calibration,
                    "pid": self.process.pid if running and not self.simulation else None,
                    "norad": self.norad if running else None,
                    "satellite": self.satellite_name if running else "Не выбран",
                    "telemetry": self.telemetry if fresh else None,
                    "position": self.position if running and (self.phase != "tracking" or fresh) else None,
                    "rx_active": running and self.rx_active, "rx": dict(self.rx),
                    "messages": list(self.messages), "exit_code": self.exit_code,
                    "last_messages": list(self.logs)[-30:]}

    def get_dashboard_state(self):
        s = self.get_status()
        t, p = s["telemetry"], s["position"]
        az = p["azimuth"] if p else None
        names = {"starting": "Запуск", "idle": "Ожидание", "goto": "Наведение",
                 "calibrating": "Калибровка", "tracking": "Сопровождение", "stopped": "Нет данных"}
        return {"connected": s["running"], "simulation": self.simulation,
                "source": "bridge-sim" if self.simulation else "real",
                "azimuth": az % 360 if az is not None else None,
                "elevation": p["elevation"] if p else None,
                "target_azimuth": t["satellite_az"] if t else None,
                "target_elevation": t["satellite_el"] if t else None,
                "pointing_error": t["error"] if t else None,
                "position_note": "Расчётное положение при сопровождении" if t else "Последнее сообщённое положение" if p else "Нет данных о положении",
                "mode": "Приём своего сигнала" if s["rx_active"] and s["phase"] == "idle" else names.get(s["phase"], "Нет данных"),
                "satellite": s["satellite"]}
