import json
from urllib.error import URLError
from datetime import datetime
from flask import Flask, jsonify, render_template, request, redirect, url_for
from forecast import calculate_passes
from satellite_api import get_satellite, update_catalog
from trajectory import make_trajectory
from telemetry import (
    get_antenna_state,
    get_controller_test_state,
    get_controller_simulated_state
)
from telemetry_parser import parse_track_line
from controller_bridge import StarsBridge

app = Flask(__name__)
bridge = StarsBridge(
    "/home/takonef/stars-fw",
    "/home/takonef/stepper-env/bin/python"
)
@app.route("/update", methods=["POST"])
def update_satellites():
    with open("catalog.json", "r", encoding="utf-8") as file:
        catalog = json.load(file)

    updated = update_catalog(catalog)

    with open("catalog.json", "w", encoding="utf-8") as file:
        json.dump(catalog, file, ensure_ascii=False, indent=4)

    message = "Обновлено спутников: " + str(updated)

    return redirect(url_for("home", message=message))


@app.route("/passes")
def home():
    with open("catalog.json", "r", encoding="utf-8") as file:
        catalog = json.load(file)

    min_angle = request.args.get("min_angle", default=15, type=float)
    hours = request.args.get("hours", default=24, type=int)
    norad = request.args.get("norad", "")

    if min_angle < 0 or min_angle > 85:
        min_angle = 15

    if hours < 1 or hours > 96:
        hours = 24

    if norad == "":
        selected_catalog = catalog
    elif norad in catalog:
        selected_catalog = {norad: catalog[norad]}
    else:
        selected_catalog = {}

    passes = calculate_passes(selected_catalog, min_angle, hours)
    message = request.args.get("message", "")   
    return render_template(
    "index.html",
    passes=passes,
    catalog=catalog,
    min_angle=min_angle,
    hours=hours,
    selected_norad=norad,
    message=message
)


@app.route("/satellites")
def satellites():
    with open("catalog.json", "r", encoding="utf-8") as file:
        catalog = json.load(file)

    result = []

    for norad, data in catalog.items():
        result.append({
            "norad": norad,
            "name": data["OBJECT_NAME"]
        })

    return jsonify(result)

@app.route("/api/passes")
def show_passes():
    with open("catalog.json", "r", encoding="utf-8") as file:
        catalog = json.load(file)

    passes = calculate_passes(catalog)

    return jsonify(passes)

@app.route("/add", methods=["POST"])
def add_satellite():
    norad = request.form.get("norad", "").strip()

    if not norad.isdigit():
        return redirect(url_for("home", message="Некорректный NORAD"))
    norad = str(int(norad))
    with open("catalog.json", "r", encoding="utf-8") as file:
        catalog = json.load(file)

    if norad in catalog:
        return redirect(url_for("home", message="Спутник уже добавлен"))
    
    try:
        satellite = get_satellite(norad)
    except (URLError, TimeoutError, json.JSONDecodeError):
        return redirect(url_for("home", message="Ошибка получения данных"))

    if satellite is None:
        return redirect(url_for("home", message="Спутник не найден"))

    catalog[norad] = satellite

    with open("catalog.json", "w", encoding="utf-8") as file:
        json.dump(catalog, file, ensure_ascii=False, indent=4)

    return redirect(url_for("home", message="Спутник успешно добавлен"))


@app.route("/pass")
def pass_detail():
    norad = request.args.get("norad", "")
    peak = request.args.get("peak", "")
    hours = request.args.get("hours", default=24, type=int)
    min_angle = request.args.get("min_angle", default=15, type=float)

    if norad == "" or hours < 1 or hours > 96:
        return "Некорректные параметры", 400

    if min_angle < 0 or min_angle > 85:
        return "Некорректный угол", 400

    with open("catalog.json", "r", encoding="utf-8") as file:
        catalog = json.load(file)

    if norad not in catalog:
        return "Спутник не найден", 404

    selected = {norad: catalog[norad]}
    passes = calculate_passes(selected, min_angle, hours)

    
    try:
        peak_time = datetime.fromisoformat(peak)
    except ValueError:
        return "Некорректное время пролёта", 400

    for p in passes:
        current_time = datetime.fromisoformat(p["time_iso"])

        difference = abs((current_time - peak_time).total_seconds())

        if difference < 120:
            plot = make_trajectory(
                catalog[norad],
                p["rise_iso"],
                p["set_iso"]
            )

            return render_template("pass.html", p=p, plot=plot)

    return "Пролёт не найден. Обновите список.", 404

@app.route("/")
@app.route("/dashboard")
def dashboard():
    demo = request.args.get("demo") == "1"
    antenna = get_antenna_state(demo)

    with open("catalog.json", "r", encoding="utf-8") as file:
        catalog = json.load(file)

    passes = calculate_passes(catalog, 15, 24)

    if len(passes) > 0:
        next_pass = min(passes, key=get_rise)
    else:
        next_pass = None

    return render_template(
        "dashboard.html",
        antenna=antenna,
        next_pass=next_pass,
        catalog=catalog,
        controller_simulation=bridge.simulation
    )


def get_rise(p):
    return datetime.fromisoformat(p["rise_iso"])    


@app.route("/api/antenna")
def antenna_status():
    source = request.args.get("source", "")

    if source == "controller-sim":
        state = get_controller_simulated_state()
    elif source == "controller-test":
        state = get_controller_test_state()
    else:
        if request.args.get("demo") == "1":
            state = get_antenna_state(True)
        else:
            state = bridge.get_dashboard_state()

    return jsonify(state)



@app.route("/api/controller-test")
def controller_test():
    sample = (
        "[track] Спутник az 120.0° el 45.0° (600 км) | "
        "антенна az 118.5° (накоплено 118.5°) "
        "el 44.2° | ошибка 1.33°"
    )

    state = parse_track_line(sample)

    return jsonify({
        "source": "test",
        "telemetry": state
    })

@app.route("/api/real-controller")
def real_controller_status():
    return jsonify(bridge.get_status())

@app.route("/api/controller/command", methods=["POST"])
def controller_command():
    if request.headers.get("Origin") != request.host_url.rstrip("/"):
        return jsonify({"error": "Недопустимый источник запроса"}), 403

    if not request.is_json:
        return jsonify({"error": "Ожидается JSON"}), 400

    data = request.get_json(silent=True)

    if not isinstance(data, dict):
        return jsonify({"error": "Некорректные данные"}), 400

    action = data.get("action")

    try:
        if action == "start":
            mode = data.get("mode", "sat")
            if mode not in ("sat", "own"):
                raise ValueError("Неизвестный режим")
            options = dict(
                mode=mode,
                origin_confirmed=data.get("origin_confirmed") is True,
                calibrate=data.get("calibrate") is True,
            )
            if mode == "sat":
                with open("catalog.json", "r", encoding="utf-8") as file:
                    catalog = json.load(file)
                norad = str(data.get("norad", ""))
                if norad not in catalog:
                    raise ValueError("Спутника нет в каталоге")
                options.update(
                    norad=int(norad), frequency=float(data["frequency"]),
                    latitude=float(data["latitude"]), longitude=float(data["longitude"]),
                    height=float(data["height"]), satellite_name=catalog[norad]["OBJECT_NAME"],
                    record=data.get("record") is True, auto=data.get("auto") is True,
                    auto_min_el=float(data.get("auto_min_el", 30)),
                )
            else:
                options.update(frequency=float(data.get("own_frequency", 433.92)),
                               save_iq=data.get("save_iq") is True,
                               verbose=data.get("verbose") is True)
            bridge.start(**options)

        elif action == "emergency_stop":
            bridge.emergency_stop()

        elif action == "goto":
            bridge.send(
                "goto",
                azimuth=data.get("azimuth"),
                elevation=data.get("elevation")
            )

        else:
            bridge.send(action)

        return jsonify({"ok": True})

    except (ValueError, TypeError, KeyError) as error:
        return jsonify({"error": str(error)}), 400

    except (RuntimeError, OSError) as error:
        return jsonify({"error": str(error)}), 409

if __name__ == "__main__":
    app.run(
        host="127.0.0.1" if bridge.simulation else "0.0.0.0",
        port=5000,
        debug=False,
        use_reloader=False
    )