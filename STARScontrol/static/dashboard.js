
const params = new URLSearchParams(location.search);

const demo = params.get("demo") === "1";
const controllerTest = params.get("source") === "controller-test";
const controllerSim = params.get("source") === "controller-sim";


function formatAngle(value) {
    if (typeof value !== "number") {
        return "—°";
    }

    return value.toFixed(1) + "°";
}


function rotateIndicator(id, angle) {
    const element = document.getElementById(id);

    if (typeof angle !== "number") {
        element.style.opacity = "0";
        return;
    }

    element.style.opacity = "1";
    element.style.transform = `rotate(${angle}deg)`;
}


async function updateAntenna() {
    let url = "/api/antenna";

    if (controllerSim) {
        url += "?source=controller-sim";
    } else if (controllerTest) {
        url += "?source=controller-test";
    } else if (demo) {
        url += "?demo=1";
    }

    try {
        const response = await fetch(url);

        if (!response.ok) {
            throw new Error("Ошибка сервера");
        }

        const state = await response.json();

        document.getElementById("azimuth-value").textContent =
            formatAngle(state.azimuth);

        document.getElementById("elevation-value").textContent =
            formatAngle(state.elevation);

        document.getElementById("mode-value").textContent =
            state.mode;

        document.getElementById("satellite-value").textContent =
            state.satellite;

        let status = "Контроллер не подключён";

        if (state.source === "controller-sim") {
            status = "Симуляция контроллера";
        } else if (state.source === "controller-test") {
            status = "Тестовые данные контроллера";
        } else if (state.simulation) {
            status = "СИМУЛЯЦИЯ — тестовые данные";
        } else if (state.connected) {
            status = "Контроллер подключён";
        }

        document.getElementById("antenna-status").textContent = status;

        rotateIndicator("needle-holder", state.azimuth);
        rotateIndicator("target-needle-holder", state.target_azimuth);

        rotateIndicator(
            "tilt-arm",
            typeof state.elevation === "number" ? -state.elevation : null
        );

        rotateIndicator(
            "target-tilt-arm",
            typeof state.target_elevation === "number"
                ? -state.target_elevation
                : null
        );

        document.getElementById("compass-caption").textContent =
            "Антенна: " + formatAngle(state.azimuth) +
            " | Цель: " + formatAngle(state.target_azimuth);

        document.getElementById("tilt-caption").textContent =
            "Антенна: " + formatAngle(state.elevation) +
            " | Цель: " + formatAngle(state.target_elevation);

        document.getElementById("pointing-error").textContent =
            "Ошибка наведения: " + formatAngle(state.pointing_error);
        document.getElementById("position-note").textContent = state.position_note || "";

    } catch (error) {
        document.getElementById("antenna-status").textContent =
            "Нет связи с веб-сервером";

        document.getElementById("azimuth-value").textContent = "—°";
        document.getElementById("elevation-value").textContent = "—°";
        document.getElementById("mode-value").textContent = "Нет данных";
        document.getElementById("satellite-value").textContent = "Не выбран";

        rotateIndicator("needle-holder", null);
        rotateIndicator("target-needle-holder", null);
        rotateIndicator("tilt-arm", null);
        rotateIndicator("target-tilt-arm", null);

        document.getElementById("compass-caption").textContent =
            "Нет связи";

        document.getElementById("tilt-caption").textContent =
            "Нет связи";

        document.getElementById("pointing-error").textContent =
            "Ошибка наведения: —";
        document.getElementById("position-note").textContent = "Нет связи";
    }
}


updateAntenna();
setInterval(updateAntenna, 2000);
