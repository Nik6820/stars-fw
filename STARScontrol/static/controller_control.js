const startForm = document.getElementById("controller-start-form");
const gotoForm = document.getElementById("controller-goto-form");
const feedback = document.getElementById("controller-feedback");
const startButton = document.getElementById("controller-start");
const stopButton = document.getElementById("controller-emergency");
const modeSelect = document.getElementById("controller-mode");
const commandButtons = document.querySelectorAll("[data-controller-action]");
let busy = false;
let controlState = null;
let requestNumber = 0;
function confirmMotion(message) {
    return controlState?.simulation === true || confirm(message);
}
function renderControls() {
    const running = Boolean(controlState && controlState.running);
    const ready = Boolean(controlState && controlState.ready);
    const mode = running ? controlState.mode : modeSelect.value;
    if (running) modeSelect.value = mode;
    modeSelect.disabled = busy || running || !controlState;
    for (const name of ["sat", "own"]) {
        const fieldset = document.getElementById(name + "-fields");
        fieldset.hidden = mode !== name;
        fieldset.disabled = mode !== name || running || busy;
    }
    for (const name of ["origin_confirmed", "calibrate"]) {
        startForm.elements[name].disabled = running || busy;
    }
    startButton.disabled = busy || running || !controlState;
    // STOP is not tied to the ordinary command busy flag; even during startup it is usable.
    stopButton.disabled = controlState ? !running : false;
    const cal = controlState?.calibration;
    gotoForm.querySelector("button").disabled = busy || !running || !ready || ["running", "failed"].includes(cal);
    commandButtons.forEach(button => {
        const action = button.dataset.controllerAction;
        button.hidden = Boolean(button.dataset.mode && button.dataset.mode !== mode);
        const allowed = cal === "running" ? ["stop_tracking", "rx_stop", "next_passes"].includes(action)
            : cal === "failed" ? ["calibrate", "stop_tracking", "rx_stop", "next_passes", "last"].includes(action) : true;
        button.disabled = busy || !running || !ready || !allowed;
    });
}

async function sendControllerCommand(data) {
    if (busy && data.action !== "emergency_stop") return;
    const serial = ++requestNumber;
    busy = true;
    renderControls();
    feedback.textContent = "Отправляем команду...";
    try {
        const response = await fetch("/api/controller/command", {
            method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(data)
        });
        const result = await response.json();
        if (!response.ok) throw new Error(result.error || "Ошибка команды");
        if (serial === requestNumber) feedback.textContent = "Команда принята сервером. Проверь результат в журнале.";
    } catch (error) {
        if (serial === requestNumber) feedback.textContent = "Ошибка: " + error.message;
    } finally {
        if (serial === requestNumber) {
            busy = false;
            await updateControlButtons();
        }
    }
}

async function updateControlButtons() {
    try {
        const response = await fetch("/api/real-controller", {cache: "no-store"});
        if (!response.ok) throw new Error("Нет связи");
        controlState = await response.json();
    } catch (error) {
        controlState = null;
    }
    renderControls();
}

modeSelect.addEventListener("change", renderControls);
startForm.addEventListener("submit", event => {
    event.preventDefault();
    const data = Object.fromEntries(new FormData(startForm).entries());
    data.action = "start";
    for (const name of ["origin_confirmed", "record", "calibrate", "auto", "save_iq", "verbose"]) {
        const input = startForm.elements[name];
        data[name] = !input.matches(":disabled") && input.checked;
    }
    if ((data.calibrate || data.auto) && !confirmMotion("Антенна может начать движение сразу. Механика проверена, зона свободна?")) return;
    sendControllerCommand(data);
});
gotoForm.addEventListener("submit", event => {
    event.preventDefault();
    const form = new FormData(gotoForm);
    if (!confirmMotion("Начать ручное наведение антенны?")) return;
    sendControllerCommand({action: "goto", azimuth: form.get("azimuth"), elevation: form.get("elevation")});
});
commandButtons.forEach(button => button.addEventListener("click", () => {
    const action = button.dataset.controllerAction;
    if (action.startsWith("calibrate") && !confirmMotion("Калибровка по концевикам: программные пределы не действуют. Механика и датчики проверены?")) return;
    if (["home", "quit"].includes(action) && !confirmMotion("Возможен возврат антенны к 0°, 90°. Продолжить?")) return;
    if (["track", "auto", "preposition"].includes(action) && !confirmMotion("Антенна может начать движение. Продолжить?")) return;
    sendControllerCommand({action});
}));
stopButton.addEventListener("click", () => sendControllerCommand({action: "emergency_stop"}));
renderControls();
updateControlButtons();
setInterval(updateControlButtons, 1000);
