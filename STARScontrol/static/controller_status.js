async function updateController() {
    const status = document.getElementById("controller-status");
    const telemetry = document.getElementById("controller-telemetry");
    const logs = document.getElementById("controller-log");
    const cal = document.getElementById("controller-calibration");
    const rxPanel = document.getElementById("rx-panel");
    try {
        const response = await fetch("/api/real-controller", {cache: "no-store"});
        if (!response.ok) throw new Error("Ошибка сервера");
        const data = await response.json();
        const prefix = data.simulation ? "СИМУЛЯЦИЯ · " : "";
        const mode = data.mode === "own" ? "свой сигнал" : "спутник";
        status.textContent = prefix + (data.running ? (data.ready ? "Контроллер запущен · " + mode : "Запуск контроллера…") : "Контроллер не запущен");
        if (data.exit_code !== null && !data.running) status.textContent += ` (код ${data.exit_code})`;
        if (data.telemetry) {
            const t = data.telemetry;
            telemetry.textContent = `Антенна: az ${t.antenna_az.toFixed(1)}° (накоплено ${t.antenna_total.toFixed(1)}°), el ${t.antenna_el.toFixed(1)}° | ошибка ${t.error.toFixed(2)}°`;
        } else if (data.position) {
            const p = data.position;
            telemetry.textContent = `Последнее сообщённое положение: az ${p.azimuth ?? "—"}°, el ${p.elevation ?? "—"}°`;
        } else telemetry.textContent = "Нет свежих данных о положении";
        const calText = {not_done: "Не выполнялась в этом сеансе", running: "В процессе", finished: "Контроллер сообщил о завершении (проверь, какие оси)", failed: "Не завершена: положение требует проверки"};
        cal.textContent = "Калибровка: " + (calText[data.calibration] || "Нет данных");
        logs.textContent = data.last_messages.length ? data.last_messages.join("\n") : "Сообщений пока нет";
        rxPanel.hidden = data.mode !== "own";
        document.getElementById("rx-status").textContent = prefix + (data.rx_active ? "Приём запущен" : "Приём остановлен / не подтверждён");
        document.getElementById("rx-stats").textContent = `Сообщений: ${data.rx.count} | IQ: ${data.rx.megabytes ?? "—"} МБ | пропущено блоков: ${data.rx.dropped ?? "—"}`;
        const messages = document.getElementById("rx-messages");
        messages.replaceChildren();
        if (!data.messages.length) messages.textContent = "Принятых сообщений пока нет";
        for (const m of [...data.messages].reverse()) {
            const item = document.createElement("article");
            item.className = "rx-message";
            const meta = document.createElement("small");
            meta.textContent = `${m.time} · ID ${m.id} · ${m.chunks} пак. · SNR ${m.snr} дБ · Δf ${m.shift_khz} кГц`;
            const body = document.createElement("pre");
            body.textContent = m.text;
            item.append(meta, body);
            messages.append(item);
        }
    } catch (error) {
        status.textContent = "Нет связи с сервером";
        telemetry.textContent = "Данные недоступны";
        logs.textContent = "Не удалось получить журнал";
        cal.textContent = "Калибровка: нет данных";
        rxPanel.hidden = true;
    }
}
updateController();
setInterval(updateController, 1000);
