"use strict";

(() => {
    const byId = (id) => document.getElementById(id);
    const camera = byId("camera");
    const stage = byId("camera-stage");
    const target = byId("camera-target");
    const marker = byId("target-marker");
    const streamURL = camera.getAttribute("src");
    const modeButtons = document.querySelectorAll("[data-mode]");
    const clock = new Intl.DateTimeFormat(undefined, { hour: "2-digit", minute: "2-digit", second: "2-digit", hour12: false });
    let mode = "observe";
    let cameraReady = false;
    let selectionPending = false;
    let connectionState = "pending";
    let hasBall = false;
    let hasIntercept = false;
    let selection = { x: 0.5, y: 0.5 };
    let pollingTimer;
    let pollingController;
    let cameraTimer;
    let toastTimer;

    const validPoint = (point) => point && [point.x, point.y, point.z].every(Number.isFinite);
    const number = (value) => Number.isFinite(value) ? value.toFixed(2) : "—";

    function renderCoordinates(id, point) {
        byId(id).querySelectorAll("[data-axis]").forEach((cell) => {
            cell.textContent = number(point?.[cell.dataset.axis]);
        });
    }

    function showToast(message) {
        clearTimeout(toastTimer);
        byId("toast").textContent = message;
        byId("toast").hidden = false;
        toastTimer = setTimeout(() => { byId("toast").hidden = true; }, 4500);
    }

    function addEvent(message, isError = false) {
        const list = byId("activity-list");
        list.querySelector(".activity-empty")?.remove();
        const item = document.createElement("li");
        const icon = document.createElement("span");
        icon.className = `event-icon${isError ? " error" : ""}`;
        icon.textContent = isError ? "!" : "↗";
        icon.setAttribute("aria-hidden", "true");
        const description = document.createElement("div");
        description.className = "event-description";
        description.textContent = message;
        const timestamp = document.createElement("time");
        const now = new Date();
        timestamp.dateTime = now.toISOString();
        timestamp.textContent = clock.format(now);
        description.append(timestamp);
        item.append(icon, description);
        list.prepend(item);
        while (list.children.length > 30) list.lastElementChild.remove();
    }

    async function fetchWithTimeout(url, options = {}) {
        const controller = new AbortController();
        const timer = setTimeout(() => controller.abort(), 5000);
        try {
            const response = await fetch(url, { cache: "no-store", ...options, signal: controller.signal });
            if (!response.ok) throw new Error(`Request failed (${response.status})`);
            return response;
        } finally {
            clearTimeout(timer);
        }
    }

    function syncInteraction() {
        target.disabled = !cameraReady || mode !== "manual" || selectionPending;
        stage.classList.toggle("manual", mode === "manual");
    }

    function setCameraState(state) {
        const ready = state === "ready";
        const wasReady = cameraReady;
        cameraReady = ready;
        stage.classList.toggle("ready", ready);
        byId("camera-empty").hidden = ready;
        byId("retry-camera").hidden = state !== "unavailable";
        byId("camera-metric").textContent = ready ? "Live view" : state === "connecting" ? "Connecting" : "Unavailable";
        byId("stream-badge").textContent = ready ? "LIVE FEED" : state === "connecting" ? "CONNECTING" : "NO SIGNAL";
        byId("stream-badge").classList.toggle("live", ready);
        byId("camera-caption").textContent = ready ? "Camera stream connected" : state === "connecting" ? "Waiting for camera connection" : "Camera stream unavailable";
        if (state === "unavailable") {
            byId("camera-empty-title").textContent = "Your field of view is on standby";
            byId("camera-empty-copy").textContent = "Check the camera connection, then reconnect to the live feed.";
            marker.hidden = true;
            if (wasReady) addEvent("Camera stream disconnected.", true);
        } else if (ready) {
            clearTimeout(cameraTimer);
            if (!wasReady) addEvent("Camera stream connected.");
        }
        syncInteraction();
    }

    function startCameraTimeout() {
        clearTimeout(cameraTimer);
        cameraTimer = setTimeout(() => {
            if (camera.naturalWidth > 0) setCameraState("ready");
            else setCameraState("unavailable");
        }, 8000);
    }

    camera.addEventListener("load", () => setCameraState("ready"));
    camera.addEventListener("error", () => {
        clearTimeout(cameraTimer);
        setCameraState("unavailable");
    });
    byId("retry-camera").addEventListener("click", () => {
        setCameraState("connecting");
        byId("camera-empty-title").textContent = "Reconnecting to your camera";
        byId("camera-empty-copy").textContent = "The live feed will appear here when available.";
        const url = new URL(streamURL, window.location.href);
        url.searchParams.set("reconnect", Date.now());
        camera.src = url.href;
        startCameraTimeout();
        addEvent("Camera reconnection requested.");
    });

    modeButtons.forEach((button) => button.addEventListener("click", () => {
        mode = button.dataset.mode;
        modeButtons.forEach((item) => {
            const selected = item.dataset.mode === mode;
            item.classList.toggle("selected", selected);
            item.setAttribute("aria-pressed", String(selected));
        });
        byId("mode-help").textContent = mode === "manual"
            ? "Click a point in the feed to calculate its position and angles. Keyboard: arrows, then Enter."
            : "Follow the live feed without selecting a point.";
        byId("camera-mode-label").textContent = mode === "manual" ? "POINT SELECTION MODE" : "OBSERVATION MODE";
        marker.hidden = true;
        syncInteraction();
    }));

    function showMarker() {
        marker.style.left = `${selection.x * 100}%`;
        marker.style.top = `${selection.y * 100}%`;
        marker.hidden = false;
    }

    target.addEventListener("keydown", (event) => {
        const changes = { ArrowLeft: [-0.02, 0], ArrowRight: [0.02, 0], ArrowUp: [0, -0.02], ArrowDown: [0, 0.02] };
        if (!changes[event.key]) return;
        event.preventDefault();
        const [dx, dy] = changes[event.key];
        selection.x = Math.max(0, Math.min(0.999, selection.x + dx));
        selection.y = Math.max(0, Math.min(0.999, selection.y + dy));
        showMarker();
    });

    target.addEventListener("click", async (event) => {
        if (!cameraReady || mode !== "manual" || selectionPending) return;
        const rect = camera.getBoundingClientRect();
        if (!rect.width || !rect.height) return;
        if (event.detail !== 0) {
            selection = {
                x: Math.max(0, Math.min(0.999, (event.clientX - rect.left) / rect.width)),
                y: Math.max(0, Math.min(0.999, (event.clientY - rect.top) / rect.height)),
            };
        }
        showMarker();
        selectionPending = true;
        syncInteraction();
        const feedback = byId("selection-feedback");
        feedback.classList.remove("error");
        feedback.textContent = "Reading depth at the selected point…";
        renderCoordinates("manual-coordinates", null);
        byId("manual-yaw").textContent = "—°";
        byId("manual-pitch").textContent = "—°";
        try {
            const response = await fetchWithTimeout(document.body.dataset.manualUrl, {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ x: selection.x * rect.width, y: selection.y * rect.height, width: rect.width, height: rect.height }),
            });
            const data = await response.json();
            if (!data.ok || !validPoint(data) || !Number.isFinite(data.yaw) || !Number.isFinite(data.pitch)) {
                feedback.classList.add("error");
                feedback.textContent = "No valid depth at this point. Try another location.";
                addEvent("Selected point has no valid depth.", true);
                return;
            }
            renderCoordinates("manual-coordinates", data);
            byId("manual-yaw").textContent = `${number(data.yaw)}°`;
            byId("manual-pitch").textContent = `${number(data.pitch)}°`;
            feedback.textContent = "Point measured. Position and angles updated.";
            addEvent(`Point measured: X ${number(data.x)}, Y ${number(data.y)}, Z ${number(data.z)} m.`);
        } catch {
            feedback.classList.add("error");
            feedback.textContent = "Point selection failed. Check the connection and try again.";
            addEvent("Point selection could not reach the service.", true);
        } finally {
            selectionPending = false;
            syncInteraction();
        }
    });

    function setConnection(state) {
        byId("connection").dataset.state = state;
        byId("connection-label").textContent = state === "online" ? "Service connected" : "Service offline";
        if (connectionState !== state) {
            addEvent(state === "online" ? "Tracking service connected." : "Tracking service unavailable. Retrying…", state === "offline");
            connectionState = state;
        }
    }

    function renderStatus(data) {
        const current = validPoint(data.current) ? data.current : null;
        const final = validPoint(data.final) ? data.final : null;
        renderCoordinates("current-coordinates", current);
        renderCoordinates("final-coordinates", final);
        byId("tracking-metric").textContent = current ? "Ball reported" : "Waiting";
        byId("tracking-detail").textContent = current ? "Latest reported position" : "No ball position reported";
        byId("distance-metric").textContent = current ? number(Math.hypot(current.x, current.y, current.z)) : "—";
        byId("sync-metric").textContent = clock.format(new Date());
        byId("telemetry-note").textContent = "Latest values reported by the service; positions have no capture timestamp.";
        if (current && !hasBall) addEvent("Ball position received from the tracker.");
        if (final && !hasIntercept) addEvent("Predicted intercept position received.");
        hasBall = Boolean(current);
        hasIntercept = Boolean(final);
    }

    async function pollStatus() {
        clearTimeout(pollingTimer);
        if (document.hidden) return;
        pollingController = new AbortController();
        const timeout = setTimeout(() => pollingController?.abort(), 4000);
        try {
            const response = await fetch(document.body.dataset.statusUrl, { cache: "no-store", signal: pollingController.signal });
            if (!response.ok) throw new Error("Status request failed");
            const data = await response.json();
            if (!data || typeof data !== "object" || Array.isArray(data)) throw new Error("Invalid status response");
            setConnection("online");
            renderStatus(data);
        } catch {
            if (!document.hidden) {
                setConnection("offline");
                renderCoordinates("current-coordinates", null);
                renderCoordinates("final-coordinates", null);
                byId("tracking-metric").textContent = "Unavailable";
                byId("tracking-detail").textContent = "Waiting for service connection";
                byId("distance-metric").textContent = "—";
                byId("telemetry-note").textContent = "Connection lost. Last sync shows the most recent successful response.";
            }
        } finally {
            clearTimeout(timeout);
            pollingController = null;
            if (!cameraReady && camera.naturalWidth > 0) setCameraState("ready");
            if (!document.hidden) pollingTimer = setTimeout(pollStatus, connectionState === "offline" ? 2000 : 500);
        }
    }

    document.addEventListener("visibilitychange", () => {
        clearTimeout(pollingTimer);
        if (document.hidden) pollingController?.abort();
        else if (!pollingController) pollStatus();
    });

    byId("reset-form").addEventListener("submit", async (event) => {
        event.preventDefault();
        const button = byId("reset-button");
        if (button.disabled) return;
        button.disabled = true;
        button.textContent = "Resetting…";
        try {
            await fetchWithTimeout(event.currentTarget.action);
            addEvent("Launch state reset.");
            showToast("Launch state reset successfully.");
        } catch {
            addEvent("Launch state reset failed.", true);
            showToast("Could not reset the launch state. Try again.");
        } finally {
            button.disabled = false;
            button.textContent = "↻ Reset launch state";
        }
    });

    byId("fullscreen-button").addEventListener("click", async () => {
        try {
            if (document.fullscreenElement) await document.exitFullscreen();
            else if (stage.requestFullscreen) await stage.requestFullscreen();
            else showToast("Fullscreen is not available in this browser.");
        } catch {
            showToast("The camera could not enter fullscreen.");
        }
    });

    byId("clear-activity").addEventListener("click", () => {
        byId("activity-list").replaceChildren();
        const empty = document.createElement("li");
        empty.className = "activity-empty";
        empty.textContent = "Log cleared. New session events will appear here.";
        byId("activity-list").append(empty);
    });

    document.querySelectorAll(".nav-link").forEach((link) => link.addEventListener("click", () => {
        document.querySelectorAll(".nav-link").forEach((item) => {
            item.classList.remove("active");
            item.removeAttribute("aria-current");
        });
        link.classList.add("active");
        link.setAttribute("aria-current", "location");
    }));

    startCameraTimeout();
    if (camera.complete) {
        clearTimeout(cameraTimer);
        setCameraState(camera.naturalWidth > 0 ? "ready" : "unavailable");
    }
    pollStatus();
})();
