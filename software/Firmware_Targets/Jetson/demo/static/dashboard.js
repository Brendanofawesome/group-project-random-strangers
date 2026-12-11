"use strict";

const byId = id => document.getElementById(id);
const login = byId("login");
const dashboard = byId("dashboard");
const banner = byId("banner");
const modeSelect = byId("mode");
const setupForm = byId("setup-form");
const settingsDialog = byId("settings-dialog");
const calibrationForm = byId("calibration-form");
const calibrationError = byId("calibration-error");
const saveCalibration = byId("save-calibration");
const modelSelect = byId("model");
const image = byId("camera-image");
const inputNames = ["x", "y", "z", "pitch", "yaw", "roll"];
const axes = ["pitch", "yaw"];
const ledArms = {percentage: byId("led-percentage-arm"), button: byId("led-button-arm")};
const ledPercentage = byId("led-percentage-slider");
const ledActivate = byId("led-activate");
const sliders = Object.fromEntries(axes.map(axis => [axis, byId(axis + "-slider")]));
const slideState = Object.fromEntries(axes.map(axis => [axis, {active: false, sent: 0, pending: null, timer: 0, showUntil: 0}]));
let socket, previewTimer, reconnectTimer, imageUrl, bannerTimer;
let previewPeriod = 50;
let requestedAt = 0;
let configured = false;
let loggingOut = false;
let occupiedTab = false;
let savedCalibration;
let ledSliderTimer, ledSliderPending = null, ledSliderSent = 0, ledSliderEditingUntil = 0;
let pageConnectionId;
let leavingPage = false;
const reloadingPage = performance.getEntriesByType("navigation")[0]?.type === "reload";
const webFrameTimes = [];
let backendFrameRates = null;
let backendFrameRatesAt = -Infinity;
let hardwareErrorTimer;

function showHardwareError(message) {
  clearTimeout(hardwareErrorTimer);
  const error = byId("hardware-command-error");
  error.textContent = message;
  error.hidden = false;
  byId("hardware-ok").hidden = true;
  hardwareErrorTimer = setTimeout(() => { error.hidden = true; }, 3500);
}

image.addEventListener("load", () => {
  const loadedUrl = image.src;
  requestAnimationFrame(() => {
    if (image.hidden || document.hidden || loadedUrl !== image.src) return;
    const now = performance.now();
    webFrameTimes.push(now);
    while (webFrameTimes.length > 256 || (webFrameTimes.length > 1 && now - webFrameTimes[0] > 2000)) {
      webFrameTimes.shift();
    }
  });
});

function updateFrameRates() {
  const now = performance.now();
  const cameraFps = now - backendFrameRatesAt <= 1500 ? backendFrameRates?.camera : null;
  byId("camera-fps").value = Number.isFinite(cameraFps) ? cameraFps.toFixed(1) : "—";
  let webFps = null;
  if (webFrameTimes.length) {
    if (now - webFrameTimes.at(-1) > 1000) webFps = 0;
    else if (webFrameTimes.length > 1) webFps = (webFrameTimes.length - 1) * 1000 / (now - webFrameTimes[0]);
  }
  byId("web-fps").value = Number.isFinite(webFps) ? webFps.toFixed(1) : "—";
}

document.addEventListener("visibilitychange", () => {
  webFrameTimes.length = 0;
  updateFrameRates();
});

function status(element, text, tone = "") {
  element.classList.toggle("ok", tone === "ok");
  element.classList.toggle("issue", tone === "issue");
  const dot = document.createElement("span");
  dot.className = "dot";
  element.replaceChildren(dot, document.createTextNode(text));
}

function announce(text, sticky = false) {
  clearTimeout(bannerTimer);
  banner.textContent = text;
  banner.hidden = !text;
  if (text && !sticky) bannerTimer = setTimeout(() => { banner.hidden = true; }, 3200);
}

function send(message) {
  if (socket?.readyState !== WebSocket.OPEN) return false;
  socket.send(JSON.stringify(message));
  return true;
}

function clearImage() {
  webFrameTimes.length = 0;
  updateFrameRates();
  image.removeAttribute("src");
  image.hidden = true;
  byId("video-placeholder").hidden = false;
  if (imageUrl) URL.revokeObjectURL(imageUrl);
  imageUrl = undefined;
}

function disableLedControls() {
  clearTimeout(ledSliderTimer);
  ledSliderPending = null;
  status(byId("led-status"), "Waiting");
  for (const arm of Object.values(ledArms)) {
    arm.disabled = true;
    arm.checked = false;
  }
  ledPercentage.disabled = true;
  ledActivate.disabled = true;
}

function showLogin(message = "") {
  login.hidden = false;
  dashboard.hidden = true;
  byId("login-error").textContent = message;
  byId("password").focus();
}

function showDashboard() {
  login.hidden = true;
  dashboard.hidden = false;
  dashboard.classList.add("needs-setup");
  connect();
}

function connect() {
  if (loggingOut || occupiedTab || leavingPage) return;
  clearTimeout(reconnectTimer);
  configured = false;
  byId("settings").disabled = true;
  disableLedControls();
  dashboard.classList.add("needs-setup");
  modeSelect.disabled = true;
  setupForm.querySelector("button").disabled = true;
  byId("setup-status").textContent = "Setup required";
  for (const slider of Object.values(sliders)) slider.disabled = true;
  for (const button of document.querySelectorAll(".nudge")) button.disabled = true;
  status(byId("socket-status"), "Connecting");
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  const live = new WebSocket(protocol + "//" + location.host + "/live");
  socket = live;
  live.onmessage = ({data}) => {
    if (socket !== live) return;
    if (data instanceof Blob) {
      const previous = imageUrl;
      imageUrl = URL.createObjectURL(data);
      image.src = imageUrl;
      image.hidden = false;
      byId("video-placeholder").hidden = true;
      if (previous) URL.revokeObjectURL(previous);
      schedulePreview();
      return;
    }
    const message = JSON.parse(data);
    if (message.type === "setup") {
      fillSetup(message);
    } else if (message.type === "preview") {
      updateTelemetry(message);
      if (!message.jpeg) schedulePreview();
    } else if (message.type === "pacing") {
      schedulePreview(message.wait_ms);
    } else if (message.type === "ack" && message.action === "configure") {
      configured = true;
      dashboard.classList.remove("needs-setup");
      byId("setup-status").textContent = "Applied";
      byId("setup-status").classList.add("ok");
      setupForm.querySelector("button").disabled = false;
      announce("");
    } else if (message.type === "ack" && message.action === "calibration") {
      savedCalibration = message.calibration;
      saveCalibration.disabled = false;
      settingsDialog.close();
      announce("Calibration saved.");
    } else if (message.type === "occupied") {
      if (pageConnectionId || reloadingPage) {
        status(byId("socket-status"), "Reconnecting");
        return;
      }
      occupiedTab = true;
      byId("logout").hidden = true;
      announce(message.message, true);
    } else if (message.type === "error") {
      if (message.action === "calibration") {
        saveCalibration.disabled = false;
        calibrationError.textContent = message.message;
        calibrationError.hidden = false;
      } else if (["target", "nudge", "led", "mode"].includes(message.action)) {
        showHardwareError(message.message);
      } else {
        setupForm.querySelector("button").disabled = false;
        announce(message.message);
      }
    }
  };
  live.onclose = async () => {
    if (socket !== live) return;
    backendFrameRates = null;
    clearTimeout(previewTimer);
    settingsDialog.close();
    byId("settings").disabled = true;
    disableLedControls();
    clearImage();
    graph.update(emptyScene, null);
    for (const state of Object.values(slideState)) {
      clearTimeout(state.timer);
      state.pending = null;
      state.active = false;
    }
    modeSelect.disabled = true;
    setupForm.querySelector("button").disabled = true;
    for (const slider of Object.values(sliders)) slider.disabled = true;
    for (const button of document.querySelectorAll(".nudge")) button.disabled = true;
    status(byId("socket-status"), occupiedTab ? "Occupied" : "Disconnected", "issue");
    if (loggingOut || occupiedTab || leavingPage) return;
    try {
      const reply = await fetch("/api/session");
      if (reply.status === 401) {
        showLogin("Session ended. Sign in to continue.");
        return;
      }
    } catch {
      // The server may still be restarting.
    }
    reconnectTimer = setTimeout(connect, 1000);
  };
}

function fillSetup(message) {
  pageConnectionId = message.connection_id;
  status(byId("socket-status"), "Connected", "ok");
  byId("testing").hidden = !message.testing;
  byId("simulation-panel").hidden = !message.testing;
  modelSelect.replaceChildren();
  if (!message.testing) modelSelect.append(new Option("No camera", ""));
  for (const name of message.models) modelSelect.append(new Option(name, name));
  if (message.models.includes(message.saved_model)) modelSelect.value = message.saved_model;
  else if (message.models.length) modelSelect.value = message.models[0];
  byId("model-hint").textContent = message.testing ? "Simulated detections and video" :
    message.models.length ? "" : "No ONNX files found in the configured model directory.";
  savedCalibration = message.calibration;
  byId("settings").disabled = false;
  sliders.pitch.max = message.pitch_max;
  sliders.yaw.max = message.yaw_period;
  previewPeriod = 1000 / message.display_fps;
  byId("frame-rate").textContent = "Up to " + message.display_fps + " FPS";
  setupForm.querySelector("button").disabled = false;
  schedulePreview();
}

function schedulePreview(minimum = 0) {
  clearTimeout(previewTimer);
  previewTimer = setTimeout(() => {
    requestedAt = performance.now();
    send({type: "preview"});
  }, Math.max(minimum, previewPeriod - (performance.now() - requestedAt), 0));
}

function updateTelemetry(data) {
  backendFrameRates = data.fps;
  backendFrameRatesAt = performance.now();
  modeSelect.value = data.transition || data.mode;
  modeSelect.disabled = !configured || Boolean(data.transition);
  byId("mode-status").textContent = data.transition ? "Switching" : data.mode === "manual" ? "Manual" : "Automatic";
  byId("target-status").textContent = configured ? data.target_status : "Complete setup to enable controls.";
  byId("target-legend").textContent = data.target === null ? "No automatic target" : "Target · ball " + data.target;
  const cameraStatus = byId("camera-status");
  cameraStatus.textContent = data.camera;
  cameraStatus.classList.toggle("ok", data.camera.startsWith("Live"));
  cameraStatus.classList.toggle("issue", data.camera.startsWith("Camera unavailable"));
  const placeholder = byId("video-placeholder");
  if (!data.has_image && imageUrl) clearImage();
  placeholder.textContent = configured ? data.camera : "Choose a model and apply setup to start the camera.";
  byId("world-status").textContent = (data.pose ? "Gimbal origin · meters." : "Gimbal origin · meters. Waiting for world pose.") +
    " Drag to rotate · Shift + drag to pan · Scroll to zoom.";
  const warning = byId("hardware-warning");
  warning.hidden = !data.warning;
  warning.textContent = data.warning || "";
  const manual = configured && data.mode === "manual" && !data.transition;
  for (const axis of axes) {
    const info = data.axes[axis];
    const enabled = manual && info.controls_enabled;
    const slider = sliders[axis];
    slider.disabled = !enabled;
    for (const button of document.querySelectorAll('.nudge[data-axis="' + axis + '"]')) button.disabled = !enabled;
    const angle = byId(axis + "-angle");
    angle.value = info.angle == null ? "—" : info.angle.toFixed(3);
    angle.classList.toggle("issue", info.stale);
    const name = !info.connected ? (info.controls_enabled ? "Offline · retrying" : "Offline") :
      info.busy ? "Checking target" : info.stale ? "Stale" : "Connected";
    status(byId(axis + "-status"), name, name === "Connected" ? "ok" : "issue");
    const error = byId(axis + "-error");
    error.hidden = !info.error;
    error.textContent = info.error ? axis[0].toUpperCase() + axis.slice(1) + " · " + info.error : "";
    const state = slideState[axis];
    if (!state.active && performance.now() > state.showUntil) {
      if (info.target != null) slider.value = info.target;
      byId(axis + "-target").value = info.target == null ? "—" : info.target.toFixed(3) + " rad";
    }
  }
  graph.update(data.scene, data.target);
  updateLedControls(data.leds, data.led_connection);
  byId("hardware-ok").hidden = [...byId("hardware-errors").querySelectorAll(".message")].some(error => !error.hidden);
}

function updateLedControls(controllers, connection) {
  const connectionLabel = connection.connected ? "Connected" : connection.waiting ? "Waiting" :
    connection.controls_enabled ? "Offline · retrying" : "Offline";
  status(byId("led-status"), connectionLabel, connection.connected ? "ok" : connection.waiting ? "" : "issue");
  const connectionError = byId("led-connection-error");
  connectionError.hidden = !connection.error;
  connectionError.textContent = connection.error ? "LED controller · " + connection.error : "";
  for (const [name, state] of Object.entries(controllers)) {
    ledArms[name].checked = state.armed;
    ledArms[name].disabled = !connection.controls_enabled || state.arm_pending;
    byId("led-" + name + "-status").textContent = state.pending ? "Updating" : state.armed ? "Armed" : "Disarmed";
    const error = byId("led-" + name + "-error");
    error.textContent = state.error ? (name === "percentage" ? "Percentage LED" : "Button LED") + " · " + state.error : "";
    error.hidden = !state.error;
  }
  const percentage = controllers.percentage;
  ledPercentage.disabled = !connection.controls_enabled || !percentage.armed || percentage.arm_pending;
  if (ledPercentage.disabled) {
    clearTimeout(ledSliderTimer);
    ledSliderPending = null;
  }
  if (performance.now() > ledSliderEditingUntil) {
    ledPercentage.value = percentage.percentage;
    byId("led-percentage-value").value = percentage.percentage.toFixed(1) + "%";
  }
  ledActivate.disabled = !connection.controls_enabled || !controllers.button.armed || controllers.button.pending;
  byId("led-activations").value = "Actions sent · " + controllers.button.activations;
}

for (const [controller, arm] of Object.entries(ledArms)) {
  arm.addEventListener("change", () => {
    if (controller === "percentage") {
      clearTimeout(ledSliderTimer);
      ledSliderPending = null;
      ledPercentage.disabled = true;
    } else {
      ledActivate.disabled = true;
    }
    if (send({type: "led", controller, operation: "arm", value: arm.checked})) arm.disabled = true;
  });
}

function flushLedPercentage() {
  clearTimeout(ledSliderTimer);
  const value = ledSliderPending;
  ledSliderPending = null;
  if (value !== null && !ledPercentage.disabled && send({type: "led", controller: "percentage", operation: "percentage", value})) {
    ledSliderSent = performance.now();
    ledSliderEditingUntil = ledSliderSent + 250;
  }
}
ledPercentage.addEventListener("input", () => {
  ledSliderPending = Number(ledPercentage.value);
  byId("led-percentage-value").value = ledSliderPending.toFixed(1) + "%";
  ledSliderEditingUntil = performance.now() + 250;
  clearTimeout(ledSliderTimer);
  ledSliderTimer = setTimeout(flushLedPercentage, Math.max(0, 50 - (performance.now() - ledSliderSent)));
});
ledPercentage.addEventListener("change", flushLedPercentage);
ledActivate.addEventListener("click", () => {
  if (send({type: "led", controller: "button", operation: "activate"})) {
    ledActivate.disabled = true;
  }
});

byId("login-form").addEventListener("submit", async event => {
  event.preventDefault();
  const button = event.currentTarget.querySelector("button");
  button.disabled = true;
  try {
    const reply = await fetch("/api/login", {method: "POST", headers: {"Content-Type": "application/json"},
      body: JSON.stringify({password: byId("password").value})});
    const result = await reply.json();
    if (!reply.ok) byId("login-error").textContent = result.message;
    else {
      byId("password").value = "";
      showDashboard();
    }
  } catch {
    byId("login-error").textContent = "Could not connect to the Jetson.";
  } finally {
    button.disabled = false;
  }
});

byId("logout").addEventListener("click", async () => {
  loggingOut = true;
  clearTimeout(reconnectTimer);
  try {
    const reply = await fetch("/api/logout", {method: "POST"});
    if (!reply.ok && reply.status !== 401) throw new Error("Logout failed");
    socket?.close();
    showLogin();
  } catch {
    socket?.close();
    showLogin("Connection lost. Reconnect to confirm logout.");
  } finally {
    loggingOut = false;
  }
});

window.addEventListener("pagehide", () => {
  leavingPage = true;
  clearTimeout(reconnectTimer);
  clearTimeout(previewTimer);
  if (pageConnectionId && login.hidden) {
    navigator.sendBeacon("/api/page-close", JSON.stringify({connection_id: pageConnectionId}));
    socket?.close(1000, "page closed");
  }
});
window.addEventListener("pageshow", async event => {
  if (!event.persisted) return;
  leavingPage = false;
  try {
    const response = await fetch("/api/session");
    if (response.ok) connect();
    else showLogin();
  } catch {
    reconnectTimer = setTimeout(connect, 1000);
  }
});

setupForm.addEventListener("submit", event => {
  event.preventDefault();
  if (send({type: "configure", model: modelSelect.value || null, calibration: savedCalibration})) {
    setupForm.querySelector("button").disabled = true;
  }
});
byId("settings").addEventListener("click", () => {
  for (const name of inputNames) calibrationForm.elements[name].value = savedCalibration[name];
  calibrationError.hidden = true;
  saveCalibration.disabled = false;
  settingsDialog.showModal();
});
byId("cancel-settings").addEventListener("click", () => settingsDialog.close());
calibrationForm.addEventListener("submit", event => {
  event.preventDefault();
  const calibration = Object.fromEntries(inputNames.map(name => [name, calibrationForm.elements[name].valueAsNumber]));
  calibrationError.hidden = true;
  if (send({type: "calibration", calibration})) saveCalibration.disabled = true;
});
modeSelect.addEventListener("change", () => send({type: "mode", mode: modeSelect.value}));
document.querySelectorAll(".nudge").forEach(button => button.addEventListener("click", () => {
  send({type: "nudge", axis: button.dataset.axis, step: Number(button.dataset.step)});
}));
document.querySelectorAll("[data-fault]").forEach(button => button.addEventListener("click", () => {
  send({type: "simulate", fault: button.dataset.fault});
}));

function flushSlider(axis, final) {
  const state = slideState[axis];
  clearTimeout(state.timer);
  const angle = state.pending;
  state.pending = null;
  if (angle !== null && !sliders[axis].disabled && send({type: "target", axis, angle, ack: final})) {
    state.sent = performance.now();
    state.showUntil = state.sent + 240;
  }
}
for (const axis of axes) {
  const slider = sliders[axis];
  const state = slideState[axis];
  slider.addEventListener("pointerdown", () => { state.active = true; });
  slider.addEventListener("pointercancel", () => { state.active = false; });
  slider.addEventListener("pointerup", () => { state.active = false; });
  slider.addEventListener("input", () => {
    state.pending = Number(slider.value);
    byId(axis + "-target").value = state.pending.toFixed(3) + " rad";
    state.showUntil = performance.now() + 240;
    clearTimeout(state.timer);
    const wait = Math.max(0, 25 - (performance.now() - state.sent));
    if (wait === 0) flushSlider(axis, false);
    else state.timer = setTimeout(() => flushSlider(axis, false), wait);
  });
  slider.addEventListener("change", () => { state.active = false; flushSlider(axis, true); });
}

const emptyScene = {balls: [], people: [], flights: [], active: [], landmarks: []};

class Graph {
  constructor(canvas) {
    this.canvas = canvas;
    this.context = canvas.getContext("2d");
    this.scene = emptyScene;
    this.target = null;
    this.pointers = new Map();
    this.reset();
    new ResizeObserver(() => this.invalidate()).observe(canvas);
    canvas.addEventListener("contextmenu", event => event.preventDefault());
    canvas.addEventListener("wheel", event => {
      event.preventDefault();
      this.zoom = Math.max(.32, Math.min(4, this.zoom * Math.exp(-event.deltaY * .0014)));
      this.invalidate();
    }, {passive: false});
    canvas.addEventListener("pointerdown", event => {
      canvas.setPointerCapture(event.pointerId);
      this.pointers.set(event.pointerId, {x: event.clientX, y: event.clientY});
    });
    canvas.addEventListener("pointermove", event => this.drag(event));
    for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) {
      canvas.addEventListener(type, event => this.pointers.delete(event.pointerId));
    }
    canvas.addEventListener("keydown", event => {
      const arrows = {ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1]};
      if (arrows[event.key]) {
        event.preventDefault();
        this.move(arrows[event.key][0] * 13, arrows[event.key][1] * 13, event.shiftKey);
      } else if (event.key === "+" || event.key === "-") {
        event.preventDefault();
        this.zoom = Math.max(.32, Math.min(4, this.zoom * (event.key === "+" ? 1.15 : .87)));
        this.invalidate();
      }
    });
  }

  reset() {
    this.yaw = -.65;
    this.pitch = .48;
    this.zoom = 1;
    this.panX = this.panY = 0;
    this.invalidate();
  }

  drag(event) {
    const last = this.pointers.get(event.pointerId);
    if (!last) return;
    const point = {x: event.clientX, y: event.clientY};
    this.pointers.set(event.pointerId, point);
    const other = [...this.pointers].find(([id]) => id !== event.pointerId)?.[1];
    if (other) {
      const before = Math.hypot(last.x - other.x, last.y - other.y);
      const after = Math.hypot(point.x - other.x, point.y - other.y);
      if (before > 8) this.zoom = Math.max(.32, Math.min(4, this.zoom * after / before));
    }
    this.move(point.x - last.x, point.y - last.y, Boolean(other) || event.shiftKey || event.buttons === 2);
  }

  move(x, y, pan) {
    if (pan) {
      this.panX += x;
      this.panY += y;
    } else {
      this.yaw += x * .008;
      this.pitch = Math.max(-1.48, Math.min(1.48, this.pitch + y * .008));
    }
    this.invalidate();
  }

  update(scene, target) {
    this.scene = scene;
    this.target = target;
    this.invalidate();
  }

  invalidate() {
    if (this.pending) return;
    this.pending = requestAnimationFrame(() => {
      this.pending = 0;
      this.draw();
    });
  }

  project([x, y, z]) {
    const depth = z;
    const cy = Math.cos(this.yaw), sy = Math.sin(this.yaw);
    const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
    const right = cy*x + sy*depth;
    const ahead = -sy*x + cy*depth;
    const up = cp*y - sp*ahead;
    const scale = Math.min(this.width / 13, this.height / 10) * this.zoom;
    return [this.width * .38 + this.panX + right * scale, this.height * .68 + this.panY - up * scale];
  }

  path(points, color, width = 1, dash = [], opacity = 1) {
    if (points.length < 2) return;
    const ctx = this.context;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.globalAlpha = opacity;
    ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(...this.project(points[0]));
    for (const point of points.slice(1)) ctx.lineTo(...this.project(point));
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.globalAlpha = 1;
  }

  point(position, color, radius, opacity = 1) {
    const ctx = this.context;
    ctx.globalAlpha = opacity;
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(...this.project(position), radius, 0, 2 * Math.PI);
    ctx.fill();
    ctx.globalAlpha = 1;
  }

  draw() {
    const {width, height} = this.canvas.getBoundingClientRect();
    if (!width || !height) return;
    const ratio = Math.min(2, devicePixelRatio);
    if (this.canvas.width !== Math.round(width * ratio) || this.canvas.height !== Math.round(height * ratio)) {
      this.canvas.width = Math.round(width * ratio);
      this.canvas.height = Math.round(height * ratio);
    }
    this.width = width;
    this.height = height;
    const ctx = this.context;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    ctx.font = "12px system-ui";
    for (let x = -4; x <= 4; x++) this.path([[x, 0, -10], [x, 0, 0]], "#293e48");
    for (let z = -10; z <= 0; z++) this.path([[-4, 0, z], [4, 0, z]], "#293e48");
    const axes = [
      [[4.2, 0, 0], "X (m)", "#e3a19a"],
      [[0, 3.4, 0], "Y (m)", "#9fe0ad"],
      [[0, 0, -10.3], "−Z (m)", "#a8c8fb"]
    ];
    for (const [end, label, color] of axes) {
      this.path([[0, 0, 0], end], color, 1.4);
      const [x, y] = this.project(end);
      ctx.fillStyle = color;
      ctx.fillText(label, x + 5, y - 5);
    }
    const activeIds = new Set(this.scene.active.map(flight => flight.id));
    for (const flight of this.scene.flights) {
      if (!activeIds.has(flight.id)) this.path(flight.points, "#ffd584", 1.6, [4, 5], .46);
    }
    for (const flight of this.scene.active) this.path(flight.points, "#ffd584", 2, [5, 4], 1);
    for (const person of this.scene.people) this.point(person.point, "#83bdf6", 5);
    for (const ball of this.scene.balls) {
      ball.points.forEach((point, i) => this.point(point, "#73ebbc", 2.5, .18 + .55 * (i + 1) / ball.points.length));
      if (ball.current && ball.points.length) {
        const point = ball.points.at(-1);
        this.point(point, ball.id === this.target ? "#fff1ab" : "#73ebbc", ball.id === this.target ? 6 : 4.5);
        const [x, y] = this.project(point);
        ctx.fillStyle = "#d5e6e8";
        ctx.fillText(String(ball.id), x + 8, y - 6);
      }
    }
    for (const landmark of this.scene.landmarks) {
      const [x, y] = this.project(landmark.point);
      const isGimbal = landmark.label === "Gimbal";
      const color = isGimbal ? "#ffb29d" : "#c9aeff";
      if (isGimbal) {
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(x, y, 8, 0, 2 * Math.PI);
        ctx.stroke();
      }
      this.point(landmark.point, color, isGimbal ? 2.5 : 4.5);
      ctx.fillStyle = color;
      ctx.fillText(isGimbal ? "Gimbal (origin)" : "Camera", x + 12, y + (isGimbal ? 21 : -12));
    }
  }
}

const graph = new Graph(byId("graph"));
setInterval(updateFrameRates, 500);
byId("reset-view").addEventListener("click", () => graph.reset());
fetch("/api/session").then(response => {
  if (response.ok && !socket) showDashboard();
}).catch(() => showLogin("Could not connect to the Jetson."));
