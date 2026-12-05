import {mountModel} from "./model.js";

const $ = id => document.getElementById(id);
const degreesPerStep = 360 / 4096;
const angleToPulse = degrees => 500 + degrees * 10;
const pulseToAngle = pulse => (pulse - 500) / 10;
const scene = mountModel($("scene"));
$("reset-view").addEventListener("click", scene.reset);
const initial = {revision: -1, link: "offline", port: null, base: null, tilt: null, stopping: false, yawSteps: null, tiltPulse: null, events: []};
let state = initial;
const pending = new Set();
let polling = false;
let shownEvent = -1;
let commandError = "";

async function api(path, data) {
  const options = data === undefined ? undefined : {
    method: "POST", headers: {"Content-Type": "application/json"},
    body: JSON.stringify(data),
  };
  const response = await fetch("/api/" + path, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || "操作失败");
  return result;
}

function adopt(next) {
  if (typeof next.revision !== "number") {
    state = {...initial, link: "unavailable"};
    commandError = "本地服务版本过旧，请重新启动网页控制台。";
  } else if (next.revision >= state.revision) {
    if (next.events[0]?.id < state.events[0]?.id) shownEvent = -1;
    state = next;
  }
}

async function refreshPorts() {
  const select = $("ports");
  const selected = state.port || select.value;
  try {
    const {ports} = await api("ports");
    if (state.port && !ports.some(port => port.name === state.port)) {
      ports.push({name: state.port, label: state.port});
    }
    select.replaceChildren();
    for (const port of ports) {
      const option = new Option(port.name, port.name);
      option.title = port.label;
      select.add(option);
    }
    if (!ports.length) select.add(new Option("无 USB 串口", ""));
    if (ports.some(port => port.name === selected)) select.value = selected;
  } catch {
    commandError = "无法读取串口列表，请检查本地控制服务。";
  }
  render();
}

async function sync() {
  if (polling) return;
  polling = true;
  try {
    const continuous = state.base?.mode === "continuous" && !state.base.stopping;
    const recovering = state.link === "unavailable";
    adopt(await api(continuous ? "keep" : "state", continuous ? {} : undefined));
    if (recovering && state.link !== "unavailable") {
      commandError = "";
      refreshPorts();
    }
    if (state.port && !Array.from($("ports").options).some(option => option.value === state.port)) {
      $("ports").add(new Option(state.port, state.port));
    }
  } catch {
    if (state.link !== "unavailable") shownEvent = -1;
    state = {...initial, link: "unavailable"};
  } finally {
    polling = false;
    render();
  }
}

async function send(path, lane, payload = {}) {
  if (pending.has(lane)) return;
  pending.add(lane);
  commandError = "";
  render();
  try {
    adopt(await api(path, payload));
  } catch (error) {
    commandError = error.message;
  } finally {
    pending.delete(lane);
    render();
  }
}

const stepCount = () => $("step-count").valueAsNumber;
const stepInterval = () => Number($("step-interval").value);
const showSeconds = seconds => seconds < 10 ? seconds.toFixed(1) : Math.round(seconds).toString();
const tiltAngle = () => $("tilt-number").valueAsNumber;
const validStep = value => Number.isInteger(value) && value >= 1 && value <= 4096;
const validTilt = value => Number.isInteger(value) && value >= 0 && value <= 180;

function renderEvents(events) {
  const nextEvent = events[0]?.id || 0;
  if (nextEvent === shownEvent) return;
  shownEvent = nextEvent;
  const items = events.map(item => {
    const line = document.createElement("li");
    const time = document.createElement("time");
    const text = document.createElement("span");
    line.dataset.kind = item.kind;
    time.textContent = item.time;
    text.textContent = item.message;
    line.append(time, text);
    return line;
  });
  if (!items.length) {
    const empty = document.createElement("li");
    empty.className = "empty";
    empty.textContent = "等待串口连接";
    items.push(empty);
  }
  $("events").replaceChildren(...items);
}

function render() {
  const {link, port, base, tilt, stopping, yawSteps, tiltPulse, events} = state;
  const linked = link === "ready";
  const blocked = !linked || stopping || pending.has("link") || pending.has("all");
  const baseReady = !blocked && !base && !pending.has("base") && !pending.has("base-stop");
  const tiltReady = !blocked && !tilt && !pending.has("tilt") && !pending.has("tilt-stop");
  const labels = {offline: "未连接", connecting: "等待 Nano", ready: "已连接", unavailable: "服务断开"};
  $("link").dataset.state = link;
  $("link").lastElementChild.textContent = labels[link];
  if (port) $("ports").value = port;
  $("ports").disabled = Boolean(port) || pending.has("link");
  $("refresh").disabled = Boolean(port) || pending.has("link");
  $("connect").textContent = port ? "断开" : "连接 Nano";
  $("connect").disabled = pending.has("link") || link === "unavailable" || (!port && !$("ports").value);
  $("stop").disabled = !linked || stopping || pending.has("all") || pending.has("link");
  $("zero").disabled = !baseReady;
  $("forward").disabled = $("reverse").disabled = !baseReady || !validStep(stepCount());
  $("step-interval").disabled = Boolean(base) || pending.has("base");
  $("continuous-forward").disabled = $("continuous-reverse").disabled = !baseReady;
  $("base-stop").disabled = blocked || !base || base.stopping || pending.has("base-stop");
  $("apply").disabled = !tiltReady || !validTilt(tiltAngle());
  $("tilt-stop").disabled = blocked || !tilt || tilt.stopping || pending.has("tilt-stop");
  const slowAvailable = tiltPulse !== null;
  $("slow").disabled = !tiltReady || !slowAvailable;
  if (!slowAvailable && !tilt && !pending.has("tilt")) $("slow").checked = false;
  $("slow-note").textContent = slowAvailable ? "从上次指令角度平滑起步并减速到位。" : "先发送一次普通俯仰，以建立缓启动的起点。";
  const interval = stepInterval();
  const rpm = 60000 / (4096 * (base?.intervalMs ?? interval));
  $("step-speed").textContent = "约 " + rpm.toFixed(2) + " 转/分";
  $("step-angle").textContent = validStep(stepCount())
    ? "约 " + (stepCount() * degreesPerStep).toFixed(2) + "° · " + showSeconds(stepCount() * interval / 1000) + " 秒"
    : "请输入 1～4096 半步";
  $("tilt-command").textContent = validTilt(tiltAngle()) ? angleToPulse(tiltAngle()) + " µs" : "请输入 0～180°";
  for (const button of $("step-options").children) {
    button.setAttribute("aria-pressed", String(Number(button.dataset.steps) === stepCount()));
  }

  const counted = yawSteps === null ? null : yawSteps + (base?.progress || 0);
  const yaw = counted === null ? null : counted * degreesPerStep;
  const targetPulse = tilt?.value ?? tiltPulse;
  const pitch = targetPulse === null ? null : pulseToAngle(targetPulse);
  $("yaw").textContent = yaw === null ? "—" : yaw.toFixed(1) + "°";
  $("pitch").textContent = pitch === null ? "—" : pitch.toFixed(0) + "°";
  $("step-info").textContent = counted === null
    ? (linked ? "位置未知，可重新设零" : "连接后从当前位置计数") : counted + " 半步 · 相对零点";
  $("pulse-info").textContent = targetPulse === null ? "等待发送俯仰指令" : targetPulse + " µs · 按行程换算";
  const previewPulse = tilt?.progress ?? tiltPulse;
  scene.aim(yaw, previewPulse === null ? null : pulseToAngle(previewPulse));

  let status = linked ? "两轴独立控制" : "连接 Nano 后可控制两轴";
  if (link === "connecting") status = "等待串口握手…";
  if (link === "unavailable") status = "本地控制服务已断开";
  if (tilt) status = tilt.slow ? "俯仰缓启动中…" : "正在发送俯仰脉冲…";
  if (tilt?.stopping) status = "正在停止俯仰…";
  if (stopping) status = "等待停止回执…";
  $("motion-status").textContent = commandError || status;
  $("motion-status").setAttribute("role", "status");
  let baseStatus = "底座待命";
  if (base?.mode === "step") baseStatus = Math.abs(base.progress) + " / " + Math.abs(base.value) + " 半步";
  if (base?.mode === "continuous") baseStatus = base.value > 0 ? "连续正转中" : "连续反转中";
  if (base?.stopping || (stopping && base)) baseStatus = "正在停止";
  $("base-status").textContent = baseStatus;
  renderEvents(events);
}

$("refresh").addEventListener("click", refreshPorts);
$("connect").addEventListener("click", () => state.port
  ? send("disconnect", "link") : send("connect", "link", {port: $("ports").value}));
$("stop").addEventListener("click", () => send("stop", "all"));
$("base-stop").addEventListener("click", () => send("base-stop", "base-stop"));
$("zero").addEventListener("click", () => send("zero", "base"));
function moveBase(action, value) {
  return send(action, "base", {value, intervalMs: stepInterval()});
}

$("forward").addEventListener("click", () => moveBase("step", stepCount()));
$("reverse").addEventListener("click", () => moveBase("step", -stepCount()));
$("continuous-forward").addEventListener("click", () => moveBase("continuous", 1));
$("continuous-reverse").addEventListener("click", () => moveBase("continuous", -1));
$("step-interval").addEventListener("change", render);
$("tilt-stop").addEventListener("click", () => send("tilt-stop", "tilt-stop"));
$("apply").addEventListener("click", () => send("tilt", "tilt", {value: angleToPulse(tiltAngle()), slow: $("slow").checked}));
$("step-count").addEventListener("input", render);
$("step-options").addEventListener("click", event => {
  const button = event.target.closest("[data-steps]");
  if (button) {
    $("step-count").value = button.dataset.steps;
    render();
  }
});
$("tilt-range").addEventListener("input", () => {
  $("tilt-number").value = $("tilt-range").value;
  render();
});
$("tilt-number").addEventListener("input", () => {
  if (validTilt(tiltAngle())) $("tilt-range").value = tiltAngle();
  render();
});
$("ports").addEventListener("change", render);
render();
refreshPorts();
sync();
setInterval(sync, 300);
