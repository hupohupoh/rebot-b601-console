"use strict";

const get = (id) => document.getElementById(id);
const names = ["front", "wrist"];
const openRadians = -325 * Math.PI / 180;
const token = document.querySelector('meta[name="rebot-token"]').content;
const jointCells = [...get("joints").querySelectorAll("dd")];
const streams = new Map();
const modelEndpoints = {
  pi05_v3_001500: "http://127.0.0.1:18068",
  pi05_v3_002500: "http://127.0.0.1:18069",
  pi05_005000: "http://127.0.0.1:18065",
  smolvla_005000: "http://127.0.0.1:18067",
};

let view = "live";
let status;
let recording;
let busy = false;
let heartbeatBusy = false;
let starting = "";
let cancelStart = false;
let pendingPoll = false;
let initialized = false;
let angles;
let degrees = true;
let loadController;
let frameController;
let clip;
let frameIndex = -1;
let playing = false;
let startClock = 0;
let startTime = 0;
let animation = 0;

async function request(path, options = {}) {
  const response = await fetch(path, { cache: "no-store", ...options });
  const data = await response.json();
  if (!response.ok || !data.ok) throw new Error(data.error || `请求失败 (${response.status})`);
  return data;
}

function post(action, payload = {}, signal) {
  return request("/api/command", {
    method: "POST",
    headers: { "Content-Type": "application/json", "X-Rebot-Token": token },
    body: JSON.stringify({ action, ...payload }),
    signal,
  });
}

function notice(message = "", fault = false) {
  const item = get("notice");
  item.hidden = !message;
  item.textContent = message;
  item.dataset.tone = fault ? "fault" : "neutral";
}

function renderAngles(values, normalizeGripper = false) {
  angles = values && [...values];
  if (angles && normalizeGripper) angles[6] *= openRadians;
  jointCells.forEach((cell, index) => {
    const value = angles?.[index];
    const display = degrees ? value * 180 / Math.PI : value;
    cell.textContent = Number.isFinite(display) ? display.toFixed(degrees ? 2 : 3) : "—";
  });
}

function cameraPlaceholder(name, message) {
  get(name).hidden = true;
  const empty = get(`${name}-empty`);
  empty.textContent = message;
  empty.hidden = false;
}

function paint(name, bitmap) {
  const canvas = get(name);
  if (canvas.width !== bitmap.width || canvas.height !== bitmap.height) {
    canvas.width = bitmap.width;
    canvas.height = bitmap.height;
  }
  canvas.getContext("2d").drawImage(bitmap, 0, 0);
  canvas.hidden = false;
  get(`${name}-empty`).hidden = true;
}

async function watchCamera(name, controller) {
  let reader;
  try {
    const response = await fetch(`/api/camera/${name}/stream`, { signal: controller.signal });
    if (!response.ok) throw new Error("相机未连接");
    reader = response.body.getReader();
    let pending = new Uint8Array(0);
    let size = 0;
    while (!controller.signal.aborted) {
      const { value, done } = await reader.read();
      if (done) break;
      const packet = new Uint8Array(pending.length + value.length);
      packet.set(pending);
      packet.set(value, pending.length);
      pending = packet;
      while (!controller.signal.aborted) {
        if (!size) {
          if (pending.length < 4) break;
          size = new DataView(pending.buffer, pending.byteOffset, 4).getUint32(0);
          pending = pending.subarray(4);
          if (size < 3 || size > 16_000_000) throw new Error("相机帧无效");
        }
        if (pending.length < size) break;
        const bytes = pending.subarray(0, size);
        pending = pending.subarray(size);
        size = 0;
        const bitmap = await createImageBitmap(new Blob([bytes], { type: "image/jpeg" }));
        if (!controller.signal.aborted && view === "live") paint(name, bitmap);
        bitmap.close();
      }
    }
  } catch (error) {
    if (!controller.signal.aborted) cameraPlaceholder(name, "等待重连");
  } finally {
    if (reader) await reader.cancel().catch(() => {});
    if (streams.get(name) === controller) streams.delete(name);
  }
}

function stopCamera(name) {
  streams.get(name)?.abort();
  streams.delete(name);
}

function renderLive() {
  if (view !== "live") return;
  for (const name of names) {
    const camera = status?.cameras?.[name];
    const available = camera?.connected && !camera.simulated;
    const fps = camera?.capture_fps;
    get(`${name}-status`).textContent = available ? (fps ? `720p · ${fps.toFixed(1)} fps` : "实时") : "未连接";
    if (!available) {
      stopCamera(name);
      cameraPlaceholder(name, "等待相机");
    } else if (!streams.has(name)) {
      const controller = new AbortController();
      streams.set(name, controller);
      void watchCamera(name, controller);
    }
  }
  const preview = status?.joint_preview;
  if (status?.connected && status.feedback_valid) {
    renderAngles(status.joints, true);
    get("feedback-state").textContent = "控制器反馈";
  } else {
    renderAngles(preview?.angles);
    get("feedback-state").textContent = preview?.angles ? "只读反馈" : "等待反馈";
  }
}

function renderControls() {
  const vla = status?.vla;
  const connected = Boolean(status?.connected);
  const running = Boolean(vla?.running);
  const powered = Boolean(status?.powered);
  const live = view === "live";
  const camerasReady = names.every((name) => status?.cameras?.[name]?.connected);
  const readyForStart = connected && !running && status.feedback_valid && camerasReady &&
    ["idle", "hold"].includes(status.state) && !status.recording;
  const state = get("machine-state");
  state.dataset.tone = status?.state === "fault" ? "fault" : connected ? "live" : "neutral";
  state.textContent = !status ? "离线" : status.state === "fault" ? "设备故障"
    : running ? "推理执行中" : powered ? "已使能"
      : connected ? "已连接 · 失能" : "实机未连接";

  get("connect").textContent = connected ? "断开实机" : "连接实机";
  get("connect").disabled = busy || !status || running || powered ||
    (!connected && !status.hardware?.ready);
  get("connect").title = !connected && !status?.hardware?.ready
    ? (status?.hardware?.missing || []).join("，") : "";
  get("camera-toggle").textContent = status?.camera_preview ? "关闭预览" : "相机预览";
  get("camera-toggle").disabled = busy || !status || connected;
  get("joints-toggle").textContent = status?.joint_preview?.active ? "关闭读取" : "读取关节";
  get("joints-toggle").disabled = busy || !status || connected;
  get("clear-error").disabled = busy || !status || running || powered;
  get("record-button").disabled = busy || !live || !status || (!recording?.active && !camerasReady);
  get("record-button").textContent = recording?.active ? "结束录像" : "录像";
  const recordState = get("record-state");
  recordState.hidden = !recording?.active;
  recordState.textContent = recording?.active ? `● 录像 ${recording.frames} 帧` : "";
  get("stop").disabled = !starting && !running && !powered && !connected;
  get("stop").textContent = starting || running ? "停止策略" : powered ? "失能" : "停止";
  get("stop").title = powered && !running ? "托稳机械臂后失能" : "Esc 停止策略";
  get("start").disabled = busy || !live || !readyForStart;
  get("probe").disabled = busy || !status || running;
  get("save-config").disabled = busy || !status || running;
  for (const field of ["model", "endpoint", "task", "max-steps"]) get(field).disabled = busy || running;
  const probe = status?.vla_probe;
  get("inference-state").textContent = running
    ? `${vla.step} 步 · ${vla.chunks_fetched} 块`
    : probe?.ok ? "推理服务在线" : "";
}

function applyStatus(data) {
  if (data.status) status = data.status;
  if (data.monitor_recording) recording = data.monitor_recording;
  if (!initialized && status?.vla_config) {
    const cfg = status.vla_config;
    if (!(cfg.model_name in modelEndpoints)) get("model").add(new Option(cfg.model_name, cfg.model_name));
    get("model").value = cfg.model_name;
    get("endpoint").value = cfg.server_url;
    get("task").value = cfg.task;
    get("max-steps").value = cfg.max_steps;
    initialized = true;
  }
  renderControls();
  renderLive();
  const error = recording?.error || status?.last_error || status?.error || status?.vla?.error;
  if (error && !busy && view === "live") notice(error, status?.state === "fault" || status?.vla?.phase === "error");
}

async function poll() {
  if (pendingPoll || busy) return;
  pendingPoll = true;
  try {
    applyStatus(await request("/api/monitor/status", { signal: AbortSignal.timeout(2000) }));
  } catch (error) {
    status = null;
    recording = null;
    renderControls();
    renderLive();
    if (view === "live") notice(error.message, true);
  } finally {
    pendingPoll = false;
  }
}

async function heartbeat() {
  if (heartbeatBusy || !status?.connected) return;
  heartbeatBusy = true;
  try {
    await post("heartbeat", {}, AbortSignal.timeout(2200));
  } catch (error) {
    if (status?.connected) notice(error.message, true);
  } finally {
    heartbeatBusy = false;
  }
}

async function action(work) {
  if (busy) return;
  busy = true;
  renderControls();
  try {
    await work();
    notice();
  } catch (error) {
    notice(error.message, true);
  } finally {
    busy = false;
    renderControls();
    if (!pendingPoll) void poll();
  }
}

function configFields() {
  return {
    model_name: get("model").value,
    server_url: get("endpoint").value.trim(),
    task: get("task").value.trim(),
    max_steps: Number(get("max-steps").value),
  };
}

async function probeModel(config) {
  const result = await post("vla_probe", { server_url: config.server_url });
  const model = result.status?.vla_probe?.info?.model;
  if (model && model !== config.model_name) {
    throw new Error(`推理端口返回的是 ${model}，请选择对应的模型`);
  }
  applyStatus(result);
}

get("model").addEventListener("change", () => {
  const endpoint = modelEndpoints[get("model").value];
  if (endpoint) get("endpoint").value = endpoint;
});
get("connect").addEventListener("click", () => action(async () => {
  if (status.connected) {
    applyStatus(await post("disconnect"));
    return;
  }
  if (status.joint_preview?.active) applyStatus(await post("joint_stop"));
  if (status.camera_preview) applyStatus(await post("camera_stop"));
  applyStatus(await post("connect", { mode: "hardware" }));
}));
get("camera-toggle").addEventListener("click", () => action(async () => {
  applyStatus(await post(status.camera_preview ? "camera_stop" : "camera_preview"));
}));
get("joints-toggle").addEventListener("click", () => action(async () => {
  applyStatus(await post(status.joint_preview?.active ? "joint_stop" : "joint_preview"));
}));
get("clear-error").addEventListener("click", () => action(async () => {
  applyStatus(await post("clear_error"));
}));
get("record-button").addEventListener("click", () => action(async () => {
  applyStatus(await post(recording?.active ? "monitor_record_stop" : "monitor_record_start"));
}));
get("save-config").addEventListener("click", () => {
  if (!get("inference").reportValidity()) return;
  void action(async () => {
    applyStatus(await post("vla_configure", { config: configFields() }));
  });
});
get("probe").addEventListener("click", () => action(async () => {
  if (!get("endpoint").reportValidity()) return;
  await probeModel(configFields());
}));
get("inference").addEventListener("submit", (event) => {
  event.preventDefault();
  if (get("start").disabled) return;
  void action(async () => {
    const config = configFields();
    starting = "preparing";
    cancelStart = false;
    renderControls();
    let madeRecording = false;
    try {
      applyStatus(await post("vla_configure", { config }));
      if (cancelStart) return;
      await probeModel(config);
      if (cancelStart) return;
      if (!recording?.active) {
        applyStatus(await post("monitor_record_start", { follow_vla: true }));
        madeRecording = true;
      }
      if (cancelStart) {
        if (madeRecording) applyStatus(await post("monitor_record_stop"));
        return;
      }
      starting = "sent";
      applyStatus(await post("vla_start", { config }));
    } catch (error) {
      if (madeRecording) applyStatus(await post("monitor_record_stop").catch(() => ({})));
      throw error;
    } finally {
      starting = "";
    }
  });
});

async function stopRobot() {
  if (starting === "preparing") {
    cancelStart = true;
    return;
  }
  if (!status?.connected && !status?.vla?.running) return;
  try {
    applyStatus(await post(starting === "sent" || status?.vla?.running ? "vla_stop" : "hold"));
  } catch (error) {
    notice(error.message, true);
  }
}
get("stop").addEventListener("click", stopRobot);
document.addEventListener("keydown", (event) => {
  if (event.key === "Escape" && (starting || status?.vla?.running)) {
    event.preventDefault();
    void stopRobot();
  }
});
get("unit").addEventListener("click", () => {
  degrees = !degrees;
  get("unit").textContent = degrees ? "°" : "rad";
  renderAngles(angles);
});

function replayNote(message = "") {
  get("replay-note").hidden = !message;
  get("replay-note").textContent = message;
}

function timeLabel(seconds) {
  const tenths = Math.round(seconds * 10);
  return `${Math.floor(tenths / 600)}:${(tenths % 600 / 10).toFixed(1).padStart(4, "0")}`;
}

function showTime(seconds) {
  const time = `${timeLabel(seconds)} / ${timeLabel(clip?.duration || 0)}`;
  get("play-time").value = time;
  get("timeline").value = seconds;
  get("timeline").setAttribute("aria-valuetext", time);
}

async function loadImage(url, signal) {
  if (!url) return null;
  try {
    const response = await fetch(url, { signal: AbortSignal.any([signal, AbortSignal.timeout(2200)]) });
    return response.ok ? await createImageBitmap(await response.blob()) : null;
  } catch (error) {
    return null;
  }
}

async function seek(seconds, force = false) {
  if (!clip?.frames.length) return;
  const frames = clip.frames;
  let low = 0;
  let high = frames.length;
  while (low + 1 < high) {
    const middle = (low + high) >> 1;
    if (frames[middle].time <= seconds) low = middle;
    else high = middle;
  }
  if (low === frameIndex && !force) {
    showTime(seconds);
    return;
  }
  if (frameController && !force) return;
  frameController?.abort();
  const controller = new AbortController();
  frameController = controller;
  const frame = frames[low];
  const bitmaps = await Promise.all(names.map((name) => loadImage(
    frame.cameras.includes(name) ? `${clip.url}/${low}/${name}` : null, controller.signal)));
  if (!controller.signal.aborted && view === "replay") {
    names.forEach((name, i) => {
      if (bitmaps[i]) paint(name, bitmaps[i]);
      else cameraPlaceholder(name, "此帧没有画面");
      get(`${name}-status`).textContent = bitmaps[i] ? clip.label : "无画面";
    });
    renderAngles(frame.joints);
    get("feedback-state").textContent = frame.joints ? "录像反馈" : "此帧没有反馈";
    frameIndex = low;
    showTime(seconds);
  }
  bitmaps.forEach((image) => image?.close());
  if (frameController === controller) frameController = null;
}

function pause() {
  playing = false;
  cancelAnimationFrame(animation);
  get("play").textContent = "播放";
}

function playback(now) {
  if (!playing) return;
  const seconds = Math.min(clip.duration, startTime + (now - startClock) / 1000);
  void seek(seconds);
  if (seconds >= clip.duration && !frameController) pause();
  else animation = requestAnimationFrame(playback);
}

get("play").addEventListener("click", () => {
  if (playing) {
    pause();
    return;
  }
  if (!clip?.duration) return;
  startTime = Number(get("timeline").value);
  if (startTime >= clip.duration) startTime = 0;
  startClock = performance.now();
  playing = true;
  get("play").textContent = "暂停";
  animation = requestAnimationFrame(playback);
});
get("timeline").addEventListener("input", () => {
  pause();
  void seek(Number(get("timeline").value), true);
});

async function chooseRecording() {
  pause();
  loadController?.abort();
  frameController?.abort();
  frameController = null;
  clip = null;
  frameIndex = -1;
  get("play").disabled = true;
  get("timeline").disabled = true;
  showTime(0);
  renderAngles(null);
  names.forEach((name) => cameraPlaceholder(name, "正在读取录像"));
  const key = get("recordings").value;
  if (!key) return;
  const controller = new AbortController();
  loadController = controller;
  try {
    const url = `/api/monitor/recordings/${key}`;
    const data = await request(url, { signal: controller.signal });
    if (controller.signal.aborted || view !== "replay") return;
    const duration = data.frames.at(-1)?.time || 0;
    clip = { url, frames: data.frames, duration, label: data.recording.label };
    get("play").disabled = duration <= 0;
    get("timeline").max = duration;
    get("timeline").disabled = duration <= 0;
    if (!data.frames.length) {
      names.forEach((name) => cameraPlaceholder(name, "录像没有可显示的帧"));
      return;
    }
    replayNote(clip.label === "运行抽样" ? "这段实机运行存有抽样画面。" : "");
    await seek(0, true);
  } catch (error) {
    if (!controller.signal.aborted) replayNote(error.message);
  }
}

get("recordings").addEventListener("change", chooseRecording);
async function loadRecordings() {
  const selector = get("recordings");
  const previous = selector.value;
  selector.disabled = true;
  try {
    const { recordings } = await request("/api/monitor/recordings");
    if (view !== "replay") return;
    const date = new Intl.DateTimeFormat("zh-CN", { month: "numeric", day: "numeric", hour: "2-digit", minute: "2-digit" });
    selector.replaceChildren(...recordings.map((item) => {
      const time = new Date(item.date);
      const label = Number.isNaN(time.getTime()) ? "" : `${date.format(time)} · `;
      return new Option(`${label}${item.label} · ${item.title}`, `${item.kind}/${encodeURIComponent(item.id)}`);
    }));
    if (!recordings.length) {
      selector.add(new Option("暂无录像", ""));
      names.forEach((name) => cameraPlaceholder(name, "暂无录像"));
      return;
    }
    if ([...selector.options].some((option) => option.value === previous)) selector.value = previous;
    await chooseRecording();
  } catch (error) {
    if (view === "replay") replayNote(error.message);
  } finally {
    selector.disabled = !selector.value;
  }
}

function switchView(next) {
  if (view === next) return;
  view = next;
  pause();
  loadController?.abort();
  frameController?.abort();
  frameController = null;
  const live = view === "live";
  get("show-live").setAttribute("aria-pressed", String(live));
  get("show-replay").setAttribute("aria-pressed", String(!live));
  get("live-panel").hidden = !live;
  get("replay-panel").hidden = live;
  get("play").disabled = true;
  get("timeline").disabled = true;
  names.forEach((name) => {
    stopCamera(name);
    cameraPlaceholder(name, "等待画面");
    get(`${name}-status`).textContent = "等待画面";
  });
  renderAngles(null);
  get("feedback-state").textContent = "等待反馈";
  renderControls();
  if (live) {
    renderLive();
    void poll();
  } else {
    replayNote();
    void loadRecordings();
  }
}

get("show-live").addEventListener("click", () => switchView("live"));
get("show-replay").addEventListener("click", () => switchView("replay"));
if (new URLSearchParams(window.location.search).get("view") === "replay") switchView("replay");
void poll();
setInterval(poll, 350);
setInterval(heartbeat, 1000);
