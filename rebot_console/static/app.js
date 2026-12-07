'use strict';
(() => {
  const $ = id => document.getElementById(id);
  const token = document.querySelector('meta[name="rebot-token"]').content;
  const stateNames = { idle: '已连接 · 失能', disconnected: '未连接', hold: '位置保持', teaching: '手拖示教', replaying: '轨迹回放', policy: 'VLA 自主执行', fault: '设备故障' };
  const vlaPhaseNames = { idle: '待机', connecting: '等待首帧推理', running: '自主执行中', holding: '已停止 · 保持', completed: '执行完成', error: '执行异常' };
  const viewNames = { workspace: '工作台', episodes: '演示与回放', dataset: '数据集', settings: '设备设置', guide: '使用指南' };
  let status = null, episodes = [], busy = false, selected = new Set(), reviewId = null, pollBusy = false, heartbeatBusy = false, serviceAvailable = false, currentView = 'workspace', lastError = null, lastRecordingId = null, framesLoading = false, episodeControlState = '', settingsInitialized = false, vlaInitialized = false;
  let cameraDevices = [], cameraDraft = null, deviceScanBusy = false, devicesLoaded = false;
  let activeCommands = 0;
  const knownCameraNames = new Map();
  const targets = ['A1','A2','A3','B1','B2','B3','C1','C2','C3'];
  const plan = JSON.parse(sessionStorage.getItem('pick-place-plan') || '{"order":[],"step":0,"episode":null,"custom":"","type":"custom"}');
  const savePlan = () => sessionStorage.setItem('pick-place-plan', JSON.stringify(plan));
  const pickLabel = () => plan.order.length === 9 && plan.step < 9 ? `Pick up the white block and place it on ${plan.order[plan.step]}.` : '';
  function drawPlan() {
    const pick = plan.type === 'pick', locked = busy || Boolean(status?.recording) || Boolean(plan.episode);
    $('task-type').value = plan.type;
    $('task-type').disabled = locked;
    $('pick-plan').hidden = !pick;
    $('custom-task-field').hidden = pick;
    const label = pick ? pickLabel() : '';
    $('pick-task-label').hidden = !label;
    $('pick-task-label').textContent = label;
    $('plan-progress').textContent = plan.order.length < 9 ? `点选第 ${plan.order.length + 1} 个目标` : plan.step === 9 ? '本组已完成' : `第 ${plan.step + 1}/9 段 · ${plan.order[plan.step]}`;
    $('previous-target').disabled = locked || plan.step < 1;
    $('reset-plan').disabled = locked || !plan.order.length;
    for (const button of $('target-grid').children) {
      const i = plan.order.indexOf(button.value);
      button.textContent = button.value + (i < 0 ? '' : ` · ${i+1}`);
      button.classList.toggle('current-target', i >= 0 && i === plan.step && plan.order.length === 9);
      button.disabled = locked || plan.step > 0 || plan.order.length === 9;
    }
  }
  for (const target of targets) {
    const button = document.createElement('button'); button.type = 'button'; button.value = target;
    button.onclick = () => {
      if (plan.order.includes(target)) plan.order = plan.order.filter(t => t !== target);
      else plan.order.push(target);
      savePlan(); drawPlan(); if (status) renderStatus(status);
    };
    $('target-grid').append(button);
  }
  $('task-type').onchange = () => {
    if (plan.type === 'custom') plan.custom = $('task-input').value;
    plan.type = $('task-type').value;
    if (plan.type === 'custom') $('task-input').value = plan.custom;
    savePlan(); drawPlan(); if (status) renderStatus(status);
  };
  $('previous-target').onclick = () => {
    if (busy || status?.recording || plan.episode || plan.step < 1) return;
    plan.step--;
    savePlan();
    drawPlan();
    if (status) renderStatus(status);
  };
  $('reset-plan').onclick = () => { plan.order = []; plan.step = 0; savePlan(); drawPlan(); if (status) renderStatus(status); };
  $('front-exposure').oninput = e => { $('exposure-value').textContent = (e.target.value / 10).toFixed(1) + ' ms'; };
  $('front-exposure').onchange = e => command('front_exposure', { value: Number(e.target.value) });
  drawPlan();
  const cameraFailed = { front: false, wrist: false };
  const streams = new Map(), previewFps = {};
  const preview = { id: null, total: 0, fps: 20, frame: 0, cameras: [], timer: null, generation: 0 };
  const rendered = new Map();
  const stableSignature = value => JSON.stringify(value, (_, item) => item && typeof item === 'object' && !Array.isArray(item) ? Object.fromEntries(Object.keys(item).sort().map(key => [key, item[key]])) : item);
  const datasetSignature = () => stableSignature([episodes, [...selected].sort()]);
  function updateMarkup(id, markup) { if (rendered.get(id) !== markup) { $(id).innerHTML = markup; rendered.set(id, markup); } }
  const escapeHtml = value => String(value ?? '').replace(/[&<>"']/g, char => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[char]));
  const fixed = (value, places = 2) => Number.isFinite(Number(value)) && value !== null ? Number(value).toFixed(places) : '—';
  function notify(message, good = false) { $('notice-text').textContent = message; $('notice').classList.toggle('success', good); $('notice').hidden = false; }
  function errorMessage(error) { return error instanceof Error ? error.message : String(error); }
  async function api(path, body) {
    let response;
    try { response = await fetch(path, body ? { method: 'POST', headers: { 'Content-Type': 'application/json', 'X-Rebot-Token': token }, body: JSON.stringify(body), cache: 'no-store' } : { cache: 'no-store', signal: path === '/api/status' ? AbortSignal.timeout(2000) : undefined }); }
    catch { throw new Error('无法连接本地服务。请检查服务进程和 SSH 端口转发。'); }
    let data;
    try { data = await response.json(); } catch { throw new Error(`服务响应异常（HTTP ${response.status}），请检查服务日志。`); }
    if (!response.ok || data.ok === false) throw new Error(data.error || `请求失败（HTTP ${response.status}）`);
    return data;
  }
  function setEnabled(id, enabled, reason = '') {
    const element = $(id); element.disabled = !enabled; element.title = enabled ? '' : reason; element.setAttribute('aria-disabled', String(!enabled));
  }
  function cameraChoice(value) {
    if (value === undefined || value === null) return '';
    const match = cameraDevices.find(camera => typeof value === 'number' ? camera.index === value : camera.id === value);
    return match?.id || (typeof value === 'number' ? `legacy:${value}` : value);
  }
  function renderCameraChoices() {
    for (const role of ['front', 'wrist']) {
      const select = $(`${role}-index`);
      select.disabled = busy || Boolean(status?.connected) || !devicesLoaded;
      if (!devicesLoaded) continue;
      const value = cameraDraft ? cameraDraft[role] : cameraChoice(status?.camera_config?.[role]);
      let options = '<option value="">不使用</option>' + cameraDevices.map(camera => `<option value="${escapeHtml(camera.id)}">${escapeHtml(camera.name)} · ${escapeHtml(camera.path)}</option>`).join('');
      if (value && !cameraDevices.some(camera => camera.id === value)) {
        const name = knownCameraNames.get(value) || (value.startsWith('legacy:') ? `/dev/video${value.slice(7)}` : '已保存相机');
        options += `<option value="${escapeHtml(value)}" disabled>${escapeHtml(name)}（未连接）</option>`;
      }
      updateMarkup(`${role}-index`, options);
      if (document.activeElement !== select) select.value = value || '';
    }
  }
  async function refreshDevices() {
    if (deviceScanBusy) return;
    deviceScanBusy = true;
    $('refresh-devices').disabled = true;
    try {
      const devices = await api('/api/devices');
      cameraDevices = Array.isArray(devices.camera_devices) ? devices.camera_devices : [];
      devicesLoaded = true;
      cameraDevices.forEach(camera => knownCameraNames.set(camera.id, camera.name));
      $('device-scan-note').textContent = cameraDevices.length ? `检测到 ${cameraDevices.length} 路相机` : '未检测到 USB 相机';
      $('serial-summary').textContent = devices.serial?.length ? `串口：${devices.serial.join('、')}` : '未检测到 USB 串口';
      renderCameraChoices();
    } catch (error) {
      devicesLoaded = false;
      $('device-scan-note').textContent = `检测失败：${errorMessage(error)}`;
    } finally {
      deviceScanBusy = false;
      $('refresh-devices').disabled = false;
      if (status && serviceAvailable) renderStatus(status);
    }
  }
  function showView(name) {
    if (!viewNames[name]) return;
    currentView = name;
    document.querySelectorAll('.view').forEach(view => view.classList.toggle('active', view.id === `view-${name}`));
    document.querySelectorAll('[data-view]').forEach(button => { button.classList.toggle('active', button.dataset.view === name); if (button.dataset.view === name) button.setAttribute('aria-current', 'page'); else button.removeAttribute('aria-current'); });
    $('breadcrumb').textContent = viewNames[name];
    history.replaceState(null, '', `#${name}`);
    if (name === 'episodes' || name === 'dataset') refreshEpisodes();
    if (name === 'settings') refreshDevices();
  }
  function renderStatus(next) {
    const wasRecording = status?.recording;
    status = next; serviceAvailable = true;
    const connected = Boolean(status.connected), powered = Boolean(status.powered), recording = status.recording, hardware = status.mode === 'hardware', teaching = status.state === 'teaching', holding = status.state === 'hold', replaying = status.state === 'replaying', vlaRunning = Boolean(status.vla?.running) || status.state === 'policy', available = !busy;
    if (!settingsInitialized) {
      $('settings-task').value = status.task || '';
      settingsInitialized = true;
    }
    renderVla(status, connected, vlaRunning, available);
    renderCameraChoices();
    const cameraPreview = Boolean(status.camera_preview);
    const monitor = status.joint_preview || {}, reading = !connected && Boolean(monitor.active);
    $('mode-badge').textContent = reading ? '实机只读' : cameraPreview ? '相机预览' : hardware ? '实机' : '离线';
    $('mode-badge').className = `badge ${hardware ? 'hardware' : 'neutral'}`;
    $('connection').className = `connection ${connected ? 'online' : ''}`;
    $('connection').replaceChildren(Object.assign(document.createElement('i'), {}), document.createTextNode(connected ? '设备已连接' : reading ? '运动控制已断开' : cameraPreview ? '机械臂未连接' : '设备未连接'));
    $('mode-note').hidden = !hardware;
    $('mode-note').innerHTML = hardware ? '<span>实机控制已启用，请确认工作空间。</span><button class="text-button" data-go="settings">设备设置 ↗</button>' : '';
    $('record-indicator').hidden = !recording;
    $('status-notices').hidden = !(status.notices || []).length;
    $('status-notices').textContent = (status.notices || []).join(' · ');
    const stateName = connected && !powered && status.state !== 'fault' ? stateNames.idle : stateNames[status.state];
    $('state-badge').textContent = stateName || status.state || '未知';
    $('state-badge').className = `state-badge ${connected ? 'active' : ''} ${status.state === 'fault' ? 'fault' : ''}`;
    $('control-state').textContent = connected || powered ? `驱动${powered ? '已使能' : '已失能'} · ${stateName || '状态未知'}` : '等待连接';
    const hardwareMissing = status.hardware?.missing || [];
    const connectReason = cameraPreview ? '请先关闭相机预览' : !status.hardware?.ready ? `实机未就绪：${hardwareMissing.join('、') || '请检查设备设置'}` : connected ? '设备已连接' : '';
    setEnabled('connect-button', available && !connected && !reading && !cameraPreview && Boolean(status.hardware?.ready), reading ? '请先关闭关节反馈' : connectReason || '正在处理请求');
    $('camera-preview-button').textContent = cameraPreview ? '关闭预览' : '连接相机';
    $('camera-preview-button').dataset.action = cameraPreview ? 'camera_stop' : 'camera_preview';
    setEnabled('camera-preview-button', available && !connected && !recording, '请先断开机械臂');
    setEnabled('disconnect-button', available && connected && !powered && !recording && !vlaRunning, powered ? '请停止并保持，支撑机械臂后先失能' : recording ? '请先结束录制，再断开设备' : '请先连接设备');
    const pulse = status.gravity_pulse || {};
    setEnabled('gravity-pulse', available && pulse.enabled && !pulse.running && !connected && !reading && !recording && !vlaRunning && status.capture_test?.state !== 'running', '测试前关闭关节读取并断开设备控制');
    $('pulse-result').textContent = pulse.message || '';
    $('stop-label').textContent = pulse.running ? '停止测试' : '停止并保持';
    setEnabled('stop-button', serviceAvailable && (powered || pulse.running || vlaRunning), '当前驱动未使能');
    setEnabled('enable-button', available && connected && !powered && status.feedback_valid && ['idle', 'hold'].includes(status.state), !connected ? '请先连接设备' : powered ? '驱动已使能' : '等待有效关节反馈');
    setEnabled('disarm-button', available && connected && powered && !recording && !vlaRunning && (holding || status.state === 'fault'), !powered ? '驱动已失能' : '请先停止并保持');
    setEnabled('teach-button', available && powered && holding && !recording && !vlaRunning, !powered ? '请先使能机械臂' : vlaRunning ? '请先停止 VLA 策略' : teaching ? '当前已在手拖示教' : replaying ? '请先停止回放并保持' : recording ? '请先结束录制' : '请先切换到位置保持');
    $('teach-button').innerHTML = teaching ? '<span>⌁</span>示教中' : '<span>⌁</span>进入手拖示教';
    $('connection-help').textContent = !status.hardware?.ready ? '实机未就绪，查看设备设置。' : '';
    $('teach-help').textContent = teaching ? '手动调整姿态后，点击「停止并保持」或按 Esc。' : '';
    const gripperReady = available && connected && powered && !vlaRunning && (teaching || holding);
    for (const id of ['gripper-close', 'gripper-open', 'gripper-value']) setEnabled(id, gripperReady, '请连接设备，并进入保持或手拖示教状态');
    if (document.activeElement !== $('gripper-value') && Number.isFinite(status.gripper_target)) $('gripper-value').value = status.gripper_target;
    $('gripper-output').textContent = fixed(status.gripper_target);
    const gripperCfg = status.gripper_config || {};
    for (const [id, key] of [['gripper-close-limit', 'close_limit'], ['gripper-open-limit', 'open_limit'], ['gripper-torque', 'torque']]) {
      const input = $(id);
      if (input) {
        input.disabled = !serviceAvailable || busy;
        if (document.activeElement !== input && Number.isFinite(gripperCfg[key])) input.value = gripperCfg[key];
      }
    }
    setEnabled('gripper-config-apply', available, '正在处理请求');
    $('gripper-help').textContent = connected && !gripperReady ? '当前状态不可调节夹爪。' : '';
    const angles = reading ? monitor.angles : connected && status.feedback_valid ? status.joints : null;
    $('feedback-badge').textContent = reading ? angles ? '实机实时' : monitor.error ? '反馈中断' : '正在连接' : angles ? hardware ? '反馈有效' : '模拟反馈' : '暂无反馈';
    $('feedback-badge').className = `badge ${angles ? 'good' : 'neutral'}`;
    $('joint-preview-button').textContent = reading ? '关闭反馈' : '读取关节';
    $('joint-preview-button').dataset.action = reading ? 'joint_stop' : 'joint_preview';
    setEnabled('joint-preview-button', available && !connected && !recording, '请先断开控制连接');
    $('joint-error').textContent = status.error || (!connected && monitor.error) || '';
    $('joint-error').hidden = !$('joint-error').textContent;
    $('joint-units').textContent = reading ? '关节与夹爪电机转角 · rad' : '关节角单位 rad · 夹爪 0 闭 / 1 开';
    $('joint-age').hidden = !reading || !angles;
    $('joint-age').textContent = reading && angles ? `采样距今 ${monitor.age_ms} ms` : '';
    $('control-rate').hidden = $('record-rate').hidden = reading;
    for (let i = 0; i < 7; i++) {
      const value = angles?.[i];
      $(`joint-value-${i}`).textContent = Number.isFinite(value) ? fixed(value, 3) : '—';
      const fraction = i === 6 && !reading ? value : (value + Math.PI) / (2 * Math.PI);
      $(`joint-fill-${i}`).style.width = Number.isFinite(value) ? `${Math.max(0, Math.min(1, fraction)) * 100}%` : '0%';
    }
    $('control-hz').textContent = connected ? fixed(status.control_hz, 0) : '—';
    $('record-fps').textContent = connected ? fixed(status.record_fps, 0) : '—';
    const elapsed = Math.max(0, Number(recording?.elapsed || 0));
    $('elapsed').innerHTML = `${String(Math.floor(elapsed / 60)).padStart(2, '0')}:${String(Math.floor(elapsed % 60)).padStart(2, '0')}<span>.${Math.floor((elapsed % 1) * 10)}</span>`;
    $('frame-count').innerHTML = `${Number(recording?.frames || 0)}<small>帧</small>`;
    $('record-button').classList.toggle('recording', Boolean(recording));
    $('record-button').dataset.action = recording ? 'record_stop' : 'record_start';
    $('record-button').querySelector('kbd').textContent = recording ? 'Q' : 'R';
    $('record-button-label').textContent = recording ? '结束录制' : '开始录制';
    $('task-input').disabled = Boolean(recording) || busy;
    if (recording && status.task && !$('task-input').value) $('task-input').value = status.task;
    drawPlan();
    $('front-exposure').disabled = busy || !status.cameras?.front?.connected || status.cameras.front.simulated;
    if (document.activeElement !== $('front-exposure')) {
      if (status.front_exposure != null) $('front-exposure').value = status.front_exposure;
      $('exposure-value').textContent = status.front_exposure == null ? '—' : (status.front_exposure / 10).toFixed(1) + ' ms';
    }
    const taskMissing = !(plan.type === 'pick' ? pickLabel() : $('task-input').value.trim()) || Boolean(plan.episode && !recording);
    const recordReason = !connected ? '请先连接设备' : vlaRunning ? '请先停止 VLA 策略' : !teaching && !recording ? '请先进入手拖示教' : taskMissing && !recording ? '请填写任务' : '正在处理请求';
    setEnabled('record-button', available && !vlaRunning && (Boolean(recording) || (connected && teaching && !taskMissing)), recordReason);
    const keyframeLabel = recording?.last_keyframe
      ? ({ close: '闭合', open: '张开', gripper: '夹爪' }[recording.last_keyframe.action] || '')
      : '';
    $('record-help').textContent = recording ? (recording.last_keyframe ? `已标记${keyframeLabel}第 ${recording.last_keyframe.frame_index + 1} 帧 · ${fixed(recording.last_keyframe.timestamp, 2)} s` : '夹爪闭合/张开自动标记关键帧。') + ' 结束录制不停止运动。' : available && connected && teaching && !taskMissing ? '' : recordReason;
    $('hardware-ready').textContent = status.hardware?.ready ? '待实机验收' : '实机未就绪';
    $('hardware-ready').className = `badge ${status.hardware?.ready ? 'good' : 'neutral'}`;
    $('hardware-missing').innerHTML = hardwareMissing.length ? `<ul>${hardwareMissing.map(item => `<li>${escapeHtml(item)}</li>`).join('')}</ul>` : '<p>配置齐全，待实机验收。</p>';
    setEnabled('configure-button', available && !connected && devicesLoaded, connected ? '请先断开机械臂' : !devicesLoaded ? '请先检测设备' : '正在处理请求');
    $('configure-help').textContent = connected ? '请先断开机械臂。' : cameraPreview ? '保存后更新画面。' : '保存后点击“连接相机”。';
    const step = recording ? 3 : teaching ? 2 : connected ? 2 : 1;
    document.querySelectorAll('[data-step]').forEach(el => { const n = Number(el.dataset.step); el.classList.toggle('current', n === step); el.classList.toggle('done', n < step); });
    let cameraCount = 0;
    for (const camera of ['front', 'wrist']) {
      const info = status.cameras?.[camera] || {}, ready = Boolean(info.connected), simulated = Boolean(info.simulated);
      cameraCount += Number(ready);
      $(`${camera}-label`).textContent = ready ? '在线' : '未连接';
      $(`camera-${camera}`).classList.toggle('simulated-image', simulated);
      $(`source-${camera}`).textContent = ready ? simulated ? '模拟' : '实机' : '无信号';
      $(`${camera}-health`).textContent = info.error || (ready && cameraFailed[camera] ? '图像读取失败' :
        ready && !simulated ? `720p · 采集 ${fixed(info.capture_fps, 1)} fps · 预览 ${fixed(previewFps[camera], 1)} fps` : '');
      if (!ready) { $(`camera-${camera}`).hidden = true; $(`placeholder-${camera}`).hidden = false; }
    }
    $('camera-summary').textContent = `${cameraCount} / 2 路已连接`;
    $('capture-test').hidden = !(reading && cameraPreview && cameraCount === 2);
    setEnabled('capture-test', !busy && Boolean(monitor.angles) && status.capture_test?.state !== 'running', '等待读取完成');
    $('trial-status').textContent = status.capture_test?.message || '';
    $('service-status').textContent = '';
    const activeError = status.last_error || (status.state === 'fault' ? status.error : null);
    const hasError = Boolean(activeError || status.vla?.error || status.vla_probe?.ok === false);
    const resetBlocked = powered || (connected && status.state === 'fault');
    setEnabled('clear-error-button', available && hasError && !resetBlocked, powered ? '请先失能' : resetBlocked ? '请先断开故障设备' : '没有待清除的报错');
    if (activeError && activeError !== lastError) { lastError = activeError; notify(activeError); }
    if (!activeError) lastError = null;
    if (status.export_result) renderExportResult(status.export_result);
    if (wasRecording && !recording) {
      lastRecordingId = wasRecording.id;
      if (!status.last_error) notify(`录制已保存，请审查。`, true);
      refreshEpisodes();
    }
    if ((Number(status.episodes_count) !== episodes.length || (plan.episode && !recording)) && !framesLoading) refreshEpisodes();
    const controls = `${connected}/${status.state}/${Boolean(recording)}/${busy}/${status.mode}/${serviceAvailable}`;
    if (controls !== episodeControlState) { episodeControlState = controls; renderEpisodes(); }
    renderExportControls();
  }
  function renderVla(next, connected, vlaRunning, available) {
    const cfg = next.vla_config || {}, vla = next.vla || {};
    if (!vlaInitialized && cfg.server_url) {
      $('vla-server-url').value = cfg.server_url || '';
      $('vla-protocol').value = cfg.protocol || 'b601_npz';
      $('vla-model-name').value = cfg.model_name || '';
      $('vla-front-key').value = cfg.front_camera_key || 'external';
      $('vla-resolution').value = `${cfg.image_width || 1280}x${cfg.image_height || 720}`;
      $('vla-task').value = cfg.task || '';
      $('vla-control-hz').value = cfg.control_hz ?? 30;
      $('vla-max-step-delta').value = cfg.max_step_delta ?? 0.05;
      $('vla-replan-interval').value = cfg.replan_interval ?? 15;
      $('vla-max-steps').value = cfg.max_steps ?? 900;
      vlaInitialized = true;
    }
    for (const id of ['vla-server-url', 'vla-protocol', 'vla-model-name', 'vla-front-key', 'vla-resolution', 'vla-target-preset', 'vla-task', 'vla-control-hz', 'vla-max-step-delta', 'vla-replan-interval', 'vla-max-steps']) {
      $(id).disabled = !serviceAvailable || busy || vlaRunning;
    }
    const camsReady = Boolean(next.cameras?.front?.connected && next.cameras?.wrist?.connected);
    const canStart = available && connected && next.powered && !vlaRunning && !next.recording && camsReady && next.feedback_valid && next.state === 'hold';
    const startReason = !connected ? '请先连接设备' : !next.powered ? '请先使能机械臂' : vlaRunning ? '策略正在执行' : !camsReady ? '需要前视与腕部两路相机' : !next.feedback_valid ? '关节反馈无效' : next.recording ? '请先结束录制' : next.state !== 'hold' ? '请先停止并保持' : '正在处理请求';
    setEnabled('vla-probe-button', available && !vlaRunning, '执行期间不可检测');
    setEnabled('vla-save-button', available && !vlaRunning, '执行期间不可修改配置');
    setEnabled('vla-start-button', canStart, startReason);
    $('vla-start-note').textContent = canStart ? '策略将从当前反馈姿态开始。' : startReason;
    setEnabled('vla-stop-button', serviceAvailable && vlaRunning, '当前未在执行 VLA 策略');
    $('vla-phase-badge').textContent = vlaPhaseNames[vla.phase] || vla.phase || '待机';
    $('vla-phase-badge').className = `badge ${vla.phase === 'error' ? 'bad' : vlaRunning ? 'good' : 'neutral'}`;
    $('vla-step-count').textContent = `${Number(vla.step || 0)} / ${Number(cfg.max_steps || 0)}`;
    $('vla-chunks-count').textContent = Number(vla.chunks_fetched || 0);
    $('vla-latency').textContent = vla.last_inference_ms != null ? `${fixed(vla.last_inference_ms, 1)} ms` : '—';
    $('vla-clamped-count').textContent = Number(vla.clamped_steps || 0);
    $('vla-camera-drops').textContent = Number(vla.camera_drops || 0);
    const probe = next.vla_probe;
    $('vla-probe-note').textContent = probe ? (probe.ok ? `推理服务在线 (${probe.url}) · 模型 ${probe.info?.model || 'ready'}` : `推理服务异常 (${probe.url})：${probe.error || '不可达'}`) : '';
    $('vla-warning').textContent = vla.warning || '';
    $('vla-warning').hidden = !vla.warning;
    $('vla-error').textContent = vla.error || '';
    $('vla-error').hidden = !vla.error;
  }
  function collectVlaConfig() {
    const [w, h] = ($('vla-resolution').value || '1280x720').split('x').map(Number);
    return {
      server_url: $('vla-server-url').value.trim(),
      protocol: $('vla-protocol').value,
      model_name: $('vla-model-name').value.trim(),
      front_camera_key: $('vla-front-key').value,
      image_width: w || 1280,
      image_height: h || 720,
      task: $('vla-task').value.trim(),
      control_hz: Number($('vla-control-hz').value),
      max_step_delta: Number($('vla-max-step-delta').value),
      replan_interval: Number($('vla-replan-interval').value),
      max_steps: Number($('vla-max-steps').value),
    };
  }
  function renderExportResult(result) {
    $('export-result').hidden = false;
    $('export-result').classList.toggle('export-error', result.state === 'error');
    $('export-result').classList.toggle('export-running', result.state === 'running');
    if (typeof result === 'string') { updateMarkup('export-result', escapeHtml(result)); return; }
    if (result.state === 'running') { updateMarkup('export-result', `<strong>导出中…</strong><p>${escapeHtml(result.message || '正在检查并整理演示数据。')}</p>`); return; }
    if (result.state === 'error') { updateMarkup('export-result', `<strong>导出未完成</strong><p>${escapeHtml(result.message || '请检查演示审查与数据质量后重试。')}</p>`); return; }
    if (result.state !== 'done') { updateMarkup('export-result', escapeHtml(result.message || '等待导出结果。')); return; }
    const splitLabel = { train: '训练集', validation: '验证集', val: '验证集', test: '测试集' }[result.split] || '未指定划分';
    const source = result.simulation === true ? '<span class="badge mock">模拟数据</span>' : result.simulation === false ? '<span class="badge hardware">实机数据</span>' : '<span class="badge neutral">请核对数据来源</span>';
    const warnings = [...new Set((Array.isArray(result.warnings) ? result.warnings : []).map(String))];
    const outputPath = result.output_dir || result.path;
    updateMarkup('export-result', `<div class="export-success-heading"><strong>导出完成</strong>${source}</div><dl class="export-summary"><div><dt>演示数量</dt><dd>${escapeHtml(result.episodes ?? '—')} <small>条</small></dd></div><div><dt>有效数据帧</dt><dd>${escapeHtml(result.frames ?? '—')} <small>帧</small></dd></div><div><dt>数据划分</dt><dd>${splitLabel}</dd></div></dl>${outputPath ? `<span class="export-path-label">输出目录</span><div class="export-path" role="textbox" aria-label="导出输出目录" aria-readonly="true" tabindex="0">${escapeHtml(outputPath)}</div>` : ''}${warnings.length ? `<div class="export-warnings"><ul>${warnings.map(warning => `<li>${escapeHtml(warning)}</li>`).join('')}</ul></div>` : ''}`);
  }
  function renderExportControls() {
    const count = selected.size;
    const exporting = status?.export_result?.state === 'running', moving = ['teaching', 'replaying', 'policy'].includes(status?.state);
    setEnabled('export-button', !busy && !exporting && serviceAvailable && count > 0 && !status?.recording && !moving, exporting ? '导出进行中，请等待当前任务完成' : !count ? '请先选择演示' : status?.recording ? '请先结束录制' : moving ? '请先停止并保持，再导出数据' : '正在处理请求');
    $('export-button').innerHTML = exporting ? '<span class="spinner"></span> 正在导出…' : '导出所选演示 <span>↗</span>';
    $('export-help').textContent = exporting ? '导出中…' : moving ? '请先停止并保持，再导出数据。' : count ? `已选 ${count} 条` : '请选择已通过的演示。';
  }
  function isReviewed(ep) { return ep.reviewed === true || ep.reviewed === 'reviewed' || ep.review?.reviewed === true || ep.review?.status === 'reviewed' || ['reviewed', 'approved', 'rejected'].includes(ep.review_status) || ep.review === 'reviewed'; }
  function isSuccessful(ep) { return ep.success === true || ep.review?.success === true; }
  function frameCount(ep) { return ep.frame_count ?? ep.frames ?? ep.num_frames ?? 0; }
  function renderEpisodes() {
    const eligibleIds = new Set(episodes.filter(ep => isReviewed(ep) && isSuccessful(ep)).map(ep => ep.id));
    for (const id of selected) if (!eligibleIds.has(id)) selected.delete(id);
    const successful = episodes.filter(ep => isReviewed(ep) && isSuccessful(ep)).length;
    updateMarkup('episode-summary', [['演示总数', episodes.length, '条'], ['待审查', episodes.filter(ep => !isReviewed(ep)).length, '条'], ['审查成功', successful, '条']].map(([label, count, unit]) => `<div class="summary-item"><span>${label}</span><strong>${count}<small>${unit}</small></strong></div>`).join(''));
    $('episode-empty').hidden = episodes.length > 0;
    const latest = episodes.find(ep => ep.id === lastRecordingId);
    if ($('review-latest')) {
      $('review-latest').hidden = !latest || Boolean(status?.recording);
      if (latest) {
        const latestReviewable = ['finished', 'interrupted'].includes(latest.status) && frameCount(latest) > 0;
        const latestTitle = latest.status === 'interrupted'
          ? (latestReviewable ? '本条录制已中断，仍可审查已保存帧。' : '本条录制已中断且无有效帧，请重新采集。')
          : (isReviewed(latest) ? '本条演示已完成审查' : '本条演示已结束，请审查结果');
        updateMarkup('review-latest', latestReviewable ? `<strong>${latestTitle}</strong><button class="button secondary" data-review="${escapeHtml(latest.id)}">${isReviewed(latest) ? '查看 / 更新审查' : '审查这条演示'} →</button>` : `<strong>${latestTitle}</strong><button class="button secondary" data-go="episodes">查看记录与原因 →</button>`);
      }
    }
    const rowSignature = stableSignature([episodes, serviceAvailable, Boolean(status?.connected), status?.state, status?.mode, Boolean(status?.recording), busy]);
    if (rendered.get('episode-list-signature') !== rowSignature) {
      $('episode-list').innerHTML = episodes.map(ep => {
      const reviewed = isReviewed(ep), success = isSuccessful(ep), id = escapeHtml(ep.id), good = reviewed && success;
      const reviewable = ['finished', 'interrupted'].includes(ep.status) && frameCount(ep) > 0;
      const interrupted = ep.status === 'interrupted';
      const reviewLabel = ep.status === 'recording' ? '正在录制'
        : interrupted ? (reviewed ? (success ? '采集中断 · 已采纳' : '采集中断 · 失败') : '采集中断 · 待审查')
        : reviewed ? (success ? '已审查 · 成功' : '已审查 · 失败') : '待审查';
      const sameMode = Boolean(ep.simulation) === (status?.mode === 'mock');
      const replayAllowed = serviceAvailable && status?.connected && !status?.recording && status?.state === 'hold' && !busy && good && reviewable && sameMode;
      const replayReason = !good ? '请先完成成功审查' : !sameMode ? '演示来源与当前设备模式不一致' : '请连接设备，结束录制并切换到保持状态';
      const reviewReason = ep.status === 'recording' ? '请先结束录制再审查' : '该记录没有已保存帧，无法审查';
      const duration = ep.duration ?? (Number(ep.fps) > 0 ? Number(frameCount(ep)) / Number(ep.fps) : null);
      return `<tr><td><strong>${escapeHtml(ep.task || '未填写任务')}</strong><small>${id}</small></td><td><span class="badge ${ep.simulation ? 'mock' : 'hardware'}">${ep.simulation ? '模拟' : '实机'}</span><br><small>${escapeHtml(ep.collection_kind === 'replay' ? '回放采集' : '手拖示教')}</small></td><td>${escapeHtml(frameCount(ep))} 帧<br><small>${duration != null ? fixed(duration, 1) + ' s' : '时长见原始记录'}</small></td><td><span class="badge ${good ? 'good' : reviewed ? 'bad' : 'neutral'}">${reviewLabel}</span></td><td><div class="table-actions"><button data-review="${id}" ${busy || !reviewable ? `disabled title="${reviewReason}"` : ''}>${reviewed ? '重新审查' : '审查'}</button><button data-replay="${id}" ${replayAllowed ? '' : `disabled title="${replayReason}"`}>回放 ↗</button></div></td></tr>`;
      }).join('');
      rendered.set('episode-list-signature', rowSignature);
    }
    const selectionSignature = datasetSignature();
    if (rendered.get('dataset-list-signature') !== selectionSignature) {
      $('dataset-list').innerHTML = episodes.length ? episodes.map(ep => {
      const eligible = isReviewed(ep) && isSuccessful(ep), id = escapeHtml(ep.id);
      return `<label class="dataset-item"><input type="checkbox" data-episode="${id}" ${selected.has(ep.id) ? 'checked' : ''} ${eligible ? '' : 'disabled'} aria-label="选择演示 ${id}"><div><strong>${escapeHtml(ep.task || '未填写任务')}</strong><small>${id} · ${escapeHtml(frameCount(ep))} 帧 · ${ep.simulation ? 'MOCK' : 'HARDWARE'}</small></div><span class="badge ${eligible ? 'good' : 'neutral'}">${eligible ? '已通过' : '未通过'}</span></label>`;
      }).join('') : '<div class="empty-state"><span>▦</span><h3>暂无演示</h3><p>录制并审查后可导出。</p></div>';
      rendered.set('dataset-list-signature', selectionSignature);
    }
    renderExportControls();
  }
  async function refreshEpisodes() {
    if (framesLoading) return;
    framesLoading = true;
    try { const result = await api('/api/episodes'); episodes = Array.isArray(result.episodes) ? result.episodes.filter(ep => ep.simulation !== true) : []; const segment = plan.episode && episodes.find(ep => ep.id === plan.episode);
      if (segment && ['finished','interrupted'].includes(segment.status)) {
        if (segment.status === 'finished' && segment.frame_count > 0) plan.step++;
        plan.episode = null; savePlan(); drawPlan();
      }
      renderEpisodes(); }
    catch (error) { if (currentView === 'episodes' || currentView === 'dataset') notify(errorMessage(error)); }
    finally { framesLoading = false; }
  }
  async function command(action, payload = {}) {
    if (busy && !['hold', 'vla_stop'].includes(action)) return null;
    activeCommands += 1;
    busy = true; document.body.classList.add('busy'); if (status) renderStatus(status);
    try {
      const result = await api('/api/command', { action, ...payload });
      if (result.status) renderStatus(result.status);
      else await pollStatus();
      if (action === 'record_start' && plan.type === 'pick' && result.status?.recording) {
        plan.episode = result.status.recording.id; savePlan();
      }
      if (action === 'review' || action === 'record_stop') await refreshEpisodes();
      if (action === 'export') { if (result.result) renderExportResult(result.result); else if (result.export_result) renderExportResult(result.export_result); }
      if (action === 'configure') notify('配置已保存。', true);
      if (action === 'clear_error') notify('报错已清除。', true);
      return result;
    } catch (error) { notify(errorMessage(error)); return null; }
    finally { activeCommands -= 1; busy = activeCommands > 0; document.body.classList.toggle('busy', busy); if (status) renderStatus(status); renderEpisodes(); }
  }
  async function pollStatus() {
    if (pollBusy) return;
    pollBusy = true;
    try { const response = await api('/api/status'); if (!response.status) throw new Error('服务未返回设备状态。'); renderStatus(response.status); }
    catch (error) {
      serviceAvailable = false;
      $('connection').className = 'connection'; $('connection').innerHTML = '<i></i>服务离线';
      $('service-status').textContent = errorMessage(error);
      $('feedback-badge').textContent = '服务离线';
      $('joint-age').hidden = true;
      document.querySelectorAll('.joint-value').forEach(el => el.textContent = '—');
      document.querySelectorAll('.joint-fill').forEach(el => el.style.width = '0%');
      document.querySelectorAll('[data-action], [data-gripper], #export-button, #configure-button, #gripper-value, [data-replay], #vla-probe-button, #vla-save-button, #vla-start-button, #vla-stop-button').forEach(el => { el.disabled = true; el.title = '本地服务不可用，请检查服务进程与 SSH 转发'; });
      for (const camera of ['front', 'wrist']) { $(`camera-${camera}`).hidden = true; $(`placeholder-${camera}`).hidden = false; $(`source-${camera}`).textContent = '离线'; }
      $('record-help').textContent = '服务离线，请重连并核对录制状态。';
    } finally { pollBusy = false; }
  }
  async function heartbeat() {
    if (!(status?.connected || status?.gravity_pulse?.running) || !serviceAvailable || heartbeatBusy) return;
    heartbeatBusy = true;
    try { await api('/api/command', { action: 'heartbeat' }); }
    catch (error) { $('service-status').textContent = `心跳失败：${errorMessage(error)}`; }
    finally { heartbeatBusy = false; }
  }
  function drawCamera(camera, bitmap) {
    const canvas = $(`camera-${camera}`);
    if (canvas.width !== bitmap.width || canvas.height !== bitmap.height) {
      canvas.width = bitmap.width; canvas.height = bitmap.height;
    }
    canvas.getContext('2d', {alpha:false}).drawImage(bitmap, 0, 0);
    canvas.hidden = false; $(`placeholder-${camera}`).hidden = true;
    cameraFailed[camera] = false;
  }
  async function streamCamera(camera, controller) {
    const {signal} = controller;
    let painting = false, count = 0, since = performance.now();
    async function paint(bytes) {
      painting = true;
      let bitmap;
      try {
        bitmap = await createImageBitmap(new Blob([bytes], {type:'image/jpeg'}));
        await new Promise(resolve => requestAnimationFrame(resolve));
        if (signal.aborted) return;
        drawCamera(camera, bitmap);
        count++;
        const now = performance.now();
        if (now - since >= 1500) { previewFps[camera] = count * 1000 / (now - since); count = 0; since = now; }
      } catch { if (!signal.aborted) cameraFailed[camera] = true; }
      finally { bitmap?.close(); painting = false; }
    }
    try {
      const response = await fetch(`/api/camera/${camera}/stream`, {signal, cache:'no-store'});
      if (!response.ok) throw new Error('相机未就绪');
      const reader = response.body.getReader();
      let chunk = new Uint8Array();
      async function take(size) {
        const result = new Uint8Array(size);
        for (let pos = 0; pos < size;) {
          if (!chunk.length) {
            const next = await reader.read();
            if (next.done) throw new Error('相机流已结束');
            chunk = next.value;
          }
          const n = Math.min(chunk.length, size - pos);
          result.set(chunk.subarray(0,n), pos); pos += n; chunk = chunk.subarray(n);
        }
        return result;
      }
      while (!signal.aborted) {
        const size = new DataView((await take(4)).buffer).getUint32(0);
        if (!size || size > 8*1024*1024) throw new Error('图像长度无效');
        const bytes = await take(size);
        if (!painting) void paint(bytes);
      }
    } catch { if (!signal.aborted) cameraFailed[camera] = true; }
    finally {
      controller.abort();
      streams.delete(camera); delete previewFps[camera];
    }
  }
  function refreshCameras() {
    const visible = serviceAvailable && !document.hidden && currentView === 'workspace';
    for (const camera of ['front', 'wrist']) {
      const info = status?.cameras?.[camera], ready = visible && info?.connected;
      if (!ready || info.simulated) streams.get(camera)?.abort();
      if (!ready || info.simulated) continue;
      if (!streams.has(camera)) {
        const controller = new AbortController(); streams.set(camera, controller);
        void streamCamera(camera, controller);
      }
    }
  }
  function actionPayload(action) {
    if (action === 'connect') return { mode: 'hardware' };
    if (action === 'disarm') return { supported: true };
    if (action === 'record_start') return { task: plan.type === 'pick' ? pickLabel() : $('task-input').value.trim() };
    return {};
  }
  function pausePreview() {
    if (preview.timer !== null) clearInterval(preview.timer);
    preview.timer = null;
    $('preview-play').textContent = '▶ 播放画面';
    $('preview-play').setAttribute('aria-pressed', 'false');
  }
  function showPreviewFrame(frame) {
    preview.frame = Math.max(0, Math.min(preview.total - 1, Math.trunc(Number(frame) || 0)));
    $('preview-frame').value = preview.frame;
    $('preview-position').textContent = `第 ${preview.total ? preview.frame + 1 : 0} / ${preview.total} 帧 · ${fixed(preview.frame / preview.fps, 2)} s`;
    if (!preview.id || !preview.total) return;
    for (const camera of preview.cameras) {
      const image = $(`preview-${camera}`), message = $(`preview-error-${camera}`), generation = preview.generation;
      image.onload = () => { if (generation !== preview.generation || !$('review-dialog').open) return; image.hidden = false; message.hidden = true; };
      image.onerror = () => { if (generation !== preview.generation || !$('review-dialog').open) return; image.hidden = true; message.hidden = false; message.textContent = `第 ${preview.frame + 1} 帧图像缺失或无法读取`; };
      image.src = `/api/episodes/${encodeURIComponent(preview.id)}/preview?frame=${preview.frame}&camera=${camera}`;
    }
  }
  async function loadReviewPreview(episode) {
    pausePreview();
    preview.id = reviewId;
    preview.total = Math.max(0, Math.trunc(Number(frameCount(episode || {})) || 0));
    preview.fps = Number(episode?.fps) > 0 ? Number(episode.fps) : 20;
    preview.frame = 0;
    preview.cameras = (Array.isArray(episode?.camera_names) ? episode.camera_names : ['front', 'wrist']).filter(camera => camera === 'front' || camera === 'wrist');
    const generation = ++preview.generation, identity = preview.id;
    $('preview-frame').max = Math.max(0, preview.total - 1);
    $('preview-frame').disabled = preview.total < 2 || preview.cameras.length === 0;
    $('preview-play').disabled = preview.total < 2 || preview.cameras.length === 0;
    $('preview-empty').hidden = preview.total > 0 && preview.cameras.length > 0;
    $('review-cameras').classList.toggle('single-camera', preview.cameras.length === 1);
    for (const camera of ['front', 'wrist']) {
      $(`preview-card-${camera}`).hidden = !preview.cameras.includes(camera) || preview.total === 0;
      $(`preview-${camera}`).hidden = true;
      $(`preview-${camera}`).classList.toggle('simulated-image', Boolean(episode?.simulation));
      $(`preview-${camera}`).removeAttribute('src');
      $(`preview-error-${camera}`).hidden = false;
      $(`preview-error-${camera}`).textContent = '正在读取录制画面…';
    }
    $('preview-source').textContent = episode?.simulation ? '模拟数据' : '实机数据';
    $('preview-source').className = `badge ${episode?.simulation ? 'mock' : 'hardware'}`;
    $('review-quality').className = 'review-quality';
    $('review-quality').innerHTML = '<strong>检查中…</strong>';
    showPreviewFrame(0);
    try {
      const response = await api(`/api/episodes/${encodeURIComponent(identity)}/quality`);
      if (generation !== preview.generation || !$('review-dialog').open) return;
      const report = response.report;
      if (!report) throw new Error('服务未返回质量检查结果。');
      const errors = Array.isArray(report.errors) ? report.errors : [], warnings = Array.isArray(report.warnings) ? report.warnings : [];
      $('review-quality').classList.toggle('quality-good', Boolean(report.valid));
      $('review-quality').classList.toggle('quality-attention', !report.valid);
      $('review-quality').innerHTML = `<strong>${report.valid ? '质量检查通过' : '未通过质量检查'}</strong><span class="quality-count">${escapeHtml(report.frame_count ?? preview.total)} 帧</span>${errors.length ? `<ul>${errors.slice(0, 4).map(error => `<li>${escapeHtml(error)}</li>`).join('')}</ul>${errors.length > 4 ? `<p>另有 ${errors.length - 4} 项，请检查原始记录。</p>` : ''}` : ''}${warnings.length ? `<p>提示：${warnings.slice(0, 3).map(escapeHtml).join('；')}${warnings.length > 3 ? `；另有 ${warnings.length - 3} 项提示` : ''}</p>` : ''}`;
    } catch (error) {
      if (generation !== preview.generation || !$('review-dialog').open) return;
      $('review-quality').className = 'review-quality quality-attention';
      $('review-quality').textContent = `质量检查暂不可用：${errorMessage(error)}`;
    }
  }
  document.addEventListener('click', event => {
    const viewButton = event.target.closest('[data-view], [data-go]');
    if (viewButton) showView(viewButton.dataset.view || viewButton.dataset.go);
    const actionButton = event.target.closest('[data-action]');
    if (actionButton && !actionButton.disabled) {
      const action = actionButton.dataset.action;
      if (action !== 'disarm' || window.confirm('失能会解除关节驱动力矩。请托稳或支撑机械臂，确认后继续。')) {
        command(action, actionPayload(action));
      }
    }
    const gripperButton = event.target.closest('[data-gripper]');
    if (gripperButton && !gripperButton.disabled) command('gripper', { value: Number(gripperButton.dataset.gripper) });
    const review = event.target.closest('[data-review]');
    if (review && !review.disabled) {
      reviewId = review.dataset.review;
      const episode = episodes.find(ep => ep.id === reviewId);
      const interruptNote = episode?.status === 'interrupted' && episode?.interruption_reason ? `\n中断原因：${episode.interruption_reason}` : '';
      $('review-description').textContent = `${episode?.simulation ? '模拟数据' : '实机数据'} · ${frameCount(episode || {})} 帧\n${episode?.task || '演示'} / ${reviewId}${interruptNote}`;
      $('review-result').value = episode && isReviewed(episode) ? String(isSuccessful(episode)) : 'true';
      $('review-note').value = episode?.review?.note || episode?.review_note || episode?.note || '';
      $('review-feedback').textContent = '';
      $('review-dialog').showModal();
      loadReviewPreview(episode);
    }
    const replay = event.target.closest('[data-replay]');
    if (replay && !replay.disabled) command('replay', { id: replay.dataset.replay });
  });
  $('notice-close').addEventListener('click', () => { $('notice').hidden = true; });
  $('task-input').addEventListener('input', () => { if (status) renderStatus(status); });
  $('gripper-value').addEventListener('input', event => { $('gripper-output').textContent = fixed(event.target.value); });
  $('gripper-value').addEventListener('change', event => command('gripper', { value: Number(event.target.value) }));
  async function applyGripperConfig() {
    const close_limit = Number($('gripper-close-limit').value);
    const open_limit = Number($('gripper-open-limit').value);
    const torque = Number($('gripper-torque').value);
    if (![close_limit, open_limit, torque].every(Number.isFinite)) { notify('夹爪参数必须是有效数字。'); return; }
    if (!(close_limit >= 0 && close_limit < open_limit && open_limit <= 1)) { notify('失能位置需满足 0 ≤ 闭合位 < 张开位 ≤ 1。'); return; }
    if (!(torque >= 0 && torque <= 2)) { notify('夹爪持续力矩需在 0 到 2.0 N·m 之间。'); return; }
    const result = await command('gripper_config', { config: { close_limit, open_limit, torque } });
    if (result) {
      if (document.activeElement && $('view-workspace').contains(document.activeElement)) document.activeElement.blur();
      notify('夹爪参数已更新。', true);
    }
  }
  $('gripper-config-apply').addEventListener('click', applyGripperConfig);
  $('vla-target-preset').addEventListener('change', event => {
    const val = event.target.value;
    if (val !== 'custom') $('vla-task').value = `Pick up the white block and place it on ${val}.`;
  });
  $('vla-probe-button').addEventListener('click', async () => {
    const res = await command('vla_probe', { server_url: $('vla-server-url').value.trim() });
    if (res) notify('推理服务连接正常。', true);
  });
  $('vla-save-button').addEventListener('click', async () => {
    const res = await command('vla_configure', { config: collectVlaConfig() });
    if (res) notify('VLA 策略参数已保存。', true);
  });
  $('vla-start-button').addEventListener('click', () => command('vla_start', { config: collectVlaConfig() }));
  $('vla-stop-button').addEventListener('click', () => command('vla_stop'));
  for (const id of ['gripper-close-limit', 'gripper-open-limit', 'gripper-torque']) {
    $(id).addEventListener('keydown', event => { if (event.key === 'Enter') { event.preventDefault(); applyGripperConfig(); } });
  }
  $('refresh-episodes').addEventListener('click', refreshEpisodes);
  $('refresh-devices').addEventListener('click', refreshDevices);
  for (const role of ['front', 'wrist']) $(`${role}-index`).addEventListener('change', () => {
    cameraDraft = { front: $('front-index').value, wrist: $('wrist-index').value };
  });
  $('dataset-list').addEventListener('change', event => { const id = event.target.dataset.episode; if (id) { if (event.target.checked) selected.add(id); else selected.delete(id); rendered.set('dataset-list-signature', datasetSignature()); renderExportControls(); } });
  $('select-reviewed').addEventListener('click', () => { selected = new Set(episodes.filter(ep => isReviewed(ep) && isSuccessful(ep)).map(ep => ep.id)); renderEpisodes(); });
  $('export-button').addEventListener('click', () => command('export', { ids: [...selected], split: $('split-select').value }));
  $('configure-button').addEventListener('click', async () => {
    const front = $('front-index').value, wrist = $('wrist-index').value;
    if ([front, wrist].some(value => value && !cameraDevices.some(camera => camera.id === value))) { notify('所选相机未连接，请刷新设备。'); return; }
    if (front && front === wrist) { notify('前视和腕部请选择不同的相机。'); return; }
    if (!$('settings-task').value.trim()) { notify('请填写默认任务描述，再保存采集配置。'); return; }
    const cameras = Object.fromEntries(Object.entries({ front, wrist }).filter(([, value]) => value));
    const config = { task: $('settings-task').value.trim(), cameras };
    if (await command('configure', { config })) { cameraDraft = null; renderCameraChoices(); }
  });
  $('close-review').addEventListener('click', () => $('review-dialog').close());
  $('review-dialog').addEventListener('close', () => { pausePreview(); preview.generation++; });
  $('preview-frame').addEventListener('input', event => { pausePreview(); showPreviewFrame(event.target.value); });
  $('preview-play').addEventListener('click', () => {
    if (preview.timer !== null) { pausePreview(); return; }
    if (preview.total < 2 || !preview.cameras.length || !$('review-dialog').open) return;
    if (preview.frame >= preview.total - 1) showPreviewFrame(0);
    $('preview-play').textContent = 'Ⅱ 暂停画面';
    $('preview-play').setAttribute('aria-pressed', 'true');
    preview.timer = setInterval(() => {
      if (!$('review-dialog').open || document.hidden) { pausePreview(); return; }
      showPreviewFrame(Math.min(preview.total - 1, preview.frame + Math.max(1, Math.round(preview.fps / 5))));
      if (preview.frame >= preview.total - 1) pausePreview();
    }, 200);
  });
  document.addEventListener('visibilitychange', () => { if (document.hidden) pausePreview(); });
  $('review-form').addEventListener('submit', async event => {
    event.preventDefault(); pausePreview(); $('review-submit').disabled = true;
    const result = await command('review', { id: reviewId, success: $('review-result').value === 'true', note: $('review-note').value.trim() });
    $('review-submit').disabled = false;
    if (result) { $('review-dialog').close(); notify('审查已保存。', true); }
    else $('review-feedback').textContent = '保存失败，请查看错误提示。';
  });
  document.addEventListener('keydown', event => {
    if (event.ctrlKey || event.altKey || event.metaKey || $('review-dialog').open) return;
    const editing = event.target.closest('input, textarea, select, [contenteditable="true"]');
    // 空格手动标记关键帧已注释停用，改为输入夹爪闭合/张开时自动标记关键帧。
    // if (event.code === 'Space' && !editing && !event.isComposing && currentView === 'workspace' && status?.recording) {
    //   event.preventDefault();
    //   if (!event.repeat) command('mark_keyframe', { episode_id: status.recording.id });
    //   return;
    // }
    if (event.repeat) return;
    if (event.key === 'Escape' && !$('stop-button').disabled) { event.preventDefault(); command('hold'); return; }
    if (editing) return;
    const shortcuts = { [status?.recording ? 'q' : 'r']: 'record-button', j: 'gripper-open', k: 'gripper-close' }, button = $(shortcuts[event.key.toLowerCase()] || '');
    if (button && !button.disabled) { event.preventDefault(); button.click(); }
  });
  $('joints').innerHTML = Array.from({ length: 7 }, (_, index) => `<div class="joint"><div class="joint-label"><span>${index === 6 ? '夹爪' : `J${index + 1}`}</span></div><strong class="joint-value" id="joint-value-${index}">—</strong><div class="joint-track"><div class="joint-fill" id="joint-fill-${index}" style="width:0"></div></div></div>`).join('');
  const latestReview = document.createElement('div'); latestReview.id = 'review-latest'; latestReview.className = 'review-latest'; latestReview.hidden = true; $('record-button').closest('.record-panel').append(latestReview);
  document.querySelectorAll('[data-action], [data-gripper], #export-button, #configure-button, #gripper-value, #vla-probe-button, #vla-save-button, #vla-start-button, #vla-stop-button').forEach(el => { el.disabled = true; el.title = '等待本地服务状态'; });
  renderEpisodes();
  showView(location.hash.slice(1) || 'workspace');
  pollStatus(); refreshEpisodes(); refreshDevices();
  async function updateStatusLoop() {
    await pollStatus();
    setTimeout(updateStatusLoop, status?.joint_preview?.active && currentView === 'workspace' && !document.hidden ? 250 : 750);
  }
  setTimeout(updateStatusLoop, 750);
  setInterval(heartbeat, 1000);
  setInterval(refreshCameras, 300);
  setInterval(() => { if (currentView === 'episodes' || currentView === 'dataset') refreshEpisodes(); }, 4000);
  setInterval(() => { if (currentView === 'settings') refreshDevices(); }, 5000);
})();
