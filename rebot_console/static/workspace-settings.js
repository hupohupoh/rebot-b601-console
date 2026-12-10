(() => {
  'use strict';

  const tabs = { service: '推理服务', policy: '执行参数', devices: '相机与机械臂', shortcuts: '键盘快捷键' };
  const transportPresets = [
    { id: 'b601_jpeg_448', label: 'b601_jpeg + 448×252（推荐 · 低延迟）', protocol: 'b601_jpeg', width: 448, height: 252 },
    { id: 'b601_jpeg_720', label: 'b601_jpeg + 1280×720（二进制原画）', protocol: 'b601_jpeg', width: 1280, height: 720 },
    { id: 'json_b64_720', label: 'json_b64 + 1280×720（JSON 原画）', protocol: 'json_b64', width: 1280, height: 720 },
  ];
  const schemas = {
    service: [
      ['服务连接', [
        ['server_url', '服务地址', 'url', 500],
        ['model_name', '模型标识', 'text', 120],
        ['protocol', '请求协议', [['b601_npz', 'NPZ'], ['json_b64', 'JSON · Base64'], ['b601_jpeg', '二进制 JPEG · 极速']]],
        ['seed', '随机种子', 0, 2147483647, 1],
      ]],
      ['图像输入', [
        ['front_camera_key', '前视图像字段', [['external', 'external'], ['front', 'front']]],
        ['image_resize_mode', '图像缩放', [['letterbox', '等比缩放并补边'], ['stretch', '拉伸至目标尺寸']]],
        ['image_width', '输入宽度', 64, 1920, 1, 'px'],
        ['image_height', '输入高度', 64, 1080, 1, 'px'],
      ]],
    ],
    policy: [
      ['执行节奏', [
        ['control_hz', '控制频率', 1, 50, 'any', 'Hz'],
        ['max_steps', '单次步数上限', 1, 10000, 1, '步'],
        ['replan_interval', '重规划间隔', 1, 50, 1, '步'],
        ['prefetch_lead', '提前请求', 0, 49, 1, '步'],
        ['sync_wait_mode', '同步等待模式', [['false', '关闭 · 异步流畅预取（默认）'], ['true', '开启 · 走完重规划步数后原地等新块']]],
      ]],
      ['关节控制', [
        ['policy_kp_scale', 'KP 倍率', 0.5, 20, 'any', '×'],
        ['policy_kd_scale', 'KD 倍率', 0.5, 2, 'any', '×'],
        ['policy_velocity_enabled', '目标速度', [['true', '开启 · 低通滤波'], ['false', '关闭']]],
        ['policy_torque_cap_nm', '六轴策略力矩上限', 1, 20, 'any', 'N·m'],
        ['policy_speed_limit_rad_s', '六轴策略角速度上限', 0.1, 1.5, 'any', 'rad/s'],
      ]],
      ['动作约束', [
        ['max_current_offset_deg', '推理相对当前角度限幅（0 为不限）', 0, 30, 'any', '°'],
        ['max_step_delta', '关节单步限幅', 0.002, 0.25, 'any', 'rad'],
        ['max_initial_jump', '首帧最大跳变', 0.02, 1.5, 'any', 'rad'],
        ['limit_violation_abort_rad', '关节越界中止阈值', 0.01, 1, 'any', 'rad'],
      ]],
      ['超时与容错', [
        ['request_timeout_s', '推理请求超时', 0.1, 15, 'any', 's'],
        ['stale_timeout_s', '动作更新超时', 0.2, 15, 'any', 's'],
        ['camera_stale_grace_s', '可用画面最大帧龄', 0.1, 5, 'any', 's'],
        ['camera_lost_hold_s', '连续丢帧保持阈值', 0.5, 15, 'any', 's'],
        ['max_consecutive_failures', '连续请求失败上限', 1, 10, 1, '次'],
      ]],
    ],
    gripper: [
      ['夹爪参数', [
        ['close_limit', '闭合停止开度', 0, 1, 'any'],
        ['open_limit', '张开停止开度', 0, 1, 'any'],
        ['torque', '夹持力矩', 0, 2, 'any', 'N·m'],
      ]],
    ],
  };

  let root = null;
  let status = null;
  let active = 'service';
  let pending = false;
  let devices = null;
  let scanError = '';
  let scanRequest = null;
  let capturingShortcut = null;
  const drafts = new Map();
  const shortcutDrafts = new Map();
  const notices = new Map();
  const field = key => root?.querySelector(`[name="${key}"]`);
  const area = key => root?.querySelector(`[data-area="${key}"]`);
  const form = name => root?.querySelector(`form[data-group="${name}"]`);
  const online = () => Boolean(window.WB.online && status);
  const el = (tag, name) => Object.assign(document.createElement(tag), {textContent: name});

  function fieldMarkup([key, label, type, max, step, unit]) {
    let control;
    if (Array.isArray(type)) {
      control = `<select name="${key}" id="ws-${key}">${type.map(([v, t]) => `<option value="${v}">${t}</option>`).join('')}</select>`;
    } else if (typeof type === 'number') {
      control = `<input name="${key}" id="ws-${key}" type="number" min="${type}" max="${max}" step="${step}" required>`;
    } else {
      control = `<input name="${key}" id="ws-${key}" type="${type}" maxlength="${max}" spellcheck="false" autocomplete="off" required>`;
    }
    return `<div class="settings-field"><label for="ws-${key}">${label}</label><div class="settings-control">${control}${unit ? `<span class="settings-unit">${unit}</span>` : ''}</div></div>`;
  }

  function footer(group, title, probe = false) {
    return `<div class="settings-footer"><span class="settings-note" data-note="${group}" role="status"></span><div class="settings-actions">
      ${probe ? '<button class="btn" type="button" data-do="connectServer">连接服务器</button><button class="btn" type="button" data-do="probe">检测模型</button>' : ''}
      <button class="btn" type="button" data-do="reset" hidden>撤销修改</button>
      <button class="btn primary" type="submit">${title}</button></div></div>`;
  }

  function transportPresetMarkup() {
    const opts = [
      ...transportPresets.map(p => `<option value="${p.id}">${p.label}</option>`),
      '<option value="custom">自定义（使用下方参数）</option>',
    ].join('');
    return `<div class="settings-field"><label for="ws-transport-preset">协议与分辨率快捷方案</label><div class="settings-control"><select id="ws-transport-preset" data-preset="transport">${opts}</select></div></div>`;
  }

  function schemaForm(group, saveLabel) {
    const blocks = schemas[group].map(([title, fields]) => `<section class="settings-block"><h2>${title}</h2>
      ${group === 'gripper' ? '<p class="settings-hint">开度 0 为全闭（0°），1 为全开（−325°）。夹持力矩上限为 2 N·m。</p>' : ''}
      ${title === '关节控制' ? '<p class="settings-hint">下次运行生效。各轴取设置值和该轴原有上限中的较小值。</p>' : ''}
      <div class="settings-grid">${title === '图像输入' ? transportPresetMarkup() : ''}${fields.map(fieldMarkup).join('')}</div></section>`).join('');
    return `<form class="panel settings-card" data-group="${group}">${blocks}${footer(group, saveLabel, group === 'service')}</form>`;
  }

  function shortcutsPane() {
    const sc = window.WB.shortcuts;
    const blocks = sc.groups.map(([title, items], idx) => `<section class="settings-block"><h2>${title}</h2>
      ${idx === 0 ? '<p class="settings-hint">点击任意按键按钮后按下新键即可修改（按 Esc 取消；焦点在输入框时不触发）。手动接管快捷键在模型推理运行中随时可用。</p>' : ''}
      <div class="settings-grid">${items.map(([id, label]) => `
        <div class="settings-field shortcut-field">
          <label for="ws-sc-${id}">${label}</label>
          <button type="button" class="btn shortcut-key-btn" id="ws-sc-${id}" data-shortcut-id="${id}"></button>
        </div>`).join('')}</div></section>`).join('');
    return `<form class="panel settings-card" data-group="shortcuts">${blocks}
      <div class="settings-footer"><span class="settings-note" data-note="shortcuts" role="status"></span>
        <div class="settings-actions">
          <button class="btn" type="button" data-do="resetShortcutsDefault">恢复默认</button>
          <button class="btn" type="button" data-do="resetShortcuts" hidden>撤销修改</button>
          <button class="btn primary" type="submit">保存快捷键</button>
        </div>
      </div></form>`;
  }

  function updateShortcutsForm() {
    const target = form('shortcuts');
    if (!target) return;
    const sc = window.WB.shortcuts;
    const saved = sc.get();
    const dirty = shortcutDrafts.size > 0;
    for (const btn of target.querySelectorAll('[data-shortcut-id]')) {
      const id = btn.dataset.shortcutId;
      const isCapturing = capturingShortcut === id;
      const key = shortcutDrafts.has(id) ? shortcutDrafts.get(id) : saved[id];
      btn.classList.toggle('is-capturing', isCapturing);
      btn.classList.toggle('is-modified', shortcutDrafts.has(id));
      btn.textContent = isCapturing ? '请按下新按键… (Esc 取消)' : sc.format(key);
    }
    const resetBtn = target.querySelector('[data-do="resetShortcuts"]');
    resetBtn.hidden = !dirty;
    target.querySelector('[type="submit"]').disabled = !dirty;
    const note = target.querySelector('[data-note="shortcuts"]');
    const result = notices.get('shortcuts');
    note.textContent = capturingShortcut
      ? '正在录制按键：直接按下想要绑定的键盘按键，或按 Esc 取消。'
      : (result?.text || (dirty ? '有未保存的快捷键修改' : '修改保存在当前浏览器，立即生效。'));
    note.classList.toggle('settings-error', !capturingShortcut && Boolean(result?.error));
  }

  function devicePane() {
    return `<form class="panel settings-card" data-group="cameras">
        <section class="settings-block"><div class="settings-split"><h2>相机分配</h2><button class="btn" type="button" data-do="scan">重新扫描</button></div>
          <p class="settings-hint" data-area="scan" role="status"></p>
          <div class="settings-grid">${[['front', '前视相机'], ['wrist', '腕部相机']].map(([role, title]) => `<div class="settings-field"><label for="ws-${role}">${title}</label><select name="${role}" id="ws-${role}"></select></div>`).join('')}</div>
        </section>${footer('cameras', '保存相机分配')}</form>
      <div class="panel settings-card"><section class="settings-block"><h2>设备检查</h2>
        <dl class="settings-readings"><div><dt>实机配置检查</dt><dd data-area="preflight">—</dd></div><div><dt>USB 串口</dt><dd data-area="serial">—</dd></div></dl>
        <div class="settings-actions"><button class="btn" type="button" data-do="cameraPreview"></button><button class="btn" type="button" data-do="jointPreview"></button></div>
        <p class="settings-hint" data-area="diagNote" role="status"></p>
        <div class="settings-images" data-area="images" hidden></div><div class="settings-joints" data-area="joints" hidden></div>
      </section>
      <form data-group="exposure"><section class="settings-block"><h2>本次前视曝光</h2>
        <div class="settings-grid">${fieldMarkup(['exposure', '曝光时间', 0.3, 33, 0.1, 'ms'])}</div></section>${footer('exposure', '应用曝光')}</form></div>
      ${schemaForm('gripper', '保存夹爪参数')}
      <details class="panel settings-card settings-reference"><summary>本机型号与标定</summary><dl class="settings-readings">
        <div><dt>电机电压</dt><dd>48 V</dd></div><div><dt>J1</dt><dd>达妙 DM4340</dd></div>
        <div><dt>J3</dt><dd>DM-J4340P-2EC V1.1</dd></div><div><dt>J2、J4–J7 型号</dt><dd>待逐轴核实</dd></div>
        <div><dt>夹爪全闭 / 全开</dt><dd>0° / −325°</dd></div><div><dt>夹爪力矩上限</dt><dd>2 N·m</dd></div>
      </dl></details>`;
  }

  function groupFields(group) {
    return Array.from(form(group).querySelectorAll('[name]'));
  }

  function rawValue(group, key) {
    if (group === 'cameras') {
      const value = status?.camera_config?.[key];
      if (typeof value === 'number') return devices?.camera_devices?.find(c => c.index === value)?.id ?? `legacy:${value}`;
      return value ?? '';
    }
    if (group === 'gripper') return status?.gripper_config?.[key] ?? '';
    if (group === 'exposure') return status?.front_exposure == null ? '' : status.front_exposure / 10;
    return status?.vla_config?.[key] ?? '';
  }

  function isDirty(group) {
    return groupFields(group).some(input => drafts.has(input.name));
  }

  function message(group, text, error = false) {
    notices.set(group, {text, error});
  }

  function serviceAddress() {
    return field('server_url').value.trim().replace(/\/+$/, '');
  }

  function hasServerConnection() {
    const link = status?.vla_connection;
    return link?.connected === true && link.url === serviceAddress();
  }

  function modelStatus() {
    if (!hasServerConnection()) return '服务器未连接';
    const probe = status?.vla_probe;
    if (!probe || probe.url !== serviceAddress()) return '服务器已连接';
    if (probe.fresh === false) return '服务器已连接，需重新检测模型。';
    if (!probe.ok) return '服务器已连接，模型检测失败。';
    const info = probe.info;
    if (!info?.model) return '服务已响应，未返回模型标识。';
    if (info.model !== field('model_name').value.trim()) return `模型不匹配，服务端加载的是 ${info.model}。`;
    if (info.ok === false || info.ready === false || info.error || !['ready', 'ok', 'healthy', 'online', 'running'].includes(String(info.status || 'ready').toLowerCase())) return '服务已响应，模型尚未就绪。';
    return `检测通过 · ${info.model}`;
  }

  function lockReason(group) {
    if (!online()) return '等待本地工作台连接。';
    if (status.vla?.running || status.state === 'policy') return '停止推理后可调整参数。';
    if (status.gravity_pulse?.running || status.capture_test?.state === 'running' || status.recording || status.state === 'replaying') return '请先结束当前测试或录制。';
    if (group === 'cameras') {
      if (status.connected) return '断开机械臂后可重新分配相机。';
      if (!devices) return '请先完成设备扫描。';
    }
    if (group === 'gripper' && status.connected && status.mode === 'hardware' && !(status.native || status.hardware?.backend === 'dmcan')) return '当前驱动仅支持断开机械臂后保存。';
    if (group === 'exposure' && (!status.cameras?.front?.connected || status.cameras.front.simulated)) return '连接实机前视相机后可调整曝光。';
    return '';
  }

  function updateForm(group) {
    const target = form(group);
    const reason = lockReason(group);
    const dirty = isDirty(group);
    for (const input of groupFields(group)) {
      input.disabled = Boolean(reason || pending);
      const value = String(drafts.has(input.name) ? drafts.get(input.name) : rawValue(group, input.name));
      if (input.value !== value && (document.activeElement !== input || !drafts.has(input.name))) input.value = value;
    }
    const reset = target.querySelector('[data-do="reset"]');
    reset.hidden = !dirty;
    reset.disabled = pending;
    target.querySelector('[type="submit"]').disabled = !dirty || Boolean(reason || pending);
    const note = target.querySelector('[data-note]');
    const result = notices.get(group);
    note.textContent = reason || result?.text || (dirty ? '有未保存的修改' : '');
    note.classList.toggle('settings-error', !reason && Boolean(result?.error));
    if (group === 'service') {
      const presetEl = target.querySelector('[data-preset="transport"]');
      if (presetEl) {
        presetEl.disabled = Boolean(reason || pending);
        const curProto = drafts.has('protocol') ? drafts.get('protocol') : String(rawValue('service', 'protocol'));
        const curW = Number(drafts.has('image_width') ? drafts.get('image_width') : rawValue('service', 'image_width'));
        const curH = Number(drafts.has('image_height') ? drafts.get('image_height') : rawValue('service', 'image_height'));
        const matched = transportPresets.find(p => p.protocol === curProto && p.width === curW && p.height === curH);
        presetEl.value = matched ? matched.id : 'custom';
      }
      const connected = hasServerConnection();
      const connect = target.querySelector('[data-do="connectServer"]');
      const probe = target.querySelector('[data-do="probe"]');
      connect.disabled = Boolean(reason || pending || !serviceAddress());
      connect.textContent = pending === 'vla_connect' ? '连接中…' : connected ? '重新连接' : '连接服务器';
      probe.disabled = Boolean(reason || pending || !connected);
      probe.textContent = pending === 'vla_probe' ? '检测中…' : '检测模型';
      if (!reason && !result?.text) note.textContent = [modelStatus(), dirty && '有未保存的修改'].filter(Boolean).join(' · ');
    }
  }

  function updateCameraChoices() {
    for (const role of ['front', 'wrist']) {
      const select = field(role);
      const saved = String(rawValue('cameras', role));
      const chosen = drafts.get(role) ?? saved;
      const choices = devices?.camera_devices || [];
      const options = [new Option('未分配', ''), ...choices.map(c => new Option(`${c.name} · ${c.path}`, c.id))];
      for (const id of new Set([saved, chosen])) {
        if (id && !choices.some(c => c.id === id)) {
          const display = id.startsWith('legacy:') ? '/dev/video' + id.slice(7) : id;
          const option = new Option(`${display} · ${devices ? '未发现' : '已配置'}`, id);
          option.disabled = true;
          options.push(option);
        }
      }
      // Replacing options while the native dropdown is open interrupts keyboard selection.
      const signature = JSON.stringify(options.map(option => [option.value, option.text]));
      if (select.dataset.options !== signature) {
        select.replaceChildren(...options);
        select.dataset.options = signature;
      }
      select.value = chosen;
    }
  }

  function diagnosticReason() {
    if (!online()) return '等待本地工作台连接。';
    if (status.connected) return '独立预览和只读关节检查需要先断开机械臂。';
    if (status.gravity_pulse?.running || status.capture_test?.state === 'running' || status.recording) return '当前正在测试或录制。';
    return '';
  }

  let lastCameraRefresh = 0;
  function renderDiagnostics() {
    const live = online();
    const validPreview = live && status.camera_preview;
    const cameras = live ? status.cameras || {} : {};
    const readOnly = live ? status.joint_preview || {} : {};
    const scan = root.querySelector('[data-do="scan"]');
    scan.disabled = !live || Boolean(scanRequest);
    area('scan').textContent = scanRequest ? '正在扫描 USB 设备…' : scanError || (devices ? `检测到 ${devices.camera_devices.length} 路相机` : '等待设备扫描');
    area('serial').textContent = devices && live ? devices.serial?.join('、') || '未发现' : '—';
    const hardware = live ? status.hardware : null;
    area('preflight').textContent = hardware ? hardware.ready ? '已通过' : hardware.missing?.join('；') || '未就绪' : '—';
    const reason = diagnosticReason();
    const assigned = Object.keys(status?.camera_config || {}).length > 0;
    const camButton = root.querySelector('[data-do="cameraPreview"]');
    camButton.textContent = validPreview ? '关闭独立预览' : '独立预览相机';
    camButton.disabled = Boolean(reason || pending || (!validPreview && !assigned));
    const jointsButton = root.querySelector('[data-do="jointPreview"]');
    jointsButton.textContent = readOnly.active ? '关闭只读反馈' : '读取关节反馈';
    jointsButton.disabled = Boolean(reason || pending);
    const diagNotice = notices.get('diagnostics');
    area('diagNote').textContent = reason || diagNotice?.text || readOnly.error || (!assigned ? '分配并保存相机后可独立预览。' : (validPreview || readOnly.active) ? '连接机械臂前，请关闭独立检查。' : '');
    area('diagNote').classList.toggle('settings-error', !reason && Boolean(diagNotice?.error || readOnly.error));
    const jointArea = area('joints');
    jointArea.hidden = !readOnly.active;
    if (readOnly.active) {
      jointArea.replaceChildren(...Array.from({length: 7}, (_, i) => {
        const item = document.createElement('div');
        const angle = readOnly.angles?.[i];
        item.append(el('span', 'J' + (i + 1)), el('strong', Number.isFinite(angle) ? (angle * 180 / Math.PI).toFixed(1) + '°' : '—'));
        return item;
      }));
    }
    const imgs = area('images');
    imgs.hidden = !validPreview;
    if (!validPreview) {
      imgs.replaceChildren();
      lastCameraRefresh = 0;
      return;
    }
    const now = Date.now();
    if (now - lastCameraRefresh < 700) return;
    lastCameraRefresh = now;
    for (const [role, title] of [['front', '前视'], ['wrist', '腕部']]) {
      let item = imgs.querySelector(`[data-role="${role}"]`);
      if (!item) {
        item = document.createElement('figure');
        item.dataset.role = role;
        const img = document.createElement('img');
        img.alt = title + '相机预览';
        img.addEventListener('error', () => {img.hidden = true;});
        img.addEventListener('load', () => {img.hidden = false;});
        item.append(el('figcaption', title), img);
        imgs.append(item);
      }
      const img = item.querySelector('img');
      if (cameras[role]?.connected && (img.complete || !img.hasAttribute('src'))) img.src = `/api/camera/${role}?t=${now}`;
      if (!cameras[role]?.connected) { img.removeAttribute('src'); img.hidden = true; }
      item.querySelector('figcaption').textContent = cameras[role]?.connected ? title : title + ' · 等待画面';
    }
  }

  function redraw() {
    if (!root) return;
    for (const [id] of Object.entries(tabs)) {
      const selected = active === id;
      const button = root.querySelector(`[data-tab="${id}"]`);
      button.setAttribute('aria-pressed', String(selected));
      button.classList.toggle('selected', selected);
      button.classList.toggle('unsaved', id === 'shortcuts'
        ? shortcutDrafts.size > 0
        : (id === 'devices' ? ['cameras','gripper','exposure'] : [id]).some(isDirty));
      root.querySelector(`[data-pane="${id}"]`).hidden = !selected;
    }
    if (active === 'devices') {
      updateCameraChoices();
      renderDiagnostics();
      ['cameras', 'exposure', 'gripper'].forEach(updateForm);
    } else if (active === 'shortcuts') {
      updateShortcutsForm();
    } else {
      updateForm(active);
    }
  }

  async function scanDevices() {
    if (!root || !online() || scanRequest) return;
    const controller = new AbortController();
    scanRequest = controller;
    redraw();
    try {
      const response = await fetch('/api/devices', {cache:'no-store', signal:controller.signal});
      const body = await response.json();
      if (!response.ok || !Array.isArray(body.camera_devices)) throw new Error(body.error || '设备扫描失败');
      devices = body;
      scanError = '';
    } catch (error) {
      if (!controller.signal.aborted) { devices = null; scanError = '扫描失败 · ' + error.message; }
    } finally {
      if (scanRequest === controller) scanRequest = null;
      redraw();
    }
  }

  function validate(group) {
    const target = form(group);
    const inputs = groupFields(group);
    for (const input of inputs) {
      input.setCustomValidity('');
      if (input.required && !input.value.trim()) input.setCustomValidity('请填写此项。');
    }
    if (group === 'service') {
      const address = field('server_url');
      try {
        const url = new URL(address.value.trim());
        if (!['http:', 'https:'].includes(url.protocol) || /\s/.test(address.value.trim())) throw new Error();
      } catch { address.setCustomValidity('请输入完整的 HTTP 或 HTTPS 服务地址。'); }
    }
    if (group === 'policy') {
      if (Number(field('prefetch_lead').value) >= Number(field('replan_interval').value)) field('prefetch_lead').setCustomValidity('提前请求步数须小于重规划间隔。');
      if (Number(field('camera_lost_hold_s').value) < Number(field('camera_stale_grace_s').value)) field('camera_lost_hold_s').setCustomValidity('连续丢帧保持阈值须大于或等于最大帧龄。');
    }
    if (group === 'gripper' && Number(field('close_limit').value) >= Number(field('open_limit').value)) field('open_limit').setCustomValidity('张开停止开度须大于闭合停止开度。');
    if (group === 'cameras') {
      for (const input of inputs) {
        if (input.value && !devices?.camera_devices.some(c => c.id === input.value)) input.setCustomValidity('所选设备未连接，请重新分配或清空此项。');
      }
      if (field('front').value && field('front').value === field('wrist').value) field('wrist').setCustomValidity('前视和腕部需要选择不同的设备。');
    }
    if (target.reportValidity()) return true;
    const invalid = inputs.find(input => !input.checkValidity());
    message(group, invalid.validationMessage, true);
    redraw();
    return false;
  }

  async function send(group, action, args, success, clear = false) {
    if (pending || !online()) return;
    pending = action;
    notices.delete(group);
    redraw();
    try {
      const response = await window.WB.command(action, args);
      if (response?.status) status = response.status;
      if (clear) for (const input of groupFields(group)) drafts.delete(input.name);
      message(group, typeof success === 'function' ? success(response?.status ?? status) : success);
    } catch (error) {
      message(group, error.message || '操作未完成，请重试。', true);
    } finally {
      pending = false;
      redraw();
    }
  }

  function save(group) {
    if (group === 'shortcuts') {
      if (!shortcutDrafts.size) return;
      capturingShortcut = null;
      const nextMap = {...window.WB.shortcuts.get(), ...Object.fromEntries(shortcutDrafts)};
      window.WB.shortcuts.save(nextMap);
      shortcutDrafts.clear();
      message('shortcuts', '快捷键已保存并立即生效');
      redraw();
      return;
    }
    if (lockReason(group) || pending || !isDirty(group) || !validate(group)) return;
    if (group === 'cameras') {
      const cameras = Object.fromEntries(groupFields(group).filter(i => i.value).map(i => [i.name, i.value]));
      return send(group, 'configure', {config:{cameras}}, '相机分配已保存', true);
    }
    if (group === 'exposure') return send(group, 'front_exposure', {value:Math.round(Number(field('exposure').value) * 10)}, '已应用至当前相机', true);
    const config = {};
    for (const input of groupFields(group)) {
      if (group !== 'gripper' && !drafts.has(input.name)) continue;
      config[input.name] = (input.name === 'policy_velocity_enabled' || input.name === 'sync_wait_mode') ? input.value === 'true'
        : input.type === 'number' ? Number(input.value) : input.value.trim();
    }
    return send(group, group === 'gripper' ? 'gripper_config' : 'vla_configure', {config}, '已保存', true);
  }

  function recordEdit(input) {
    if (input?.dataset?.preset === 'transport') {
      const chosen = transportPresets.find(p => p.id === input.value);
      if (!chosen) return;
      const updates = {
        protocol: chosen.protocol,
        image_width: String(chosen.width),
        image_height: String(chosen.height),
      };
      for (const [key, val] of Object.entries(updates)) {
        const ctrl = field(key);
        if (ctrl) ctrl.setCustomValidity('');
        if (val === String(rawValue('service', key))) drafts.delete(key);
        else drafts.set(key, val);
      }
      notices.delete('service');
      redraw();
      return;
    }
    const group = input.closest('form')?.dataset.group;
    if (!group || !input.name) return;
    groupFields(group).forEach(i => i.setCustomValidity(''));
    if (input.value === String(rawValue(group, input.name))) drafts.delete(input.name);
    else drafts.set(input.name, input.value);
    notices.delete(group);
    redraw();
  }

  function handleShortcutKeyDown(event) {
    if (!capturingShortcut || active !== 'shortcuts') return;
    event.preventDefault();
    event.stopPropagation();
    if (event.key === 'Escape') {
      capturingShortcut = null;
      redraw();
      return;
    }
    const sc = window.WB.shortcuts;
    const key = sc.normalizeEvent(event);
    if (!key) {
      message('shortcuts', '不支持绑定修饰键（Ctrl/Alt/Shift/Meta）或保留键，请按其他按键。', true);
      redraw();
      return;
    }
    const saved = sc.get();
    const effective = {...saved, ...Object.fromEntries(shortcutDrafts)};
    const conflictId = Object.keys(effective).find(id => id !== capturingShortcut && effective[id] === key);
    if (conflictId) {
      const conflictLabel = sc.groups.flatMap(([, items]) => items).find(([id]) => id === conflictId)?.[1] || conflictId;
      message('shortcuts', `按键 ${sc.format(key)} 已被「${conflictLabel}」占用，请换一个按键。`, true);
      capturingShortcut = null;
      redraw();
      return;
    }
    if (key === saved[capturingShortcut]) shortcutDrafts.delete(capturingShortcut);
    else shortcutDrafts.set(capturingShortcut, key);
    notices.delete('shortcuts');
    capturingShortcut = null;
    redraw();
  }

  function handleClick(event) {
    const button = event.target.closest('button');
    if (!button || button.disabled) return;
    if (button.dataset.shortcutId) {
      capturingShortcut = capturingShortcut === button.dataset.shortcutId ? null : button.dataset.shortcutId;
      notices.delete('shortcuts');
      redraw();
      return;
    }
    if (button.dataset.tab) {
      capturingShortcut = null;
      if (active === 'devices' && button.dataset.tab !== 'devices') area('images').replaceChildren();
      active = button.dataset.tab;
      redraw();
      if (active === 'devices' && !devices) void scanDevices();
      return;
    }
    const group = button.closest('form')?.dataset.group;
    switch (button.dataset.do) {
      case 'resetShortcuts':
        capturingShortcut = null;
        shortcutDrafts.clear();
        notices.delete('shortcuts');
        redraw();
        break;
      case 'resetShortcutsDefault':
        capturingShortcut = null;
        shortcutDrafts.clear();
        window.WB.shortcuts.reset();
        message('shortcuts', '已恢复默认快捷键');
        redraw();
        break;
      case 'reset':
        for (const input of groupFields(group)) { drafts.delete(input.name); input.setCustomValidity(''); }
        notices.delete(group);
        redraw();
        break;
      case 'connectServer': {
        const address = field('server_url');
        if (!address.reportValidity()) break;
        void send('service', 'vla_connect', {server_url: serviceAddress()}, '');
        break;
      }
      case 'probe':
        if (!hasServerConnection()) break;
        if (!validate('service')) break;
        void send('service', 'vla_probe', {server_url: serviceAddress(), require_connection: true}, '');
        break;
      case 'scan':
        void scanDevices();
        break;
      case 'cameraPreview':
        void send('diagnostics', status.camera_preview ? 'camera_stop' : 'camera_preview', {}, '');
        break;
      case 'jointPreview':
        void send('diagnostics', status.joint_preview?.active ? 'joint_stop' : 'joint_preview', {}, '');
        break;
    }
  }

  const handleEdit = e => recordEdit(e.target);
  const handleSubmit = e => {e.preventDefault(); void save(e.target.dataset.group);};

  window.WorkbenchSettings = {
    mount(container) {
      root = container;
      status = window.WB.status;
      root.innerHTML = `<div class="settings-shell"><div class="settings-tabs" role="group" aria-label="设置分组">${Object.entries(tabs).map(([key,title]) => `<button type="button" data-tab="${key}">${title}</button>`).join('')}</div>
        <div class="settings-pane" data-pane="service">${schemaForm('service', '保存服务设置')}</div>
        <div class="settings-pane" data-pane="policy" hidden>${schemaForm('policy', '保存执行参数')}</div>
        <div class="settings-pane" data-pane="devices" hidden>${devicePane()}</div>
        <div class="settings-pane" data-pane="shortcuts" hidden>${shortcutsPane()}</div></div>`;
      // Submit validation includes constraints between related fields.
      root.querySelectorAll('form').forEach(target => {target.noValidate = true;});
      root.addEventListener('input', handleEdit);
      root.addEventListener('change', handleEdit);
      root.addEventListener('submit', handleSubmit);
      root.addEventListener('click', handleClick);
      window.addEventListener('keydown', handleShortcutKeyDown, true);
      redraw();
      if (active === 'devices') void scanDevices();
    },
    update(value) {
      status = value;
      redraw();
      if (root && active === 'devices' && !devices && !scanError && !scanRequest && online()) void scanDevices();
    },
    leave() {
      if (!root) return true;
      if (pending) {window.WB.notify('正在提交设置，请稍候。'); return false;}
      root.removeEventListener('input', handleEdit);
      root.removeEventListener('change', handleEdit);
      root.removeEventListener('submit', handleSubmit);
      root.removeEventListener('click', handleClick);
      window.removeEventListener('keydown', handleShortcutKeyDown, true);
      capturingShortcut = null;
      root = null;
      scanRequest?.abort();
      scanRequest = null;
      devices = null;
      scanError = '';
      return true;
    },
  };
})();
