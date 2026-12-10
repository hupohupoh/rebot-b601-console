'use strict';
(() => {
  const token = document.querySelector('meta[name="rebot-token"]').content;
  const page = document.getElementById('page');
  const title = document.getElementById('page-title');
  const link = document.getElementById('link-state');
  const stop = document.getElementById('global-stop');
  const notice = document.getElementById('notice');
  const pages = {
    workspace: {title: '推理工作台', view: window.WorkbenchHome},
    replay: {title: '推理回放', view: window.WorkbenchReplay},
    settings: {title: '设置', view: window.WorkbenchSettings}
  };
  let current, status = null, online = false, failed = false;
  let revision = 0, polling = null, heartbeating = false, notificationTimer;

  function render() {
    link.dataset.state = online ? 'online' : failed ? 'offline' : 'waiting';
    link.lastElementChild.textContent = online
      ? (status?.hardware?.backend === 'mock' ? '模拟控制台在线' : '控制台在线')
      : failed ? '控制台离线' : '连接控制台中';
    document.getElementById('connection-error').hidden = !failed;
    stop.hidden = !online || !status?.vla?.running || current === 'workspace';
    pages[current]?.view?.update?.(status);
  }

  async function request(url, options = {}) {
    const response = await fetch(url, {cache:'no-store', ...options});
    const result = await response.json();
    if (!response.ok || !result.ok) throw new Error(result.error || '控制台请求失败');
    return result;
  }

  function post(action, payload = {}, signal) {
    return request('/api/command', {method:'POST', signal,
      headers:{'Content-Type':'application/json', 'X-Rebot-Token':token},
      body:JSON.stringify({...payload, action})});
  }

  function refresh() {
    if (polling) return polling;
    const atStart = revision;
    polling = (async () => {
      try {
        const result = await request('/api/status', {signal: AbortSignal.timeout(2500)});
        if (atStart === revision) {
          status = result.status;
          online = true;
          failed = false;
        }
      } catch {
        if (atStart === revision) {status = null; online = false; failed = true;}
      } finally {
        polling = null;
        render();
      }
      return status;
    })();
    return polling;
  }

  async function command(action, payload) {
    // Stop can overtake a pending command. Its older response must not restore stale controls.
    const mine = ++revision;
    try {
      const result = await post(action, payload, AbortSignal.timeout(65000));
      if (mine === revision && result.status) {
        revision++;
        status = result.status;
        online = true;
        failed = false;
        render();
      }
      return result;
    } finally {
      void refresh();
    }
  }

  function notify(message) {
    clearTimeout(notificationTimer);
    notice.textContent = String(message);
    notice.hidden = false;
    notificationTimer = setTimeout(() => { notice.hidden = true; }, 5500);
  }

  function navigate() {
    const name = location.hash.slice(1);
    const next = Object.hasOwn(pages, name) ? name : 'workspace';
    if (current === next) return;
    if (pages[current]?.view?.leave?.() === false) {
      history.replaceState(null, '', '#' + current);
      return;
    }
    current = next;
    title.textContent = pages[next].title;
    document.title = title.textContent + ' · B601-DM';
    for (const anchor of document.querySelectorAll('.wb-nav a')) {
      if (anchor.hash === '#' + next) anchor.setAttribute('aria-current', 'page');
      else anchor.removeAttribute('aria-current');
    }
    page.replaceChildren();
    pages[next].view.mount(page);
    render();
    window.scrollTo(0, 0);
  }

  const SHORTCUT_STORAGE_KEY = 'rebot.workbench.shortcuts.v1';
  const shortcutGroups = [
    ['推理接管与控制', [
      ['takeover_toggle', '手动接管 / 恢复模型推理', 'space'],
      ['hold_here', '原地锁定目标位姿', 'x'],
    ]],
    ['末端平移（XYZ）', [
      ['move_x_pos', '+X 向前', 'w'],
      ['move_x_neg', '-X 向后', 's'],
      ['move_y_pos', '+Y 向左', 'a'],
      ['move_y_neg', '-Y 向右', 'd'],
      ['move_z_pos', '+Z 向上', 'e'],
      ['move_z_neg', '-Z 向下', 'q'],
    ]],
    ['末端姿态（Rx / Ry / Rz）', [
      ['rot_rx_neg', '-Rx 横滚', 'u'],
      ['rot_rx_pos', '+Rx 横滚', 'o'],
      ['rot_ry_pos', '+Ry 俯仰', 'i'],
      ['rot_ry_neg', '-Ry 俯仰', 'k'],
      ['rot_rz_pos', '+Rz 偏航', 'j'],
      ['rot_rz_neg', '-Rz 偏航', 'l'],
    ]],
    ['夹爪与步长档位', [
      ['gripper_open', '张开夹爪', 'z'],
      ['gripper_close', '闭合夹爪', 'c'],
      ['tier_1', '步长档位 1（精细 2mm / 1°）', '1'],
      ['tier_2', '步长档位 2（标准 5mm / 2.5°）', '2'],
      ['tier_3', '步长档位 3（快速 12mm / 5°）', '3'],
    ]],
  ];
  const defaultShortcuts = Object.fromEntries(shortcutGroups.flatMap(([, items]) => items.map(([id, , key]) => [id, key])));
  const keyLabels = {
    space: 'Space', arrowup: '↑', arrowdown: '↓', arrowleft: '←', arrowright: '→',
    backspace: 'Backspace', enter: 'Enter', tab: 'Tab', delete: 'Delete',
  };

  function normalizeShortcutKey(raw) {
    if (typeof raw !== 'string') return '';
    if (raw === ' ') return 'space';
    const lowered = raw.trim().toLowerCase();
    if (!lowered || ['shift', 'control', 'alt', 'meta', 'escape', 'dead', 'unidentified', 'capslock'].includes(lowered)) return '';
    return lowered === 'spacebar' ? 'space' : lowered;
  }

  function formatShortcutKey(key) {
    if (!key) return '未设置';
    if (keyLabels[key]) return keyLabels[key];
    return key.length === 1 ? key.toUpperCase() : key.charAt(0).toUpperCase() + key.slice(1);
  }

  function loadShortcuts() {
    const merged = {...defaultShortcuts};
    try {
      const saved = JSON.parse(localStorage.getItem(SHORTCUT_STORAGE_KEY) || '{}');
      if (saved && typeof saved === 'object') {
        for (const id of Object.keys(defaultShortcuts)) {
          const norm = normalizeShortcutKey(saved[id]);
          if (norm) merged[id] = norm;
        }
      }
    } catch {}
    return merged;
  }

  let activeShortcuts = loadShortcuts();
  const shortcuts = {
    groups: shortcutGroups,
    defaults: {...defaultShortcuts},
    get() { return {...activeShortcuts}; },
    save(nextMap) {
      const merged = {...defaultShortcuts};
      for (const id of Object.keys(defaultShortcuts)) {
        const norm = normalizeShortcutKey(nextMap?.[id] ?? activeShortcuts[id]);
        if (norm) merged[id] = norm;
      }
      activeShortcuts = merged;
      try { localStorage.setItem(SHORTCUT_STORAGE_KEY, JSON.stringify(activeShortcuts)); } catch {}
      return {...activeShortcuts};
    },
    reset() {
      activeShortcuts = {...defaultShortcuts};
      try { localStorage.removeItem(SHORTCUT_STORAGE_KEY); } catch {}
      return {...activeShortcuts};
    },
    normalizeEvent(event) { return normalizeShortcutKey(event?.key); },
    format: formatShortcutKey,
  };

  window.WB = {command, refresh, notify, shortcuts, get status() {return status;}, get online() {return online;}};
  document.querySelector('.skip-link').onclick = event => {
    event.preventDefault();
    document.getElementById('content').focus();
  };
  stop.onclick = async () => {
    stop.disabled = true;
    try { await command('vla_stop'); }
    catch (error) { notify(error.message); }
    finally { stop.disabled = false; }
  };
  window.addEventListener('hashchange', navigate);
  navigate();
  void refresh();
  setInterval(refresh, 650);
  setInterval(async () => {
    if (heartbeating || !online || !(status?.connected || status?.gravity_pulse?.running)) return;
    heartbeating = true;
    try { await post('heartbeat', {}, AbortSignal.timeout(1800)); }
    catch { void refresh(); }
    finally { heartbeating = false; }
  }, 900);
})();
