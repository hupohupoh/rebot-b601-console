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

  window.WB = {command, refresh, notify, get status() {return status;}, get online() {return online;}};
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
