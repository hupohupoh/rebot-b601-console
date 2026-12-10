"use strict";

window.WorkbenchHome = (() => {
  const roles = [["front", "前视"], ["wrist", "腕部"]];
  const presets = {
    pi05_v3_001500: { label: "π0.5 动作专家 v3 · 1500步 (推荐)", url: "http://127.0.0.1:18068" },
    pi05_v3_002500: { label: "π0.5 动作专家 v3 · 2500步", url: "http://127.0.0.1:18069" },
    pi05_005000: { label: "π0.5 LoRA", url: "http://127.0.0.1:18065" },
    smolvla_005000: { label: "SmolVLA", url: "http://127.0.0.1:18067" },
  };
  const targets = ["A1", "A2", "A3", "B1", "B2", "B3", "C1", "C2", "C3"];
  const stepTiers = [
    { id: "tier_1", label: "精细 2mm / 1°", mm: 2.0, deg: 1.0 },
    { id: "tier_2", label: "标准 5mm / 2.5°", mm: 5.0, deg: 2.5 },
    { id: "tier_3", label: "快速 12mm / 5°", mm: 12.0, deg: 5.0 },
  ];
  const teleopActions = {
    move_x_pos: { axis: "dx_mm", sign: 1, label: "+X 前" },
    move_x_neg: { axis: "dx_mm", sign: -1, label: "-X 后" },
    move_y_pos: { axis: "dy_mm", sign: 1, label: "+Y 左" },
    move_y_neg: { axis: "dy_mm", sign: -1, label: "-Y 右" },
    move_z_pos: { axis: "dz_mm", sign: 1, label: "+Z 上" },
    move_z_neg: { axis: "dz_mm", sign: -1, label: "-Z 下" },
    rot_rx_neg: { axis: "drx_deg", sign: -1, label: "-Rx" },
    rot_rx_pos: { axis: "drx_deg", sign: 1, label: "+Rx" },
    rot_ry_pos: { axis: "dry_deg", sign: 1, label: "+Ry" },
    rot_ry_neg: { axis: "dry_deg", sign: -1, label: "-Ry" },
    rot_rz_pos: { axis: "drz_deg", sign: 1, label: "+Rz" },
    rot_rz_neg: { axis: "drz_deg", sign: -1, label: "-Rz" },
  };
  const shortcutMap = () => window.WB?.shortcuts?.get?.() || {};
  const shortcutLabel = id => window.WB?.shortcuts?.format?.(shortcutMap()[id]) || "";
  const addresses = new Map();
  const streams = new Map();
  const gpuChoices = new Map();
  let gpuInfo, gpuRequest, gpuTimer, gpuError = "";
  const draft = {model: "", type: "pick", target: "A1", custom: ""};
  const teleop = {tier: 1, frame: "base", busy: false, lastKeyAt: 0, absEdited: false, held: new Set(), holdTimer: null};
  let root, current, pending = "", savedModel = "", savedTask = "", savedUrl = "";
  const el = id => root.querySelector("#wh-" + id);
  const online = () => Boolean(window.WB.online && current);
  const active = () => Boolean(current?.vla?.running || current?.state === "policy");
  const feedback = () => Boolean(current?.connected && current.feedback_valid
    && Array.isArray(current.joints) && current.joints.length === 7 && current.joints.every(Number.isFinite));
  const selectedUrl = () => addresses.get(draft.model) || presets[draft.model]?.url || "";
  const taskText = () => draft.type === "pick"
    ? `Pick up the white block and place it on ${draft.target}.` : draft.custom.trim();
  const ms = value => Number.isFinite(value) ? `${Math.round(value)} ms` : "—";

  function markup() {
    return `<div class="wh-layout">
      <div class="wh-observe">
        <section class="panel wh-monitor">
          <div class="panel-head"><h2>实时观测</h2><span class="wh-caption" id="wh-camera-count"></span></div>
          <div class="wh-cameras">${roles.map(([role, name]) => `
            <figure class="wh-camera" aria-label="${name}相机">
              <canvas id="wh-${role}-image" hidden></canvas>
              <div class="wh-viewport-empty" id="wh-${role}-empty">
                <span id="wh-${role}-message">等待画面</span>
              </div>
              <figcaption><b>${name}</b><span id="wh-${role}-detail"></span></figcaption>
            </figure>`).join("")}</div>
          <div class="wh-telemetry-head"><h3>关节反馈</h3><span class="wh-caption" id="wh-feedback-age"></span></div>
          <dl class="wh-angles">${Array.from({length:7}, (_,i) => `<div><dt>J${i+1}</dt><dd id="wh-j${i}">—</dd></div>`).join("")}</dl>
        </section>
        <div class="wh-lower">
        <section class="panel wh-latency" aria-labelledby="wh-latency-title">
          <div class="panel-head"><h2 id="wh-latency-title">延迟</h2></div>
          <dl class="wh-latency-list">
            <div><dt title="前视相机采集至 Jetson 读取状态的时间">前视帧龄</dt><dd id="wh-front-age">—</dd></div>
            <div><dt title="腕部相机采集至 Jetson 读取状态的时间">腕部帧龄</dt><dd id="wh-wrist-age">—</dd></div>
            <div><dt title="Jetson 到模型服务器的 HTTP 健康检查往返">服务端往返</dt><dd id="wh-health">—</dd></div>
            <div><dt title="发送观测至收到推理响应的完整 HTTP 往返">推理请求往返</dt><dd id="wh-roundtrip">—</dd></div>
            <div><dt title="服务器返回的模型计算耗时">服务端推理</dt><dd id="wh-compute">—</dd></div>
          </dl>
        </section>
        <section class="panel wh-equipment">
          <div class="panel-head"><h2>设备与服务</h2><button id="wh-clear" type="button" class="btn" hidden>清除故障</button></div>
          <div class="wh-device-rows">
            ${[["arm","机械臂","连接实机"],["link","服务器","连接服务器"],["model-service","推理程序","启动模型"],["server","模型检测","检测模型"],
               ["drive","驱动","使能"],["teach","摆位模式","进入重力补偿"]].map(([key,label,action]) => `
              <div class="wh-device-row" ${key === "model-service" ? 'id="wh-service-row" hidden' : ""}><span>${label}</span><span class="wh-indicator" id="wh-${key}-state"></span>
                <button class="btn" type="button" id="wh-${key}">${action}</button></div>`).join("")}
            <div class="wh-device-row"><span>夹爪</span><span class="wh-indicator" id="wh-gripper-state"></span>
              <div class="wh-gripper-actions"><button class="btn" type="button" id="wh-gripper-open">张开</button><button class="btn" type="button" id="wh-gripper-close">闭合</button></div></div>
          </div>
        </section>
        </div>
      </div>
      <section class="panel wh-inference">
        <div class="panel-head"><h2>推理任务</h2><span class="wb-chip wh-phase" id="wh-phase"></span></div>
        <div class="wh-form">
          <label class="field" for="wh-model">模型<select id="wh-model"></select></label>
          <div class="wh-gpu-picker" id="wh-gpu-picker" hidden><span>运行显卡</span>
            <button class="btn" id="wh-gpus" type="button" aria-haspopup="dialog">查看显卡</button></div>
          <label class="field" for="wh-task">任务<select id="wh-task"><option value="pick">抓取白方块</option><option value="custom">自定义指令</option></select></label>
          <fieldset id="wh-targets" class="wh-targets"><legend>目标位置</legend><div class="wh-grid">
            ${targets.map(t => `<button type="button" data-target="${t}" aria-pressed="false">${t}</button>`).join("")}
          </div></fieldset>
          <label class="field wh-custom" id="wh-custom-field" hidden for="wh-custom">任务指令<textarea id="wh-custom" maxlength="500" rows="3" placeholder="输入模型执行的任务指令"></textarea></label>
        </div>
        <div class="wh-execute">
          <div id="wh-reason" class="wh-reason" aria-live="polite"></div>
          <button type="button" class="btn wh-takeover-btn" id="wh-takeover" disabled>手动接管（保持并键控末端）</button>
          <section class="wh-teleop" id="wh-teleop" hidden aria-label="手动接管键盘控制">
            <div class="wh-teleop-head">
              <strong>键盘末端控制（30 Hz 持续采集中）</strong>
              <div class="wh-teleop-frame">
                <button type="button" class="btn" id="wh-frame-base" aria-pressed="true">基座系</button>
                <button type="button" class="btn" id="wh-frame-tool" aria-pressed="false">末端系</button>
              </div>
            </div>
            <div class="wh-pose-readout">
              <div><span>实测末端</span><code id="wh-pose-actual">—</code></div>
              <div><span>目标末端</span><code id="wh-pose-target">—</code></div>
            </div>
            <div class="wh-tier-bar" role="group" aria-label="步长档位">
              ${stepTiers.map((t, idx) => `<button type="button" class="btn" data-tier="${idx}" aria-pressed="${idx === 1}"><kbd data-sc="${t.id}">${shortcutLabel(t.id)}</kbd> ${t.label}</button>`).join("")}
            </div>
            <div class="wh-keypads">
              <div class="wh-keypad">
                <span class="wh-keypad-title">位置 XYZ</span>
                <div class="wh-keygrid">
                  <button type="button" class="btn" data-taction="move_z_neg"><kbd data-sc="move_z_neg">${shortcutLabel("move_z_neg")}</kbd> -Z下</button>
                  <button type="button" class="btn" data-taction="move_x_pos"><kbd data-sc="move_x_pos">${shortcutLabel("move_x_pos")}</kbd> +X前</button>
                  <button type="button" class="btn" data-taction="move_z_pos"><kbd data-sc="move_z_pos">${shortcutLabel("move_z_pos")}</kbd> +Z上</button>
                  <button type="button" class="btn" data-taction="move_y_pos"><kbd data-sc="move_y_pos">${shortcutLabel("move_y_pos")}</kbd> +Y左</button>
                  <button type="button" class="btn" data-taction="move_x_neg"><kbd data-sc="move_x_neg">${shortcutLabel("move_x_neg")}</kbd> -X后</button>
                  <button type="button" class="btn" data-taction="move_y_neg"><kbd data-sc="move_y_neg">${shortcutLabel("move_y_neg")}</kbd> -Y右</button>
                </div>
              </div>
              <div class="wh-keypad">
                <span class="wh-keypad-title">姿态角 Rx/Ry/Rz</span>
                <div class="wh-keygrid">
                  <button type="button" class="btn" data-taction="rot_rx_neg"><kbd data-sc="rot_rx_neg">${shortcutLabel("rot_rx_neg")}</kbd> -Rx</button>
                  <button type="button" class="btn" data-taction="rot_ry_pos"><kbd data-sc="rot_ry_pos">${shortcutLabel("rot_ry_pos")}</kbd> +Ry</button>
                  <button type="button" class="btn" data-taction="rot_rx_pos"><kbd data-sc="rot_rx_pos">${shortcutLabel("rot_rx_pos")}</kbd> +Rx</button>
                  <button type="button" class="btn" data-taction="rot_rz_pos"><kbd data-sc="rot_rz_pos">${shortcutLabel("rot_rz_pos")}</kbd> +Rz</button>
                  <button type="button" class="btn" data-taction="rot_ry_neg"><kbd data-sc="rot_ry_neg">${shortcutLabel("rot_ry_neg")}</kbd> -Ry</button>
                  <button type="button" class="btn" data-taction="rot_rz_neg"><kbd data-sc="rot_rz_neg">${shortcutLabel("rot_rz_neg")}</kbd> -Rz</button>
                </div>
              </div>
            </div>
            <div class="wh-teleop-gripper">
              <button type="button" class="btn" id="wh-teleop-open"><kbd data-sc="gripper_open">${shortcutLabel("gripper_open")}</kbd> 张开夹爪</button>
              <button type="button" class="btn" id="wh-teleop-close"><kbd data-sc="gripper_close">${shortcutLabel("gripper_close")}</kbd> 闭合夹爪</button>
              <button type="button" class="btn" id="wh-teleop-hold"><kbd data-sc="hold_here">${shortcutLabel("hold_here")}</kbd> 原地锁定</button>
            </div>
            <details class="wh-abs-box">
              <summary>输入绝对末端坐标与角度 (mm / °)</summary>
              <div class="wh-abs-grid">
                <label>X(mm)<input type="number" step="1" id="wh-abs-x"></label>
                <label>Y(mm)<input type="number" step="1" id="wh-abs-y"></label>
                <label>Z(mm)<input type="number" step="1" id="wh-abs-z"></label>
                <label>Rx(°)<input type="number" step="0.5" id="wh-abs-rx"></label>
                <label>Ry(°)<input type="number" step="0.5" id="wh-abs-ry"></label>
                <label>Rz(°)<input type="number" step="0.5" id="wh-abs-rz"></label>
              </div>
              <div class="wh-abs-actions">
                <button type="button" class="btn" id="wh-abs-fill">填入实测位姿</button>
                <button type="button" class="btn primary" id="wh-abs-go">移动到绝对位姿</button>
              </div>
            </details>
          </section>
          <details class="wh-keyhelp" id="wh-keyhelp">
            <summary>接管键盘方案说明（可在「设置 → 键盘快捷键」自定义）</summary>
            <p>模型运行中按 <kbd data-sc="takeover_toggle">${shortcutLabel("takeover_toggle")}</kbd> 或点上方<b>「手动接管」</b>即可锁定原地并用键盘纠偏；再按一次恢复自主推理，全程 30 Hz 连续录制并自动标记手动/推理分段。</p>
            <ul>
              <li><b>平移 XYZ</b>：<kbd data-sc="move_x_pos">${shortcutLabel("move_x_pos")}</kbd>/<kbd data-sc="move_x_neg">${shortcutLabel("move_x_neg")}</kbd> 前后(±X)，<kbd data-sc="move_y_pos">${shortcutLabel("move_y_pos")}</kbd>/<kbd data-sc="move_y_neg">${shortcutLabel("move_y_neg")}</kbd> 左右(±Y)，<kbd data-sc="move_z_pos">${shortcutLabel("move_z_pos")}</kbd>/<kbd data-sc="move_z_neg">${shortcutLabel("move_z_neg")}</kbd> 上下(±Z)</li>
              <li><b>旋转角度</b>：<kbd data-sc="rot_rx_neg">${shortcutLabel("rot_rx_neg")}</kbd>/<kbd data-sc="rot_rx_pos">${shortcutLabel("rot_rx_pos")}</kbd> 横滚(∓Rx)，<kbd data-sc="rot_ry_pos">${shortcutLabel("rot_ry_pos")}</kbd>/<kbd data-sc="rot_ry_neg">${shortcutLabel("rot_ry_neg")}</kbd> 俯仰(±Ry)，<kbd data-sc="rot_rz_pos">${shortcutLabel("rot_rz_pos")}</kbd>/<kbd data-sc="rot_rz_neg">${shortcutLabel("rot_rz_neg")}</kbd> 偏航(±Rz)</li>
              <li><b>夹爪与档位</b>：<kbd data-sc="gripper_open">${shortcutLabel("gripper_open")}</kbd> 张开，<kbd data-sc="gripper_close">${shortcutLabel("gripper_close")}</kbd> 闭合，<kbd data-sc="hold_here">${shortcutLabel("hold_here")}</kbd> 原地锁定，<kbd data-sc="tier_1">${shortcutLabel("tier_1")}</kbd>/<kbd data-sc="tier_2">${shortcutLabel("tier_2")}</kbd>/<kbd data-sc="tier_3">${shortcutLabel("tier_3")}</kbd> 切换步长档位</li>
            </ul>
          </details>
          <div class="wh-execution-actions"><button type="button" class="btn" id="wh-preview" disabled>单次推理</button>
            <button type="button" class="btn primary wh-run" id="wh-run" disabled>开始实机运行</button></div>
        </div>
        <dl class="wh-run-stats">
          <div><dt>已采集 (30Hz)</dt><dd id="wh-steps">—</dd></div>
          <div><dt>模型推理</dt><dd id="wh-policy-steps">—</dd></div>
          <div><dt>手动接管</dt><dd id="wh-manual-steps">—</dd></div>
        </dl>
        <p id="wh-warning" class="wh-warning" role="status" hidden></p>
      </section>
    </div>
    <dialog class="wh-disarm" id="wh-disarm-dialog" aria-labelledby="wh-disarm-title">
      <h2 id="wh-disarm-title">确认失能</h2>
      <p>失能后驱动将停止支撑。请先托稳机械臂。</p>
      <div><button class="btn" type="button" id="wh-cancel-disarm" autofocus>取消</button>
      <button class="btn danger" type="button" id="wh-confirm-disarm">已托稳，确认失能</button></div>
    </dialog>
    <dialog class="wh-gpu-dialog panel" id="wh-gpu-dialog" aria-labelledby="wh-gpu-title">
      <div class="panel-head"><h2 id="wh-gpu-title">服务器显卡</h2>
        <button class="btn" id="wh-gpu-refresh" type="button">刷新</button></div>
      <p id="wh-gpu-note" class="muted" role="status"></p>
      <div class="wh-gpu-table"><table>
        <thead><tr><th scope="col">显卡</th><th scope="col">显存已用 / 总量</th><th scope="col">可用显存</th>
          <th scope="col">GPU 利用率</th><th scope="col">选择</th></tr></thead>
        <tbody id="wh-gpu-rows"></tbody>
      </table></div>
      <form method="dialog"><button class="btn" type="submit">关闭</button></form>
    </dialog>`;
  }

  function syncDraft(cfg) {
    if (!cfg) return;
    if (cfg.model_name !== savedModel || cfg.server_url !== savedUrl) {
      savedModel = draft.model = cfg.model_name;
      savedUrl = cfg.server_url;
      addresses.set(savedModel, savedUrl);
    }
    if (cfg.task !== savedTask) {
      savedTask = cfg.task;
      const pick = /^Pick up the white block and place it on ([ABC][123])\.?$/i.exec(cfg.task);
      draft.type = pick ? "pick" : "custom";
      if (pick) draft.target = pick[1].toUpperCase();
      else draft.custom = cfg.task;
    }
  }

  const selectedConnection = () => current?.vla_connection?.url === selectedUrl() ? current.vla_connection : null;
  const selectedService = () => current?.vla_service?.url === selectedUrl() && current.vla_service.model_name === draft.model
    ? current.vla_service : null;
  const config = () => ({model_name:draft.model, server_url:selectedUrl(), task:taskText()});
  const selectedGpuInfo = () => gpuInfo?.url === selectedUrl() && gpuInfo.model_name === draft.model ? gpuInfo : null;
  const gpuChoice = () => gpuChoices.get(draft.model) || selectedGpuInfo()?.default_gpu;

  function renderGpuDialog() {
    if (!root || !el("gpu-dialog").open) return;
    const info = selectedGpuInfo(), service = selectedService();
    const writable = online() && service && !service.owned && !active() && !pending && service.phase !== "external";
    const tbody = el("gpu-rows");
    const focused = document.activeElement?.dataset.gpu;
    const rows = info?.gpus || [];
    const signature = JSON.stringify([rows, gpuChoice(), service?.gpu_uuid, writable, gpuError]);
    const mib = value => Number.isFinite(value) ? ((value / 1024).toFixed(1) + " GiB") : "—";
    el("gpu-note").textContent = gpuError || (info ? `所选模型需要至少 ${mib(info.min_free_mib)} 可用显存` : "正在读取显卡用量…");
    if (tbody.dataset.signature === signature) return;
    tbody.dataset.signature = signature;
    tbody.replaceChildren(...rows.map(card => {
      const row = document.createElement("tr");
      const shortage = card.free_mib < info.min_free_mib;
      const chosen = card.uuid === (service?.gpu_uuid || gpuChoice());
      const label = document.createElement("th");
      label.scope = "row";
      label.textContent = "GPU " + card.index;
      label.title = card.name;
      row.append(label);
      for (const value of [`${mib(card.used_mib)} / ${mib(card.total_mib)}`, mib(card.free_mib),
        card.utilization == null ? "—" : card.utilization + "%"]) row.insertCell().textContent = value;
      const button = document.createElement("button");
      button.type = "button";
      button.className = "btn";
      button.dataset.gpu = card.uuid;
      button.textContent = chosen ? (service?.owned ? "使用中" : "已选择") : shortage ? "显存不足" : "选择";
      button.disabled = !writable || shortage || Boolean(gpuError);
      button.setAttribute("aria-label", button.textContent + " GPU " + card.index);
      button.onclick = () => {
        gpuChoices.set(draft.model, card.uuid);
        el("gpu-dialog").close();
        render();
      };
      row.insertCell().append(button);
      return row;
    }));
    if (focused) tbody.querySelector(`[data-gpu="${CSS.escape(focused)}"]`)?.focus();
  }

  async function refreshGpus() {
    if (gpuRequest || selectedConnection()?.transport !== "ssh" || !selectedConnection()?.connected) return;
    const url = selectedUrl(), model = draft.model;
    const request = gpuRequest = new AbortController();
    try {
      const response = await fetch("/api/vla/gpus", {cache:"no-store", signal:request.signal});
      const result = await response.json();
      if (request.signal.aborted || url !== selectedUrl() || model !== draft.model) return;
      if (!response.ok || !result.ok) throw Error(result.error || "显卡用量读取失败");
      if (result.url === url && result.model_name === model) {gpuInfo = result; gpuError = "";}
    } catch (error) {
      if (!request.signal.aborted && url === selectedUrl() && model === draft.model) {
        gpuInfo = null;
        gpuError = error.message;
      }
    } finally {
      if (request === gpuRequest) gpuRequest = null;
      if (root && !request.signal.aborted) render();
    }
  }
  function previewMatches() {
    const preview = current?.vla_preview;
    return preview?.phase === "ready" && preview.fresh && preview.model_name === draft.model
      && preview.server_url === selectedUrl() && preview.task === taskText();
  }

  function service() {
    const p = current?.vla_probe;
    if (!online()) return ["未知", "", "等待工作台服务连接。"];
    if (active() && current.vla.phase === "connecting") return ["等待首帧", "wait", ""];
    if (active()) return current.vla.consecutive_failures
      ? ["推理重试中", "wait", ""] : ["推理中", "good", ""];
    if (!selectedConnection()?.connected) return ["等待连接", "", "先连接所选模型的服务器。"];
    const model = selectedService();
    if (model?.phase === "stopped") return ["未检测", "", "先启动所选模型。"];
    if (model?.phase === "starting") return ["等待模型", "wait", "正在加载模型，等待服务就绪。"];
    if (pending === "probe") return ["检测中", "wait", "正在检测所选模型。"];
    if (!p || p.url !== selectedUrl()) return ["未检测", "", "检测所选模型的推理服务。"];
    if (p.fresh === false) return ["待复检", "wait", "上次检测已过期，请重新检测服务。"];
    if (!p.ok) return ["连接失败", "bad", "检查服务地址和 SSH 转发后重新检测。"];
    if (p.info?.model !== draft.model) return ["模型不符", "bad", `服务端模型为 ${p.info?.model || "未知"}，请核对模型和服务地址。`];
    const {status: serviceState = "ready"} = p.info;
    if (p.info.ok === false || p.info.ready === false || p.info.error ||
        !["ready","ok","healthy","online","running"].includes(String(serviceState).toLowerCase())) {
      return ["未就绪", "wait", "模型服务尚未就绪，请稍后检测。"];
    }
    return ["检测就绪", "good", ""];
  }

  function blockingReason() {
    const s = current;
    if (!online()) return "等待工作台服务连接。";
    if (s.state === "fault") return s.powered ? "托稳机械臂并失能，再断开故障设备。"
      : s.connected ? "断开故障设备，再清除故障。" : "清除故障后再连接设备。";
    if (s.error) return s.error;
    if (s.gravity_pulse?.running || s.capture_test?.state === "running" || s.recording || s.state === "replaying") return "等待当前测试、录制或轨迹回放结束。";
    if (!s.connected) return s.hardware?.ready ? "连接机械臂以准备执行。" : "实机控制未就绪，可在设置中检查连接条件。";
    if (!feedback()) return "等待七轴有效反馈。";
    if (!s.powered) return "使能机械臂并保持当前姿态。";
    if (s.state === "teaching") return s.gravity_drag_ready
      ? "摆位后停住机械臂，再点「锁定当前姿态」。" : "重力补偿正在切入，请等待「可手拖」。";
    if (s.state !== "hold") return "等待机械臂进入位置保持。";
    if (s.vla_pose_error) return s.vla_pose_error;
    const missing = roles.filter(([role]) => !s.cameras?.[role]?.connected).map(([,label]) => label);
    if (missing.length) return `等待${missing.join("和")}相机画面。`;
    if (!taskText()) return "输入任务指令。";
    return service()[2];
  }

  function setButton(id, text, enabled, visible = true) {
    const button = el(id);
    button.textContent = text;
    button.hidden = !visible;
    button.disabled = !enabled;
  }

  function indicator(id, text, tone) {
    const node = el(id);
    node.textContent = text;
    node.dataset.tone = tone;
  }

  function render() {
    if (!root) return;
    const s = current || {}, v = s.vla || {};
    const available = online(), running = active(), connected = available && s.connected;
    const powered = connected && s.powered, fault = s.state === "fault" || Boolean(s.error);
    const teaching = s.state === "teaching", hold = s.state === "hold";
    const occupied = !!s.recording || s.gravity_pulse?.running || s.capture_test?.state === "running" || s.state === "replaying";
    const unlocked = available && !pending && !running && !occupied;
    const mode = connected && s.mode === "mock" ? "模拟" : "";
    const probe = service();
    const why = blockingReason();
    const count = available ? roles.filter(([role]) => s.cameras?.[role]?.connected).length : 0;
    el("camera-count").textContent = available ? `${count} / 2 路在线` : "状态未知";
    indicator("arm-state", !available ? "未知" : fault ? "故障" : connected ? mode + "已连接" : "未连接",
      !available ? "" : fault ? "bad" : connected ? "good" : "");
    indicator("drive-state", !available || (fault && !connected) ? "未知" : !connected ? "未连接" : powered ? "已使能" : "已失能", powered ? "good" : "");
    const dragReady = powered && teaching && feedback() && !fault && s.gravity_drag_ready;
    indicator("teach-state", !available || fault ? "未知" : !powered ? "未开启" : running ? "策略控制" :
      teaching ? (dragReady ? "重力补偿 · 可手拖" : "重力补偿切入中") : hold ? "位置保持" : "未开启",
      dragReady ? "good" : powered && teaching ? "wait" : "");
    const connection = selectedConnection();
    const linking = pending === "link" || connection?.connecting;
    indicator("link-state", !available ? "未知" : linking ? "连接中" : connection?.connected ? "已连接"
      : connection?.error ? "连接失败" : "未连接", linking ? "wait" : connection?.connected ? "good" : connection?.error ? "bad" : "");
    indicator("server-state", probe[0], probe[1]);
    const previewing = s.camera_preview || s.joint_preview?.active;
    const connectLabel = s.hardware?.backend === "mock" ? "连接模拟臂" : "连接实机";
    setButton("arm", pending === "arm" ? "处理中…" : connected ? "断开" : previewing ? "结束预览并连接" : connectLabel,
      unlocked && (connected ? !powered : !!s.hardware?.ready && !fault));
    el("arm").title = !s.hardware?.ready && !connected ? (s.hardware?.missing || []).join("；") : "";
    setButton("drive", pending === "drive" ? "处理中…" : powered ? "失能" : "使能", unlocked && connected
      && (powered ? hold || s.state === "fault" : feedback() && !fault && ["idle", "hold"].includes(s.state)));
    if (el("drive").disabled && el("disarm-dialog").open) el("disarm-dialog").close();
    setButton("teach", teaching ? "锁定当前姿态" : "进入重力补偿",
      unlocked && powered && !fault && (teaching || (hold && feedback())));
    const gripperTarget = Number.isFinite(s.gripper_target) ? s.gripper_target : null;
    const closeLimit = s.gripper_config?.close_limit ?? 0.1;
    const openLimit = s.gripper_config?.open_limit ?? 0.9;
    const gripperLabel = !available || fault ? "未知" : !powered ? "未开启" : running ? "策略控制"
      : gripperTarget != null && gripperTarget <= closeLimit ? "已闭合"
      : gripperTarget != null && gripperTarget >= openLimit ? "已张开"
      : Number.isFinite(s.joints?.[6]) ? `开度 ${Math.round(Math.max(0, Math.min(1, s.joints[6])) * 100)}%` : "可控制";
    indicator("gripper-state", gripperLabel, !available || fault ? "" : powered && !running ? "good" : "");
    const isManualNow = running && v.control_mode === "manual";
    const canGrip = (unlocked && powered && !fault && (teaching || hold)) || (available && isManualNow && v.phase !== "resuming" && !pending);
    setButton("gripper-open", pending === "gripper-open" ? "张开中…" : "张开", canGrip);
    setButton("gripper-close", pending === "gripper-close" ? "闭合中…" : "闭合", canGrip);
    setButton("link", linking ? "连接中…" : connection?.connected ? "重新连接" : "连接服务器",
      available && !!selectedUrl() && !pending && !linking && !running);
    setButton("server", pending === "probe" ? "检测中…" : "检测模型",
      available && !pending && !running && !linking && connection?.connected);
    const model = selectedService();
    const servicePending = pending === "service";
    const info = selectedGpuInfo();
    const card = info?.gpus.find(row => row.uuid === (model?.gpu_uuid || gpuChoice()));
    const short = card && card.free_mib < info.min_free_mib;
    el("gpu-picker").hidden = !available || !connection?.connected || connection.transport !== "ssh";
    el("gpus").textContent = card ? `GPU ${card.index} · ${(card.free_mib / 1024).toFixed(1)} GiB 可用` : "查看显卡";
    const modelLabels = {starting:"加载中", ready:"已就绪", stopping:"关闭中", stopped:"已关闭", external:"外部进程", error:"服务异常"};
    el("service-row").hidden = !model;
    indicator("model-service-state", modelLabels[model?.phase] || "等待连接",
      model?.phase === "ready" || model?.phase === "external" ? "good" :
        model?.phase === "error" ? "bad" : ["starting","stopping"].includes(model?.phase) ? "wait" : "");
    setButton("model-service", model?.owned ? "关闭模型" : "启动模型",
      available && connection?.connected && !pending && !running && s.vla_preview?.phase !== "pending"
        && model && !servicePending && model.phase !== "stopping" && model.phase !== "external"
        && (model.owned || !short));
    el("model-service").title = !model?.owned && short ? "所选显卡可用显存不足，请在「运行显卡」换卡" : "";
    setButton("clear", "清除故障", unlocked && !powered && !(s.state === "fault" && connected),
      fault || v.phase === "error" || !!s.last_error);
    const modelControl = el("model");
    const choices = [...new Set([...Object.keys(presets), savedModel, draft.model].filter(Boolean))];
    if (choices.join("/") !== modelControl.dataset.choices) {
      modelControl.replaceChildren(...choices.map(key => new Option(presets[key]?.label || key, key)));
      modelControl.dataset.choices = choices.join("/");
    }
    modelControl.value = draft.model;
    modelControl.disabled = el("task").disabled = el("custom").disabled = !unlocked;
    el("task").value = draft.type;
    el("targets").hidden = draft.type !== "pick";
    el("custom-field").hidden = draft.type !== "custom";
    if (el("custom").value !== draft.custom) el("custom").value = draft.custom;
    for (const b of root.querySelectorAll("[data-target]")) {
      b.setAttribute("aria-pressed", String(b.dataset.target === draft.target));
      b.disabled = !unlocked;
    }
    const previewingPolicy = pending === "preview" || s.vla_preview?.phase === "pending";
    const previewReady = previewMatches();
    const isManual = running && v.control_mode === "manual";
    const isResuming = isManual && v.phase === "resuming";
    const canTakeover = running && !v.fixed_rollout && v.phase !== "connecting";
    const phase = !available ? "未知"
      : isResuming ? "恢复推理中"
      : isManual ? "手动接管中"
      : running ? (v.phase === "connecting" ? "等待首帧" : v.phase === "waiting" ? "同步等待新块" : "执行中")
      : previewingPolicy ? "试算中" : previewReady && !why ? "可运行"
      : v.phase === "error" ? "上次执行中断" : v.phase === "completed" ? "上次已完成"
      : v.phase === "holding" ? "上次已停止" : !why ? "可试算" : "待准备";
    indicator("phase", phase, !available ? "" : v.phase === "error" ? "bad" : (isManual || isResuming || v.phase === "waiting") ? "wait" : running || !why ? "good" : "");
    el("reason").textContent = isResuming ? "正在从当前姿态请求新模型动作块，30 Hz 保持采集中…"
      : isManual ? "已锁定原地并切入手动接管（30 Hz 采集中），用键盘或下方按钮调整末端至正轨。"
      : running ? (v.phase === "connecting" ? "正在等待服务端首批动作。" : v.phase === "waiting" ? "同步等待模式：已走完本段步数，原地保持等待新动作块返回…" : "运行中：若轨迹异常可点下方「手动接管」原地修正。")
      : why || (previewingPolicy ? "正在请求模型，机械臂保持当前姿态。" : previewReady
        ? `模型返回 ${s.vla_preview.steps} 步动作。确认工作区清空后可运行。` : "先单次推理，检查模型能否从当前姿态生成动作。");
    const takeoverKey = shortcutLabel("takeover_toggle");
    const takeoverSuffix = takeoverKey ? ` [${takeoverKey}]` : "";
    const takeoverLabel = isResuming ? "正在恢复模型推理…"
      : isManual ? `恢复模型推理（继续采集）${takeoverSuffix}`
      : `手动接管（保持并键控末端）${takeoverSuffix}`;
    setButton("takeover", takeoverLabel, available && canTakeover && !isResuming && pending !== "takeover");
    for (const kbd of root.querySelectorAll("[data-sc]")) {
      const text = shortcutLabel(kbd.dataset.sc);
      if (kbd.textContent !== text) kbd.textContent = text;
    }
    el("takeover").classList.toggle("is-manual", isManual);
    el("takeover").classList.toggle("is-ready", canTakeover && !isManual);
    el("teleop").hidden = !isManual;
    el("keyhelp").hidden = isManual;
    if (isManual) {
      const fmtPose = p => p ? `X ${p.xyz_mm[0].toFixed(1)}  Y ${p.xyz_mm[1].toFixed(1)}  Z ${p.xyz_mm[2].toFixed(1)} mm · Rx ${p.rpy_deg[0].toFixed(1)}° Ry ${p.rpy_deg[1].toFixed(1)}° Rz ${p.rpy_deg[2].toFixed(1)}°` : "—";
      el("pose-actual").textContent = fmtPose(s.ee_pose);
      el("pose-target").textContent = fmtPose(v.manual_target_pose || s.ee_pose);
      el("frame-base").setAttribute("aria-pressed", String(teleop.frame === "base"));
      el("frame-tool").setAttribute("aria-pressed", String(teleop.frame === "tool"));
      for (const btn of root.querySelectorAll("[data-tier]")) {
        btn.setAttribute("aria-pressed", String(Number(btn.dataset.tier) === teleop.tier));
      }
      const refPose = v.manual_target_pose || s.ee_pose;
      if (refPose && !teleop.absEdited) {
        ["x", "y", "z"].forEach((k, idx) => { el("abs-" + k).value = refPose.xyz_mm[idx].toFixed(1); });
        ["rx", "ry", "rz"].forEach((k, idx) => { el("abs-" + k).value = refPose.rpy_deg[idx].toFixed(1); });
      }
    } else {
      teleop.absEdited = false;
    }
    setButton("preview", previewingPolicy ? "试算中…" : "单次推理", unlocked && !previewingPolicy && !why);
    const runLabel = s.hardware?.backend === "mock" ? "开始模拟运行" : "开始实机运行";
    setButton("run", running ? "停止并保持" : pending === "start" ? "正在启动…" : runLabel,
      available && (running ? pending !== "stop" : unlocked && !why && previewReady && !previewingPolicy));
    el("run").classList.toggle("primary", !running);
    el("run").classList.toggle("danger", running);
    const valid = available && feedback();
    const preview = available && !connected && s.joint_preview?.active ? s.joint_preview : null;
    const rawAngles = preview?.angles?.length === 7 && preview.angles.every(Number.isFinite) ? preview.angles : null;
    el("feedback-age").textContent = valid ? (Number.isFinite(s.feedback_age_ms) ? `帧龄 ${ms(s.feedback_age_ms)}` : "反馈有效")
      : rawAngles ? `只读 · 帧龄 ${ms(preview.age_ms)}` : preview?.error || "等待反馈";
    const degrees = radians => radians * 180 / Math.PI;
    const angles = (valid ? s.joints : rawAngles)?.map(degrees);
    if (valid) angles[6] = Number.isFinite(s.motor_gripper_rad) ? degrees(s.motor_gripper_rad) : -325 * s.joints[6];
    for (let i=0; i<7; i++) {
      const deg = angles?.[i];
      el("j"+i).textContent = Number.isFinite(deg) ? `${deg.toFixed(1)}°` : "—";
    }
    el("steps").textContent = available && Number.isFinite(v.step) ? `${v.step} 帧` : "—";
    el("policy-steps").textContent = available && Number.isFinite(v.policy_steps) ? `${v.policy_steps} 帧` : "—";
    el("manual-steps").textContent = available && Number.isFinite(v.manual_steps)
      ? `${v.manual_steps} 帧${v.takeover_count ? ` (${v.takeover_count}次)` : ""}` : "—";
    for (const [role] of roles) {
      const camera = s.cameras?.[role];
      el(role+"-age").textContent = available && camera?.connected && !camera.simulated ? ms(camera.frame_age_ms) : "—";
    }
    const timing = previewReady && !running ? s.vla_preview : v.model_name === draft.model && v.server_url === selectedUrl() ? v : {};
    el("health").textContent = available && connection?.connected && s.vla_probe?.url === selectedUrl() && s.vla_probe.ok
      ? ms(s.vla_probe.roundtrip_ms) : "—";
    el("roundtrip").textContent = available ? ms(timing.last_roundtrip_ms) : "—";
    el("compute").textContent = available ? ms(timing.last_inference_ms) : "—";
    const warning = available && (s.error || (v.phase === "error" && v.error) || v.warning || v.recording_error || s.last_error || model?.error || connection?.error || s.vla_preview?.error
      || (probe[1] === "bad" && probe[2]));
    el("warning").textContent = warning || "";
    el("warning").hidden = !warning;
    renderGpuDialog();
    refreshCameras();
  }

  function empty(role, message) {
    el(role+"-image").hidden = true;
    el(role+"-empty").hidden = false;
    el(role+"-message").textContent = message;
  }

  function paint(role, bitmap) {
    const canvas = el(role+"-image");
    if (canvas.width !== bitmap.width || canvas.height !== bitmap.height) {
      canvas.width = bitmap.width; canvas.height = bitmap.height;
    }
    canvas.getContext("2d").drawImage(bitmap, 0, 0);
    canvas.hidden = false;
    el(role+"-empty").hidden = true;
  }

  async function watch(role, controller, simulated) {
    const signal = controller.signal;
    let reader, painting = false;
    const showFrame = async blob => {
      painting = true;
      let bitmap;
      try {
        bitmap = await createImageBitmap(blob);
        if (!signal.aborted && root) paint(role, bitmap);
      } finally { bitmap?.close(); painting = false; }
    };
    try {
      if (simulated) {
        // Mock frames are only exposed by the simulation backend.
        const response = await fetch("/api/camera/"+role, {cache:"no-store", signal});
        if (!response.ok) throw Error();
        await showFrame(await response.blob());
        return;
      }
      const response = await fetch("/api/camera/"+role+"/stream", {cache:"no-store",signal});
      if (!response.ok) throw Error();
      reader = response.body.getReader();
      let buf = new Uint8Array(0);
      async function take(size) {
        const data = new Uint8Array(size);
        for (let offset=0; offset<size;) {
          if (!buf.length) {
            const packet = await reader.read();
            if (packet.done) throw Error();
            buf = packet.value;
          }
          const length = Math.min(size-offset, buf.length);
          data.set(buf.subarray(0,length),offset);
          offset += length;
          buf = buf.subarray(length);
        }
        return data;
      }
      while (!signal.aborted) {
        const size = new DataView((await take(4)).buffer).getUint32(0);
        if (!size || size > 8*1024*1024) throw Error();
        const bytes = await take(size);
        if (!painting) void showFrame(new Blob([bytes],{type:"image/jpeg"})).catch(() => {
          if (!signal.aborted && root) empty(role, "画面解码失败");
        });
      }
    } catch {
      if (!signal.aborted && root) empty(role, "等待画面恢复");
    } finally {
      if (reader) await reader.cancel().catch(() => {});
      controller.abort();
      if (streams.get(role) === controller) streams.delete(role);
    }
  }

  function refreshCameras() {
    for (const [role] of roles) {
      const camera = current?.cameras?.[role];
      const ready = online() && !document.hidden && camera?.connected;
      if (!ready) {
        streams.get(role)?.abort();
        streams.delete(role);
        empty(role, !online() ? "等待工作台服务" : camera?.error ? "等待画面恢复" : "等待相机连接");
      } else if (!streams.has(role)) {
        const controller = new AbortController();
        streams.set(role, controller);
        void watch(role, controller, camera.simulated);
      }
      el(role+"-detail").textContent = !ready ? "" : camera.simulated ? "模拟画面" :
        Number.isFinite(camera.capture_fps) && camera.capture_fps > 0 ? `${Math.round(camera.capture_fps)} fps` : "";
    }
  }

  async function perform(name, callback) {
    if (pending && name !== "stop") return;
    pending = name;
    render();
    try {
      await callback();
    } catch (error) {
      window.WB.notify(error.message);
    } finally {
      if (pending === name) pending = "";
      await window.WB.refresh();
      if (root) render();
    }
  }

  async function sendManualCartesian(payload) {
    if (teleop.busy || !current?.vla?.running || current?.vla?.control_mode !== "manual") return;
    teleop.busy = true;
    try {
      await window.WB.command("vla_manual_cartesian", payload);
    } catch (error) {
      window.WB.notify(error.message);
    } finally {
      teleop.busy = false;
      if (root) render();
    }
  }

  function triggerTakeoverToggle() {
    if (!current?.vla?.running || current.vla.fixed_rollout || current.vla.phase === "connecting") return;
    const isManual = current.vla.control_mode === "manual";
    if (isManual && current.vla.phase === "resuming") return;
    teleop.absEdited = false;
    void perform("takeover", () => window.WB.command(isManual ? "vla_resume" : "vla_takeover"));
  }

  function clearHeldTeleop() {
    teleop.held.clear();
    if (teleop.holdTimer) {
      clearInterval(teleop.holdTimer);
      teleop.holdTimer = null;
    }
  }

  function sendHeldTeleopTick() {
    if (!teleop.held.size || !root || !current?.vla?.running || current.vla.control_mode !== "manual") {
      clearHeldTeleop();
      return;
    }
    if (teleop.busy) return;
    const tier = stepTiers[teleop.tier] || stepTiers[1];
    const payload = {mode: "delta", frame: teleop.frame};
    let hasDelta = false;
    for (const actionId of teleop.held) {
      const spec = teleopActions[actionId];
      if (!spec) continue;
      const stepVal = spec.axis.endsWith("_mm") ? tier.mm * spec.sign : tier.deg * spec.sign;
      payload[spec.axis] = (payload[spec.axis] || 0) + stepVal;
      hasDelta = true;
    }
    if (!hasDelta) return;
    teleop.absEdited = false;
    void sendManualCartesian(payload);
  }

  function startHeldTeleop(actionId) {
    if (!teleopActions[actionId]) return;
    const wasEmpty = teleop.held.size === 0;
    teleop.held.add(actionId);
    if (wasEmpty) {
      sendHeldTeleopTick();
      teleop.holdTimer = setInterval(sendHeldTeleopTick, 60);
    }
  }

  function stopHeldTeleop(actionId) {
    if (actionId) teleop.held.delete(actionId);
    else teleop.held.clear();
    if (!teleop.held.size && teleop.holdTimer) {
      clearInterval(teleop.holdTimer);
      teleop.holdTimer = null;
    }
  }

  function triggerTeleopAction(actionId) {
    const spec = teleopActions[actionId];
    if (!spec) return false;
    const tier = stepTiers[teleop.tier] || stepTiers[1];
    const stepVal = spec.axis.endsWith("_mm") ? tier.mm * spec.sign : tier.deg * spec.sign;
    teleop.absEdited = false;
    void sendManualCartesian({mode: "delta", frame: teleop.frame, [spec.axis]: stepVal});
    return true;
  }

  function onKeyDown(event) {
    if (!root || !current?.vla?.running) return;
    if (event.ctrlKey || event.altKey || event.metaKey) return;
    const tag = document.activeElement?.tagName;
    if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || document.activeElement?.isContentEditable) return;
    const key = window.WB?.shortcuts?.normalizeEvent?.(event) || event.key.toLowerCase();
    if (!key) return;
    const sc = shortcutMap();
    if (key === sc.takeover_toggle) {
      if (event.repeat || pending === "takeover") return;
      event.preventDefault();
      clearHeldTeleop();
      triggerTakeoverToggle();
      return;
    }
    if (current.vla.control_mode !== "manual") return;
    if (key === sc.tier_1 || key === sc.tier_2 || key === sc.tier_3) {
      event.preventDefault();
      teleop.tier = key === sc.tier_1 ? 0 : key === sc.tier_2 ? 1 : 2;
      render();
      return;
    }
    if (key === sc.gripper_open) {
      event.preventDefault();
      void sendManualCartesian({mode: "gripper", gripper: 1});
      return;
    }
    if (key === sc.gripper_close) {
      event.preventDefault();
      void sendManualCartesian({mode: "gripper", gripper: 0});
      return;
    }
    if (key === sc.hold_here) {
      event.preventDefault();
      clearHeldTeleop();
      teleop.absEdited = false;
      void sendManualCartesian({mode: "hold_here"});
      return;
    }
    const matchedAction = Object.keys(teleopActions).find(id => sc[id] === key);
    if (matchedAction) {
      event.preventDefault();
      if (!event.repeat) startHeldTeleop(matchedAction);
    }
  }

  function onKeyUp(event) {
    if (!teleop.held.size) return;
    const key = window.WB?.shortcuts?.normalizeEvent?.(event) || event.key.toLowerCase();
    if (!key) return;
    const sc = shortcutMap();
    const matchedAction = Object.keys(teleopActions).find(id => sc[id] === key);
    if (matchedAction) stopHeldTeleop(matchedAction);
  }

  function fillAbsInputs(pose) {
    if (!pose) return;
    ["x", "y", "z"].forEach((k, idx) => { el("abs-" + k).value = pose.xyz_mm[idx].toFixed(1); });
    ["rx", "ry", "rz"].forEach((k, idx) => { el("abs-" + k).value = pose.rpy_deg[idx].toFixed(1); });
  }

  function mount(container) {
    root = container;
    root.innerHTML = markup();
    el("model").onchange = e => { draft.model = e.target.value; gpuError = ""; render(); };
    el("task").onchange = e => { draft.type = e.target.value; render(); };
    el("custom").oninput = e => { draft.custom = e.target.value; render(); };
    el("targets").onclick = e => {
      if (e.target.dataset.target) { draft.target = e.target.dataset.target; render(); }
    };
    el("arm").onclick = () => void perform("arm", async () => {
      if (current.connected) return window.WB.command("disconnect");
      if (current.joint_preview?.active) await window.WB.command("joint_stop");
      if (current.camera_preview) await window.WB.command("camera_stop");
      await window.WB.command("connect", {mode:"hardware"});
    });
    el("drive").onclick = () => {
      if (current.powered) el("disarm-dialog").showModal();
      else void perform("drive", () => window.WB.command("enable"));
    };
    el("cancel-disarm").onclick = () => el("disarm-dialog").close();
    el("confirm-disarm").onclick = () => {
      el("disarm-dialog").close();
      if (current?.powered && !el("drive").disabled) {
        void perform("drive", () => window.WB.command("disarm", {supported:true}));
      }
    };
    el("teach").onclick = () => void perform("teach", () => current.state === "teaching"
      ? window.WB.command("hold") : window.WB.command("teach", {require_hold:true}));
    el("gripper-open").onclick = () => void perform("gripper-open", () => window.WB.command("gripper", {value: 1}));
    el("gripper-close").onclick = () => void perform("gripper-close", () => window.WB.command("gripper", {value: 0}));
    el("link").onclick = () => void perform("link", async () => {
      gpuError = "";
      await window.WB.command("vla_connect", {server_url:selectedUrl()});
      void refreshGpus();
    });
    el("model-service").onclick = () => void perform("service", () => window.WB.command(
      selectedService()?.owned ? "vla_service_stop" : "vla_service_start", {...config(), gpu_uuid:gpuChoice()}));
    el("gpus").onclick = () => {
      el("gpu-dialog").showModal();
      renderGpuDialog();
      void refreshGpus();
    };
    el("gpu-refresh").onclick = () => void refreshGpus();
    gpuTimer = setInterval(() => {if (!document.hidden) void refreshGpus();}, 5000);
    el("server").onclick = () => void perform("probe", () => window.WB.command("vla_probe", {server_url:selectedUrl(), require_connection:true}));
    el("preview").onclick = () => void perform("preview", () => window.WB.command("vla_preview",
      {config:config(), require_probe:true, require_connection:true}));
    el("clear").onclick = () => void perform("clear", () => window.WB.command("clear_error"));
    el("takeover").onclick = () => triggerTakeoverToggle();
    el("frame-base").onclick = () => { teleop.frame = "base"; render(); };
    el("frame-tool").onclick = () => { teleop.frame = "tool"; render(); };
    el("teleop").addEventListener("click", event => {
      const tierBtn = event.target.closest("[data-tier]");
      if (tierBtn) { teleop.tier = Number(tierBtn.dataset.tier); render(); return; }
    });
    el("teleop").addEventListener("pointerdown", event => {
      const actionBtn = event.target.closest("[data-taction]");
      if (actionBtn) { event.preventDefault(); startHeldTeleop(actionBtn.dataset.taction); }
    });
    el("teleop").addEventListener("pointerup", () => clearHeldTeleop());
    el("teleop").addEventListener("pointercancel", () => clearHeldTeleop());
    el("teleop").addEventListener("pointerleave", () => clearHeldTeleop());
    el("teleop-open").onclick = () => void sendManualCartesian({mode: "gripper", gripper: 1});
    el("teleop-close").onclick = () => void sendManualCartesian({mode: "gripper", gripper: 0});
    el("teleop-hold").onclick = () => { teleop.absEdited = false; void sendManualCartesian({mode: "hold_here"}); };
    for (const k of ["x", "y", "z", "rx", "ry", "rz"]) {
      el("abs-" + k).oninput = () => { teleop.absEdited = true; };
    }
    el("abs-fill").onclick = () => { teleop.absEdited = true; fillAbsInputs(current?.ee_pose); };
    el("abs-go").onclick = () => {
      const vals = {};
      for (const [id, field] of [["x","x_mm"],["y","y_mm"],["z","z_mm"],["rx","rx_deg"],["ry","ry_deg"],["rz","rz_deg"]]) {
        const v = Number(el("abs-" + id).value);
        if (!Number.isFinite(v)) { window.WB.notify("请填写有效的末端坐标与角度数值"); return; }
        vals[field] = v;
      }
      teleop.absEdited = false;
      void sendManualCartesian({mode: "absolute", ...vals});
    };
    el("run").onclick = () => {
      if (active()) return void perform("stop", () => window.WB.command("vla_stop"));
      if (blockingReason() || !previewMatches()) return;
      void perform("start", () => window.WB.command("vla_start", {
        require_probe:true, require_preview:true, require_connection:true, config:config(),
      }));
    };
    document.addEventListener("visibilitychange", refreshCameras);
    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    window.addEventListener("blur", clearHeldTeleop);
    update(window.WB.status);
  }

  function update(status) {
    current = status;
    if (!root) return;
    syncDraft(status?.vla_config);
    render();
    if (selectedConnection()?.connected && selectedConnection().transport === "ssh" && !selectedGpuInfo() && !gpuError) {
      void refreshGpus();
    }
  }

  function leave() {
    clearHeldTeleop();
    document.removeEventListener("visibilitychange", refreshCameras);
    window.removeEventListener("keydown", onKeyDown);
    window.removeEventListener("keyup", onKeyUp);
    window.removeEventListener("blur", clearHeldTeleop);
    for (const controller of streams.values()) controller.abort();
    streams.clear();
    clearInterval(gpuTimer);
    gpuRequest?.abort();
    gpuRequest = null;
    root = null;
  }
  return {mount,update,leave};
})();
