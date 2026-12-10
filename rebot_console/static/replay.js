/* Read-only playback. Each completed seek commits the image pair and telemetry together. */
window.WorkbenchReplay = (() => {
  const base = "/api/monitor/recordings";
  const cameras = [["front", "前视"], ["wrist", "腕部"]];
  const degrees = (value) => Number.isFinite(value) ? (value * 180 / Math.PI).toFixed(1) + "°" : "—";
  const duration = (value) => {
    const tenths = Math.floor(Math.max(0, value || 0) * 10 + 1e-6);
    return Math.floor(tenths / 600) + ":" + String(Math.floor(tenths / 10) % 60).padStart(2, "0") + "." + tenths % 10;
  };
  let active;

  function leave() {
    if (active) active.abort();
    active = null;
  }

  function mount(host) {
    leave();
    const scope = active = new AbortController();
    const { signal } = scope;
    host.innerHTML = `
      <div class="rp-shell">
        <section class="panel rp-picker">
          <div class="rp-picker-row">
            <label for="rp-recording">运行记录</label>
            <select id="rp-recording" disabled aria-label="运行记录"><option>读取中…</option></select>
            <span class="rp-meta muted" data-rp="meta" hidden></span>
            <span class="wb-chip rp-source" data-rp="outcome" hidden></span>
            <button type="button" class="btn" data-rp="refresh">刷新</button>
          </div>
          <div class="rp-exec-row" data-rp="execBar" hidden>
            <span class="rp-exec-title">实机指令回放</span>
            <label class="rp-field"><span>起始</span><input type="number" min="0" step="0.1" value="0" data-rp="startTime" aria-label="起始时间（秒）"><span>s</span></label>
            <label class="rp-field"><span>终止</span><input type="number" min="0.1" step="0.1" value="5" data-rp="endTime" aria-label="终止时间（秒）"><span>s</span></label>
            <button type="button" class="btn primary" data-rp="execStart" disabled>开始回放</button>
            <button type="button" class="btn" data-rp="execStop" hidden>停止并保持</button>
            <span class="rp-exec-hint muted" data-rp="execHint" role="status"></span>
          </div>
        </section>
        <div class="rp-note" role="status" data-rp="pending" hidden>本次推理记录正在写入，当前显示历史记录。</div>
        <div class="rp-note" role="status" data-rp="note" hidden></div>
        <section class="panel rp-empty" data-rp="empty" hidden>
          <h2>暂无运行记录</h2><p class="muted">完成一次推理后，可在这里检查画面、关节反馈和已发送的指令。</p>
        </section>
        <section class="panel rp-player" data-rp="player" aria-label="录像播放器" hidden>
          <div class="rp-cameras">${cameras.map(([key, name]) => `<figure><div class="rp-view" data-view="${key}"><canvas aria-label="${name}回放画面" role="img" hidden></canvas><span class="rp-view-note" role="status" hidden></span></div><figcaption>${name}</figcaption></figure>`).join("")}</div>
          <div class="rp-transport">
            <div class="rp-time"><output data-rp="time"></output><span class="muted" data-rp="frame"></span></div>
            <input type="range" aria-label="回放时间轴" min="0" step="1" value="0" data-rp="seek">
            <div class="rp-buttons">
              <button class="btn" type="button" data-rp="prev">上一帧</button>
              <button class="btn primary rp-play" type="button" data-rp="play">播放</button>
              <button class="btn" type="button" data-rp="next">下一帧</button>
              <select data-rp="speed" aria-label="播放速度"><option value="0.25">0.25×</option><option value="0.5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option></select>
            </div>
          </div>
        </section>
        <section class="panel rp-readings" data-rp="readings" hidden>
          <div class="panel-head rp-head">
            <h2>关节指令与反馈</h2>
            <div class="rp-step-wrap">
              <span class="wb-chip rp-mode-chip" data-rp="sourceBadge" hidden></span>
              <span class="muted" data-rp="step"></span>
            </div>
          </div>
          <div class="rp-segments" data-rp="segments" hidden></div>
          <div class="rp-scroll"><table><thead><tr><th scope="col">角度</th>${Array.from({length:7}, (_, i) => `<th scope="col">J${i+1}</th>`).join("")}</tr></thead><tbody>
          ${[["原始推理","raw_command"],["指令","command"],["反馈","joints"]].map(([label, key]) => `<tr data-joints="${key}"><th scope="row">${label}</th>${"<td>—</td>".repeat(7)}</tr>`).join("")}
          </tbody></table></div>
        </section>
      </div>`;
    const element = (name) => host.querySelector('[data-rp="' + name + '"]');
    const picker = host.querySelector("#rp-recording");
    const surfaces = cameras.map(([key]) => {
      const view = host.querySelector('[data-view="' + key + '"]');
      const canvas = view.querySelector("canvas");
      return {canvas, context:canvas.getContext("2d"), note:view.querySelector(".rp-view-note")};
    });
    let frames = [], entry, target = 0, shown = -1, seekId = 0, loadId = 0, listId = 0;
    let playing = false, chosenByUser = false, timer = 0, refreshTimer = 0, clockStart = 0, timeStart = 0;
    let detailRequest;
    let awaitingRecording;
    let liveStatus = null;
    let execBusy = false;
    let wasRunning = false;
    const date = new Intl.DateTimeFormat("zh-CN", {
      year:"numeric", month:"2-digit", day:"2-digit", hour:"2-digit", minute:"2-digit", second:"2-digit", hour12:false
    });
    const formatDate = (stamp) => Number.isFinite(Date.parse(stamp)) ? date.format(new Date(stamp)) : "";
    const pathOf = (clip) => encodeURIComponent(clip.kind) + "/" + encodeURIComponent(clip.id);

    function note(message) {
      element("note").textContent = message;
      element("note").hidden = !message;
    }

    function pause() {
      playing = false;
      clearTimeout(timer);
      element("play").textContent = "播放";
    }

    function controls() {
      const last = frames.length - 1;
      element("prev").disabled = target <= 0;
      element("next").disabled = target >= last;
      element("play").disabled = last < 1;
      element("seek").disabled = last < 1;
    }

    function schedule() {
      if (!playing || signal.aborted) return;
      if (shown >= frames.length - 1) { pause(); return; }
      const rate = Number(element("speed").value);
      const elapsed = () => timeStart + (performance.now() - clockStart) / 1000 * rate;
      const delay = (frames[shown + 1].time - elapsed()) * 1000 / rate;
      timer = setTimeout(() => {
        let next = shown + 1;
        const now = elapsed();
        while (next + 1 < frames.length && frames[next+1].time <= now) next++;
        void show(next);
      }, Math.max(0, delay));
    }

    async function show(index) {
      const id = ++seekId;
      target = index;
      const frame = frames[index];
      if (!frame) return;
      element("seek").value = index;
      controls();
      const photos = await Promise.all(cameras.map(async ([key, label]) => {
        if (frame.cameras.includes(key)) {
          const img = new Image();
          img.alt = label + "回放画面";
          img.src = base + "/" + pathOf(entry) + "/" + index + "/" + key;
          try { await img.decode(); return img; } catch { /* show the unavailable camera explicitly */ }
        }
        return null;
      }));
      if (signal.aborted || id !== seekId) return;
      shown = index;
      photos.forEach((photo, i) => {
        const {canvas, context, note} = surfaces[i];
        if (photo) {
          if (canvas.width !== photo.naturalWidth || canvas.height !== photo.naturalHeight) {
            canvas.width = photo.naturalWidth;
            canvas.height = photo.naturalHeight;
          }
          context.drawImage(photo, 0, 0);
          canvas.hidden = false;
        } else {
          note.textContent = canvas.hidden ? "此帧无可用画面" : "此帧缺失 · 显示上一帧";
        }
        note.hidden = Boolean(photo);
      });
      for (const prop of ["raw_command", "command", "joints"]) {
        host.querySelectorAll('[data-joints="' + prop + '"] td').forEach((cell, i) => {
          const value = frame[prop]?.[i];
          const gripperCommand = prop === "command" && i === 6 && entry.gripper_command_mode === "open_close";
          cell.textContent = gripperCommand && Number.isFinite(value)
            ? (value === 0 ? "闭合" : "张开")
            : degrees(value);
        });
      }
      element("time").textContent = duration(frame.time) + " / " + duration(frames.at(-1).time);
      element("seek").setAttribute("aria-valuetext", duration(frame.time) + "，第 " + (index+1) + " 帧");
      element("frame").textContent = (index+1) + " / " + frames.length + " 帧";
      element("step").textContent = frame.step == null ? "" : "执行步 " + frame.step;
      const badge = element("sourceBadge");
      if (frame.control_source === "manual") {
        badge.textContent = "手动接管";
        badge.dataset.source = "manual";
        badge.hidden = false;
      } else if (frame.control_source === "policy_wait") {
        badge.textContent = "同步等待";
        badge.dataset.source = "policy_wait";
        badge.hidden = false;
      } else if (frame.control_source === "policy") {
        badge.textContent = "模型推理";
        badge.dataset.source = "policy";
        badge.hidden = false;
      } else {
        badge.hidden = true;
      }
      schedule();
    }

    async function getJSON(path, requestSignal) {
      const response = await fetch(path, {cache:"no-store", signal:requestSignal});
      const result = await response.json();
      if (!response.ok || !result.ok) throw new Error(result.error || "无法读取运行记录");
      return result;
    }

    async function loadClip() {
      const id = ++loadId;
      ++seekId;
      pause();
      detailRequest?.abort();
      detailRequest = new AbortController();
      for (const name of ["player","readings","empty","meta","outcome","execBar","segments"]) element(name).hidden = true;
      frames = [];
      entry = null;
      for (const {canvas, note} of surfaces) {
        canvas.hidden = true;
        note.hidden = true;
      }
      if (!picker.value) return;
      note("正在读取记录…");
      try {
        const result = await getJSON(base + "/" + picker.value, detailRequest.signal);
        if (id !== loadId || signal.aborted) return;
        frames = result.frames;
        entry = result.recording;
        const messages = [];
        if (entry.phase === "error") messages.push(entry.reason || "本次推理异常结束");
        if (entry.phase === "partial") messages.push("这次记录尚未封存，仅显示已写入的帧。");
        if (entry.missing_images) messages.push(entry.missing_images + " 帧缺少相机画面");
        if (!frames.length) { note(messages.concat("此记录没有可读帧。").join(" · ")); return; }
        if (!frames.some((f) => f.command)) messages.push("此记录没有已发送的关节指令。");
        note(messages.join(" · "));
        element("meta").textContent = entry.model || "";
        element("meta").hidden = !entry.model;
        const outcome = {completed:"运行结束", holding:"停止保持", error:"异常结束", partial:"部分记录"}[entry.phase];
        element("outcome").textContent = outcome || "";
        element("outcome").hidden = !outcome;
        element("seek").max = frames.length - 1;
        const maxTime = frames.at(-1)?.time || 0;
        const endMax = Math.ceil(maxTime * 10) / 10;
        const startInput = element("startTime");
        const endInput = element("endTime");
        startInput.max = String(endMax);
        endInput.max = String(endMax);
        startInput.value = "0";
        endInput.value = String(endMax);
        shown = -1;
        await show(0);
        if (id !== loadId || signal.aborted) return;
        const segHost = element("segments");
        const segs = Array.isArray(entry.mode_segments) ? entry.mode_segments : [];
        if (segs.length > 1 || entry.manual_frame_count > 0 || entry.wait_frame_count > 0) {
          segHost.replaceChildren();
          const titleSpan = document.createElement("span");
          titleSpan.className = "rp-seg-label muted";
          titleSpan.textContent = "控制分段（点击跳转起点）：";
          segHost.append(titleSpan);
          segs.forEach((seg) => {
            const btn = document.createElement("button");
            btn.type = "button";
            btn.className = "btn rp-seg-pill";
            btn.dataset.source = seg.source;
            const name = seg.source === "manual" ? "手动接管" : seg.source === "policy_wait" ? "同步等待" : "模型推理";
            btn.textContent = `${name} · 步 ${seg.start_step}–${seg.end_step} (${seg.start_time.toFixed(1)}–${seg.end_time.toFixed(1)}s)`;
            btn.onclick = () => {
              pause();
              const idx = frames.findIndex((f) => f.step === seg.start_step);
              if (idx >= 0) void show(idx);
            };
            segHost.append(btn);
          });
          segHost.hidden = false;
        } else {
          segHost.hidden = true;
        }
        for (const name of ["player","readings","execBar"]) element(name).hidden = false;
        renderExecState();
      } catch (error) {
        if (id === loadId && !signal.aborted && error.name !== "AbortError") note(error.message);
      }
    }

    async function refresh(auto = false) {
      const id = ++listId;
      clearTimeout(refreshTimer);
      element("refresh").disabled = true;
      try {
        const result = await getJSON(base, signal);
        if (signal.aborted || id !== listId) return;
        const previous = picker.value;
        const records = result.recordings;
        element("pending").hidden = !(result.pending && records.length && !result.recording_error);
        if (result.pending_id) awaitingRecording = result.pending_id;
        picker.replaceChildren(...records.map((clip) => new Option(
          [formatDate(clip.date), clip.label, clip.title].join(" · "), pathOf(clip)
        )));
        picker.disabled = !records.length;
        if (!records.length) {
          picker.add(new Option("暂无记录", ""));
          await loadClip();
          element("empty").hidden = false;
          note(result.recording_error || (result.pending ? "本次推理记录正在写入。" : ""));
        } else {
          const keep = records.some((clip) => pathOf(clip) === previous);
          const justSaved = records.find((clip) => clip.kind === "rollout" && clip.id === awaitingRecording);
          const latest = justSaved || records.find((clip) => clip.label === "实机推理" || clip.kind === "run")
            || records.find((clip) => clip.kind === "rollout") || records[0];
          picker.value = keep && chosenByUser ? previous : pathOf(latest);
          if (justSaved) awaitingRecording = null;
          if (!auto || picker.value !== previous || !entry) await loadClip();
          if (result.recording_error && !signal.aborted) note("记录写入失败 · " + result.recording_error);
        }
        if (result.pending && !signal.aborted) refreshTimer = setTimeout(() => refresh(true), 1200);
      } catch (error) {
        if (!signal.aborted && id === listId) note("读取记录失败 · " + error.message);
      } finally {
        if (!signal.aborted && id === listId) element("refresh").disabled = false;
      }
    }

    function play() {
      if (!frames.length) return;
      clearTimeout(timer);
      const index = shown >= frames.length - 1 || shown < 0 ? 0 : shown;
      timeStart = frames[index].time;
      clockStart = performance.now();
      playing = true;
      element("play").textContent = "暂停";
      void show(index);
    }

    function renderExecState() {
      const bar = element("execBar");
      if (!bar || bar.hidden || !entry) return;
      const startBtn = element("execStart");
      const stopBtn = element("execStop");
      const startInput = element("startTime");
      const endInput = element("endTime");
      const hint = element("execHint");
      const vla = liveStatus?.vla;
      const running = Boolean(vla?.running || liveStatus?.state === "policy");
      const supportedKind = entry.kind === "rollout" || entry.kind === "episode";
      const hasCommands = entry.kind === "episode"
        ? frames.some((f) => Boolean(f.joints))
        : frames.some((f) => Boolean(f.command));
      const camsReady = Boolean(liveStatus?.cameras?.front?.connected && liveStatus?.cameras?.wrist?.connected);

      let reason = "";
      if (!window.WB?.online || !liveStatus) reason = "等待控制台连接";
      else if (!supportedKind) reason = "仅支持回放推理记录或示教采集片段";
      else if (!hasCommands) reason = "此记录不含可回放的指令角度";
      else if (running) reason = "";
      else if (!liveStatus.connected) reason = "请先在工作台连接机械臂";
      else if (!liveStatus.powered || liveStatus.state !== "hold") reason = "请先使能并进入保持状态";
      else if (!camsReady) reason = "需要前视与腕部两路相机在线";

      startBtn.disabled = execBusy || running || Boolean(reason);
      stopBtn.hidden = !running;
      stopBtn.disabled = execBusy;
      startInput.disabled = execBusy || running || !supportedKind;
      endInput.disabled = execBusy || running || !supportedKind;

      if (running) {
        const total = vla?.chunk_size ? " / " + vla.chunk_size : "";
        hint.textContent = "回放执行中 · 第 " + (vla?.step ?? 0) + total + " 步（结束后自动保持）";
      } else if (reason) {
        hint.textContent = reason;
      } else {
        hint.textContent = "按截幅后指令回放：自动平滑回到起始第一帧，结束后自动保持";
      }
    }

    async function startReplayExec() {
      if (!entry || execBusy) return;
      const startTime = Number(element("startTime").value);
      const endTime = Number(element("endTime").value);
      if (!Number.isFinite(startTime) || !Number.isFinite(endTime) || startTime < 0 || endTime <= startTime) {
        window.WB?.notify?.("请填写有效的起始与终止时间（终止需大于起始）");
        return;
      }
      execBusy = true;
      renderExecState();
      try {
        await window.WB.command("replay_recording_start", {
          kind: entry.kind,
          id: entry.id,
          start_time: startTime,
          end_time: endTime,
        });
        window.WB?.notify?.("已开始指令回放：先平滑回到起始帧，结束后自动保持");
      } catch (error) {
        window.WB?.notify?.(error.message || "启动回放失败");
      } finally {
        execBusy = false;
        renderExecState();
      }
    }

    async function stopReplayExec() {
      if (execBusy) return;
      execBusy = true;
      renderExecState();
      try {
        await window.WB.command("vla_stop");
        window.WB?.notify?.("已停止回放并切入保持状态");
      } catch (error) {
        window.WB?.notify?.(error.message || "停止回放失败");
      } finally {
        execBusy = false;
        renderExecState();
      }
    }

    function update(status) {
      liveStatus = status;
      const running = Boolean(status?.vla?.running || status?.state === "policy");
      if (wasRunning && !running && status?.vla) {
        if (status.vla.phase === "completed") window.WB?.notify?.("回放完成，已自动切入保持状态");
        else if (status.vla.phase === "error" && status.vla.error) window.WB?.notify?.("回放中止：" + status.vla.error);
      }
      wasRunning = running;
      renderExecState();
    }

    picker.onchange = () => { chosenByUser = true; void loadClip(); };
    element("refresh").onclick = () => refresh();
    element("execStart").onclick = () => void startReplayExec();
    element("execStop").onclick = () => void stopReplayExec();
    element("prev").onclick = () => { pause(); void show(Math.max(0, target-1)); };
    element("next").onclick = () => { pause(); void show(Math.min(frames.length-1, target+1)); };
    element("play").onclick = () => playing ? pause() : play();
    element("speed").onchange = () => { if (playing) play(); };
    element("seek").oninput = (event) => { pause(); void show(Number(event.target.value)); };
    scope.update = update;
    signal.addEventListener("abort", () => {
      clearTimeout(timer);
      clearTimeout(refreshTimer);
      detailRequest?.abort();
    }, {once:true});
    return refresh();
  }

  function update(status) {
    active?.update?.(status);
  }

  return {mount, leave, update};
})();
