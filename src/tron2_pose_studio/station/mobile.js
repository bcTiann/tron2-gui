mobilePanel = (() => {
  const panel = document.createElement("section");
  panel.id = "platformPanel";
  panel.setAttribute("aria-label", "底盘与升降 / Mobile platform");
  const tab = document.createElement("button");
  tab.id = "platformTab";
  tab.innerHTML = bi("移动平台|Mobile");
  tab.classList.add("active");
  tab.setAttribute("aria-expanded", "true");
  get("sourceBox").before(tab);
  const pad = [
    ["↶", "左转", "Turn left", 0,0,1], ["↑", "前进", "Forward", 1,0,0], ["↷", "右转", "Turn right", 0,0,-1],
    ["←", "左移", "Left", 0,1,0], ["■", "停止", "Stop base"], ["→", "右移", "Right", 0,-1,0],
    null, ["↓", "后退", "Back", -1,0,0], null,
  ];
  panel.innerHTML = [
    '<div class="pfRow"><b>移动平台 <small>Mobile</small></b><button id="pfClose" aria-label="收起 Collapse">×</button></div>',
    '<div class="pfRow"><span id="pfMode"></span><button id="pfAccess" disabled></button></div>',
    '<div id="pfMessage" role="status"></div>',
    '<div class="pfGroup"><div class="pfRow"><b>底盘 <small>Chassis</small></b><span id="pfBase"></span></div>',
    '<div class="pfStats"><div>纵向 · m/s<output id="pfVX">—</output></div><div>横摆 · rad/s<output id="pfYaw">—</output></div></div>',
    '<label class="pfRow">比例 · Ratio<input type="range" id="pfScale" min="5" max="100" step="5" value="20"><output id="pfRatio">20%</output></label>',
    '<div id="pfPad">',
    ...pad.map((p, i) => p ? '<button data-dir="'+i+'" title="'+p[2]+'" aria-label="'+p[1]+' '+p[2]+'"><i>'+p[0]+'</i>'+p[1]+'</button>' : '<span></span>'),
    '</div><p id="pfHint">按住移动，松开发零速 · Hold to move</p>',
    '<details><summary>组合输入 · X / Y / Yaw</summary><div class="pfVector">',
    ...["x","y","yaw"].map(k=>'<label>'+k+'<input type="number" min="-1" max="1" step="any" value="0" id="pf'+k+'"></label>'),
    '</div><button id="pfCustom">按住发送比例 · Hold</button></details></div>',
    '<div class="pfGroup"><div class="pfRow"><b>升降柱 <small>Lift</small></b><span id="pfLift"></span></div>',
    '<div class="pfRow"><output id="pfHeight">—</output><span id="pfSpeed">—</span></div><div class="pfTrack"><div></div></div>',
    '<div id="pfKinds"><button data-kind="position" class="active">位置 · mm</button><button data-kind="velocity">速度 · mm/s</button></div>',
    '<div class="pfVector"><label><span id="pfUnit">高度 · Position</span><input id="pfTarget" type="number" step="any" required placeholder="mm"></label>',
    '<label>时长 · ms<input id="pfTime" type="number" min="0" max="2147483647" step="1" required value="2000"></label></div>',
    '<button id="pfSend" disabled>确认升降参数 · Review</button>',
    '<p id="pfNote">位置模式下，0 ms 表示最快到达</p></div>',
  ].join("");
  host.append(panel);
  const dirs = all("#pfPad button, #pfCustom");
  const mode = get("pfMode"), access = get("pfAccess"), target = get("pfTarget"), duration = get("pfTime");
  const scale = get("pfScale"), submit = get("pfSend"), note = get("pfNote");
  const stopKey = panel.querySelector('[data-dir="4"]');
  const opts = {signal:lifecycle.signal};
  let kind = "position", source, held, timer, pending, review;
  const sendOp = (op, serial, data) => send("mobile", {op, serial, data, sent:Date.now()});
  const fmt = (n, digits=1) => Number.isFinite(n) ? n.toFixed(digits) : "—";
  function release() {
    if (!held) return;
    clearInterval(timer);
    held.classList.remove("held");
    held = null;
    sendOp("release");
  }
  function cancelInput() {
    release();
    review = pending = null;
    if (source?.mobile?.control) sendOp("cancel");
  }
  function toggle() {
    if (!panel.hidden) cancelInput();
    panel.hidden = !panel.hidden;
    if (!panel.hidden) get("info").hidden = true;
    tab.classList.toggle("active", !panel.hidden);
    tab.setAttribute("aria-expanded", String(!panel.hidden));
  }
  // The route details and the platform share the left side of the viewport.
  get("info").hidden = true;
  get("indicator").addEventListener("click", () => {
    if (!panel.hidden) toggle();
  }, opts);
  tab.onclick = get("pfClose").onclick = toggle;
  access.onclick = () => {
    if (source.current === "none") send("switch","robot");
  };
  function reset() {
    review = null;
    if (source) draw(source);
  }
  for (const b of all("#pfKinds button")) b.onclick = () => {
    if (kind === b.dataset.kind) return;
    kind = b.dataset.kind;
    for (const el of all("#pfKinds button")) el.classList.toggle("active", el===b);
    const abs = kind === "position";
    get("pfUnit").textContent = abs ? "高度 · Position" : "速度 · Velocity";
    target.value = "";
    target.placeholder = abs ? "mm" : "± mm/s";
    duration.min = abs ? "0" : "1";
    reset();
  };
  for (const el of [target, duration, scale, ...all("#pfx, #pfy, #pfyaw")]) el.oninput = reset;
  submit.onclick = () => {
    const c = source.mobile.control;
    if (submit.disabled || !target.reportValidity() || !duration.reportValidity()) return;
    const data = {[kind]:target.valueAsNumber, duration:duration.valueAsNumber};
    if (!review) {
      review = data;
    } else if (JSON.stringify(review) === JSON.stringify(data)) {
      pending = c.serial + 1;
      sendOp(kind, pending, data);
      target.value = "";
      review = null;
    }
    draw(source);
  };
  function vector(b) {
    if (b === get("pfCustom")) return ["x","y","yaw"].map(k=>get("pf"+k).valueAsNumber);
    return pad[b.dataset.dir].slice(3).map(n=>n*scale.value/100);
  }
  for (const b of dirs) {
    b.oncontextmenu = e => e.preventDefault();
    b.onpointerdown = e => {
      if (e.button !== 0 || b.disabled) return;
      e.preventDefault();
      if (b === stopKey) { release(); sendOp("stop"); return; }
      if (held || pending || !e.isPrimary) return;
      const [x,y,yaw] = vector(b);
      const serial = source.mobile.control.serial + 1;
      b.setPointerCapture(e.pointerId);
      held = b;
      submit.disabled = true;
      b.classList.add("held");
      sendOp("drive", serial, {x,y,yaw});
      timer = setInterval(()=>sendOp("renew", serial), 60);
    };
    b.onpointerup = b.onpointercancel = b.onlostpointercapture = () => { if (held === b) release(); };
  }
  stopKey.onclick = e=>{ if(e.detail===0) sendOp("stop"); };
  for (const ev of ["blur","pagehide"]) window.addEventListener(ev, cancelInput, opts);
  window.addEventListener("keydown", e=>{ if(e.key==="Escape") cancelInput(); }, {...opts,capture:true});
  document.addEventListener("visibilitychange", ()=>{ if(document.hidden) cancelInput(); }, opts);
  lifecycle.signal.addEventListener("abort",cancelInput);
  const results = {
    accepted:"已收到升降回执，请核对高度 · Accepted",
    stale:"反馈或操作已过期 · Stale",
    unknown:"未确认指令结果，请检查设备 · No reply",
    stopUnknown:"未确认底盘停止，请立即检查设备 · Check base",
    invalid:"参数无效 · Invalid input", travel:"超出设备行程 · Out of travel", duration:"时长无效 · Invalid duration",
  };
  let layoutSet = false;
  function draw(d) {
    if (!layoutSet && d.cameraAvailable && d.current === "robot") {
      layoutSet = true;
      if (!held && !panel.hidden) {
        panel.hidden = true;
        tab.classList.remove("active");
        tab.setAttribute("aria-expanded", "false");
      }
    }
    if (d.generation !== source?.generation) {
      release();
      review = pending = null;
      target.value = "";
    }
    source = d;
    const m = d.mobile || {}, c = m.control || {};
    const connected = d.current === "robot", active = connected && c.ready && !c.armBusy;
    const base = m.base?.status === "ok" && m.base, lift = m.lift?.status === "ok" && m.lift;
    if (!active || !base) release();
    if (!active) review = pending = null;
    if (pending && c.serial >= pending) pending = null;
    const idle = active && !c.driving && !c.lifting && !pending;
    mode.textContent = !d.robotAvailable ? "离线预览 · Offline" : !connected ? "未连接 · Offline" :
      c.armBusy ? "上身操作中 · Busy" : m.unavailable ? "等待反馈 · Waiting" : !m.control ? "只读 · Read only" :
      c.viewers > 1 ? "请只保留一个控制页面 · Close duplicate tabs (" + c.viewers + ")" :
      c.mode==="unknown" ? "主控状态读取失败 · Status unavailable" :
      c.mode==="not_dev" ? "需上层开发者模式 · High Level Dev required" : !c.ready ? "检查设备 · Checking" :
      "已连接 · Connected";
    mode.classList.toggle("lit", !!active);
    access.hidden = !d.robotAvailable || connected;
    access.disabled = connected || d.busy;
    access.textContent = "连接真机 · Connect";
    const msg = get("pfMessage");
    msg.textContent = c.lifting ? "等待升降回执 · Pending" : results[c.result] || c.result || "";
    msg.hidden = !msg.textContent;
    get("pfBase").textContent = c.driving ? "发送中 · Active" : base ? "反馈 · Live" : "—";
    get("pfVX").textContent = fmt(base?.vx,3);
    get("pfYaw").textContent = fmt(base?.wz,3);
    scale.disabled = !!held;
    get("pfRatio").textContent = scale.value + "%";
    get("pfHint").textContent = +scale.value < 20 ? "默认纯横移需 ≥ 20% · Lateral ≥ 20%" : "按住移动，松开发零速 · Hold to move";
    for (const b of dirs) {
      if (b === stopKey) { b.disabled = !active || c.lifting || !!pending; continue; }
      const xyz = vector(b);
      b.disabled = !active || !base || (!idle && held !== b) || !!review ||
        xyz.some(n=>!Number.isFinite(n) || Math.abs(n)>1) || xyz.every(n=>n===0);
    }
    const liftStatus = {empty:"无数据 · No data", stale:"已过期 · Stale", timeout:"超时 · Timeout",
      invalid:"数据无效 · Invalid", rejected:"请求被拒 · Rejected", lost:"连接中断 · Lost"};
    get("pfLift").textContent = ({upper:"上限 · Upper",lower:"下限 · Lower"})[lift?.limit] ||
      (lift ? "反馈 · Live" : liftStatus[m.lift?.status] || "—");
    get("pfHeight").textContent = fmt(lift?.mm) + (lift?.travel ? " / "+lift.travel : "") + " mm";
    get("pfSpeed").textContent = fmt(lift?.velocity) + " mm/s";
    panel.querySelector(".pfTrack div").style.width = (lift?.travel ? 100*lift.mm/lift.travel : 0)+"%";
    const abs = kind === "position";
    target.min = abs ? "0" : "";
    target.max = abs && lift?.travel ? String(lift.travel) : "";
    if (!idle || !lift) review = null;
    submit.disabled = !idle || !lift || !!held || (abs && !lift.travel) || !target.validity.valid || !duration.validity.valid;
    submit.textContent = review ? "发送 " + review[kind] + (abs ? " mm" : " mm/s") + " · " +
        (review.duration || "最快") + (review.duration ? " ms" : "") : "确认升降参数 · Review";
    submit.classList.toggle("review",!!review);
    note.textContent = connected && !lift && m.lift?.status ? "升降高度未知，请核对实际净空 · Check lift clearance" :
      review ? "断开后，已发送的升降仍可能执行。再次点击发送。Lift may continue after disconnect." :
      abs ? "0 ms 表示最快到达 · 0 ms = fastest" : "有符号速度，时长须大于 0 · Signed speed";
  }
  return {draw, disconnect(){ cancelInput(); draw({current:"none"}); }};
})();
