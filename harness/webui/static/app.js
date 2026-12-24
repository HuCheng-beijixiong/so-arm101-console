"use strict";
const $ = (id) => document.getElementById(id);
const JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"];
let lastStatus = null;
let renderedMsgId = 0;
let renderedPlanKey = "";
let camStreaming = false;
let camSwitching = false;
let lastCamListKey = "";
let lastCamSelected = "";
let modalStep = 0;

async function api(path, body) {
  const opt = body === undefined ? {} : {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
  };
  const r = await fetch(path, opt);
  let data = {};
  try { data = await r.json(); } catch (e) { /* ignore */ }
  if (!r.ok || data.ok === false) throw new Error(data.error || `请求失败 (${r.status})`);
  return data;
}

let toastTimer = null;
function toast(text) {
  const t = $("toast");
  t.textContent = text;
  t.classList.remove("hidden");
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.add("hidden"), 3000);
}

// ---------------- 渲染 ----------------
function renderTop(st) {
  const mb = $("modeBadge");
  mb.textContent = st.mode === "mock" ? "模拟机械臂" : "真机（会动！）";
  mb.className = "badge " + (st.mode === "mock" ? "mock" : "real");
  $("llmBadge").textContent = "模型：" + st.llm_model + (st.llm_error ? "（未配置）" : "");
  const bb = $("busyBadge");
  if (st.busy) { bb.textContent = st.busy_label + "…"; bb.classList.remove("hidden"); }
  else bb.classList.add("hidden");
}

function renderEe(st) {
  const p = st.ee_position_cm;
  if (!p || p.length < 3) {
    $("eeXyz").textContent = "X –　Y –　Z – cm";
    return;
  }
  $("eeXyz").textContent = `X ${Number(p[0]).toFixed(2)}　Y ${Number(p[1]).toFixed(2)}　Z ${Number(p[2]).toFixed(2)} cm`;
}

function renderHandEye(st) {
  const he = st.hand_eye || {};
  const badge = $("heBadge");
  const box = $("heStatus");
  if (he.calibrated) {
    badge.textContent = "已标定";
    const rms = he.reprojection_error_mm == null ? "–" : Number(he.reprojection_error_mm).toFixed(2);
    const live = (he.live_width && he.live_height) ? ` · 当前画面 ${he.live_width}×${he.live_height}` : "";
    box.textContent = `已标定 · RMS ${rms} mm · 分辨率 ${he.resolution || (he.frame_width + "×" + he.frame_height)}${live}`;
  } else {
    badge.textContent = "未标定";
    box.textContent = he.error || "尚未加载九点标定。可点“开始九点标定”，或粘贴 calibrate_tool 结果后导入。";
  }
  const resetBtn = $("heResetBtn");
  if (resetBtn) resetBtn.classList.toggle("hidden", !he.has_user_override);
  renderCalLive(st);
}

function renderCalLive(st) {
  const fkEl = $("calFk");
  if (fkEl) {
    const p = st.ee_position_cm;
    if (!p || p.length < 3) fkEl.textContent = "X –　Y –　Z – mm";
    else fkEl.textContent = `X ${(Number(p[0]) * 10).toFixed(1)}　Y ${(Number(p[1]) * 10).toFixed(1)}　Z ${(Number(p[2]) * 10).toFixed(1)} mm`;
  }
  const tq = st.torque || (st.hand_eye && st.hand_eye.torque) || {};
  const tqEl = $("calTorqueState");
  if (tqEl) {
    if (tq.enabled === false) tqEl.textContent = "力矩：已释放，可手动搬动";
    else tqEl.textContent = tq.mock ? "力矩：模拟模式（保持）" : "力矩：保持";
  }
}

function renderJoints(st) {
  const tb = $("jointTable").querySelector("tbody");
  let html = "";
  for (const j of JOINTS) {
    const v = st.joints[j];
    const s = st.start_pose[j];
    const [lo, hi] = st.limits[j] || [-180, 180];
    const elo = Math.min(lo, s ?? lo), ehi = Math.max(hi, s ?? hi);
    const pct = (x) => Math.max(0, Math.min(100, ((x - elo) / (ehi - elo || 1)) * 100));
    const p = pct(v), ps = pct(s ?? v);
    const unit = j === "gripper" ? "" : "°";
    html += `<tr><td>${st.joint_labels[j]}<div class="small muted">${j}</div></td>
      <td style="width:90px"><div class="bar"><i style="left:0;width:${p}%"></i><b style="left:${ps}%"></b></div></td>
      <td class="val">${v === undefined ? "–" : v.toFixed(1) + unit}</td>
      <td class="start">起点 ${s === undefined ? "–" : s.toFixed(1) + unit}</td></tr>`;
  }
  tb.innerHTML = html;
}

function renderMode(st) {
  $("mockModeBtn").className = "seg" + (st.mode === "mock" ? " active" : "");
  $("realModeBtn").className = "seg real" + (st.mode === "real" ? " active" : "");
  $("modeDesc").textContent = st.mode === "mock"
    ? "模拟模式：只在电脑里计算，不会连接真机。"
    : "真机模式：点“执行”后机械臂会真的动。注意周围安全。";
  const busy = !!st.busy;
  $("homeBtn").disabled = busy || st.closing;
  $("sendBtn").disabled = busy || st.closing;
  $("mockModeBtn").disabled = busy || st.closing;
  $("realModeBtn").disabled = busy || st.closing;
}

function renderChat(st) {
  const chat = $("chat");
  let added = false;
  const atBottom = chat.scrollHeight - chat.scrollTop - chat.clientHeight < 60;
  for (const m of st.messages) {
    if (m.id <= renderedMsgId) continue;
    renderedMsgId = m.id;
    const div = document.createElement("div");
    div.className = "msg " + m.role;
    const who = { user: "我", assistant: "大模型", system: "系统", warn: "注意", error: "错误" }[m.role] || m.role;
    div.innerHTML = `<span class="meta"></span><span class="txt"></span>`;
    div.querySelector(".meta").textContent = `${who} · ${m.time}` + (m.with_image ? " · 带摄像头画面" : "");
    div.querySelector(".txt").textContent = m.text;
    chat.appendChild(div);
    added = true;
  }
  if (added && atBottom) chat.scrollTop = chat.scrollHeight;
}

function fmtDelta(c) {
  const sign = c.delta > 0 ? "+" : "";
  return `${sign}${c.delta}${c.unit}`;
}

function renderPlan(st) {
  const box = $("planBox");
  const pend = st.pending_plan;
  const executing = st.busy === "executing";
  const key = JSON.stringify([pend && pend.id, st.progress, executing]);
  if (key === renderedPlanKey) return;
  renderedPlanKey = key;
  if (!pend) {
    if (lastPlanSteps) {
      // 执行中/执行后：pending 已被取走，用缓存的步骤显示
    } else {
      box.innerHTML = `<div class="empty">大模型给出计划后会显示在这里。<br>执行前需要你点“执行”确认。</div>`;
      $("planState").textContent = "暂无";
      $("planActions").classList.add("hidden");
      return;
    }
  }
  const steps = pend ? pend.steps : lastPlanSteps;
  const warnings = pend ? pend.warnings : (lastPlanWarnings || []);
  const total = pend ? pend.total_duration_s : lastPlanTotal;
  if (pend) { lastPlanSteps = pend.steps; lastPlanWarnings = pend.warnings; lastPlanTotal = pend.total_duration_s; }
  let html = `<ol class="steps">`;
  for (const s of steps) {
    let cls = "";
    if (st.progress) {
      if (s.index < st.progress.current) cls = "done";
      else if (s.index === st.progress.current) cls = "current";
    }
    const chg = s.changes.length
      ? s.changes.map(c => `<div class="chg"><span>${c.label}</span><span><span class="d ${c.delta > 0 ? "pos" : "neg"}">${fmtDelta(c)}</span> <span class="muted">(${c.from} → ${c.to})</span></span></div>`).join("")
      : `<div class="chg muted">${s.type === "wait" ? "原地等待" : "无变化"}</div>`;
    const sum = s.summary ? `<div class="chg ee-summary">${escapeHtml(s.summary)}</div>` : "";
    html += `<li class="${cls}"><div class="step-head"><span>${s.index}. ${s.label}</span><span class="muted">用时 ${s.duration_s}s</span></div>${sum}${chg}</li>`;
  }
  html += `</ol>`;
  if (warnings.length) {
    html += `<div class="warnings"><b>校正：</b>` + warnings.map(w => `<div>${escapeHtml(w)}</div>`).join("") + `</div>`;
  }
  html += `<div class="total">预计总用时 <b>${total}s</b>${st.mode === "real" ? "　<span style='color:#b91c1c;font-weight:700'>真机模式，执行会让机械臂动</span>" : "　（模拟机械臂）"}</div>`;
  box.innerHTML = html;
  if (pend) {
    $("planState").textContent = "等待确认";
    $("planActions").classList.remove("hidden");
  } else if (executing) {
    $("planState").textContent = st.progress ? `执行中 ${st.progress.current}/${st.progress.total}` : "执行中";
    $("planActions").classList.add("hidden");
  } else {
    $("planState").textContent = "上一个计划";
    $("planActions").classList.add("hidden");
  }
}
let lastPlanSteps = null, lastPlanWarnings = null, lastPlanTotal = null;

function escapeHtml(s) {
  return String(s).replace(/[&<>"']/g, c => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
}

function fillCameraSelect(cameras, selected) {
  const sel = $("camSelect");
  const key = JSON.stringify((cameras || []).map(c => [c.id, c.label]));
  if (key === lastCamListKey && sel.options.length) {
    if (selected && sel.value !== selected) {
      const has = Array.from(sel.options).some(o => o.value === selected);
      if (!has) {
        const o = document.createElement("option");
        o.value = selected;
        o.textContent = selected + "（当前配置）";
        sel.appendChild(o);
      }
      sel.value = selected;
    }
    lastCamSelected = selected || sel.value;
    return;
  }
  lastCamListKey = key;
  sel.innerHTML = "";
  if (!cameras || !cameras.length) {
    const o = document.createElement("option");
    o.value = selected || "";
    o.textContent = selected ? (selected + "（未检测到可用摄像头）") : "未检测到摄像头";
    sel.appendChild(o);
    lastCamSelected = o.value;
    return;
  }
  let found = false;
  for (const c of cameras) {
    const o = document.createElement("option");
    o.value = c.id;
    o.textContent = c.label || c.name || c.id;
    if (c.id === selected || c.path === selected || String(c.index) === String(selected) || c.by_id === selected) {
      o.selected = true;
      found = true;
    }
    sel.appendChild(o);
  }
  if (!found && selected) {
    const o = document.createElement("option");
    o.value = selected;
    o.textContent = selected + "（当前配置）";
    o.selected = true;
    sel.appendChild(o);
  }
  lastCamSelected = selected || sel.value;
}

async function loadCameras() {
  try {
    const d = await api("/api/cameras");
    fillCameraSelect(d.cameras || [], d.selected || d.device || "");
  } catch (err) {
    toast("读取摄像头列表失败：" + err.message);
  }
}

function renderCamera(st) {
  $("camToggle").checked = st.camera_enabled;
  $("camToggleLabel").textContent = st.camera_enabled ? "开" : "关";
  $("camDevice").textContent = "设备：" + (st.camera.device || "");
  const img = $("camImg"), msg = $("camMsg");
  if (camSwitching) {
    if (camStreaming) { img.removeAttribute("src"); camStreaming = false; }
    msg.classList.remove("hidden");
    msg.textContent = "正在切换摄像头…";
    $("camHint").textContent = "";
    return;
  }
  if (st.camera_enabled && st.camera.ok) {
    if (!camStreaming) { img.src = "/api/camera.mjpg?t=" + Date.now(); camStreaming = true; }
    msg.classList.add("hidden");
  } else {
    if (camStreaming) { img.removeAttribute("src"); camStreaming = false; }
    msg.classList.remove("hidden");
    msg.textContent = !st.camera_enabled ? "摄像头已关闭" : (st.camera.error || "正在打开摄像头…");
  }
  $("camHint").textContent = st.camera_enabled && st.camera.hint ? st.camera.hint : "";
}

function render(st) {
  lastStatus = st;
  renderTop(st);
  renderEe(st);
  renderJoints(st);
  renderHandEye(st);
  renderMode(st);
  renderChat(st);
  renderPlan(st);
  renderCamera(st);
  if (st.closing) toast("控制台正在关闭…");
}

async function poll() {
  try {
    const st = await api("/api/status");
    render(st);
    connected = true;
  } catch (e) {
    if (connected) toast("与后端失去连接");
    connected = false;
  }
}
let connected = true;

// ---------------- 交互 ----------------
$("chatForm").addEventListener("submit", async (e) => {
  e.preventDefault();
  const text = $("chatText").value.trim();
  if (!text) return;
  try {
    await api("/api/chat", { text });
    $("chatText").value = "";
  } catch (err) { toast(err.message); }
  poll();
});

$("execBtn").addEventListener("click", async () => {
  const pend = lastStatus && lastStatus.pending_plan;
  if (!pend) return;
  try { await api("/api/execute", { plan_id: pend.id }); } catch (err) { toast(err.message); }
  poll();
});
$("cancelBtn").addEventListener("click", async () => {
  const pend = lastStatus && lastStatus.pending_plan;
  if (!pend) return;
  try { await api("/api/cancel", { plan_id: pend.id }); } catch (err) { toast(err.message); }
  lastPlanSteps = null;
  renderedPlanKey = "";
  poll();
});

$("stopBtn").addEventListener("click", async () => {
  try { await api("/api/stop", {}); } catch (err) { toast(err.message); }
  poll();
});
document.addEventListener("keydown", (e) => {
  if (e.key === "Escape") {
    if (!$("apiModal").classList.contains("hidden")) { closeApiModal(); return; }  // 先关 API 设置面板
    if ($("calModal") && !$("calModal").classList.contains("hidden")) { closeCalModal(); return; }
    $("stopBtn").click();  // Esc = 停止
  }
});

$("homeBtn").addEventListener("click", async () => {
  try { await api("/api/home", {}); } catch (err) { toast(err.message); }
  poll();
});

$("heImportBtn").addEventListener("click", async () => {
  const text = $("hePaste").value.trim();
  if (!text) { toast("请先粘贴 calibrate_tool 的标定结果"); return; }
  try {
    const d = await api("/api/hand_eye", { text });
    $("hePaste").value = "";
    toast("标定已导入");
    if (lastStatus) { lastStatus.hand_eye = d; renderHandEye(lastStatus); }
  } catch (err) { toast(err.message); }
  poll();
});

$("heTestBtn").addEventListener("click", async () => {
  const u = $("heU").value, v = $("heV").value;
  const box = $("heTestResult");
  try {
    const d = await api("/api/hand_eye/test", { u: Number(u), v: Number(v) });
    box.className = "he-result ok";
    box.textContent = `像素 (${d.u}, ${d.v}) → X ${d.x_cm} cm，Y ${d.y_cm} cm（${d.x_mm} mm, ${d.y_mm} mm）`;
  } catch (err) {
    box.className = "he-result fail";
    box.textContent = err.message;
  }
});

$("camToggle").addEventListener("change", async (e) => {
  try { await api("/api/camera", { enabled: e.target.checked }); } catch (err) { toast(err.message); }
  poll();
});

$("camRefresh").addEventListener("click", async () => {
  lastCamListKey = "";
  await loadCameras();
  toast("已重新检测摄像头");
});

$("camSelect").addEventListener("change", async (e) => {
  const device = e.target.value;
  if (!device || device === lastCamSelected) return;
  camSwitching = true;
  camStreaming = false;
  $("camImg").removeAttribute("src");
  $("camMsg").classList.remove("hidden");
  $("camMsg").textContent = "正在切换摄像头…";
  try {
    const d = await api("/api/camera", { device });
    fillCameraSelect(d.cameras || [], d.selected || device);
    toast("已切换摄像头");
  } catch (err) {
    toast(err.message);
    lastCamListKey = "";
    await loadCameras();
  } finally {
    camSwitching = false;
  }
  poll();
});

$("quitBtn").addEventListener("click", async () => {
  if (!confirm("关闭控制台？真机模式下如果手臂离开了起点，会先回到起点再断开。")) return;
  try { await api("/api/quit", {}); } catch (e) { /* ignore */ }
  document.body.innerHTML = "<div style='padding:40px;font-size:18px'>控制台已关闭，可以关掉这个窗口。</div>";
});

// 真机二次确认
function openModal(title, text, okLabel) {
  $("modalTitle").textContent = title;
  $("modalText").textContent = text;
  $("modalOk").textContent = okLabel;
  $("modal").classList.remove("hidden");
}
$("realModeBtn").addEventListener("click", () => {
  if (!lastStatus || lastStatus.mode === "real") return;
  modalStep = 1;
  openModal("切换到真机？（第 1 次确认）",
    "切换后会连接真实的 SO-ARM101 机械臂。\n请确认：机械臂已通电并接好串口，周围没有人和障碍物，手放在电源旁边。",
    "继续");
});
$("mockModeBtn").addEventListener("click", async () => {
  if (!lastStatus || lastStatus.mode === "mock") return;
  try { await api("/api/mode", { mode: "mock" }); } catch (err) { toast(err.message); }
  poll();
});
$("modalCancel").addEventListener("click", () => { modalStep = 0; $("modal").classList.add("hidden"); });
$("modalOk").addEventListener("click", async () => {
  if (modalStep === 1) {
    modalStep = 2;
    openModal("再次确认（第 2 次确认）",
      "确定要切换到【真机】吗？\n之后每个计划仍然需要你点“执行”才会动，但请确保现场有人看着。",
      "确定切换到真机");
    return;
  }
  if (modalStep === 2) {
    modalStep = 0;
    $("modal").classList.add("hidden");
    try { await api("/api/mode", { mode: "real", confirm: true }); } catch (err) { toast(err.message); }
    poll();
  }
});

// 心跳：窗口关了后端就知道该退出了
function heartbeat() { fetch("/api/heartbeat", { method: "POST" }).catch(() => {}); }
setInterval(heartbeat, 2000);
heartbeat();
window.addEventListener("pagehide", () => {
  try { navigator.sendBeacon("/api/window_closed"); } catch (e) { /* ignore */ }
});

setInterval(poll, 400);
poll();
loadCameras();
$("chatText").focus();

// ---------------- API 设置 ----------------
function apiForm() {
  return { base_url: $("apiBase").value.trim(), model: $("apiModel").value.trim(), api_key: $("apiKey").value.trim() };
}

function showApiResult(kind, text) {
  const r = $("apiResult");
  r.className = "api-result " + kind;
  r.textContent = text;
}

async function rawJson(path, body) {
  const opt = body === undefined ? {} : {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
  };
  const r = await fetch(path, opt);
  let data = {};
  try { data = await r.json(); } catch (e) { /* ignore */ }
  if (!r.ok) throw new Error(data.error || `请求失败 (${r.status})`);
  return data;
}

async function openApiModal() {
  $("apiKey").value = "";
  $("apiKey").type = "password";
  $("apiKeyShow").textContent = "显示";
  $("apiResult").className = "api-result hidden";
  try {
    const d = await rawJson("/api/llm_settings");
    $("apiBase").value = d.base_url || "";
    $("apiModel").value = d.model || "";
    $("apiKeyHint").textContent = d.api_key_set ? d.api_key_hint + "，留空表示不修改" : "未设置";
    const box = $("presetBtns");
    box.innerHTML = "";
    for (const p of d.presets || []) {
      const b = document.createElement("button");
      b.type = "button";
      b.className = "preset-btn";
      b.textContent = p.name;
      b.title = p.base_url + (p.model ? "  ·  " + p.model : "");
      b.addEventListener("click", () => {
        $("apiBase").value = p.base_url;
        if (p.model) $("apiModel").value = p.model;
        showApiResult("pending", `已填入 ${p.name} 的接口地址${p.model ? "和模型名" : ""}，点“保存”才会生效。`);
      });
      box.appendChild(b);
    }
    if (d.mock_llm) showApiResult("pending", "当前用的是假模型（--mock-llm），保存的配置会在不用假模型启动时生效。");
  } catch (err) {
    showApiResult("fail", "读取设置失败：" + err.message);
  }
  $("apiModal").classList.remove("hidden");
  $("apiBase").focus();
}

function closeApiModal() {
  $("apiModal").classList.add("hidden");
  $("apiKey").value = "";  // 不在页面里留着输入的 key
}

$("apiBtn").addEventListener("click", openApiModal);
$("apiClose").addEventListener("click", closeApiModal);
$("apiCancel").addEventListener("click", closeApiModal);
$("apiModal").addEventListener("mousedown", (e) => { if (e.target === $("apiModal")) closeApiModal(); });

$("apiKeyShow").addEventListener("click", () => {
  const k = $("apiKey");
  const show = k.type === "password";
  k.type = show ? "text" : "password";
  $("apiKeyShow").textContent = show ? "隐藏" : "显示";
});

$("apiTest").addEventListener("click", async () => {
  const btn = $("apiTest");
  btn.disabled = true;
  showApiResult("pending", "正在测试连接…");
  try {
    const d = await rawJson("/api/llm_test", apiForm());
    let text = (d.ok ? "✓ " : "✗ ") + (d.message || "");
    if (d.ok && d.returned_model) text += `\n返回的模型名：${d.returned_model}`;
    if (d.ok && d.available_models && d.available_models.length) text += `\n可用模型：${d.available_models.join("、")}`;
    if (d.elapsed_s !== undefined) text += `\n用时 ${d.elapsed_s}s`;
    showApiResult(d.ok ? "ok" : "fail", text);
  } catch (err) {
    showApiResult("fail", "✗ 测试失败：" + err.message);
  } finally {
    btn.disabled = false;
  }
});

$("apiSave").addEventListener("click", async () => {
  const btn = $("apiSave");
  btn.disabled = true;
  try {
    const d = await rawJson("/api/llm_settings", apiForm());
    $("apiKey").value = "";
    toast(`API 设置已保存：${d.model}`);
    closeApiModal();
  } catch (err) {
    showApiResult("fail", "✗ 保存失败：" + err.message);
  } finally {
    btn.disabled = false;
  }
  poll();
});

if (location.hash === "#api") openApiModal();  // 方便截图/直接打开设置面板
if (location.hash === "#calibrate") openCalModal();

// ---------------- 九点标定 ----------------
let calSession = {
  image_points: Array(9).fill(null),
  platform_points: Array(9).fill(null),
  grid_points: [],
  solve: null,
  width: 640,
  height: 480,
  captured: false,
};
let calSelected = 0;
let calImage = null;
let calManualNext = 0;

function openCalModal() {
  $("calModal").classList.remove("hidden");
  renderCalTable();
  drawCalCanvas();
}
function closeCalModal() {
  $("calModal").classList.add("hidden");
}

function applyCalSession(d) {
  calSession = {
    image_points: d.image_points || Array(9).fill(null),
    platform_points: d.platform_points || Array(9).fill(null),
    grid_points: d.grid_points || [],
    solve: d.solve || null,
    width: d.width || 640,
    height: d.height || 480,
    captured: !!d.captured,
  };
  if (d.cols) $("calCols").value = d.cols;
  if (d.rows) $("calRows").value = d.rows;
  if (d.detect) {
    $("calDetectMsg").textContent = `已识别 ${d.detect.cols}×${d.detect.rows} 圆点阵，并取出 9 个点。可点击图上编号点进行调整。`;
  }
  if (d.solve) showSolveResult(d.solve);
  renderCalTable();
  if (d.captured) loadCalImage();
  else drawCalCanvas();
}

function showSolveResult(solve) {
  const box = $("calSolveMsg");
  if (!solve) { box.textContent = ""; return; }
  const rms = Number(solve.rms_mm).toFixed(2);
  let text = `RMS 重投影误差 ${rms} mm`;
  if (solve.outliers && solve.outliers.length) {
    text += `。偏差较大的点：${solve.outliers.join("、")}，可重新采集后再算一次。`;
    box.className = "he-result fail";
  } else {
    text += "。可以保存并立即使用。";
    box.className = "he-result ok";
  }
  box.textContent = text;
}

function renderCalTable() {
  const tb = $("calTable").querySelector("tbody");
  const solve = calSession.solve;
  let html = "";
  for (let i = 0; i < 9; i++) {
    const ip = calSession.image_points[i];
    const pp = calSession.platform_points[i];
    const err = solve && solve.per_point && solve.per_point[i] ? solve.per_point[i] : null;
    const outlier = err && err.outlier;
    html += `<tr data-idx="${i}" class="${i === calSelected ? "selected" : ""} ${outlier ? "outlier" : ""}">
      <td>${i + 1}</td>
      <td><input data-k="u" data-i="${i}" type="number" step="0.1" value="${ip ? Number(ip[0]).toFixed(1) : ""}"></td>
      <td><input data-k="v" data-i="${i}" type="number" step="0.1" value="${ip ? Number(ip[1]).toFixed(1) : ""}"></td>
      <td><input data-k="x" data-i="${i}" type="number" step="0.1" value="${pp ? Number(pp[0]).toFixed(1) : ""}"></td>
      <td><input data-k="y" data-i="${i}" type="number" step="0.1" value="${pp ? Number(pp[1]).toFixed(1) : ""}"></td>
      <td><button type="button" class="btn small-btn" data-sample="${i + 1}">采集当前位置</button></td>
      <td>${err ? Number(err.error_mm).toFixed(2) : "–"}</td>
    </tr>`;
  }
  tb.innerHTML = html;
}

function collectCalPointsFromTable() {
  const image_points = [];
  const platform_points = [];
  for (let i = 0; i < 9; i++) {
    const u = $("calTable").querySelector(`input[data-k="u"][data-i="${i}"]`);
    const v = $("calTable").querySelector(`input[data-k="v"][data-i="${i}"]`);
    const x = $("calTable").querySelector(`input[data-k="x"][data-i="${i}"]`);
    const y = $("calTable").querySelector(`input[data-k="y"][data-i="${i}"]`);
    image_points.push(u && v && u.value !== "" && v.value !== "" ? [Number(u.value), Number(v.value)] : null);
    platform_points.push(x && y && x.value !== "" && y.value !== "" ? [Number(x.value), Number(y.value)] : null);
  }
  calSession.image_points = image_points;
  calSession.platform_points = platform_points;
  return { image_points, platform_points };
}

function loadCalImage() {
  const img = new Image();
  img.onload = () => {
    calImage = img;
    $("calCanvasMsg").classList.add("hidden");
    drawCalCanvas();
  };
  img.onerror = () => {
    $("calCanvasMsg").classList.remove("hidden");
    $("calCanvasMsg").textContent = "标定图像加载失败";
  };
  img.src = "/api/hand_eye/capture.jpg?overlay=0&t=" + Date.now();
}

function drawCalCanvas() {
  const canvas = $("calCanvas");
  const ctx = canvas.getContext("2d");
  const w = calSession.width || 640;
  const h = calSession.height || 480;
  canvas.width = w;
  canvas.height = h;
  ctx.fillStyle = "#0b0f17";
  ctx.fillRect(0, 0, w, h);
  if (calImage) ctx.drawImage(calImage, 0, 0, w, h);
  (calSession.grid_points || []).forEach((p) => {
    ctx.beginPath();
    ctx.arc(p[0], p[1], 3, 0, Math.PI * 2);
    ctx.strokeStyle = "rgba(255,255,255,.55)";
    ctx.stroke();
  });
  (calSession.image_points || []).forEach((p, i) => {
    if (!p) return;
    ctx.beginPath();
    ctx.arc(p[0], p[1], 12, 0, Math.PI * 2);
    ctx.lineWidth = i === calSelected ? 3 : 2;
    ctx.strokeStyle = i === calSelected ? "#fbbf24" : "#38bdf8";
    ctx.stroke();
    const label = String(i + 1);
    const tx = p[0] + 14;
    const ty = p[1] - 12;
    ctx.font = "bold 16px sans-serif";
    ctx.lineWidth = 4;
    ctx.strokeStyle = "#111827";
    ctx.strokeText(label, tx, ty);
    ctx.fillStyle = i === calSelected ? "#f59e0b" : "#1d4ed8";
    ctx.fillText(label, tx, ty);
  });
}

function canvasEventToPixel(canvas, ev) {
  const rect = canvas.getBoundingClientRect();
  const x = (ev.clientX - rect.left) * (canvas.width / rect.width);
  const y = (ev.clientY - rect.top) * (canvas.height / rect.height);
  return [x, y];
}

function nearestCalPoint(u, v) {
  let best = -1, bestD = 18;
  (calSession.image_points || []).forEach((p, i) => {
    if (!p) return;
    const d = Math.hypot(p[0] - u, p[1] - v);
    if (d < bestD) { bestD = d; best = i; }
  });
  return best;
}

async function syncCalPoints(rerender) {
  const pts = collectCalPointsFromTable();
  const d = await api("/api/hand_eye/points", pts);
  calSession.image_points = d.image_points || pts.image_points;
  calSession.platform_points = d.platform_points || pts.platform_points;
  calSession.solve = d.solve || null;
  if (rerender) {
    applyCalSession(d);
  } else {
    drawCalCanvas();
  }
}

$("heStartBtn").addEventListener("click", openCalModal);
$("calClose").addEventListener("click", closeCalModal);
$("calModal").addEventListener("mousedown", (e) => { if (e.target === $("calModal")) closeCalModal(); });

$("heResetBtn").addEventListener("click", async () => {
  if (!confirm("恢复仓库自带的默认标定？当前自定义 hand_eye.json 会被删除。")) return;
  try {
    const d = await api("/api/hand_eye/reset", {});
    toast("已恢复默认标定");
    if (lastStatus) { lastStatus.hand_eye = d; renderHandEye(lastStatus); }
  } catch (err) { toast(err.message); }
  poll();
});

$("calCaptureBtn").addEventListener("click", async () => {
  try {
    const d = await api("/api/hand_eye/capture", {});
    calManualNext = 0;
    calSelected = 0;
    applyCalSession(d);
    toast("已采集当前画面");
  } catch (err) { toast(err.message); }
});

$("calDetectBtn").addEventListener("click", async () => {
  try {
    if (!calSession.captured) await api("/api/hand_eye/capture", {});
    const d = await api("/api/hand_eye/detect", {
      cols: Number($("calCols").value || 5),
      rows: Number($("calRows").value || 7),
      try_swap: true,
    });
    applyCalSession(d);
    toast("已自动识别 9 个标定点");
  } catch (err) {
    $("calDetectMsg").textContent = err.message + " 请按 1→9 在图上点击圆心。";
    toast(err.message);
  }
});

$("calCanvas").addEventListener("click", async (ev) => {
  if (!calSession.captured) { toast("请先采集当前画面"); return; }
  const canvas = $("calCanvas");
  const [u, v] = canvasEventToPixel(canvas, ev);
  const near = nearestCalPoint(u, v);
  if (near >= 0) calSelected = near;
  else if (calSession.image_points.some(p => !p)) {
    const idx = calSession.image_points.findIndex(p => !p);
    calSelected = idx >= 0 ? idx : calManualNext;
  }
  calSession.image_points[calSelected] = [u, v];
  calManualNext = Math.min(8, calSelected + 1);
  drawCalCanvas();
  renderCalTable();
  try { await syncCalPoints(true); } catch (err) { toast(err.message); }
});

function highlightCalRow(idx) {
  calSelected = idx;
  $("calTable").querySelectorAll("tr[data-idx]").forEach((tr) => {
    tr.classList.toggle("selected", Number(tr.dataset.idx) === idx);
  });
  drawCalCanvas();
}

$("calTable").addEventListener("click", (ev) => {
  const btn = ev.target.closest("button[data-sample]");
  const row = ev.target.closest("tr[data-idx]");
  if (row) highlightCalRow(Number(row.dataset.idx));
  if (!btn) return;
  ev.preventDefault();
  const index = Number(btn.dataset.sample);
  api("/api/hand_eye/sample", { index }).then((d) => {
    applyCalSession(d);
    toast(`已采集第 ${index} 点的当前位置`);
  }).catch((err) => toast(err.message));
});

$("calTable").addEventListener("input", () => {
  collectCalPointsFromTable();
  drawCalCanvas();
});
$("calTable").addEventListener("change", async () => {
  try { await syncCalPoints(false); } catch (err) { toast(err.message); }
});

$("calTorqueOffBtn").addEventListener("click", async () => {
  try {
    const d = await api("/api/hand_eye/torque", { enabled: false });
    toast(d.torque && d.torque.note ? d.torque.note : "已释放力矩");
  } catch (err) { toast(err.message); }
  poll();
});
$("calTorqueOnBtn").addEventListener("click", async () => {
  try {
    await api("/api/hand_eye/torque", { enabled: true });
    toast("已恢复力矩");
  } catch (err) { toast(err.message); }
  poll();
});

$("calSolveBtn").addEventListener("click", async () => {
  try {
    const pts = collectCalPointsFromTable();
    const d = await api("/api/hand_eye/solve", pts);
    applyCalSession(d);
    toast("单应矩阵已计算");
  } catch (err) {
    $("calSolveMsg").className = "he-result fail";
    $("calSolveMsg").textContent = err.message;
    toast(err.message);
  }
});

$("calSaveBtn").addEventListener("click", async () => {
  try {
    const pts = collectCalPointsFromTable();
    const d = await api("/api/hand_eye/save", pts);
    applyCalSession(d);
    toast("标定已保存，正在使用新结果");
    poll();
  } catch (err) { toast(err.message); }
});

function imageClickToPixel(img, ev) {
  const rect = img.getBoundingClientRect();
  const nw = img.naturalWidth || (lastStatus && lastStatus.camera && lastStatus.camera.width) || 640;
  const nh = img.naturalHeight || (lastStatus && lastStatus.camera && lastStatus.camera.height) || 480;
  const scale = Math.min(rect.width / nw, rect.height / nh);
  const dw = nw * scale, dh = nh * scale;
  const ox = rect.left + (rect.width - dw) / 2;
  const oy = rect.top + (rect.height - dh) / 2;
  const u = (ev.clientX - ox) / scale;
  const v = (ev.clientY - oy) / scale;
  if (u < 0 || v < 0 || u > nw || v > nh) return null;
  return { u, v, width: nw, height: nh };
}

$("camImg").addEventListener("click", async (ev) => {
  if (!lastStatus || !lastStatus.camera_enabled) return;
  const pix = imageClickToPixel($("camImg"), ev);
  if (!pix) return;
  $("heU").value = pix.u.toFixed(1);
  $("heV").value = pix.v.toFixed(1);
  const box = $("camVerify");
  try {
    const d = await api("/api/hand_eye/test", { u: pix.u, v: pix.v, width: pix.width, height: pix.height });
    const text = `像素 (${d.u.toFixed(1)}, ${d.v.toFixed(1)}) → X ${d.x_cm} cm, Y ${d.y_cm} cm（${d.x_mm} mm, ${d.y_mm} mm）`;
    box.className = "he-result ok";
    box.textContent = text;
    $("heTestResult").className = "he-result ok";
    $("heTestResult").textContent = text;
    if ($("calVerify")) {
      $("calVerify").className = "cal-verify he-result ok";
      $("calVerify").textContent = text;
    }
  } catch (err) {
    box.className = "he-result fail";
    box.textContent = err.message;
  }
});

